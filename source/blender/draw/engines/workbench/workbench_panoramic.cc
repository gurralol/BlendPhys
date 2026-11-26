/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup draw_engine
 *
 * Panoramic cameras, rendered as cube-face views and resampled into the film. The projections and
 * the choice of faces are shared with EEVEE (see `eevee_camera.hh`).
 */

#include "BLI_math_geom.h"
#include "BLI_math_matrix.hh"

#include "DNA_scene_types.h"

#include "GPU_capabilities.hh"

#include "workbench_private.hh"

namespace blender::workbench {

void PanoramicPass::init(const SceneState &scene_state)
{
  enabled_ = scene_state.is_panoramic;
  if (!enabled_) {
    face_color_tx_.free();
    face_depth_tx_.free();
    face_depth_in_front_tx_.free();
    distance_tx_.free();
    return;
  }

  const Camera &cam = *scene_state.camera;
  const RenderData &r = scene_state.scene->r;
  const View &default_view = View::default_get();

  eevee::CameraData &data = camera_buf_;
  data.type = eevee::camera_type_get(cam);
  data.viewmat = default_view.viewmat();
  data.viewinv = default_view.viewinv();
  data.winmat = default_view.winmat();
  data.wininv = default_view.wininv();
  data.persmat = data.winmat * data.viewmat;
  data.persinv = math::invert(data.persmat);
  /* Film UVs to camera frame UVs. */
  const float2 frame_extent = float2(scene_state.frame_extent);
  data.uv_scale = float2(scene_state.resolution) / frame_extent;
  data.uv_bias = float2(scene_state.film_offset) / frame_extent;
  data.clip_near = cam.clip_start;
  data.clip_far = cam.clip_end;
  eevee::panoramic_data_set(data, cam, r);
  data.initialized = true;
  camera_buf_.push_update();

  film_extent_ = scene_state.resolution;
  faces_.update(data, film_extent_);

  /* Same as EEVEE's film. */
  const float face_size = eevee::panoramic_face_size_get(data.type, cam, r, frame_extent);
  const int max_size = min_ii(GPU_max_texture_size(),
                              2 * math::reduce_max(scene_state.frame_extent));
  face_extent_ = int2(clamp_i(int(ceilf(face_size)), 16, max_ii(16, max_size)));
}

void PanoramicPass::sync()
{
  if (!enabled_) {
    return;
  }

  const GPUSamplerState filter = {GPU_SAMPLER_FILTERING_LINEAR};

  accumulate_ps_.init();
  accumulate_ps_.state_set(DRW_STATE_WRITE_COLOR | DRW_STATE_BLEND_ADD_FULL);
  accumulate_ps_.shader_set(ShaderCache::get().panoramic_accumulate.get());
  accumulate_ps_.bind_ubo("camera", camera_buf_);
  accumulate_ps_.bind_texture("face_color_tx", &face_color_tx_, filter);
  accumulate_ps_.bind_texture("face_depth_tx", &face_depth_tx_);
  accumulate_ps_.push_constant("face_from_camera", &face_from_camera_);
  accumulate_ps_.push_constant("face_jitter", &face_jitter_);
  accumulate_ps_.push_constant("film_offset", &film_offset_);
  accumulate_ps_.push_constant("film_extent", &film_extent_f_);
  accumulate_ps_.push_constant("face_side", eevee::panoramic_face_side);
  accumulate_ps_.push_constant("use_bilinear", &use_bilinear_);
  accumulate_ps_.draw_procedural(GPU_PRIM_TRIS, 1, 3);

  resolve_ps_.init();
  resolve_ps_.state_set(DRW_STATE_WRITE_COLOR);
  resolve_ps_.shader_set(ShaderCache::get().panoramic_resolve.get());
  resolve_ps_.bind_texture("accum_color_tx", &accum_color_tx_);
  resolve_ps_.bind_texture("accum_weight_tx", &accum_weight_tx_);
  resolve_ps_.draw_procedural(GPU_PRIM_TRIS, 1, 3);
}

void PanoramicPass::face_matrices_get(const int face,
                                      const float2 sample_offset,
                                      float4x4 &r_viewmat,
                                      float4x4 &r_winmat) const
{
  const eevee::CameraData &cam = camera_buf_;
  /* Over-scan each face so that neighbor faces overlap, like in EEVEE. */
  const float side = cam.clip_near * eevee::panoramic_face_side;
  r_viewmat = eevee::cubeface_mat(face) * cam.viewmat;
  r_winmat = math::projection::perspective(
      -side, side, -side, side, cam.clip_near, cam.clip_far);

  if (sample_offset != float2(0.0f)) {
    float4x4 persmat = r_winmat * r_viewmat;
    window_translate_m4(r_winmat.ptr(),
                        persmat.ptr(),
                        sample_offset.x / face_extent_.x,
                        sample_offset.y / face_extent_.y);
  }
}

void PanoramicPass::begin_sample()
{
  const eGPUTextureUsage face_usage = GPU_TEXTURE_USAGE_GENERAL;
  face_color_tx_.ensure_2d(gpu::TextureFormat::SFLOAT_16_16_16_16, face_extent_, face_usage);
  face_depth_tx_.ensure_2d(gpu::TextureFormat::SFLOAT_32_DEPTH_UINT_8, face_extent_, face_usage);
  face_depth_in_front_tx_.ensure_2d(
      gpu::TextureFormat::SFLOAT_32_DEPTH_UINT_8, face_extent_, face_usage);

  const eGPUTextureUsage accum_usage = GPU_TEXTURE_USAGE_SHADER_READ |
                                       GPU_TEXTURE_USAGE_ATTACHMENT;
  accum_color_tx_.acquire_2d(film_extent_, gpu::TextureFormat::SFLOAT_16_16_16_16, accum_usage);
  accum_weight_tx_.acquire_2d(film_extent_, gpu::TextureFormat::SFLOAT_32_32, accum_usage);

  accumulate_fb_.ensure(GPU_ATTACHMENT_NONE,
                        GPU_ATTACHMENT_TEXTURE(accum_color_tx_),
                        GPU_ATTACHMENT_TEXTURE(accum_weight_tx_));
  accumulate_fb_.bind();
  GPU_framebuffer_clear_color(accumulate_fb_, double4(0.0));
}

void PanoramicPass::accumulate(Manager &manager,
                               const int face,
                               const float2 sample_offset,
                               const bool use_bilinear)
{
  face_from_camera_ = eevee::cubeface_mat(face);
  /* The face projection is offset by `sample_offset / face_extent` in NDC (see
   * #face_matrices_get). The film samples move by half of the offset in pixels, like the
   * projection of a regular render. */
  face_jitter_ = sample_offset / float2(face_extent_);
  film_offset_ = sample_offset * 0.5f;
  film_extent_f_ = float2(film_extent_);
  use_bilinear_ = int(use_bilinear);

  accumulate_fb_.bind();
  manager.submit(accumulate_ps_);
}

void PanoramicPass::resolve(Manager &manager, SceneResources &resources, bool write_distance)
{
  if (write_distance) {
    distance_tx_.ensure_2d(
        gpu::TextureFormat::SFLOAT_32, film_extent_, GPU_TEXTURE_USAGE_GENERAL);
    resolve_fb_.ensure(GPU_ATTACHMENT_NONE,
                       GPU_ATTACHMENT_TEXTURE(resources.color_tx),
                       GPU_ATTACHMENT_TEXTURE(distance_tx_));
  }
  else {
    resolve_fb_.ensure(GPU_ATTACHMENT_NONE, GPU_ATTACHMENT_TEXTURE(resources.color_tx));
  }
  resolve_fb_.bind();
  manager.submit(resolve_ps_);

  accum_color_tx_.release();
  accum_weight_tx_.release();
}

}  // namespace blender::workbench
