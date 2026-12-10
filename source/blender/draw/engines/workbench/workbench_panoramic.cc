/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup draw_engine
 *
 * Panoramic cameras, rendered as cube-face views and resampled into the film. The projections and
 * the choice of faces are shared with EEVEE (see `eevee_camera.hh`).
 */

#include "BLI_math_geom_c.hh"
#include "BLI_math_matrix.hh"

#include <cmath>

#include "DNA_scene_types.h"
#include "DNA_screen_types.h"
#include "DNA_view3d_types.h"

#include "GPU_capabilities.hh"

#include "ED_view3d.hh"

#include "DRW_panoramic.hh"

#include "workbench_engine.h"
#include "workbench_private.hh"

namespace blender::workbench {

const Camera *viewport_panoramic_camera_get(const DRWContext &ctx)
{
  return viewport_panoramic_camera_get(ctx.scene, ctx.v3d, ctx.rv3d);
}

const Camera *viewport_panoramic_camera_get(const Scene *scene,
                                            const View3D *v3d,
                                            const RegionView3D *rv3d)
{
  if (scene == nullptr || v3d == nullptr || rv3d == nullptr || rv3d->persp != RV3D_CAMOB ||
      v3d->camera == nullptr || v3d->camera->type != OB_CAMERA)
  {
    return nullptr;
  }
  /* Same engine choice as `DRWContext::enable_engines`. */
  const bool workbench_draws = v3d->shading.type == OB_SOLID ||
                               (v3d->shading.type == OB_RENDER &&
                                ED_view3d_engine_type(scene, v3d->shading.type) ==
                                    &DRW_engine_viewport_workbench_type);
  if (!workbench_draws) {
    return nullptr;
  }
  const Camera &cam = DRW_object_get_data_for_drawing<Camera>(*v3d->camera);
  return workbench_pano::is_panoramic(workbench_pano::camera_type_get(cam)) ? &cam : nullptr;
}

void panoramic_camera_data_set(workbench_pano::WorkbenchCameraData &data,
                               const Camera &cam,
                               const RenderData &r,
                               const float4x4 &viewmat,
                               const float4x4 &winmat,
                               const float4 &uv_scale_bias)
{
  data.type = workbench_pano::camera_type_get(cam);
  data.viewmat = viewmat;
  data.viewinv = math::invert(viewmat);
  data.winmat = winmat;
  data.wininv = math::invert(winmat);
  data.persmat = data.winmat * data.viewmat;
  data.persinv = math::invert(data.persmat);
  data.uv_scale = uv_scale_bias.xy();
  data.uv_bias = uv_scale_bias.zw();
  data.clip_near = cam.clip_start;
  data.clip_far = cam.clip_end;
  workbench_pano::panoramic_data_set(data, cam, r);
  data.initialized = true;
}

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

  workbench_pano::WorkbenchCameraData &data = camera_buf_;
  /* Film UVs to camera frame UVs. */
  const float2 frame_extent = scene_state.frame_extent;
  const float4 uv_scale_bias = float4(float2(scene_state.resolution) / frame_extent,
                                      float2(scene_state.film_offset) / frame_extent);
  panoramic_camera_data_set(
      data, cam, r, default_view.viewmat(), default_view.winmat(), uv_scale_bias);
  camera_buf_.push_update();

  film_extent_ = scene_state.resolution;
  faces_.update(data, film_extent_);

  /* Overlays project points the same way to be occluded by the panorama. */
  depth_coefs_ = float2(data.winmat[2][2], data.winmat[3][2]);

  /* Same as EEVEE's film. */
  const float face_size = workbench_pano::panoramic_face_size_get(data.type, cam, r, frame_extent);
  const int max_size = min_ii(GPU_max_texture_size(),
                              2 * math::reduce_max(scene_state.resolution));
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
  accumulate_ps_.push_constant("face_side", workbench_pano::panoramic_face_side);
  accumulate_ps_.push_constant("use_bilinear", &use_bilinear_);
  accumulate_ps_.draw_procedural(GPU_PRIM_TRIS, 1, 3);

  resolve_ps_.init();
  resolve_ps_.state_set(DRW_STATE_WRITE_COLOR | DRW_STATE_WRITE_DEPTH | DRW_STATE_DEPTH_ALWAYS);
  resolve_ps_.shader_set(ShaderCache::get().panoramic_resolve.get());
  resolve_ps_.bind_texture("accum_color_tx", &accum_color_tx_);
  resolve_ps_.bind_texture("accum_weight_tx", &accum_weight_tx_);
  resolve_ps_.push_constant("depth_coefs", &depth_coefs_);
  resolve_ps_.draw_procedural(GPU_PRIM_TRIS, 1, 3);
}

void PanoramicPass::face_matrices_get(const int face,
                                      const float2 sample_offset,
                                      float4x4 &r_viewmat,
                                      float4x4 &r_winmat) const
{
  const workbench_pano::WorkbenchCameraData &cam = camera_buf_;
  /* Over-scan each face so that neighbor faces overlap, like in EEVEE. */
  const float side = cam.clip_near * workbench_pano::panoramic_face_side;
  r_viewmat = workbench_pano::cubeface_mat(face) * cam.viewmat;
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
  face_from_camera_ = workbench_pano::cubeface_mat(face);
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
    resolve_fb_.ensure(GPU_ATTACHMENT_TEXTURE(resources.depth_tx),
                       GPU_ATTACHMENT_TEXTURE(resources.color_tx),
                       GPU_ATTACHMENT_TEXTURE(distance_tx_));
  }
  else {
    resolve_fb_.ensure(GPU_ATTACHMENT_TEXTURE(resources.depth_tx),
                       GPU_ATTACHMENT_TEXTURE(resources.color_tx));
  }
  resolve_fb_.bind();
  manager.submit(resolve_ps_);

  accum_color_tx_.release();
  accum_weight_tx_.release();
}

}  // namespace blender::workbench

namespace blender {

/** Projection of the viewport's panoramic camera, or false when the view isn't panoramic. */
static bool viewport_panoramic_data_get(const Scene *scene,
                                        const View3D *v3d,
                                        const ARegion *region,
                                        workbench_pano::WorkbenchCameraData &r_data)
{
  if (region == nullptr || region->regiontype != RGN_TYPE_WINDOW ||
      region->regiondata == nullptr)
  {
    return false;
  }
  const RegionView3D *rv3d = static_cast<const RegionView3D *>(region->regiondata);
  const Camera *cam = workbench::viewport_panoramic_camera_get(scene, v3d, rv3d);
  if (cam == nullptr) {
    return false;
  }
  /* Same projection as the overlays (see `overlay_panoramic_lib.glsl`). */
  workbench::panoramic_camera_data_set(r_data,
                                       *cam,
                                       scene->r,
                                       float4x4(rv3d->viewmat),
                                       float4x4(rv3d->winmat),
                                       float4(rv3d->viewcamtexcofac));
  return true;
}

bool DRW_view3d_panoramic_project(const Scene *scene,
                                  const View3D *v3d,
                                  const ARegion *region,
                                  const float3 &co,
                                  float2 &r_region_co,
                                  bool *r_in_projection)
{
  workbench_pano::WorkbenchCameraData data;
  if (!viewport_panoramic_data_get(scene, v3d, region, data)) {
    return false;
  }
  const float3 vP = math::transform_point(data.viewmat, co);
  if (math::length_squared(vP) == 0.0f) {
    return false;
  }
  const float2 uv = workbench_pano::panoramic_film_uv_from_view(data, vP);
  if (!std::isfinite(uv.x) || !std::isfinite(uv.y)) {
    return false;
  }
  r_region_co = uv * float2(region->winx, region->winy);
  if (r_in_projection) {
    const float3 dir = workbench_pano::panoramic_view_from_film_uv(data, uv);
    *r_in_projection = !math::is_zero(dir) && math::dot(dir, vP) > 0.0f;
  }
  return true;
}

bool DRW_view3d_panoramic_unproject(const Scene *scene,
                                    const View3D *v3d,
                                    const ARegion *region,
                                    const float2 &region_co,
                                    float3 &r_dir)
{
  workbench_pano::WorkbenchCameraData data;
  if (!viewport_panoramic_data_get(scene, v3d, region, data)) {
    return false;
  }
  const float2 uv = region_co / float2(region->winx, region->winy);
  const float3 vV = workbench_pano::panoramic_view_from_film_uv(data, uv);
  if (math::is_zero(vV)) {
    return false;
  }
  r_dir = math::normalize(math::transform_direction(data.viewinv, vV));
  return true;
}

}  // namespace blender
