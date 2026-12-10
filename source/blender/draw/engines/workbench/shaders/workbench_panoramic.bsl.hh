/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/**
 * Panoramic cameras.
 *
 * The scene is rendered as up to 6 perspective cube-face views that share the camera origin.
 * `accumulate` adds one face to the film pixels that look into it, weighted to cross-fade where
 * neighbor faces overlap. `resolve` divides by the accumulated weight. Film pixels outside of the
 * projection are opaque black, like in Cycles.
 */

#pragma once

#include "workbench_projection.bsl.hh"
#include "gpu_shader_fullscreen.bsl.hh"

/** Distance written for the background and outside of the projection. */
#define PANORAMIC_DISTANCE_BACKGROUND 1e10f

namespace workbench::panoramic {

[[vertex]] void vert([[vertex_id]] const int &vert_id, [[position]] float4 &out_pos)
{
  fullscreen_vertex(vert_id, out_pos);
}

struct Accumulate {
  [[uniform(0)]] const WorkbenchCameraData &camera;
  [[sampler(0)]] sampler2D face_color_tx;
  [[sampler(1)]] sampler2DDepth face_depth_tx;

  /** Rotation from the camera view space to the face view space. */
  [[push_constant]] const float4x4 face_from_camera;
  /** Sub-pixel offset of the face projection, in NDC. */
  [[push_constant]] const float2 face_jitter;
  /** Sub-pixel offset of the film samples, in film pixels. */
  [[push_constant]] const float2 film_offset;
  [[push_constant]] const float2 film_extent;
  /** Half size of the face on the plane at unit distance. */
  [[push_constant]] const float face_side;
  /** Interpolate the face color instead of using the nearest texel. */
  [[push_constant]] const int use_bilinear;
};

struct AccumulateOut {
  [[frag_color(0)]] float4 color;
  /** Weight, and distance from the camera times weight. */
  [[frag_color(1)]] float2 weight_distance;
};

[[fragment]] void accumulate_frag([[frag_coord]] const float4 &frag_co,
                                  [[resource_table]] Accumulate &srt,
                                  [[out]] AccumulateOut &frag_out)
{
  float2 uv = (frag_co.xy - srt.film_offset) / srt.film_extent;
  float3 vV = workbench_pano::camera::view_from_uv(srt.camera, uv);
  if (all(equal(vV, float3(0.0f))) || any(isnan(vV))) {
    /* Outside of the projection. */
    gpu_discard_fragment();
    return;
  }

  float3 fV = (srt.face_from_camera * float4(vV, 0.0f)).xyz;
  if (fV.z >= 0.0f) {
    gpu_discard_fragment();
    return;
  }
  /* Position on the face plane at unit distance. */
  float2 plane = fV.xy / -fV.z;
  float tangent = max(abs(plane.x), abs(plane.y));
  /* Full weight inside the region where this face is the closest one, fading out towards the
   * border of the face. Every direction is inside the full weight region of a face. */
  float weight = 1.0f - smoothstep(1.0f, srt.face_side, tangent);
  if (tangent >= srt.face_side || weight <= 0.0f) {
    gpu_discard_fragment();
    return;
  }

  float2 face_uv = (plane / srt.face_side + srt.face_jitter) * 0.5f + 0.5f;
  int2 face_extent = textureSize(srt.face_color_tx, 0).xy;
  int2 texel = clamp(int2(floor(face_uv * float2(face_extent))), int2(0), face_extent - 1);

  float4 color = (srt.use_bilinear != 0) ? texture(srt.face_color_tx, face_uv) :
                                           texelFetch(srt.face_color_tx, texel, 0);

  float depth = texelFetch(srt.face_depth_tx, texel, 0).r;
  float distance = PANORAMIC_DISTANCE_BACKGROUND;
  if (depth < 1.0f) {
    float near = srt.camera.clip_near;
    float far = srt.camera.clip_far;
    float view_depth = 2.0f * near * far / ((far + near) - (depth * 2.0f - 1.0f) * (far - near));
    distance = view_depth * length(fV) / -fV.z;
  }

  frag_out.color = color * weight;
  frag_out.weight_distance = float2(weight, distance * weight);
}


struct Resolve {
  [[sampler(0)]] sampler2D accum_color_tx;
  [[sampler(1)]] sampler2D accum_weight_tx;
  /**
   * `winmat[2][2]` and `winmat[3][2]` of the viewport projection. The depth buffer stores the
   * perspective depth of the distance from the camera, like the overlays draw with in panoramic
   * views (see `overlay_panoramic_lib.glsl`).
   */
  [[push_constant]] const float2 depth_coefs;
};

struct ResolveOut {
  [[frag_color(0)]] float4 color;
  /** Distance from the camera, for the depth pass. */
  [[frag_color(1)]] float distance;
};

[[fragment]] void resolve_frag([[frag_coord]] const float4 &frag_co,
                               [[resource_table]] Resolve &srt,
                               [[out]] ResolveOut &frag_out,
                               [[frag_depth(any)]] float &frag_depth)
{
  int2 texel = int2(frag_co.xy);
  float2 weight_distance = texelFetch(srt.accum_weight_tx, texel, 0).xy;
  if (weight_distance.x > 0.0f) {
    frag_out.color = texelFetch(srt.accum_color_tx, texel, 0) / weight_distance.x;
    frag_out.distance = weight_distance.y / weight_distance.x;
  }
  else {
    frag_out.color = float4(0.0f, 0.0f, 0.0f, 1.0f);
    frag_out.distance = PANORAMIC_DISTANCE_BACKGROUND;
  }
  if (weight_distance.x > 0.0f && frag_out.distance < PANORAMIC_DISTANCE_BACKGROUND) {
    float distance = frag_out.distance;
    float ndc_depth = (-srt.depth_coefs.x * distance + srt.depth_coefs.y) / distance;
    frag_depth = clamp(ndc_depth * 0.5f + 0.5f, 0.0f, 1.0f);
  }
  else {
    frag_depth = 1.0f;
  }
}


}  // namespace workbench::panoramic

PipelineGraphic workbench_panoramic_accumulate(workbench::panoramic::vert, workbench::panoramic::accumulate_frag);

PipelineGraphic workbench_panoramic_resolve(workbench::panoramic::vert, workbench::panoramic::resolve_frag);
