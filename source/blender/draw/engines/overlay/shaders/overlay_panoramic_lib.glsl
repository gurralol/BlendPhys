/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/**
 * Projection of overlays in panoramic camera views.
 *
 * When Workbench shows the viewport through a panoramic camera (see
 * `workbench::viewport_panoramic_camera_get`), overlays use the camera's projection instead of
 * the perspective matrix of the view. Points are projected one by one, so primitives stay straight
 * between their vertices.
 *
 * The clip-space position keeps `w` as the distance to the camera, so near and far clipping and
 * offsets in `NDC * w` keep working. Depth uses the perspective depth curve of the view, with the
 * view depth replaced by the distance to the camera. Workbench writes the same depth for the
 * panorama.
 *
 * Without a panoramic camera, these functions are the same as the `drw_*` ones.
 */

#pragma once

#include "infos/overlay_common_infos.hh"

SHADER_LIBRARY_CREATE_INFO(draw_globals)

#include "draw_view_lib.glsl"
#include "workbench_projection.bsl.hh"
#include "gpu_shader_utildefines.bsl.hh"

bool overlay_is_panoramic()
{
  return uniform_buf.is_panoramic;
}

/* Clip-space depth (`z`) of a point at `distance` from the camera, with `w = distance`. */
float overlay_panoramic_clip_depth(float distance)
{
  float4x4 winmat = drw_view().winmat;
  return -winmat[2][2] * distance + winmat[3][2];
}

float4 overlay_point_view_to_homogenous(float3 vP)
{
  if (!uniform_buf.is_panoramic) {
    return drw_point_view_to_homogenous(vP);
  }
  float distance = length(vP);
  float cos_angle = -vP.z / max(distance, 1e-30f);
  bool valid = distance > 0.0f;
  switch (uniform_buf.camera.type) {
    case WB_CAMERA_PANO_EQUIDISTANT:
    case WB_CAMERA_PANO_EQUISOLID:
    case WB_CAMERA_PANO_FISHEYE_POLYNOMIAL:
    case WB_CAMERA_PANO_MIRROR:
      /* The direction right behind the camera maps to a whole circle. */
      valid = valid && cos_angle > -0.9999f;
      break;
    case WB_CAMERA_PANO_CUBEMAP_FACE:
      valid = valid && cos_angle > 1e-4f;
      break;
    default:
      break;
  }
  float2 uv = workbench_pano::camera::uv_from_view(uniform_buf.camera, vP);
  if (!valid || any(isnan(uv)) || any(isinf(uv))) {
    /* Discards the primitive. */
    return float4(NAN_FLT);
  }
  float2 ndc = (uv * 2.0f - 1.0f) * uniform_buf.panoramic_ndc_scale_bias.xy +
               uniform_buf.panoramic_ndc_scale_bias.zw;
  return float4(ndc * distance, overlay_panoramic_clip_depth(distance), distance);
}

float4 overlay_point_world_to_homogenous(float3 P)
{
  if (!uniform_buf.is_panoramic) {
    return drw_point_world_to_homogenous(P);
  }
  return overlay_point_view_to_homogenous(drw_point_world_to_view(P));
}

float3 overlay_point_view_to_ndc(float3 vP)
{
  return drw_perspective_divide(overlay_point_view_to_homogenous(vP));
}

float3 overlay_point_world_to_ndc(float3 P)
{
  return drw_perspective_divide(overlay_point_world_to_homogenous(P));
}

/* Depth buffer value of a view-space point, for shaders writing `gl_FragDepth`. */
float overlay_depth_view_to_screen(float3 vP)
{
  if (!uniform_buf.is_panoramic) {
    return drw_depth_view_to_screen(vP.z);
  }
  float distance = length(vP);
  return (overlay_panoramic_clip_depth(distance) / distance) * 0.5f + 0.5f;
}

/**
 * Same as `mul_project_m4_v3_zfac`: converts a size in pixels at `co` into world units. The
 * distance to the camera replaces the view depth in panoramic views.
 */
float overlay_mul_project_m4_v3_zfac(float pixel_fac, float3 co)
{
  float3 vP = drw_point_world_to_view(co).xyz;
  if (uniform_buf.is_panoramic) {
    return pixel_fac * length(vP);
  }
  float4x4 winmat = drw_view().winmat;
  return pixel_fac *
         (winmat[0][3] * vP.x + winmat[1][3] * vP.y + winmat[2][3] * vP.z + winmat[3][3]);
}
