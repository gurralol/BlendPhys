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

#include "draw_view.bsl.hh"
#include "workbench_projection.bsl.hh"
#include "overlay_shader_shared.hh"

namespace overlay::panoramic {

float4 project_view(const UniformData &theme, ViewMatrices view, float3 vP)
{
  if (!theme.is_panoramic) {
    return view.point_view_to_homogenous(vP);
  }
  float distance = length(vP);
  float cos_angle = -vP.z / max(distance, 1e-30f);
  bool valid = distance > 0.0f;
  switch (theme.camera.type) {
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
  float2 uv = workbench_pano::camera::uv_from_view(theme.camera, vP);
  if (!valid || any(isnan(uv)) || any(isinf(uv))) {
    /* Discards the primitive. */
    return float4(NAN_FLT);
  }
  float2 ndc = (uv * 2.0f - 1.0f) * theme.panoramic_ndc_scale_bias.xy +
               theme.panoramic_ndc_scale_bias.zw;
  return float4(ndc * distance, (-view.winmat[2][2] * distance + view.winmat[3][2]), distance);
}

float4 project_world(const UniformData &theme, ViewMatrices view, float3 P)
{
  return project_view(theme, view, view.point_world_to_view(P));
}

}  // namespace overlay::panoramic
