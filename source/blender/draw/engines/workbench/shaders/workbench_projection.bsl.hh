/* SPDX-FileCopyrightText: 2022 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/**
 * Camera projection / uv functions and utils.
 */

#include "workbench_projection_shared.hh"
#include "gpu_shader_math_base.bsl.hh"
#include "gpu_shader_math_constants.bsl.hh"
#include "gpu_shader_math_matrix_transform.bsl.hh"
#include "gpu_shader_math_safe.bsl.hh"
#include "gpu_shader_math_vector.bsl.hh"

namespace workbench_pano::camera {

/* -------------------------------------------------------------------- */
/** \name Panoramic Projections
 *
 * Adapted from Cycles to match EEVEE's coordinate system.
 * \{ */

/* All functions take film UVs and return directions in EEVEE's view space (and the inverse).
 * Directions outside of the projection are returned as `float3(0)`.
 *
 * Cycles computes panoramic directions in a space where +X is forward, +Y is left and +Z is up.
 * In EEVEE's view space, -Z is forward, -X is left and +Y is up. Formulas are kept in Cycles'
 * space so that results (and the `atan` discontinuity behind the camera) match. */

float3 cycles_from_view(float3 vV)
{
  return float3(-vV.z, -vV.x, vV.y);
}

float3 view_from_cycles(float3 D)
{
  return float3(-D.y, D.z, -D.x);
}

/* Cycles' panoramic UV (`[0..1]` over the camera frame, shift included) from film UV. */
float2 camera_uv_from_film(WorkbenchCameraData cam, float2 uv)
{
  return uv * cam.uv_scale + cam.uv_bias;
}

float2 film_uv_from_camera(WorkbenchCameraData cam, float2 uv)
{
  return (uv - cam.uv_bias) / cam.uv_scale;
}

/* Same as Cycles' `safe_normalize`. */
float2 safe_normalize_2d(float2 v)
{
  float len = length(v);
  return (len != 0.0f) ? v / len : v;
}

/* Equirectangular. Uses EEVEE's view space directly. */

float2 equirectangular_from_direction(WorkbenchCameraData cam, float3 dir)
{
  float phi = atan(-dir.x, -dir.z);
  float theta = acos(dir.y / length(dir));
  return (float2(phi, theta) - cam.equirect_bias) * cam.equirect_scale_inv;
}

float3 equirectangular_to_direction(WorkbenchCameraData cam, float2 uv)
{
  uv = uv * cam.equirect_scale + cam.equirect_bias;
  float phi = uv.x;
  float theta = uv.y;
  float sin_theta = sin(theta);
  return float3(-sin_theta * sin(phi), cos(theta), -sin_theta * cos(phi));
}

/* Central cylindrical. `equirect_*` map film UV to (longitude, height on the cylinder). */

float2 central_cylindrical_from_direction(WorkbenchCameraData cam, float3 vV)
{
  float3 D = cycles_from_view(vV);
  float z = D.z / length(D.xy);
  float theta = atan(D.y, D.x);
  return (float2(theta, z) - cam.equirect_bias) * cam.equirect_scale_inv;
}

float3 central_cylindrical_to_direction(WorkbenchCameraData cam, float2 uv)
{
  float2 theta_z = uv * cam.equirect_scale + cam.equirect_bias;
  return view_from_cycles(float3(cos(theta_z.x), sin(theta_z.x), theta_z.y));
}

/* Fish-eye. */

/* Cycles' `fisheye_to_direction`. Returns a direction in Cycles' space. */
float3 fisheye_direction(float theta, float2 uv, float r)
{
  float phi = safe_acos((r != 0.0f) ? uv.x / r : 0.0f);
  if (uv.y < 0.0f) {
    phi = -phi;
  }
  return float3(cos(theta), -cos(phi) * sin(theta), sin(phi) * sin(theta));
}

float2 fisheye_equidistant_from_direction(WorkbenchCameraData cam, float3 vV)
{
  float3 D = cycles_from_view(vV);
  float r = atan(length(D.yz), D.x) / cam.fisheye_fov;
  float2 uv = r * safe_normalize_2d(D.yz);
  return film_uv_from_camera(cam, float2(0.5f - uv.x, uv.y + 0.5f));
}

float3 fisheye_equidistant_to_direction(WorkbenchCameraData cam, float2 uv)
{
  uv = (camera_uv_from_film(cam, uv) - 0.5f) * 2.0f;
  float r = length(uv);
  if (r > 1.0f) {
    return float3(0.0f);
  }
  float theta = r * cam.fisheye_fov * 0.5f;
  return view_from_cycles(fisheye_direction(theta, uv, r));
}

float2 fisheye_equisolid_from_direction(WorkbenchCameraData cam, float3 vV)
{
  float3 D = normalize(cycles_from_view(vV));
  float theta = safe_acos(D.x);
  float r = 2.0f * cam.fisheye_lens * sin(theta * 0.5f);
  float2 uv = r * safe_normalize_2d(D.yz);
  return film_uv_from_camera(
      cam, float2(0.5f - uv.x / cam.fisheye_sensor.x, uv.y / cam.fisheye_sensor.y + 0.5f));
}

float3 fisheye_equisolid_to_direction(WorkbenchCameraData cam, float2 uv)
{
  uv = (camera_uv_from_film(cam, uv) - 0.5f) * cam.fisheye_sensor;
  float r_max = 2.0f * cam.fisheye_lens * sin(cam.fisheye_fov * 0.25f);
  float r = length(uv);
  if (r > r_max) {
    return float3(0.0f);
  }
  float theta = 2.0f * asin(r / (2.0f * cam.fisheye_lens));
  return view_from_cycles(fisheye_direction(theta, uv, r));
}

float2 fisheye_lens_polynomial_from_direction(WorkbenchCameraData cam, float3 vV)
{
  float3 D = normalize(cycles_from_view(vV));
  float theta = -safe_acos(D.x);
  float4 coeffs = cam.fisheye_polynomial;
  float coeff0 = cam.fisheye_polynomial_k0;
  /* Initialize with the closed-form solution for `coeffs.yzw = 0`. Then find the radius with
   * Newton's method, like Cycles. */
  float r = (theta - coeff0) * safe_rcp(coeffs.x);
  float4 diff_coeffs = float4(1.0f, 2.0f, 3.0f, 4.0f) * coeffs;
  for (int i = 0; i < 20; i++) {
    float old_r = r;
    float r2 = r * r;
    float F_r = theta - (coeff0 + dot(coeffs, float4(r, r2, r2 * r, r2 * r2)));
    float dF_r = dot(diff_coeffs, float4(1.0f, r, r2, r2 * r));
    r += F_r * safe_rcp(dF_r);
    if (abs(r - old_r) < 1e-6f) {
      break;
    }
  }
  float2 uv = r * safe_normalize_2d(D.yz);
  return film_uv_from_camera(
      cam, float2(0.5f - uv.x / cam.fisheye_sensor.x, uv.y / cam.fisheye_sensor.y + 0.5f));
}

float3 fisheye_lens_polynomial_to_direction(WorkbenchCameraData cam, float2 uv)
{
  uv = (camera_uv_from_film(cam, uv) - 0.5f) * cam.fisheye_sensor;
  float r = length(uv);
  float r2 = r * r;
  float theta = -(cam.fisheye_polynomial_k0 +
                  dot(cam.fisheye_polynomial, float4(r, r2, r2 * r, r2 * r2)));
  if (abs(theta) > 0.5f * cam.fisheye_fov) {
    return float3(0.0f);
  }
  return view_from_cycles(fisheye_direction(theta, uv, r));
}

/* Mirror ball. Cycles' mirror ball camera looks along -Y (instead of +X) with +Z up, so the
 * mapping to EEVEE's view space swaps Y and Z. */

float2 mirror_ball_from_direction(WorkbenchCameraData cam, float3 vV)
{
  float3 D = normalize(vV.xzy);
  D.y -= 1.0f;
  float div = 2.0f * sqrt(max(-0.5f * D.y, 0.0f));
  if (div > 0.0f) {
    D /= div;
  }
  return film_uv_from_camera(cam, float2(0.5f * (D.x + 1.0f), 0.5f * (D.z + 1.0f)));
}

float3 mirror_ball_to_direction(WorkbenchCameraData cam, float2 uv)
{
  uv = camera_uv_from_film(cam, uv);
  /* Point on the sphere. */
  float3 D;
  D.x = 2.0f * uv.x - 1.0f;
  D.z = 2.0f * uv.y - 1.0f;
  if (D.x * D.x + D.z * D.z > 1.0f) {
    return float3(0.0f);
  }
  D.y = -sqrt(max(1.0f - D.x * D.x - D.z * D.z, 0.0f));
  /* Reflection. */
  float3 I = float3(0.0f, -1.0f, 0.0f);
  float3 R = 2.0f * dot(D, I) * D - I;
  return R.xzy;
}

/* Single face of an equiangular cube-map. */

float2 equiangular_cubemap_face_from_direction(WorkbenchCameraData cam, float3 vV)
{
  float3 D = cycles_from_view(vV);
  float u = 0.5f - atan(D.y, D.x) * 2.0f / M_PI;
  float v = atan(D.z, D.x) * 2.0f / M_PI + 0.5f;
  return film_uv_from_camera(cam, float2(u, v));
}

float3 equiangular_cubemap_face_to_direction(WorkbenchCameraData cam, float2 uv)
{
  uv = camera_uv_from_film(cam, uv);
  float u = tan((0.5f - uv.x) * M_PI_2);
  float v = tan((uv.y - 0.5f) * M_PI_2);
  return view_from_cycles(normalize(float3(1.0f, u, v)));
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Regular projections
 * \{ */

float3 view_from_uv(float4x4 projmat, float2 uv)
{
  return project_point(projmat, float3(uv * 2.0f - 1.0f, 0.0f));
}

float2 uv_from_view(float4x4 projmat, bool is_persp, float3 vV)
{
  float4 tmp = projmat * float4(vV, 1.0f);
  if (is_persp && tmp.w <= 0.0f) {
    /* Return invalid coordinates for points behind the camera.
     * This can happen with panoramic projections. */
    return float2(-1.0f);
  }
  return (tmp.xy / tmp.w) * 0.5f + 0.5f;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name General functions handling all projections
 * \{ */

float3 view_from_uv(WorkbenchCameraData cam, float2 uv)
{
  float3 vV;
  switch (cam.type) {
    default:
    case WB_CAMERA_ORTHO:
    case WB_CAMERA_PERSP:
      return view_from_uv(cam.wininv, uv);
    case WB_CAMERA_PANO_EQUIRECT:
      vV = equirectangular_to_direction(cam, uv);
      break;
    case WB_CAMERA_PANO_EQUIDISTANT:
      vV = fisheye_equidistant_to_direction(cam, uv);
      break;
    case WB_CAMERA_PANO_EQUISOLID:
      vV = fisheye_equisolid_to_direction(cam, uv);
      break;
    case WB_CAMERA_PANO_FISHEYE_POLYNOMIAL:
      vV = fisheye_lens_polynomial_to_direction(cam, uv);
      break;
    case WB_CAMERA_PANO_MIRROR:
      vV = mirror_ball_to_direction(cam, uv);
      break;
    case WB_CAMERA_PANO_CUBEMAP_FACE:
      vV = equiangular_cubemap_face_to_direction(cam, uv);
      break;
    case WB_CAMERA_PANO_CYLINDRICAL:
      vV = central_cylindrical_to_direction(cam, uv);
      break;
  }
  return vV;
}

float2 uv_from_view(WorkbenchCameraData cam, float3 vV)
{
  switch (cam.type) {
    default:
    case WB_CAMERA_ORTHO:
      return uv_from_view(cam.winmat, false, vV);
    case WB_CAMERA_PERSP:
      return uv_from_view(cam.winmat, true, vV);
    case WB_CAMERA_PANO_EQUIRECT:
      return equirectangular_from_direction(cam, vV);
    case WB_CAMERA_PANO_EQUIDISTANT:
      return fisheye_equidistant_from_direction(cam, vV);
    case WB_CAMERA_PANO_EQUISOLID:
      return fisheye_equisolid_from_direction(cam, vV);
    case WB_CAMERA_PANO_FISHEYE_POLYNOMIAL:
      return fisheye_lens_polynomial_from_direction(cam, vV);
    case WB_CAMERA_PANO_MIRROR:
      return mirror_ball_from_direction(cam, vV);
    case WB_CAMERA_PANO_CUBEMAP_FACE:
      return equiangular_cubemap_face_from_direction(cam, vV);
    case WB_CAMERA_PANO_CYLINDRICAL:
      return central_cylindrical_from_direction(cam, vV);
  }
  /* Unreachable. Avoids a missing return error on some compilers. */
  return float2(-1.0f);
}

float2 uv_from_world(WorkbenchCameraData cam, float3 P)
{
  float3 vV = transform_direction(cam.viewmat, normalize(P));
  return uv_from_view(cam, vV);
}

/** \} */

}  // namespace workbench_pano::camera
