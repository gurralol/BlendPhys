/* SPDX-FileCopyrightText: 2021 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup eevee
 */

#include "BKE_screen.hh"
#include "BLI_array.hh"
#include "BLI_math_base_safe.h"
#include "BLI_math_matrix.hh"
#include "BLI_rect.h"
#include "BLI_vector.hh"

#include "CLG_log.h"

#include "DRW_render.hh"

#include "DNA_camera_types.h"
#include "DNA_view3d_types.h"

#include "RE_engine.h"
#include "RE_pipeline.h"
#include "render_types.h"

#include "eevee_camera.hh"
#include "eevee_instance.hh"

namespace blender::eevee {

/* -------------------------------------------------------------------- */
/** \name Panoramic Projections
 *
 * CPU version of the panoramic projections in `eevee_camera_lib.bsl.hh`, used to find which
 * cube-face views a panoramic camera needs. Keep in sync with the shader versions.
 * \{ */

static float3 view_from_cycles(const float3 &D)
{
  return float3(-D.y, D.z, -D.x);
}

/* Cycles' `fisheye_to_direction`. Returns a direction in Cycles' space. */
static float3 fisheye_direction(float theta, const float2 &uv, float r)
{
  float phi = safe_acosf((r != 0.0f) ? uv.x / r : 0.0f);
  if (uv.y < 0.0f) {
    phi = -phi;
  }
  return float3(cosf(theta), -cosf(phi) * sinf(theta), sinf(phi) * sinf(theta));
}

float3 panoramic_view_from_film_uv(const CameraData &cam, const float2 &uv)
{
  const float2 camera_uv = uv * cam.uv_scale + cam.uv_bias;
  switch (cam.type) {
    case CAMERA_PANO_EQUIRECT: {
      const float2 phi_theta = uv * cam.equirect_scale + cam.equirect_bias;
      const float sin_theta = sinf(phi_theta.y);
      return float3(-sin_theta * sinf(phi_theta.x),
                    cosf(phi_theta.y),
                    -sin_theta * cosf(phi_theta.x));
    }
    case CAMERA_PANO_CYLINDRICAL: {
      const float2 theta_z = uv * cam.equirect_scale + cam.equirect_bias;
      return view_from_cycles(float3(cosf(theta_z.x), sinf(theta_z.x), theta_z.y));
    }
    case CAMERA_PANO_EQUIDISTANT: {
      const float2 p = (camera_uv - 0.5f) * 2.0f;
      const float r = math::length(p);
      if (r > 1.0f) {
        return float3(0.0f);
      }
      return view_from_cycles(fisheye_direction(r * cam.fisheye_fov * 0.5f, p, r));
    }
    case CAMERA_PANO_EQUISOLID: {
      const float2 p = (camera_uv - 0.5f) * cam.fisheye_sensor;
      const float r_max = 2.0f * cam.fisheye_lens * sinf(cam.fisheye_fov * 0.25f);
      const float r = math::length(p);
      if (r > r_max) {
        return float3(0.0f);
      }
      const float theta = 2.0f * asinf(r / (2.0f * cam.fisheye_lens));
      return view_from_cycles(fisheye_direction(theta, p, r));
    }
    case CAMERA_PANO_FISHEYE_POLYNOMIAL: {
      const float2 p = (camera_uv - 0.5f) * cam.fisheye_sensor;
      const float r = math::length(p);
      const float r2 = r * r;
      const float theta = -(cam.fisheye_polynomial_k0 +
                            math::dot(cam.fisheye_polynomial, float4(r, r2, r2 * r, r2 * r2)));
      if (fabsf(theta) > 0.5f * cam.fisheye_fov) {
        return float3(0.0f);
      }
      return view_from_cycles(fisheye_direction(theta, p, r));
    }
    case CAMERA_PANO_MIRROR: {
      float3 D;
      D.x = 2.0f * camera_uv.x - 1.0f;
      D.z = 2.0f * camera_uv.y - 1.0f;
      if (D.x * D.x + D.z * D.z > 1.0f) {
        return float3(0.0f);
      }
      D.y = -sqrtf(max_ff(1.0f - D.x * D.x - D.z * D.z, 0.0f));
      const float3 I = float3(0.0f, -1.0f, 0.0f);
      const float3 R = 2.0f * math::dot(D, I) * D - I;
      return float3(R.x, R.z, R.y);
    }
    case CAMERA_PANO_CUBEMAP_FACE: {
      const float u = tanf((0.5f - camera_uv.x) * float(M_PI_2));
      const float v = tanf((camera_uv.y - 0.5f) * float(M_PI_2));
      return view_from_cycles(math::normalize(float3(1.0f, u, v)));
    }
    default:
      BLI_assert_unreachable();
      return float3(0.0f, 0.0f, -1.0f);
  }
}

static float3 cycles_from_view(const float3 &vV)
{
  return float3(-vV.z, -vV.x, vV.y);
}

/* Same as Cycles' `safe_normalize`. */
static float2 safe_normalize_2d(const float2 &v)
{
  const float len = math::length(v);
  return (len != 0.0f) ? v / len : v;
}

float2 panoramic_film_uv_from_view(const CameraData &cam, const float3 &vV)
{
  auto film_uv_from_camera = [&](const float2 &uv) { return (uv - cam.uv_bias) / cam.uv_scale; };
  switch (cam.type) {
    case CAMERA_PANO_EQUIRECT: {
      const float phi = atan2f(-vV.x, -vV.z);
      const float theta = safe_acosf(vV.y / math::length(vV));
      return (float2(phi, theta) - cam.equirect_bias) * cam.equirect_scale_inv;
    }
    case CAMERA_PANO_CYLINDRICAL: {
      const float3 D = cycles_from_view(vV);
      const float z = D.z / math::length(float2(D.x, D.y));
      const float theta = atan2f(D.y, D.x);
      return (float2(theta, z) - cam.equirect_bias) * cam.equirect_scale_inv;
    }
    case CAMERA_PANO_EQUIDISTANT: {
      const float3 D = cycles_from_view(vV);
      const float2 yz = float2(D.y, D.z);
      const float r = atan2f(math::length(yz), D.x) / cam.fisheye_fov;
      const float2 uv = r * safe_normalize_2d(yz);
      return film_uv_from_camera(float2(0.5f - uv.x, uv.y + 0.5f));
    }
    case CAMERA_PANO_EQUISOLID: {
      const float3 D = math::normalize(cycles_from_view(vV));
      const float theta = safe_acosf(D.x);
      const float r = 2.0f * cam.fisheye_lens * sinf(theta * 0.5f);
      const float2 uv = r * safe_normalize_2d(float2(D.y, D.z));
      return film_uv_from_camera(float2(0.5f - uv.x / cam.fisheye_sensor.x,
                                        uv.y / cam.fisheye_sensor.y + 0.5f));
    }
    case CAMERA_PANO_FISHEYE_POLYNOMIAL: {
      const float3 D = math::normalize(cycles_from_view(vV));
      const float theta = -safe_acosf(D.x);
      const float4 coeffs = cam.fisheye_polynomial;
      const float coeff0 = cam.fisheye_polynomial_k0;
      const float4 diff_coeffs = float4(1.0f, 2.0f, 3.0f, 4.0f) * coeffs;
      float r = (theta - coeff0) * math::safe_rcp(coeffs.x);
      for (int i = 0; i < 20; i++) {
        const float old_r = r;
        const float r2 = r * r;
        const float F_r = theta - (coeff0 + math::dot(coeffs, float4(r, r2, r2 * r, r2 * r2)));
        const float dF_r = math::dot(diff_coeffs, float4(1.0f, r, r2, r2 * r));
        r += F_r * math::safe_rcp(dF_r);
        if (fabsf(r - old_r) < 1e-6f) {
          break;
        }
      }
      const float2 uv = r * safe_normalize_2d(float2(D.y, D.z));
      return film_uv_from_camera(float2(0.5f - uv.x / cam.fisheye_sensor.x,
                                        uv.y / cam.fisheye_sensor.y + 0.5f));
    }
    case CAMERA_PANO_MIRROR: {
      float3 D = math::normalize(float3(vV.x, vV.z, vV.y));
      D.y -= 1.0f;
      const float div = 2.0f * sqrtf(max_ff(-0.5f * D.y, 0.0f));
      if (div > 0.0f) {
        D /= div;
      }
      return film_uv_from_camera(float2(0.5f * (D.x + 1.0f), 0.5f * (D.z + 1.0f)));
    }
    case CAMERA_PANO_CUBEMAP_FACE: {
      const float3 D = cycles_from_view(vV);
      const float u = 0.5f - atan2f(D.y, D.x) * 2.0f / float(M_PI);
      const float v = atan2f(D.z, D.x) * 2.0f / float(M_PI) + 0.5f;
      return film_uv_from_camera(float2(u, v));
    }
    default:
      BLI_assert_unreachable();
      return float2(-1.0f);
  }
}

eCameraType camera_type_get(const blender::Camera &cam)
{
  switch (cam.type) {
    default:
    case CAM_PERSP:
      return CAMERA_PERSP;
    case CAM_ORTHO:
      return CAMERA_ORTHO;
    case CAM_PANO:
      switch (cam.panorama_type) {
        case CAM_PANORAMA_EQUIRECTANGULAR:
          return CAMERA_PANO_EQUIRECT;
        case CAM_PANORAMA_FISHEYE_EQUIDISTANT:
          return CAMERA_PANO_EQUIDISTANT;
        case CAM_PANORAMA_FISHEYE_EQUISOLID:
          return CAMERA_PANO_EQUISOLID;
        case CAM_PANORAMA_MIRRORBALL:
          return CAMERA_PANO_MIRROR;
        case CAM_PANORAMA_FISHEYE_LENS_POLYNOMIAL:
          return CAMERA_PANO_FISHEYE_POLYNOMIAL;
        case CAM_PANORAMA_EQUIANGULAR_CUBEMAP_FACE:
          return CAMERA_PANO_CUBEMAP_FACE;
        case CAM_PANORAMA_CENTRAL_CYLINDRICAL:
          return CAMERA_PANO_CYLINDRICAL;
        default:
          return CAMERA_PERSP;
      }
  }
}

float2 panoramic_sensor_size_get(const blender::Camera &cam, const RenderData &r)
{
  /* Same as Cycles' sensor fit for panoramic cameras (see `blender_camera_sync`). */
  const float fit_xratio = float(r.xsch) * r.xasp;
  const float fit_yratio = float(r.ysch) * r.yasp;
  bool horizontal_fit;
  float sensor_size;
  switch (cam.sensor_fit) {
    case CAMERA_SENSOR_FIT_HOR:
      horizontal_fit = true;
      sensor_size = cam.sensor_x;
      break;
    case CAMERA_SENSOR_FIT_VERT:
      horizontal_fit = false;
      sensor_size = cam.sensor_y;
      break;
    case CAMERA_SENSOR_FIT_AUTO:
    default:
      horizontal_fit = fit_xratio > fit_yratio;
      sensor_size = cam.sensor_x;
      break;
  }
  if (horizontal_fit) {
    return float2(sensor_size, sensor_size * fit_yratio / fit_xratio);
  }
  return float2(sensor_size * fit_xratio / fit_yratio, sensor_size);
}

void panoramic_data_set(CameraData &data, const blender::Camera &cam, const RenderData &r)
{
  data.fisheye_fov = data.fisheye_lens = -1.0f;
  data.fisheye_polynomial = float4(0.0f);
  data.fisheye_polynomial_k0 = 0.0f;
  data.fisheye_sensor = float2(1.0f);
  data.equirect_bias = float2(0.0f);
  data.equirect_scale = float2(0.0f);
  data.equirect_scale_inv = float2(0.0f);

  if (is_panoramic(data.type)) {
    /* Camera shift offsets panoramic projections like in Cycles. */
    data.uv_bias += float2(cam.shiftx, cam.shifty);
  }

  /* Parameters follow Cycles' conventions (see `intern/cycles/kernel/camera/projection.h`). */
  switch (data.type) {
    case CAMERA_PANO_EQUIRECT:
      /* Cycles' `equirectangular_range`. */
      data.equirect_scale = float2(cam.longitude_min - cam.longitude_max,
                                   cam.latitude_min - cam.latitude_max);
      data.equirect_bias = float2(-cam.longitude_min, float(M_PI_2) - cam.latitude_min);
      break;
    case CAMERA_PANO_CYLINDRICAL: {
      /* Cycles' `central_cylindrical_range`, as a linear mapping to (longitude, height). */
      const float radius = max_ff(cam.central_cylindrical_radius, 1e-6f);
      const float4 range = float4(-cam.central_cylindrical_range_u_min,
                                  -cam.central_cylindrical_range_u_max,
                                  cam.central_cylindrical_range_v_min / radius,
                                  cam.central_cylindrical_range_v_max / radius);
      data.equirect_scale = float2(range.y - range.x, range.w - range.z);
      data.equirect_bias = float2(range.x, range.z);
      break;
    }
    case CAMERA_PANO_EQUIDISTANT:
    case CAMERA_PANO_EQUISOLID:
    case CAMERA_PANO_FISHEYE_POLYNOMIAL:
      data.fisheye_fov = cam.fisheye_fov;
      data.fisheye_lens = cam.fisheye_lens;
      data.fisheye_polynomial_k0 = cam.fisheye_polynomial_k0;
      data.fisheye_polynomial = float4(cam.fisheye_polynomial_k1,
                                       cam.fisheye_polynomial_k2,
                                       cam.fisheye_polynomial_k3,
                                       cam.fisheye_polynomial_k4);
      data.fisheye_sensor = panoramic_sensor_size_get(cam, r);
      break;
    default:
      break;
  }

  if (ELEM(data.type, CAMERA_PANO_EQUIRECT, CAMERA_PANO_CYLINDRICAL)) {
    /* Combine with the film to camera UV mapping to avoid doing extra computation in shaders. */
    data.equirect_bias += data.uv_bias * data.equirect_scale;
    data.equirect_scale *= data.uv_scale;
    for (int i : IndexRange(2)) {
      data.equirect_scale_inv[i] = (data.equirect_scale[i] != 0.0f) ?
                                       1.0f / data.equirect_scale[i] :
                                       0.0f;
    }
  }
}

float panoramic_face_size_get(const eCameraType type,
                              const blender::Camera &cam,
                              const RenderData &r,
                              const float2 frame_extent)
{
  BLI_assert(is_panoramic(type));

  /* Angle covered by a film pixel (per axis) where the projection is the densest. */
  float2 pixel_angle;
  switch (type) {
    case CAMERA_PANO_EQUIRECT: {
      const float2 range = float2(cam.longitude_max - cam.longitude_min,
                                  cam.latitude_max - cam.latitude_min);
      pixel_angle = math::abs(range) / frame_extent;
      break;
    }
    case CAMERA_PANO_CYLINDRICAL: {
      /* The height `z` maps to an angle `atan(z)`, which is the densest at `z = 0`. */
      const float radius = max_ff(cam.central_cylindrical_radius, 1e-6f);
      const float2 range = float2(
          cam.central_cylindrical_range_u_max - cam.central_cylindrical_range_u_min,
          (cam.central_cylindrical_range_v_max - cam.central_cylindrical_range_v_min) / radius);
      pixel_angle = math::abs(range) / frame_extent;
      break;
    }
    case CAMERA_PANO_EQUIDISTANT:
      /* The whole frame (as an ellipse) covers the field of view. */
      pixel_angle = float2(cam.fisheye_fov) / frame_extent;
      break;
    case CAMERA_PANO_EQUISOLID: {
      /* `r = 2 * lens * sin(theta / 2)`: the densest at the center, where `dr / dtheta = lens`. */
      const float2 sensor_pixel_size = panoramic_sensor_size_get(cam, r) / frame_extent;
      pixel_angle = sensor_pixel_size / max_ff(cam.fisheye_lens, 1e-6f);
      break;
    }
    case CAMERA_PANO_FISHEYE_POLYNOMIAL: {
      /* `theta = -(k0 + k1 * r + k2 * r^2 + k3 * r^3 + k4 * r^4)`. Search the radius with the
       * smallest angle per millimeter on the sensor. */
      const float2 sensor = panoramic_sensor_size_get(cam, r);
      const float max_radius = math::length(sensor * 0.5f);
      float min_derivative = FLT_MAX;
      for (int i : IndexRange(17)) {
        const float radius = max_radius * float(i) / 16.0f;
        const float derivative = cam.fisheye_polynomial_k1 +
                                 2.0f * cam.fisheye_polynomial_k2 * radius +
                                 3.0f * cam.fisheye_polynomial_k3 * radius * radius +
                                 4.0f * cam.fisheye_polynomial_k4 * radius * radius * radius;
        min_derivative = min_ff(min_derivative, fabsf(derivative));
      }
      pixel_angle = (sensor / frame_extent) * min_derivative;
      break;
    }
    case CAMERA_PANO_MIRROR:
      /* Reflection doubles the angle of the ball normal. The densest at the center, where a
       * frame half-extent spans 2 radians. */
      pixel_angle = float2(4.0f) / frame_extent;
      break;
    case CAMERA_PANO_CUBEMAP_FACE:
      /* The frame spans 90 degrees with a constant angular density. */
      pixel_angle = float2(float(M_PI_2)) / frame_extent;
      break;
    default:
      BLI_assert_unreachable();
      pixel_angle = float2(float(M_PI_2)) / frame_extent;
      break;
  }
  /* A face covers `[-panoramic_face_side..panoramic_face_side]` on the unit plane. At its center,
   * one radian spans `size / (2 * panoramic_face_side)` pixels. */
  return 2.0f * panoramic_face_side / max_ff(math::reduce_min(pixel_angle), 1e-6f);
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Camera
 * \{ */

void Camera::init()
{
  const Object *camera_eval = inst_.camera_eval_object;

  CameraData &data = data_;

  if (camera_eval && camera_eval->type == OB_CAMERA) {
    data.type = camera_type_get(*reinterpret_cast<const blender::Camera *>(camera_eval->data));
  }
  else if (inst_.drw_view) {
    data.type = inst_.drw_view->is_persp() ? CAMERA_PERSP : CAMERA_ORTHO;
  }
  else {
    /* Light-probe baking. */
    data.type = CAMERA_PERSP;
  }

  float overscan = 0.0f;
  /* Panoramic projections are rendered as cube faces and have no use for over-scan. */
  if ((inst_.scene->eevee.flag & SCE_EEVEE_OVERSCAN) && (inst_.drw_view || inst_.render) &&
      !is_panoramic())
  {
    overscan = inst_.scene->eevee.overscan / 100.0f;
  }
  overscan_changed_ = assign_if_different(overscan_, overscan);
  camera_changed_ = assign_if_different(last_camera_object_, inst_.camera_orig_object);
}

void Camera::sync()
{
  const Object *camera_eval = inst_.camera_eval_object;

  CameraData &data = data_;

  int2 display_extent = inst_.film.display_extent_get();
  int2 film_extent = inst_.film.film_extent_get();
  int2 film_offset = inst_.film.film_offset_get();
  /* Over-scan in film pixel. Not the same as `render_overscan_get`. */
  int film_overscan = Film::overscan_pixels_get(overscan_, film_extent);

  rcti film_rect;
  BLI_rcti_init(&film_rect,
                film_offset.x,
                film_offset.x + film_extent.x,
                film_offset.y,
                film_offset.y + film_extent.y);

  Bounds<float2> uv_region = {float2(0.0f), float2(display_extent)};
  if (inst_.drw_view) {
    float2 uv_scale = float4(inst_.rv3d->viewcamtexcofac).xy();
    float2 uv_bias = float4(inst_.rv3d->viewcamtexcofac).zw();
    /* UV region inside the display extent reference frame. */
    uv_region.min = (-uv_bias * float2(display_extent)) / uv_scale;
    uv_region.max = uv_region.min + (float2(display_extent) / uv_scale);
  }

  data.uv_scale = float2(film_extent + film_overscan * 2) / uv_region.size();
  data.uv_bias = (float2(film_offset - film_overscan) - uv_region.min) / uv_region.size();

  if (inst_.is_baking()) {
    /* Any view so that shadows and light culling works during irradiance bake. */
    draw::View &view = inst_.volume_probes.bake.view_z_;
    data.viewmat = view.viewmat();
    data.viewinv = view.viewinv();
    data.winmat = view.winmat();
    data.type = CAMERA_ORTHO;

    /* \note Follow camera parameters where distances are positive in front of the camera. */
    data.clip_near = -view.far_clip();
    data.clip_far = -view.near_clip();
    data.fisheye_fov = data.fisheye_lens = -1.0f;
    data.equirect_bias = float2(0.0f);
    data.equirect_scale = float2(0.0f);
    data.uv_scale = float2(1.0f);
    data.uv_bias = float2(0.0f);
  }
  else if (inst_.drw_view) {
    data.viewmat = inst_.drw_view->viewmat();
    data.viewinv = inst_.drw_view->viewinv();
    data.winmat = inst_.drw_view->winmat();

    if (film_offset != int2(0) || film_extent != display_extent) {
      data.winmat = projection_crop_matrix(film_offset, film_extent, display_extent) * data.winmat;
    }

    if (overscan_ != 0.0f) {
      data.winmat = projection_overscan_matrix(film_extent, int2(film_overscan)) * data.winmat;
    }
  }
  else if (inst_.render) {
    const Render *re = inst_.render->re;

    RE_GetCameraWindow(inst_.render->re, camera_eval, data.winmat.ptr());

    RE_GetCameraModelMatrix(re, camera_eval, data.viewinv.ptr());
    data.viewmat = math::invert(data.viewinv);

    rctf viewplane = re->viewplane;
    BKE_camera_params_crop_viewplane(&viewplane, UNPACK2(display_extent), &film_rect);

    RE_GetWindowMatrixWithOverscan(this->is_orthographic(),
                                   re->clip_start,
                                   re->clip_end,
                                   viewplane,
                                   overscan_,
                                   data.winmat.ptr());
  }
  else {
    data.viewmat = float4x4::identity();
    data.viewinv = float4x4::identity();
    data.winmat = math::projection::perspective(-0.1f, 0.1f, -0.1f, 0.1f, 0.1f, 1.0f);
  }

  data.wininv = math::invert(data.winmat);
  data.persmat = data.winmat * data.viewmat;
  data.persinv = math::invert(data.persmat);

  is_camera_object_ = false;
  if (camera_eval && camera_eval->type == OB_CAMERA) {
    const blender::Camera *cam = reinterpret_cast<const blender::Camera *>(camera_eval->data);
    data.clip_near = cam->clip_start;
    data.clip_far = cam->clip_end;
    panoramic_data_set(data, *cam, inst_.scene->r);
    is_camera_object_ = true;
  }
  else if (inst_.drw_view) {
    /* \note Follow camera parameters where distances are positive in front of the camera. */
    data.clip_near = -inst_.drw_view->near_clip();
    data.clip_far = -inst_.drw_view->far_clip();
    data.fisheye_fov = data.fisheye_lens = -1.0f;
    data.equirect_bias = float2(0.0f);
    data.equirect_scale = float2(0.0f);
  }

  data_.initialized = true;

  update_bounds();

  if (this->is_panoramic() && panoramic_faces_.update(data_, film_extent)) {
    CLOG_DEBUG(&Instance::log,
               "Panoramic camera: rendering %d cube faces (posX %d, negX %d, posY %d, negY %d, "
               "posZ %d, negZ %d)",
               panoramic_faces_.visible_count(),
               int(panoramic_faces_.visible(0)),
               int(panoramic_faces_.visible(1)),
               int(panoramic_faces_.visible(2)),
               int(panoramic_faces_.visible(3)),
               int(panoramic_faces_.visible(4)),
               int(panoramic_faces_.visible(5)));
  }
}

bool PanoramicFaces::update(const CameraData &cam, const int2 film_extent)
{
  /* The needed faces only depend on the projection, not on the camera transform. Avoid
   * recomputing them when navigating in camera view. */
  const std::array<float, 20> key = {float(cam.type),
                                     cam.uv_scale.x,
                                     cam.uv_scale.y,
                                     cam.uv_bias.x,
                                     cam.uv_bias.y,
                                     cam.equirect_scale.x,
                                     cam.equirect_scale.y,
                                     cam.equirect_bias.x,
                                     cam.equirect_bias.y,
                                     cam.fisheye_fov,
                                     cam.fisheye_lens,
                                     cam.fisheye_polynomial_k0,
                                     cam.fisheye_polynomial.x,
                                     cam.fisheye_polynomial.y,
                                     cam.fisheye_polynomial.z,
                                     cam.fisheye_polynomial.w,
                                     cam.fisheye_sensor.x,
                                     cam.fisheye_sensor.y,
                                     float(film_extent.x),
                                     float(film_extent.y)};
  if (key == key_) {
    return false;
  }
  key_ = key;

  /* A face is needed if the direction of at least one film pixel center is inside its primary
   * region, the part of the sphere where it is the closest face. Primary regions are smaller than
   * the face frustums (see #panoramic_face_side), so every film pixel is covered by an enabled
   * view. A coarse grid of pixel centers finds most faces, then only the cells near a primary
   * region border or near the projection border are tested pixel by pixel. */
  std::array<float3x3, 6> face_rotation;
  for (int face : IndexRange(6)) {
    face_rotation[face] = float3x3(cubeface_mat(face));
  }
  auto in_face = [&](int face, const float3 &dir) {
    const float3 v = face_rotation[face] * dir;
    return -v.z >= math::max(fabsf(v.x), fabsf(v.y));
  };
  /* Conservative test of a direction being within an angle (given by its sine) of the primary
   * region. Each of the 4 half-spaces that bound the region is expanded by that angle. */
  auto near_face = [&](int face, const float3 &dir, float sin_margin) {
    const float3 v = face_rotation[face] * dir * float(M_SQRT1_2);
    return (v.z + v.x <= sin_margin) && (v.z - v.x <= sin_margin) &&
           (v.z + v.y <= sin_margin) && (v.z - v.y <= sin_margin);
  };
  auto direction_at = [&](int x, int y) {
    const float2 uv = (float2(x, y) + 0.5f) / float2(film_extent);
    const float3 dir = panoramic_view_from_film_uv(cam, uv);
    const float len = math::length(dir);
    if (!(len > 0.0f) || !std::isfinite(len)) {
      return float3(0.0f);
    }
    return dir / len;
  };
  auto is_valid = [](const float3 &dir) { return dir != float3(0.0f); };

  std::array<bool, 6> visible = {};
  int visible_count = 0;
  auto mark_visible = [&](int face) {
    if (!visible[face]) {
      visible[face] = true;
      visible_count++;
    }
  };
  auto scan_pixels = [&](int x_min, int x_max, int y_min, int y_max) {
    for (int y = y_min; y <= y_max; y++) {
      for (int x = x_min; x <= x_max; x++) {
        const float3 dir = direction_at(x, y);
        if (!is_valid(dir)) {
          continue;
        }
        for (int face : IndexRange(6)) {
          if (!visible[face] && in_face(face, dir)) {
            mark_visible(face);
          }
        }
        if (visible_count == 6) {
          return;
        }
      }
    }
  };

  /* Grid of pixel centers, always including the last row and column. */
  const int step = max_ii(1, (math::reduce_max(film_extent) + 127) / 128);
  auto grid_coords = [&](int size) {
    Vector<int> coords;
    for (int i = 0; i < size - 1; i += step) {
      coords.append(i);
    }
    coords.append(max_ii(size - 1, 0));
    if (coords.size() == 1) {
      coords.append(coords[0]);
    }
    return coords;
  };
  const Vector<int> xs = grid_coords(film_extent.x);
  const Vector<int> ys = grid_coords(film_extent.y);
  Array<float3> samples(xs.size() * ys.size());
  for (int j : ys.index_range()) {
    for (int i : xs.index_range()) {
      samples[j * xs.size() + i] = direction_at(xs[i], ys[j]);
    }
  }

  /* Cells to scan pixel by pixel for each face. The last entry is for the cells crossing the
   * projection border, which are scanned for all faces. */
  std::array<Vector<int2>, 7> cells_to_scan;
  for (int j : IndexRange(ys.size() - 1)) {
    for (int i : IndexRange(xs.size() - 1)) {
      const float3 corners[4] = {samples[j * xs.size() + i],
                                 samples[j * xs.size() + i + 1],
                                 samples[(j + 1) * xs.size() + i],
                                 samples[(j + 1) * xs.size() + i + 1]};
      if (!is_valid(corners[0]) || !is_valid(corners[1]) || !is_valid(corners[2]) ||
          !is_valid(corners[3]))
      {
        cells_to_scan[6].append(int2(i, j));
        continue;
      }
      for (int face : IndexRange(6)) {
        for (const float3 &corner : corners) {
          if (in_face(face, corner)) {
            mark_visible(face);
          }
        }
      }
      /* Pixel centers inside the cell are within half its diagonal of a corner. Add some margin
       * for the curvature of the projection. */
      auto angle = [](const float3 &a, const float3 &b) {
        return acosf(clamp_f(math::dot(a, b), -1.0f, 1.0f));
      };
      const float diagonal = math::max(angle(corners[0], corners[3]),
                                       angle(corners[1], corners[2]));
      const float sin_margin = sinf(min_ff(0.5f * diagonal * 1.25f + 1e-4f, float(M_PI_2)));
      for (int face : IndexRange(6)) {
        if (visible[face]) {
          continue;
        }
        for (const float3 &corner : corners) {
          if (near_face(face, corner, sin_margin)) {
            cells_to_scan[face].append(int2(i, j));
            break;
          }
        }
      }
    }
  }

  auto scan_cell = [&](const int2 &cell) {
    scan_pixels(xs[cell.x], xs[cell.x + 1], ys[cell.y], ys[cell.y + 1]);
  };
  for (const int2 &cell : cells_to_scan[6]) {
    if (visible_count == 6) {
      break;
    }
    scan_cell(cell);
  }
  for (int face : IndexRange(6)) {
    for (const int2 &cell : cells_to_scan[face]) {
      if (visible[face]) {
        break;
      }
      scan_cell(cell);
    }
  }

  if (visible_count == 0) {
    /* Nothing is inside the projection. Still render a view so the film gets written. */
    mark_visible(5);
  }
  visible_ = visible;
  return true;
}

void Camera::update_bounds()
{
  if (this->is_panoramic()) {
    /* Panoramic cameras can see in every direction. */
    bound_sphere.center = data_.viewinv.location();
    bound_sphere.radius = data_.clip_far;
    /* Diagonal of a cube-face view (including its over-scan) at unit distance. */
    data_.screen_diagonal_length = 2.0f * panoramic_face_side * float(M_SQRT2);
    return;
  }

  float left, right, bottom, top, near, far;
  projmat_dimensions(data_.winmat.ptr(), &left, &right, &bottom, &top, &near, &far);

  BoundBox bbox;
  bbox.vec[0][2] = bbox.vec[3][2] = bbox.vec[7][2] = bbox.vec[4][2] = -near;
  bbox.vec[0][0] = bbox.vec[3][0] = left;
  bbox.vec[4][0] = bbox.vec[7][0] = right;
  bbox.vec[0][1] = bbox.vec[4][1] = bottom;
  bbox.vec[7][1] = bbox.vec[3][1] = top;

  /* Get the coordinates of the far plane. */
  if (!this->is_orthographic()) {
    float sca_far = far / near;
    left *= sca_far;
    right *= sca_far;
    bottom *= sca_far;
    top *= sca_far;
  }

  bbox.vec[1][2] = bbox.vec[2][2] = bbox.vec[6][2] = bbox.vec[5][2] = -far;
  bbox.vec[1][0] = bbox.vec[2][0] = left;
  bbox.vec[6][0] = bbox.vec[5][0] = right;
  bbox.vec[1][1] = bbox.vec[5][1] = bottom;
  bbox.vec[2][1] = bbox.vec[6][1] = top;

  bound_sphere.center = {0.0f, 0.0f, 0.0f};
  bound_sphere.radius = 0.0f;

  for (auto i : IndexRange(8)) {
    bound_sphere.center += float3(bbox.vec[i]);
  }
  bound_sphere.center /= 8.0f;
  for (auto i : IndexRange(8)) {
    float dist_sqr = math::distance_squared(bound_sphere.center, float3(bbox.vec[i]));
    bound_sphere.radius = max_ff(bound_sphere.radius, dist_sqr);
  }
  bound_sphere.radius = sqrtf(bound_sphere.radius);

  /* Transform into world space. */
  bound_sphere.center = math::transform_point(data_.viewinv, bound_sphere.center);

  /* Compute diagonal length. */
  float2 p0 = float2(bbox.vec[0]) / (this->is_perspective() ? bbox.vec[0][2] : 1.0f);
  float2 p1 = float2(bbox.vec[7]) / (this->is_perspective() ? bbox.vec[7][2] : 1.0f);
  data_.screen_diagonal_length = math::distance(p0, p1);
}

float Camera::panoramic_face_size_get(int2 display_extent) const
{
  BLI_assert(this->is_panoramic());
  const Object *camera_eval = inst_.camera_eval_object;
  const blender::Camera *cam = reinterpret_cast<const blender::Camera *>(camera_eval->data);

  /* Size of the camera frame in film pixels. */
  float2 frame_extent = float2(display_extent);
  if (inst_.drw_view) {
    frame_extent /= float4(inst_.rv3d->viewcamtexcofac).xy();
  }
  return eevee::panoramic_face_size_get(data_.type, *cam, inst_.scene->r, frame_extent);
}

float4x4 Camera::projection_crop_matrix(int2 film_offset, int2 film_extent, int2 display_extent)
{
  float2 uv_min = float2(film_offset) / float2(display_extent);
  float2 uv_max = float2(film_offset + film_extent) / float2(display_extent);

  float2 ndc_min = uv_min * 2.0f - 1.0f;
  float2 ndc_max = uv_max * 2.0f - 1.0f;

  float2 ndc_size = ndc_max - ndc_min;
  float2 ndc_center = (ndc_min + ndc_max) * 0.5f;

  float2 scale = 2.0f / ndc_size;
  float2 offset = -ndc_center * scale;

  float4x4 crop_matrix = float4x4::identity();
  crop_matrix[0][0] = scale.x;
  crop_matrix[1][1] = scale.y;
  crop_matrix[3][0] = offset.x;
  crop_matrix[3][1] = offset.y;

  return crop_matrix;
}

float4x4 Camera::projection_overscan_matrix(int2 film_extent, int2 film_overscan)
{
  float2 overscan_scale = float2(film_extent) / float2(film_extent + film_overscan * 2);

  float4x4 overscan_matrix = float4x4::identity();
  overscan_matrix[0][0] = overscan_scale.x;
  overscan_matrix[1][1] = overscan_scale.y;

  return overscan_matrix;
}

/** \} */

}  // namespace blender::eevee
