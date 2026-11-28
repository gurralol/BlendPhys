/* SPDX-FileCopyrightText: 2021 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/** \file
 * \ingroup eevee
 */

#include <array>

#include "BLI_math_geom.h"
#include "BLI_math_matrix.h"

#include "BKE_camera.h"

#include "eevee_camera_shared.hh"

namespace blender {
struct Camera;
struct RenderData;
}  // namespace blender

namespace blender::eevee {

class Instance;

inline float4x4 cubeface_mat(int face)
{
  switch (face) {
    default:
    case 0:
      /* Pos X */
      return float4x4({0.0f, 0.0f, -1.0f, 0.0f},
                      {0.0f, -1.0f, 0.0f, 0.0f},
                      {-1.0f, 0.0f, 0.0f, 0.0f},
                      {0.0f, 0.0f, 0.0f, 1.0f});
    case 1:
      /* Neg X */
      return float4x4({0.0f, 0.0f, 1.0f, 0.0f},
                      {0.0f, -1.0f, 0.0f, 0.0f},
                      {1.0f, 0.0f, 0.0f, 0.0f},
                      {0.0f, 0.0f, 0.0f, 1.0f});
    case 2:
      /* Pos Y */
      return float4x4({1.0f, 0.0f, 0.0f, 0.0f},
                      {0.0f, 0.0f, -1.0f, 0.0f},
                      {0.0f, 1.0f, 0.0f, 0.0f},
                      {0.0f, 0.0f, 0.0f, 1.0f});
    case 3:
      /* Neg Y */
      return float4x4({1.0f, 0.0f, 0.0f, 0.0f},
                      {0.0f, 0.0f, 1.0f, 0.0f},
                      {0.0f, -1.0f, 0.0f, 0.0f},
                      {0.0f, 0.0f, 0.0f, 1.0f});
    case 4:
      /* Pos Z */
      return float4x4({1.0f, 0.0f, 0.0f, 0.0f},
                      {0.0f, -1.0f, 0.0f, 0.0f},
                      {0.0f, 0.0f, -1.0f, 0.0f},
                      {0.0f, 0.0f, 0.0f, 1.0f});
    case 5:
      /* Neg Z */
      return float4x4({-1.0f, 0.0f, 0.0f, 0.0f},
                      {0.0f, -1.0f, 0.0f, 0.0f},
                      {0.0f, 0.0f, 1.0f, 0.0f},
                      {0.0f, 0.0f, 0.0f, 1.0f});
  }
}

/**
 * Half size of each cube-face view used to render panoramic cameras, on the plane at unit
 * distance from the camera. It is larger than 1 so that neighbor faces overlap. The overlap gives
 * screen-space effects some guard band at face borders, and the film cross-fades between faces
 * inside of it (see `panoramic_sample_get`). The cost is `side^2` more pixels per face.
 */
constexpr float panoramic_face_side = 1.15f;

inline void cubeface_winmat_get(float4x4 &winmat, float near, float far)
{
  /* Simple 90 degree FOV projection. */
  perspective_m4(winmat.ptr(), -near, near, -near, near, near, far);
}

/* -------------------------------------------------------------------- */
/** \name CameraData operators
 * \{ */

inline bool operator==(const CameraData &a, const CameraData &b)
{
  return compare_m4m4(a.persmat.ptr(), b.persmat.ptr(), FLT_MIN) && (a.uv_scale == b.uv_scale) &&
         (a.uv_bias == b.uv_bias) && (a.equirect_scale == b.equirect_scale) &&
         (a.equirect_bias == b.equirect_bias) && (a.fisheye_fov == b.fisheye_fov) &&
         (a.fisheye_lens == b.fisheye_lens) && (a.fisheye_polynomial == b.fisheye_polynomial) &&
         (a.fisheye_polynomial_k0 == b.fisheye_polynomial_k0) &&
         (a.fisheye_sensor == b.fisheye_sensor) && (a.type == b.type);
}

inline bool operator!=(const CameraData &a, const CameraData &b)
{
  return !(a == b);
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Panoramic Cameras
 *
 * Panoramic cameras are rendered as up to 6 perspective cube-face views (see #cubeface_mat),
 * which the film resamples into the panorama. Shared with the Workbench engine.
 * \{ */

/** Camera type of a camera object, following Cycles' panorama types. */
eCameraType camera_type_get(const blender::Camera &cam);

/**
 * Direction in camera view space seen by a film UV, for panoramic camera types. Returns
 * `float3(0)` outside of the projection. CPU version of `eevee::camera::view_from_uv`, keep in
 * sync.
 */
float3 panoramic_view_from_film_uv(const CameraData &cam, const float2 &uv);

/**
 * Film UV of a direction in camera view space, for panoramic camera types. CPU version of
 * `eevee::camera::uv_from_view`, keep in sync.
 */
float2 panoramic_film_uv_from_view(const CameraData &cam, const float3 &vV);

/** Sensor size in millimeters for fisheye equisolid and lens polynomial, after sensor fit. */
float2 panoramic_sensor_size_get(const blender::Camera &cam, const RenderData &r);

/**
 * Set the panorama parameters of \a data from \a cam. `data.type` must be set, as well as
 * `data.uv_scale` and `data.uv_bias`, which map film UVs to camera frame UVs. Camera shift is
 * added to `data.uv_bias`. Also resets the parameters of non panoramic cameras.
 */
void panoramic_data_set(CameraData &data, const blender::Camera &cam, const RenderData &r);

/**
 * Resolution (in film pixels) of each cube-face view so that a panoramic camera keeps the film
 * pixel density. \a frame_extent is the size of the camera frame in film pixels.
 */
float panoramic_face_size_get(eCameraType type,
                              const blender::Camera &cam,
                              const RenderData &r,
                              float2 frame_extent);

/** Cube-face views needed by a panoramic camera, indexed like #cubeface_mat. */
class PanoramicFaces {
 private:
  std::array<bool, 6> visible_ = {true, true, true, true, true, true};
  /** Projection parameters `visible_` was computed for. */
  std::array<float, 20> key_ = {};

 public:
  /**
   * Find which cube-face views see at least one film pixel of \a film_extent. Results are cached
   * on the projection parameters, which do not include the camera transform. Returns true if
   * they were recomputed.
   */
  bool update(const CameraData &cam, int2 film_extent);

  bool visible(int face) const
  {
    return visible_[face];
  }

  int visible_count() const
  {
    int count = 0;
    for (bool visible : visible_) {
      count += int(visible);
    }
    return count;
  }
};

/** \} */

/* -------------------------------------------------------------------- */
/** \name Camera
 * \{ */

/**
 * Point of view in the scene. Can be init from viewport or camera object.
 */
class Camera {
 private:
  Instance &inst_;

  CameraData &data_;

  struct {
    float3 center;
    float radius;
  } bound_sphere;

  float overscan_ = -1.0f;
  bool overscan_changed_;
  /** Whether or not the camera was synced from a camera object. */
  bool is_camera_object_ = false;
  /** Just for tracking camera changes, use Instance::camera_orig_object for data access. */
  Object *last_camera_object_ = nullptr;
  bool camera_changed_ = false;
  PanoramicFaces panoramic_faces_;

 public:
  Camera(Instance &inst, CameraData &data) : inst_(inst), data_(data) {};
  ~Camera() {};

  void init();
  void sync();

  /**
   * Getters
   */
  const CameraData &data_get() const
  {
    BLI_assert(data_.initialized);
    return data_;
  }
  bool is_panoramic() const
  {
    return eevee::is_panoramic(data_.type);
  }
  bool is_orthographic() const
  {
    return data_.type == CAMERA_ORTHO;
  }
  bool is_perspective() const
  {
    return data_.type == CAMERA_PERSP;
  }
  bool is_camera_object() const
  {
    return is_camera_object_;
  }
  const float3 &position() const
  {
    return data_.viewinv.location();
  }
  const float3 &forward() const
  {
    return data_.viewinv.z_axis();
  }
  const float3 &bound_center() const
  {
    return bound_sphere.center;
  }
  const float &bound_radius() const
  {
    return bound_sphere.radius;
  }
  float overscan() const
  {
    return overscan_;
  }
  bool overscan_changed() const
  {
    return overscan_changed_;
  }
  bool camera_changed() const
  {
    return camera_changed_;
  }

  /**
   * Resolution (in film pixels) of each cube-face view so that a panoramic camera keeps the film
   * pixel density. \a display_extent is the full output resolution. Only valid after `init()`.
   */
  float panoramic_face_size_get(int2 display_extent) const;

  /** Whether a panoramic camera needs the cube-face view \a face (see #cubeface_mat). */
  bool panoramic_face_visible(int face) const
  {
    return panoramic_faces_.visible(face);
  }

 private:
  void update_bounds();

  float4x4 projection_crop_matrix(int2 film_offset, int2 film_extent, int2 display_extent);
  float4x4 projection_overscan_matrix(int2 film_extent, int2 film_overscan);
};

/** \} */

}  // namespace blender::eevee
