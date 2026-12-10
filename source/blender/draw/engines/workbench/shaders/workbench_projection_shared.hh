/* SPDX-FileCopyrightText: 2023 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/**
 * Shared code between host and client code-bases.
 */

#pragma once

#include "GPU_shader_shared_utils.hh"

#ifndef GPU_SHADER
namespace blender::workbench_pano {
#endif

enum [[host_shared]] WorkbenchCameraType : uint32_t {
  WB_CAMERA_PERSP = 0u,
  WB_CAMERA_ORTHO = 1u,
  WB_CAMERA_PANO_EQUIRECT = 2u,
  WB_CAMERA_PANO_EQUISOLID = 3u,
  WB_CAMERA_PANO_EQUIDISTANT = 4u,
  WB_CAMERA_PANO_MIRROR = 5u,
  WB_CAMERA_PANO_FISHEYE_POLYNOMIAL = 6u,
  WB_CAMERA_PANO_CUBEMAP_FACE = 7u,
  WB_CAMERA_PANO_CYLINDRICAL = 8u
};

static inline bool is_panoramic(WorkbenchCameraType type)
{
  return type > WB_CAMERA_ORTHO;
}

struct [[host_shared]] WorkbenchCameraData {
  /* View Matrices of the camera, not from any view! */
  float4x4 persmat;
  float4x4 persinv;
  float4x4 viewmat;
  float4x4 viewinv;
  float4x4 winmat;
  float4x4 wininv;
  /** Camera UV scale and bias. */
  float2 uv_scale;
  float2 uv_bias;
  /**
   * Panorama parameters. For panoramic cameras, `uv_bias` also contains the camera shift.
   * `equirect_*` map film UV to (longitude, latitude) for equirectangular cameras and to
   * (longitude, height) for central cylindrical cameras.
   */
  float2 equirect_scale;
  float2 equirect_scale_inv;
  float2 equirect_bias;
  float fisheye_fov;
  /** Focal length in millimeters. */
  float fisheye_lens;
  /** Lens polynomial coefficients k1 to k4. */
  float4 fisheye_polynomial;
  /** Sensor size in millimeters after sensor fit. For fisheye equisolid and lens polynomial. */
  float2 fisheye_sensor;
  /** Lens polynomial coefficient k0. */
  float fisheye_polynomial_k0;
  float _pad3;
  /** Clipping distances. */
  float clip_near;
  float clip_far;
  enum WorkbenchCameraType type;
  /** World space distance between view corners at unit distance from camera. */
  float screen_diagonal_length;
  float _pad0;
  float _pad1;
  float _pad2;

  bool32_t initialized;

#ifndef GPU_SHADER
  /* Small constructor to allow detecting new buffers. */
  WorkbenchCameraData() : initialized(false) {};
#endif
};

#ifndef GPU_SHADER
}  // namespace blender::workbench_pano
#endif
