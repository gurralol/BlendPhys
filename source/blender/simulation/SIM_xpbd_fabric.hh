/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/** \file
 * \ingroup sim
 *
 * Orthotropic Green strain shared by CPU and CUDA. Each row is a quadratic
 * form in the two deformed edges e, f. The basis maps these edges to the
 * images of the orthonormal warp and weft directions in the fitted rest pose.
 */

#ifdef __CUDACC__
#  define XPBD_FABRIC_INLINE __device__ inline
#else
#  define XPBD_FABRIC_INLINE inline
#endif

namespace blender::xpbd {

struct Fabric {
  double ux, uy, vx, vy;
  double warp, weft, shear, compression;
  double stretch_time, shear_time, compression_time;
};

struct FabricRow {
  double a, b, c, target;
  XPBD_FABRIC_INLINE double strain(double ee, double ff, double ef) const
  {
    return a * ee + b * ff + c * ef - target;
  }
};

XPBD_FABRIC_INLINE FabricRow fabric_row(const Fabric &m, int row)
{
  if (row == 2) {
    return {m.ux * m.vx, m.uy * m.vy, m.ux * m.vy + m.uy * m.vx, 0.0};
  }
  const double x = row == 0 ? m.ux : m.vx;
  const double y = row == 0 ? m.uy : m.vy;
  return {0.5 * x * x, 0.5 * y * y, x * y, 0.5};
}

struct FabricProjection {
  double value, alpha;
};

XPBD_FABRIC_INLINE FabricProjection fabric_projection(
    const Fabric &m, int row, double strain, double before, double inv_dt)
{
  const bool compress = row != 2 && strain < 0;
  const double time = row == 2 ? m.shear_time : compress ? m.compression_time : m.stretch_time;
  const double compliance = row == 2 ? m.shear : compress ? m.compression :
                                              (row == 0 ? m.warp : m.weft);
  const double gamma = time * inv_dt;
  return {(strain + gamma * (strain - before)) / (1.0 + gamma),
          compliance * inv_dt * inv_dt / (1.0 + gamma)};
}

}  // namespace blender::xpbd

#undef XPBD_FABRIC_INLINE
