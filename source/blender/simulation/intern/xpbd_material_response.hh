/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/** \file
 * \ingroup sim
 *
 * Scalar strain energies shared by the host and CUDA tetrahedron projections.
 * For a strain q, energy density is modulus * value(q)^2 / 2. Multiply its
 * gradient by slope(q) before evaluating the effective inverse mass.
 */

#ifdef __CUDACC__
#  define XPBD_RESPONSE_INLINE __device__ inline
#else
#  include <cmath>
#  define XPBD_RESPONSE_INLINE inline
#endif

namespace blender::xpbd::material {

struct Response {
  double value;
  double slope;
};

/* A quadratic continuation of the deviator norm gives a quartic energy at
 * large strain without changing the linearized shear modulus. */
XPBD_RESPONSE_INLINE Response shear(const double norm)
{
  const double excess = norm > 1.0 ? norm - 1.0 : 0.0;
  return {norm + 0.5 * excess * excess, 1.0 + excess};
}

/* The logarithmic branch matches both value and slope at half volume.
 * Continue along its tangent below 5% so a cell that has already inverted
 * still gets a finite restoring force towards positive signed volume. */
XPBD_RESPONSE_INLINE Response volume(const double ratio)
{
  if (ratio >= 0.5) {
    return {ratio - 1.0, 1.0};
  }
  if (ratio <= 0.05) {
    return {0.5 * (log(0.1) - 1.0) + 10.0 * (ratio - 0.05), 10.0};
  }
  return {0.5 * (log(2.0 * ratio) - 1.0), 0.5 / ratio};
}

/* Kelvin-Voigt damping of volumetric strain. Compliance here includes
 * inverse rest volume. Convert it back to inverse pressure so refinement
 * does not change the relaxation time. */
XPBD_RESPONSE_INLINE double damping(const double compliance,
                                    const double inverse_det,
                                    const double inv_dt2)
{
  constexpr double viscosity = 25.0; /* Pa s */
  return viscosity * compliance * sqrt(inv_dt2) / (6.0 * fabs(inverse_det));
}

}  // namespace blender::xpbd::material

#undef XPBD_RESPONSE_INLINE
