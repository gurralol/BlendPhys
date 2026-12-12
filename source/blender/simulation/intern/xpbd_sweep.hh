/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/** \file
 * \ingroup sim
 *
 * Isolate the times when four linearly moving points become coplanar.
 * Shared by CPU and CUDA. The caller tests the finite features at each root.
 */

#ifdef __CUDACC__
#  define XPBD_SWEEP_INLINE __device__ inline
#else
#  include <cmath>
#  define XPBD_SWEEP_INLINE inline
#endif

namespace blender::xpbd::sweep {

struct Roots {
  double time[3];
  int count = 0;
};

/* The oriented volume is a cubic. Its Bernstein coefficients are the two
 * endpoint volumes and the two mixed triple products divided by three.
 * A uniform sign in the control polygon excludes crossings. Otherwise split
 * at extrema so that every interval contains at most one sign change. */
XPBD_SWEEP_INLINE Roots crossings(double start, double mixed_a, double mixed_b, double end)
{
  Roots roots{};
  if ((start >= 0 && mixed_a >= 0 && mixed_b >= 0 && end >= 0) ||
      (start <= 0 && mixed_a <= 0 && mixed_b <= 0 && end <= 0))
  {
    return roots;
  }
  const double a = end - start + mixed_a - mixed_b;
  const double b = 3 * start - 2 * mixed_a + mixed_b;
  const double c = mixed_a - 3 * start;
  double bounds[4] = {0};
  int last = 0;
  const double discriminant = b * b - 3 * a * c;
  if (discriminant > 0) {
    /* Use the product of roots for the smaller root to avoid cancellation. */
    const double q = -b - copysign(sqrt(discriminant), b);
    const double first = a == 0 ? 0 : q / (3 * a);
    const double second = c / q;
    const double lower = first < second ? first : second;
    const double upper = first < second ? second : first;
    if (lower > 0 && lower < 1) {
      bounds[++last] = lower;
    }
    if (upper > 0 && upper < 1 && upper != lower) {
      bounds[++last] = upper;
    }
  }
  bounds[++last] = 1;
  double left = start;
  for (int i = 1; i <= last; i++) {
    double lo = bounds[i - 1], hi = bounds[i];
    const double right = i == last ? end : ((a * hi + b) * hi + c) * hi + start;
    if ((left > 0) != (right > 0)) {
      /* Linear interpolation is exact for a translating plane. */
      double t = lo + (hi - lo) * (left / (left - right));
      for (int k = 0; k < 36; k++) {
        const double value = ((a * t + b) * t + c) * t + start;
        if (fabs(value) <= 1e-12 * (fabs(left) + fabs(right))) {
          break;
        }
        if ((value > 0) == (left > 0)) {
          lo = t;
        }
        else {
          hi = t;
        }
        t = 0.5 * (lo + hi);
      }
      roots.time[roots.count++] = t;
    }
    left = right;
  }
  return roots;
}

}  // namespace blender::xpbd::sweep

#undef XPBD_SWEEP_INLINE
