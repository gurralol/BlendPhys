/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include <algorithm>
#include <array>

#include "BLI_math_geom_c.hh"
#include "BLI_math_vector.hh"

namespace blender::modifier {

/* The 3D triangle test skips coplanar pairs. On a common plane, separating axes are the
 * in-plane normals to the six edges. Allow shared mesh boundaries, but never overlap. */
inline bool coplanar_overlap(const double3 a[3],
                             const double3 b[3],
                             const double3 &normal,
                             const bool shared)
{
  const int drop = math::dominant_axis(normal);
  const int x = (drop + 1) % 3, y = (drop + 2) % 3;
  for (int side = 0; side < 2; side++) {
    const double3 *p = side ? b : a;
    const double3 *q = side ? a : b;
    for (int i = 0; i < 3; i++) {
      const double3 edge = p[(i + 1) % 3] - p[i];
      auto orient = [&](const double3 &point) {
        return edge[x] * (point[y] - p[i][y]) - edge[y] * (point[x] - p[i][x]);
      };
      const double sign = orient(p[(i + 2) % 3]) > 0 ? 1.0 : -1.0;
      double furthest = -DBL_MAX;
      for (int j = 0; j < 3; j++) {
        furthest = std::max(furthest, sign * orient(q[j]));
      }
      if (shared ? furthest <= 0.0 : furthest < 0.0) {
        return false;
      }
    }
  }
  return true;
}

using Triangle = std::array<const float *, 3>;

inline bool triangles_intersect(const Triangle &a, const Triangle &b)
{
  for (int axis = 0; axis < 3; axis++) {
    const auto [a_min, a_max] = std::minmax({a[0][axis], a[1][axis], a[2][axis]});
    const auto [b_min, b_max] = std::minmax({b[0][axis], b[1][axis], b[2][axis]});
    if (a_max < b_min || b_max < a_min) {
      return false;
    }
  }
  double3 pa[3], pb[3];
  for (int i = 0; i < 3; i++) {
    pa[i] = double3(a[i]);
    pb[i] = double3(b[i]);
  }
  const int shared = int(ELEM(a[0], UNPACK3(b))) + int(ELEM(a[1], UNPACK3(b))) +
                     int(ELEM(a[2], UNPACK3(b)));
  const double3 normal = math::cross(pa[1] - pa[0], pa[2] - pa[0]);
  if (math::dot(normal, pb[0] - pa[0]) == 0.0 && math::dot(normal, pb[1] - pa[0]) == 0.0 &&
      math::dot(normal, pb[2] - pa[0]) == 0.0)
  {
    return coplanar_overlap(pa, pb, normal, shared > 0);
  }
  if (shared >= 2) {
    return false;
  }
  float first[3], last[3];
  if (!isect_tri_tri_v3(UNPACK3(a), UNPACK3(b), first, last)) {
    return false;
  }
  return !shared || math::distance_squared(double3(first), double3(last)) >
                        1e-12 * math::distance_squared(pa[0], pa[1]);
}

}  // namespace blender::modifier
