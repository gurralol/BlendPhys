/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup modifiers
 */

#include <array>
#include <atomic>

#include "BLI_kdopbvh.hh"
#include "BLI_math_vector.hh"

#include "BKE_lib_id.hh"
#include "BKE_mesh.hh"
#include "BKE_modifier.hh"

#include "MOD_mesh_intersections.hh"
#include "MOD_solidify_util.hh"
#include "MOD_tetrahedralize.hh"

namespace blender {
namespace {

/* Either a moving point and triangle (1+3) or two moving edges (2+2). A fixed separating
 * axis at both ends of a time interval separates the features throughout: all their vertex
 * projections are linear in time. Subdivide only when the separating axis may rotate. */
using FourPoints = std::array<double3, 4>;

template<int split>
static bool separated(const FourPoints &a, const FourPoints &b, const double3 &axis)
{
  auto ranges = [&](const FourPoints &p) {
    double lo = 0, hi = 0;
    for (int i = 1; i < split; i++) {
      const double x = math::dot(p[i] - p[0], axis);
      lo = std::min(lo, x);
      hi = std::max(hi, x);
    }
    double other_lo = DBL_MAX, other_hi = -DBL_MAX;
    for (int i = split; i < 4; i++) {
      const double x = math::dot(p[i] - p[0], axis);
      other_lo = std::min(other_lo, x);
      other_hi = std::max(other_hi, x);
    }
    return int(hi < other_lo) - int(other_hi < lo);
  };
  const int direction = ranges(a);
  return direction && direction == ranges(b);
}

template<int split>
static bool sweep_touches(const FourPoints &a, const FourPoints &b, const int depth = 0)
{
  for (int axis = 0; axis < 3; axis++) {
    double3 unit(0);
    unit[axis] = 1;
    if (separated<split>(a, b, unit)) {
      return false;
    }
  }
  FourPoints mid;
  for (int i = 0; i < 4; i++) {
    mid[i] = math::midpoint(a[i], b[i]);
  }
  if constexpr (split == 1) {
    const double3 normal = math::cross(mid[2] - mid[1], mid[3] - mid[1]);
    if (separated<1>(a, b, normal)) {
      return false;
    }
    for (int i = 0; i < 3; i++) {
      if (separated<1>(a, b, math::cross(normal, mid[1 + (i + 1) % 3] - mid[1 + i]))) {
        return false;
      }
    }
  }
  else {
    const double3 u = mid[1] - mid[0], v = mid[3] - mid[2];
    const double3 normal = math::cross(u, v);
    if (separated<2>(a, b, normal) || separated<2>(a, b, math::cross(normal, u)) ||
        separated<2>(a, b, math::cross(normal, v)) || separated<2>(a, b, u) ||
        separated<2>(a, b, math::cross(u, math::cross(mid[2] - mid[0], u))))
    {
      return false;
    }
  }
  /* At this resolution accept uncertainty as contact and retry a shorter offset. */
  return depth == 8 || sweep_touches<split>(a, mid, depth + 1) ||
         sweep_touches<split>(mid, b, depth + 1);
}

struct Motion {
  Span<float3> rest;
  Span<int> source;
  Span<float3> positions;
  Span<int3> tris;
  Span<int> face_ids;
  MutableSpan<bool> limit;

  modifier::Triangle end_triangle(const int3 &tri, bool &stationary) const
  {
    modifier::Triangle points;
    for (int j = 0; j < 3; j++) {
      const int v = tri[j];
      const float3 &origin = rest[source[v]];
      if (positions[v] == origin) {
        /* Intentionally zero thickness shares a point on the source between both copies. */
        points[j] = origin;
      }
      else {
        points[j] = positions[v];
        stationary = false;
      }
    }
    return points;
  }

  template<int split> bool touches(const std::array<int, 4> &verts) const
  {
    FourPoints a, b;
    for (int i = 0; i < 4; i++) {
      a[i] = double3(rest[source[verts[i]]]);
      b[i] = double3(positions[verts[i]]);
    }
    return sweep_touches<split>(a, b);
  }

  bool collide(const int3 &a, const int3 &b) const
  {
    for (int k = 0; k < 2; k++) {
      const int3 &p = k ? b : a, &q = k ? a : b;
      for (int j = 0; j < 3; j++) {
        /* Paired walls start coincident. Only a feature disjoint on the source can make
         * a new contact. The triangle orientation test below also checks local folds. */
        if (!ELEM(source[p[j]], source[q.x], source[q.y], source[q.z]) &&
            touches<1>({p[j], q.x, q.y, q.z}))
        {
          return true;
        }
      }
    }
    for (int i = 0; i < 3; i++) {
      const int x = a[i], y = a[(i + 1) % 3];
      for (int j = 0; j < 3; j++) {
        const int u = b[j], v = b[(j + 1) % 3];
        if (!ELEM(source[x], source[u], source[v]) && !ELEM(source[y], source[u], source[v]) &&
            touches<2>({x, y, u, v}))
        {
          return true;
        }
      }
    }
    return false;
  }

  void mark(const int3 &tri)
  {
    for (int j = 0; j < 3; j++) {
      std::atomic_ref<bool>(limit[source[tri[j]]]).store(true, std::memory_order_relaxed);
    }
  }

  bool folds(const int3 &tri) const
  {
    const double3 p(rest[source[tri.x]]), u = double3(rest[source[tri.y]]) - p,
                                          v = double3(rest[source[tri.z]]) - p;
    const double3 q(positions[tri.x]), du = double3(positions[tri.y]) - q - u,
                                       dv = double3(positions[tri.z]) - q - v;
    const double3 normal = math::cross(u, v);
    /* Projected signed area is a quadratic in time. Check its interior minimum too. */
    const double c = math::length_squared(normal);
    const double b = math::dot(normal, math::cross(u, dv) + math::cross(du, v));
    const double a = math::dot(normal, math::cross(du, dv));
    const double t = (a > 0) ? std::clamp(-0.5 * b / a, 0.0, 1.0) : 1.0;
    return c + t * (b + t * a) <= 1e-6 * c;
  }
};

static bool check_pair(void *userdata, const int a, const int b, int /*thread*/)
{
  Motion &motion = *static_cast<Motion *>(userdata);
  const bool same_face = motion.face_ids[a] == motion.face_ids[b];
  bool stationary = true;
  const modifier::Triangle first = motion.end_triangle(motion.tris[a], stationary);
  const modifier::Triangle second = motion.end_triangle(motion.tris[b], stationary);
  /* The two copies of a face start coincident and may use different internal diagonals.
   * Test their final separation too, including contacts between initially adjacent features. */
  if ((!stationary && modifier::triangles_intersect(first, second)) ||
      (!same_face && motion.collide(motion.tris[a], motion.tris[b]))) {
    motion.mark(motion.tris[a]);
    motion.mark(motion.tris[b]);
  }
  return false;
}

}  // namespace

Mesh *solidify_limit_intersections(ModifierData *md,
                                   const ModifierEvalContext &ctx,
                                   Mesh &source,
                                   Mesh *result,
                                   const Span<int> source_verts,
                                   const Span<int> source_faces)
{
  Array<int> islands;
  int count;
  if (!tetrahedralize::find_closed_surfaces(source, islands, count)) {
    return result;
  }
  if (source_verts.contains(-1) || source_faces.contains(-1)) {
    BKE_modifier_set_error(ctx.object, md, "Could not track the closed walls after merging. Reduce the merge threshold");
    BKE_id_free(nullptr, result);
    return &source;
  }
  const Span<float3> rest = source.vert_positions();
  const Array<float3> requested(result->vert_positions());
  MutableSpan<float3> positions = result->vert_positions_for_write();
  Array<bool> limit(source.verts_num);
  Array<float> scale(source.verts_num, 1.0f);
  for (int pass = 0; pass < 24; pass++) {
    const Span<int3> corners = result->corner_tris();
    const Span<int> tri_faces = result->corner_tri_faces();
    Array<int3> tris(corners.size());
    Array<int> face_ids(corners.size());
    limit.fill(false);
    Motion motion{rest, source_verts, positions, tris, face_ids, limit};
    std::unique_ptr<BVHTree, BVHTreeDeleter> tree(BLI_bvhtree_new(tris.size(), 0, 4, 6));
    for (const int i : tris.index_range()) {
      float3 swept[6];
      for (int j = 0; j < 3; j++) {
        const int v = result->corner_verts()[corners[i][j]];
        tris[i][j] = v;
        swept[j] = rest[source_verts[v]];
        swept[3 + j] = positions[v];
      }
      face_ids[i] = source_faces[tri_faces[i]];
      BLI_bvhtree_insert(tree.get(), i, swept[0], 6);
      if (motion.folds(tris[i])) {
        motion.mark(tris[i]);
      }
    }
    BLI_bvhtree_balance(tree.get());
    uint unused;
    /* Mark vertices directly in the callback. Even a deep initial overlap uses bounded memory. */
    MEM_delete(BLI_bvhtree_overlap_ex(tree.get(),
                                      tree.get(),
                                      &unused,
                                      check_pair,
                                      &motion,
                                      0,
                                      BVH_OVERLAP_SELF | BVH_OVERLAP_USE_THREADING |
                                          BVH_OVERLAP_RETURN_PAIRS));
    if (!limit.as_span().contains(true)) {
      return result;
    }
    for (const int i : scale.index_range()) {
      if (limit[i]) {
        scale[i] *= 0.5f;
      }
    }
    for (const int i : positions.index_range()) {
      const int v = source_verts[i];
      if (limit[v]) {
        positions[i] = float3(
            math::interpolate(double3(rest[v]), double3(requested[i]), double(scale[v])));
      }
    }
    result->tag_positions_changed();
  }
  BKE_modifier_set_error(
      ctx.object,
      md,
      "Could not separate the offset walls. Check the input for intersecting or degenerate faces");
  BKE_id_free(nullptr, result);
  return &source;
}

}  // namespace blender
