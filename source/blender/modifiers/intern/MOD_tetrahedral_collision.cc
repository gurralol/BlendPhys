/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup modifiers
 */

#include "MOD_tetrahedral_collision.hh"

#include <algorithm>
#include <array>

#include "BKE_collision.h"
#include "BKE_deform.hh"
#include "BKE_mesh.hh"
#include "BKE_modifier.hh"
#include "BLI_math_vector.hh"
#include "DEG_depsgraph_query.hh"
#include "DNA_meshdata_types.h"
#include "DNA_object_force_types.h"
#include "DNA_object_types.h"
#include "MEM_guardedalloc.h"

namespace blender::tetrahedral_collision {

Surface surface_from_mesh(const Mesh &mesh, const TetrahedralSoftbodyModifierData &data)
{
  Surface result;
  if (!data.use_collision && !data.use_self_collision) {
    return result;
  }
  const Span<MDeformVert> weights = mesh.deform_verts();
  const int object_group = BKE_id_defgroup_name_index(&mesh.id,
                                                      data.vertex_group_object_collisions);
  const int self_group = BKE_id_defgroup_name_index(&mesh.id, data.vertex_group_self_collisions);
  const auto excluded = [&](const int3 &face, int group) {
    if (group < 0 || weights.is_empty()) {
      return false;
    }
    for (const int i : IndexRange(3)) {
      if (BKE_defvert_find_weight(&weights[face[i]], group) <= 0.0f) {
        return false;
      }
    }
    return true;
  };
  /* Tetrahedralize exposes the boundary as mesh faces and interior cell edges as loose edges. */
  const Span<int> corners = mesh.corner_verts();
  for (const int3 tri : mesh.corner_tris()) {
    const int3 face(corners[tri.x], corners[tri.y], corners[tri.z]);
    if (data.use_collision && !excluded(face, object_group)) {
      result.object_faces.append(face);
    }
    if (data.use_self_collision && !excluded(face, self_group)) {
      result.self_faces.append(face);
    }
  }
  return result;
}

static Tree surface_tree(const Span<int3> faces,
                         const Span<double3> positions,
                         const Span<double3> previous,
                         const double margin)
{
  Tree tree(BLI_bvhtree_new(faces.size(), float(margin), 4, 6));
  for (const int i : faces.index_range()) {
    float3 points[6];
    for (const int j : IndexRange(3)) {
      points[j] = float3(positions[faces[i][j]]);
      if (!previous.is_empty()) {
        points[j + 3] = float3(previous[faces[i][j]]);
      }
    }
    BLI_bvhtree_insert(tree.get(), i, points[0], previous.is_empty() ? 3 : 6);
  }
  BLI_bvhtree_balance(tree.get());
  return tree;
}

Colliders sample_colliders(const ModifierEvalContext &ctx,
                           const TetrahedralSoftbodyModifierData &data,
                           const double meters_per_unit,
                           const Colliders &known)
{
  Colliders result;
  if (!data.use_collision) {
    return result;
  }
  unsigned int count;
  Object **objects = BKE_collision_objects_create(
      ctx.depsgraph, ctx.object, data.collision_collection, &count, eModifierType_Collision);
  for (Object *object : Span(objects, count)) {
    auto *md = reinterpret_cast<CollisionModifierData *>(
        BKE_modifiers_findby_type(object, eModifierType_Collision));
    const int mode = (ctx.flag & MOD_APPLY_RENDER) ? eModifierMode_Render : eModifierMode_Realtime;
    if (!md || !md->xnew || !md->tri_num ||
        !BKE_modifier_is_enabled(DEG_get_evaluated_scene(ctx.depsgraph), &md->modifier, mode))
    {
      continue;
    }
    const unsigned int id = DEG_get_original(object)->id.session_uid;
    const auto found = known.find(id);
    const Collider *prior = found == known.end() ? nullptr : found->second.get();
    const Span<int3> faces(reinterpret_cast<const int3 *>(md->vert_tris), md->tri_num);
    const bool same_topology = prior && prior->positions.size() == md->mvert_num &&
                               prior->faces->as_span() == faces;
    const double thickness = object->pd->pdef_sboft * meters_per_unit;
    const double friction = object->pd->pdef_cfrict * 0.01;
    const auto point = [&](int i) { return double3(float3(md->xnew[i])) * meters_per_unit; };
    if (same_topology && prior->thickness == thickness && prior->friction == friction) {
      bool unchanged = true;
      for (const int i : prior->positions.index_range()) {
        if (prior->positions[i] != point(i)) {
          unchanged = false;
          break;
        }
      }
      if (unchanged) {
        result.emplace(id, found->second);
        continue;
      }
    }
    auto sample = std::make_shared<Collider>();
    sample->faces = same_topology ? prior->faces : std::make_shared<Array<int3>>(faces);
    sample->positions.reinitialize(md->mvert_num);
    for (const int i : sample->positions.index_range()) {
      sample->positions[i] = point(i);
    }
    sample->friction = friction;
    sample->thickness = thickness;
    sample->tree = surface_tree(faces, sample->positions, {}, thickness);
    result.emplace(id, std::move(sample));
  }
  BKE_collision_objects_free(objects);
  return result;
}

static void interpolate_positions(MutableSpan<double3> result,
                                  const Collider &a,
                                  const Collider &b,
                                  double factor)
{
  for (const int i : result.index_range()) {
    result[i] = math::interpolate(a.positions[i], b.positions[i], factor);
  }
}

Colliders interpolate(const Colliders &from, const Colliders &to, const double factor)
{
  if (factor >= 1.0 || from == to) {
    return to;
  }
  Colliders result = from;
  for (auto &[id, sample] : result) {
    const auto end = to.find(id);
    if (end == to.end() || end->second == sample || end->second->faces != sample->faces) {
      continue;
    }
    auto mid = std::make_shared<Collider>();
    mid->faces = sample->faces;
    mid->friction = sample->friction;
    mid->thickness = sample->thickness;
    mid->positions.reinitialize(sample->positions.size());
    interpolate_positions(mid->positions, *sample, *end->second, factor);
    mid->tree = surface_tree(*mid->faces, mid->positions, {}, mid->thickness);
    sample = std::move(mid);
  }
  return result;
}

Frame::Frame(const Colliders &from, const Colliders &to)
{
  for (const auto &[id, end] : to) {
    const auto start = from.find(id);
    Motion motion{};
    motion.to = end.get();
    if (start != from.end() && start->second != end && start->second->faces == end->faces) {
      motion.from = start->second.get();
      motion.swept = surface_tree(
          *end->faces, end->positions, motion.from->positions, end->thickness);
      motion.previous.reinitialize(end->positions.size());
      motion.current.reinitialize(end->positions.size());
    }
    colliders_.append(std::move(motion));
  }
}

void Frame::set_substep(const double start, const double end)
{
  for (Motion &motion : colliders_) {
    if (motion.from) {
      interpolate_positions(motion.previous, *motion.from, *motion.to, start);
      interpolate_positions(motion.current, *motion.from, *motion.to, end);
    }
  }
}

/* Each surface contact has four endpoints: one vertex against a triangle, or two edges.
 * Signed barycentric weights express both the relative motion and the constraint gradient.
 * Collider endpoints and pinned vertices have zero inverse mass. */
struct ContactMesh {
  Span<double3> previous, positions;
  Span<double> inverse_masses;
};

using Points = std::array<double3, 4>;

static double3 separation(const Points &p, const double4 &weights)
{
  /* Work in a local coordinate frame, including for meshes far from the origin. */
  return (p[1] - p[0]) * weights[1] + (p[2] - p[0]) * weights[2] + (p[3] - p[0]) * weights[3];
}

static double oriented_volume(const Points &p)
{
  return math::dot(p[0] - p[1], math::cross(p[2] - p[1], p[3] - p[1]));
}

static bool face_weights(const Points &p, double4 &w)
{
  const double3 u = p[2] - p[1], v = p[3] - p[1], q = p[0] - p[1];
  const double3 n = math::cross(u, v);
  const double area_sq = math::length_squared(n);
  if (area_sq == 0.0) {
    return false;
  }
  const double b = math::dot(math::cross(q, v), n) / area_sq;
  const double c = math::dot(math::cross(u, q), n) / area_sq;
  const double a = 1.0 - b - c;
  w = double4(1.0, -a, -b, -c);
  return std::min({a, b, c}) >= -1e-9;
}

/* Closest points on two finite segments. Clamp and recompute the other parameter when the
 * unconstrained closest point lies beyond an endpoint, including parallel and collapsed edges. */
static double4 edge_weights(const Points &p)
{
  const double3 a = p[1] - p[0], b = p[3] - p[2], r = p[0] - p[2];
  const double aa = math::dot(a, a), bb = math::dot(b, b), ab = math::dot(a, b);
  const double ar = math::dot(a, r), br = math::dot(b, r);
  const double det = math::length_squared(math::cross(a, b));
  const double s0 = det > 1e-14 * aa * bb ? std::clamp((ab * br - bb * ar) / det, 0.0, 1.0) : 0.0;
  const double t = bb > 0.0 ? std::clamp((ab * s0 + br) / bb, 0.0, 1.0) : 0.0;
  const double s = aa > 0.0 ? std::clamp((ab * t - ar) / aa, 0.0, 1.0) : 0.0;
  return {1.0 - s, s, t - 1.0, -t};
}

/* A change of side can occur even when the final separation exceeds the collision margin.
 * Locate the coplanar time and test the finite features there. This also handles a translating
 * collider passing through a stationary body between two displayed frames. */
static bool crossing(const Points &old, const Points &now, bool edges, double4 &w, double3 &normal)
{
  const double start = oriented_volume(old), end = oriented_volume(now);
  if ((start > 0.0) == (end > 0.0) || start == end) {
    return false;
  }
  double lo = 0.0, hi = 1.0;
  Points hit;
  /* The first estimate is exact for pure translation; bisect for rotating/deforming features. */
  double t = start / (start - end);
  for (int i = 0; i < 24; i++) {
    for (const int j : IndexRange(4)) {
      hit[j] = math::interpolate(old[j], now[j], t);
    }
    const double value = oriented_volume(hit);
    if (std::abs(value) <= 1e-12 * (std::abs(start) + std::abs(end))) {
      break;
    }
    if ((value > 0.0) == (start > 0.0)) {
      lo = t;
    }
    else {
      hi = t;
    }
    t = (lo + hi) * 0.5;
  }
  if (edges) {
    w = edge_weights(hit);
    const double3 a = hit[1] - hit[0], b = hit[3] - hit[2];
    if (math::length_squared(separation(hit, w)) >
        1e-12 * (math::length_squared(a) + math::length_squared(b)))
    {
      return false;
    }
    normal = math::normalize(math::cross(a, b));
  }
  else {
    if (!face_weights(hit, w)) {
      return false;
    }
    normal = math::normalize(math::cross(hit[2] - hit[1], hit[3] - hit[1]));
  }
  if (math::dot(separation(old, w) - separation(now, w), normal) < 0.0) {
    normal = -normal;
  }
  return !math::is_zero(normal);
}

struct ContactPass {
  const ContactMesh &body;
  Span<double3> rest;
  MutableSpan<double3> corrections;
  MutableSpan<int> counts;
  double distance, friction;
  bool self;

  void feature(const ContactMesh &a, const ContactMesh &b, const int4 indices, const bool edges)
  {
    const int first_count = edges ? 2 : 1;
    Points old, now;
    double4 masses;
    for (const int i : IndexRange(4)) {
      const ContactMesh &mesh = i < first_count ? a : b;
      old[i] = mesh.previous[indices[i]];
      now[i] = mesh.positions[indices[i]];
      masses[i] = mesh.inverse_masses.is_empty() ? 0.0 : mesh.inverse_masses[indices[i]];
    }
    double4 w;
    double3 normal;
    if (!crossing(old, now, edges, w, normal)) {
      if (edges) {
        w = edge_weights(now);
      }
      else if (!face_weights(now, w)) {
        return;
      }
      const double3 delta = separation(now, w);
      if (math::length_squared(delta) >= distance * distance) {
        return;
      }
      normal = math::normalize(delta);
      if (math::is_zero(normal)) {
        normal = math::normalize(separation(old, w));
        if (math::is_zero(normal)) {
          return;
        }
      }
    }
    double clearance = distance;
    if (self) {
      /* A thick margin must not inflate thin features already closer together at rest. */
      const Points reference = {
          rest[indices[0]], rest[indices[1]], rest[indices[2]], rest[indices[3]]};
      clearance = std::min(clearance, math::length(separation(reference, w)));
    }
    const double3 delta = separation(now, w);
    const double depth = clearance - math::dot(delta, normal);
    const double denominator = math::dot(masses, w * w);
    if (depth <= 0.0 || denominator == 0.0) {
      return;
    }
    const double3 motion = delta - separation(old, w);
    const double3 slip = motion - normal * math::dot(motion, normal);
    const double slip_length = math::length(slip);
    double3 correction = normal * depth;
    if (slip_length > 0.0) {
      correction -= slip * std::min(1.0, friction * depth / slip_length);
    }
    for (const int i : IndexRange(4)) {
      if (masses[i] != 0.0 && std::abs(w[i]) > 1e-12) {
        corrections[indices[i]] += correction * (masses[i] * w[i] / denominator);
        counts[indices[i]]++;
      }
    }
  }

  void triangles(const int3 a, const int3 b, const ContactMesh &other)
  {
    if (self) {
      for (const int i : IndexRange(3)) {
        if (ELEM(a[i], b.x, b.y, b.z)) {
          return;
        }
      }
    }
    for (const int i : IndexRange(3)) {
      feature(body, other, int4(a[i], b.x, b.y, b.z), false);
      feature(other, body, int4(b[i], a.x, a.y, a.z), false);
      for (const int j : IndexRange(3)) {
        feature(body, other, int4(a[i], a[(i + 1) % 3], b[j], b[(j + 1) % 3]), true);
      }
    }
  }

  void apply(MutableSpan<double3> positions, const double max_displacement)
  {
    for (const int i : positions.index_range()) {
      if (counts[i] == 0) {
        continue;
      }
      double3 correction = corrections[i] / counts[i];
      const double length = math::length(correction);
      if (max_displacement > 0.0 && length > max_displacement) {
        correction *= max_displacement / length;
      }
      positions[i] += correction;
      corrections[i] = double3(0);
      counts[i] = 0;
    }
  }
};

void Frame::solve(const Surface &surface,
                  const Settings &settings,
                  const Span<double3> rest,
                  const Span<double3> previous,
                  const Span<double> inverse_masses,
                  MutableSpan<double3> positions,
                  const double dt) const
{
  const bool objects = !surface.object_faces.is_empty() && !colliders_.is_empty();
  Array<double3> corrections(positions.size(), double3(0));
  Array<int> counts(positions.size(), 0);
  const ContactMesh body{previous, positions, inverse_masses};
  ContactPass pass{body, rest, corrections, counts, settings.distance, 0.0, false};
  if (objects) {
    const Tree body_tree = surface_tree(
        surface.object_faces, positions, previous, settings.distance);
    for (const Motion &motion : colliders_) {
      const Collider &collider = *motion.to;
      const BVHTree *tree = motion.from ? motion.swept.get() : collider.tree.get();
      uint count = 0;
      BVHTreeOverlap *pairs = BLI_bvhtree_overlap_ex(
          body_tree.get(), tree, &count, nullptr, nullptr, 0, BVH_OVERLAP_RETURN_PAIRS);
      const ContactMesh other = motion.from ?
                                    ContactMesh{motion.previous, motion.current, {}} :
                                    ContactMesh{collider.positions, collider.positions, {}};
      pass.distance = settings.distance + collider.thickness;
      pass.friction = collider.friction;
      for (const BVHTreeOverlap &pair : Span(pairs, count)) {
        pass.triangles(surface.object_faces[pair.indexA], (*collider.faces)[pair.indexB], other);
      }
      MEM_SAFE_DELETE(pairs);
    }
    pass.apply(positions, settings.impulse_clamp * dt);
  }
  if (!surface.self_faces.is_empty()) {
    const Tree tree = surface_tree(
        surface.self_faces, positions, previous, settings.self_distance * 0.5);
    uint count = 0;
    BVHTreeOverlap *pairs = BLI_bvhtree_overlap_ex(tree.get(),
                                                   tree.get(),
                                                   &count,
                                                   nullptr,
                                                   nullptr,
                                                   0,
                                                   BVH_OVERLAP_RETURN_PAIRS | BVH_OVERLAP_SELF);
    pass.self = true;
    pass.distance = settings.self_distance;
    pass.friction = settings.self_friction;
    for (const BVHTreeOverlap &pair : Span(pairs, count)) {
      pass.triangles(surface.self_faces[pair.indexA], surface.self_faces[pair.indexB], body);
    }
    MEM_SAFE_DELETE(pairs);
    pass.apply(positions, settings.self_impulse_clamp * dt);
  }
}

}  // namespace blender::tetrahedral_collision
