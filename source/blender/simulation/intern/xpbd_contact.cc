/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup sim
 */

#include <algorithm>
#include <array>

#include "BLI_math_vector.hh"
#include "MEM_guardedalloc.h"

#include "SIM_xpbd_contact.hh"

namespace blender::xpbd::contact {

Tree surface_tree(const Span<int3> faces,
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

/** The speed in m/s at which pieces that overlap the contact distance are separated. */
constexpr double push_out_speed = 0.1;
/**
 * How far inside a closed volume, in contact distances, a point of another body may start a tick
 * and still be brought back out over the nearest face.
 */
constexpr double closed_depth = 2.0;
/**
 * How many times the contacts between bodies are projected in each of their passes. Points take
 * part in several contacts at once, as a point and as a corner of faces, and one averaged
 * projection leaves part of the overlap. Under a steady load, like two bodies pressed together,
 * that rest would add up over the ticks.
 */
constexpr int between_sweeps = 4;

/** A contact as a pass found it, to project again with the same weights and normal. */
struct KeptContact {
  int4 indices;
  double4 weights;
  double3 normal;
  double clearance;
  double friction;
};

struct ContactPass {
  const ContactMesh &body;
  Span<double3> rest;
  Span<int> pieces;
  MutableSpan<double3> corrections;
  MutableSpan<int> counts;
  double distance, friction;
  bool self;
  /** How far a self contact between pieces may widen its gap in one tick. */
  double push_out = 0.0;
  /** Whether the two triangles of the current self contact belong to one connected piece. */
  bool same_piece = true;

  /** Whether the triangles of the current pair belong to closed volumes wound outward. */
  bool closed_a = false;
  bool closed_b = false;
  /** The outward normal at each point of a closed volume's surface, else zero. */
  Span<double3> vertex_normals;
  /** Between bodies: the body each point is attached to, and the bodies of the current pair. */
  Span<int> attached_to;
  int body_a = -1;
  int body_b = -1;
  /** When set, the contacts found are added to it. */
  Vector<KeptContact> *kept = nullptr;

  void feature(const ContactMesh &a,
               const ContactMesh &b,
               const int4 indices,
               const bool edges,
               const bool face_closed = false)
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
    if (face_closed && !edges) {
      /* A point over the face of a closed volume belongs outside it: the signed distance along
       * the outward normal brings back a point that slipped in, however deep, where the
       * unsigned separation would push it on through. */
      if (!face_weights(now, w)) {
        return;
      }
      normal = math::normalize(math::cross(now[2] - now[1], now[3] - now[1]));
      if (math::is_zero(normal)) {
        return;
      }
      const double signed_now = math::dot(separation(now, w), normal);
      const double signed_old = math::dot(separation(old, w), normal);
      if (signed_now >= distance) {
        return;
      }
      this->closed_feature(old, now, masses, indices, w, normal, signed_now, signed_old);
      return;
    }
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
    /* A contact point that lies mostly on points that cannot move, like the pinned root of a hair
     * inside the scalp's margin, can't be resolved. The generalized mass would multiply its
     * correction onto the few movable points near it and kick them on every pass. */
    const auto movable_share = [&](const int begin, const int end) {
      double total = 0.0;
      double movable = 0.0;
      for (int i = begin; i < end; i++) {
        total += std::abs(w[i]);
        movable += masses[i] != 0.0 ? std::abs(w[i]) : 0.0;
      }
      return total > 0.0 ? movable / total : 0.0;
    };
    if (movable_share(0, first_count) < 0.5 && movable_share(first_count, 4) < 0.5) {
      return;
    }
    double clearance = distance;
    if (self && same_piece) {
      /* A thick margin must not inflate thin features already closer together at rest. */
      const Points reference = {
          rest[indices[0]], rest[indices[1]], rest[indices[2]], rest[indices[3]]};
      clearance = std::min(clearance, math::length(separation(reference, w)));
    }
    else if (self) {
      /* Separate pieces, like a sheet lying on a pad, keep the full gap. Pieces that start a
       * tick closer than that, for example placed overlapping, separate at a limited speed
       * instead of all at once, which would launch them. */
      const double start_gap = std::max(0.0, math::dot(separation(old, w), normal));
      clearance = std::min(clearance, start_gap + push_out);
    }
    this->project(old, now, masses, indices, w, normal, clearance);
  }

  /** Move the feature out to \a clearance along \a normal, with friction against its slip. */
  void project(const Points &old,
               const Points &now,
               const double4 &masses,
               const int4 indices,
               const double4 &w,
               const double3 &normal,
               const double clearance)
  {
    const double denominator = math::dot(masses, w * w);
    if (denominator == 0.0) {
      return;
    }
    if (kept) {
      kept->append({indices, w, normal, clearance, friction});
    }
    const double3 delta = separation(now, w);
    const double depth = clearance - math::dot(delta, normal);
    if (depth <= 0.0) {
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

  /** Project contacts found earlier again, at the points' current positions. */
  void project_kept(const Span<KeptContact> contacts)
  {
    for (const KeptContact &contact : contacts) {
      Points old, now;
      double4 masses;
      for (const int i : IndexRange(4)) {
        old[i] = body.previous[contact.indices[i]];
        now[i] = body.positions[contact.indices[i]];
        masses[i] = body.inverse_masses[contact.indices[i]];
      }
      friction = contact.friction;
      this->project(
          old, now, masses, contact.indices, contact.weights, contact.normal, contact.clearance);
    }
  }

  /** A point against the outward face of a closed volume, from another piece. */
  void closed_feature(const Points &old,
                      const Points &now,
                      const double4 &masses,
                      const int4 indices,
                      const double4 &w,
                      const double3 &normal,
                      const double signed_now,
                      const double signed_old)
  {
    const auto movable_share = [&](const int begin, const int end) {
      double total = 0.0;
      double movable = 0.0;
      for (int i = begin; i < end; i++) {
        total += std::abs(w[i]);
        movable += masses[i] != 0.0 ? std::abs(w[i]) : 0.0;
      }
      return total > 0.0 ? movable / total : 0.0;
    };
    if (movable_share(0, 1) < 0.5 && movable_share(1, 4) < 0.5) {
      return;
    }
    if (signed_now < 0.0 && signed_old < 0.0) {
      /* The point was inside at the start of the tick too, so it didn't come in over this face
       * just now. One that was deep inside lies beyond another of the volume's faces, or is
       * lost. Otherwise it belongs out over a face it faces, as surfaces in contact face each
       * other: a point near the edge of the other volume also lies under its side faces. */
      if (signed_old < -closed_depth * distance) {
        return;
      }
      if (!vertex_normals.is_empty()) {
        const double3 &own = vertex_normals[indices[0]];
        if (!math::is_zero(own) && math::dot(own, normal) > -0.25) {
          return;
        }
      }
    }
    /* Pieces closer than the contact distance at the start of a tick, for example placed that
     * way, separate at a limited speed instead of jumping apart. But a point that ended a tick
     * inside is always brought back to the surface, so a load can't sink it through. */
    const double start_gap = std::max(0.0, math::dot(separation(old, w), normal));
    this->project(old, now, masses, indices, w, normal, std::min(distance, start_gap + push_out));
  }

  void triangles(const int3 a, const int3 b, const ContactMesh &other)
  {
    if (self) {
      for (const int i : IndexRange(3)) {
        if (ELEM(a[i], b.x, b.y, b.z)) {
          return;
        }
      }
      same_piece = pieces.is_empty() || pieces[a.x] == pieces[b.x];
    }
    /* Whether a point is attached to the other side's body. */
    const auto held = [&](const int point, const int other_body) {
      return !attached_to.is_empty() && other_body != -1 && attached_to[point] == other_body;
    };
    const bool a_held = held(a.x, body_b) && held(a.y, body_b) && held(a.z, body_b);
    const bool b_held = held(b.x, body_a) && held(b.y, body_a) && held(b.z, body_a);
    for (const int i : IndexRange(3)) {
      if (!held(a[i], body_b) && !b_held) {
        feature(body, other, int4(a[i], b.x, b.y, b.z), false, closed_b);
      }
      if (!held(b[i], body_a) && !a_held) {
        feature(other, body, int4(b[i], a.x, a.y, a.z), false, closed_a);
      }
      if (a[i] == a[(i + 1) % 3]) {
        /* The collapsed edge of a strand's triangle. Its points are the ends of the strand's
         * edge, which keeps track of the side they started on. */
        continue;
      }
      if (held(a[i], body_b) && held(a[(i + 1) % 3], body_b)) {
        continue;
      }
      for (const int j : IndexRange(3)) {
        if (b[j] != b[(j + 1) % 3] && !(held(b[j], body_a) && held(b[(j + 1) % 3], body_a))) {
          feature(body, other, int4(a[i], a[(i + 1) % 3], b[j], b[(j + 1) % 3]), true);
        }
      }
    }
  }
};

void apply_average(const IndexRange points,
                   MutableSpan<double3> corrections,
                   MutableSpan<int> counts,
                   MutableSpan<double3> positions,
                   const double max_displacement)
{
  for (const int i : points) {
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

void Frame::solve(const Surface &surface,
                  const Settings &settings,
                  const Span<double3> rest,
                  const Span<double3> previous,
                  const Span<double> inverse_masses,
                  const Span<int> pieces,
                  MutableSpan<double3> positions,
                  const double dt,
                  const ApplyCorrections apply) const
{
  const bool objects = !surface.object_faces.is_empty() && !colliders_.is_empty();
  Array<double3> corrections(positions.size(), double3(0));
  Array<int> counts(positions.size(), 0);
  const ContactMesh body{previous, positions, inverse_masses};
  ContactPass pass{body, rest, pieces, corrections, counts, settings.distance, 0.0, false};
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
    apply(corrections, counts, settings.impulse_clamp * dt);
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
    pass.push_out = push_out_speed * dt;
    for (const BVHTreeOverlap &pair : Span(pairs, count)) {
      pass.triangles(surface.self_faces[pair.indexA], surface.self_faces[pair.indexB], body);
    }
    MEM_SAFE_DELETE(pairs);
    apply(corrections, counts, settings.self_impulse_clamp * dt);
  }
}

void solve_between_bodies(const Span<BodyFaces> bodies,
                          const Span<double3> rest,
                          const Span<double3> previous,
                          const Span<double> inverse_masses,
                          const Span<int> pieces,
                          const Span<int> attached_to,
                          MutableSpan<double3> positions,
                          const double dt,
                          const ApplyCorrections apply)
{
  Vector<int3> faces;
  Vector<int> owners;
  /* The same faces, wound outward for closed volumes. */
  Vector<int3> wound;
  double margin = 0.0;
  int bodies_with_faces = 0;
  for (const int b : bodies.index_range()) {
    faces.extend(bodies[b].faces);
    wound.extend(bodies[b].outward.is_empty() ? bodies[b].faces : bodies[b].outward);
    owners.append_n_times(b, bodies[b].faces.size());
    margin = std::max(margin, bodies[b].distance);
    bodies_with_faces += bodies[b].faces.is_empty() ? 0 : 1;
  }
  if (bodies_with_faces < 2) {
    return;
  }
  const Tree tree = surface_tree(faces, positions, previous, margin * 0.5);
  uint count = 0;
  BVHTreeOverlap *pairs = BLI_bvhtree_overlap_ex(tree.get(),
                                                 tree.get(),
                                                 &count,
                                                 nullptr,
                                                 nullptr,
                                                 0,
                                                 BVH_OVERLAP_RETURN_PAIRS | BVH_OVERLAP_SELF);
  Array<double3> corrections(positions.size(), double3(0));
  Array<int> counts(positions.size(), 0);
  const ContactMesh body{previous, positions, inverse_masses};
  /* Different bodies never share a piece, so these contacts keep the full gap. */
  ContactPass pass{body, rest, pieces, corrections, counts, 0.0, 0.0, true};
  pass.push_out = push_out_speed * dt;
  /* Outward normals of the closed volumes' points, weighted by the faces' areas. */
  Array<double3> vertex_normals;
  for (const int b : bodies.index_range()) {
    if (bodies[b].outward.is_empty()) {
      continue;
    }
    if (vertex_normals.is_empty()) {
      vertex_normals = Array<double3>(positions.size(), double3(0));
    }
    for (const int3 &face : bodies[b].outward) {
      const double3 normal = math::cross(positions[face.y] - positions[face.x],
                                         positions[face.z] - positions[face.x]);
      vertex_normals[face.x] += normal;
      vertex_normals[face.y] += normal;
      vertex_normals[face.z] += normal;
    }
  }
  for (double3 &normal : vertex_normals) {
    if (!math::is_zero(normal)) {
      normal = math::normalize(normal);
    }
  }
  pass.vertex_normals = vertex_normals;
  pass.attached_to = attached_to;
  Vector<KeptContact> kept;
  pass.kept = &kept;
  for (const BVHTreeOverlap &pair : Span(pairs, count)) {
    const BodyFaces &a = bodies[owners[pair.indexA]];
    const BodyFaces &b = bodies[owners[pair.indexB]];
    if (&a == &b) {
      continue;
    }
    pass.distance = std::max(a.distance, b.distance);
    pass.friction = 0.5 * (a.friction + b.friction);
    pass.body_a = owners[pair.indexA];
    pass.body_b = owners[pair.indexB];
    pass.closed_a = !a.outward.is_empty();
    pass.closed_b = !b.outward.is_empty();
    if (pass.closed_a || pass.closed_b) {
      pass.triangles(wound[pair.indexA], wound[pair.indexB], body);
    }
    else {
      pass.triangles(faces[pair.indexA], faces[pair.indexB], body);
    }
  }
  MEM_SAFE_DELETE(pairs);
  apply(corrections, counts, 0.0);
  pass.kept = nullptr;
  for (int sweep = 1; sweep < between_sweeps; sweep++) {
    pass.project_kept(kept);
    apply(corrections, counts, 0.0);
  }
}

}  // namespace blender::xpbd::contact
