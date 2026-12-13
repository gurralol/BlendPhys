/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup sim
 */

#include <algorithm>
#include <array>

#include "BLI_map.hh"
#include "BLI_math_vector.hh"
#include "BLI_set.hh"
#include "BLI_task.hh"
#include "MEM_guardedalloc.h"

#include "SIM_xpbd_contact.hh"
#include "xpbd_sweep.hh"

namespace blender::xpbd::contact {

/* A smooth minimum (power mean of order -4). Equal materials retain their
 * coefficient. On a slippery lining the more slippery surface dominates, and
 * either material can explicitly request frictionless contact. */
double mix_friction(const double a, const double b)
{
  const double low = std::min(a, b);
  const double high = std::max(a, b);
  if (low <= 0.0) {
    return 0.0;
  }
  const double ratio = low / high;
  const double square = ratio * ratio;
  return low * std::sqrt(std::sqrt(2.0 / (1.0 + square * square)));
}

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

/** Reuse the known topology, checking its orientation at the sampled positions. */
std::shared_ptr<const Array<int3>> orient_sample(
    const std::shared_ptr<const Array<int3>> &faces, const Span<double3> positions)
{
  if (!faces) {
    return nullptr;
  }
  const double3 origin = positions[(*faces)[0].x];
  double volume = 0.0;
  for (const int3 &face : *faces) {
    volume += math::dot(positions[face.x] - origin,
                        math::cross(positions[face.y] - origin, positions[face.z] - origin));
  }
  if (volume >= 0.0) {
    return volume > 0.0 ? faces : nullptr;
  }
  auto flipped = std::make_shared<Array<int3>>(*faces);
  for (int3 &face : *flipped) {
    std::swap(face.y, face.z);
  }
  return flipped;
}

bool is_closed_surface(const Span<int3> faces)
{
  if (faces.is_empty()) {
    return false;
  }
  Set<int2> edges;
  for (const int3 &face : faces) {
    for (const int i : IndexRange(3)) {
      const int2 edge(face[i], face[(i + 1) % 3]);
      if (edge.x == edge.y || !edges.add(edge)) {
        return false;
      }
    }
  }
  for (const int2 &edge : edges) {
    if (!edges.contains(int2(edge.y, edge.x))) {
      return false;
    }
  }
  return true;
}

/** The outward normals of the points of faces wound outward, weighted by the faces' areas. */
static Array<double3> point_normals(const Span<int3> faces,
                                    const Span<double3> positions,
                                    const int size)
{
  Array<double3> normals(size, double3(0));
  for (const int3 &face : faces) {
    const double3 normal = math::cross(positions[face.y] - positions[face.x],
                                       positions[face.z] - positions[face.x]);
    normals[face.x] += normal;
    normals[face.y] += normal;
    normals[face.z] += normal;
  }
  for (double3 &normal : normals) {
    if (!math::is_zero(normal)) {
      normal = math::normalize(normal);
    }
  }
  return normals;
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
    mid->closed = sample->closed;
    if (mid->closed) {
      mid->outward = orient_sample(sample->outward ? sample->outward : mid->faces, mid->positions);
    }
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
    motion.outward = end->outward;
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
      if (motion.to->closed) {
        motion.outward = end == 1.0 ? motion.to->outward :
                                      orient_sample(motion.to->outward ? motion.to->outward :
                                                                         motion.to->faces,
                                                    motion.current);
      }
    }
  }
}

/* Each surface contact has four endpoints: one vertex against a triangle, or two edges.
 * Signed barycentric weights express both the relative motion and the constraint gradient.
 * Collider endpoints and pinned vertices have zero inverse mass. */
struct ContactMesh {
  Span<double3> previous, positions;
  Span<double> inverse_masses;
  /** For a closed surface, the outward normals of its points, else empty. */
  Span<double3> normals = {};
};

using Points = std::array<double3, 4>;

static double3 separation(const Points &p, const double4 &weights)
{
  /* Work in a local coordinate frame, including for meshes far from the origin. */
  return (p[1] - p[0]) * weights[1] + (p[2] - p[0]) * weights[2] + (p[3] - p[0]) * weights[3];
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
static bool crossing(const Points &old, const Points &now, bool edges,
                     double4 &w,
                     double3 &normal,
                     bool entering_only = false)
{
  const double3 q0 = old[0] - old[1], q1 = now[0] - now[1];
  const double3 u0 = old[2] - old[1], u1 = now[2] - now[1];
  const double3 v0 = old[3] - old[1], v1 = now[3] - now[1];
  const double3 n0 = math::cross(u0, v0), n1 = math::cross(u1, v1);
  const double3 mixed = math::cross(u0, v1) + math::cross(u1, v0);
  const auto roots = blender::xpbd::sweep::crossings(math::dot(q0, n0),
                                                     math::dot(q1, n0) + math::dot(q0, mixed),
                                                     math::dot(q0, n1) + math::dot(q1, mixed),
                                                     math::dot(q1, n1));
  for (int root = 0; root < roots.count; root++) {
    const double t = roots.time[root];
    Points hit;
    for (int j = 0; j < 4; j++) {
      hit[j] = math::interpolate(old[j], now[j], t);
    }
    if (edges) {
      w = edge_weights(hit);
      const double3 a = hit[1] - hit[0], b = hit[3] - hit[2];
      if (math::length_squared(separation(hit, w)) >
          1e-12 * (math::length_squared(a) + math::length_squared(b)))
      {
        continue;
      }
      normal = math::normalize(math::cross(a, b));
    }
    else {
      if (!face_weights(hit, w)) {
        continue;
      }
      normal = math::normalize(math::cross(hit[2] - hit[1], hit[3] - hit[1]));
    }
    if (math::dot(separation(old, w) - separation(now, w), normal) < 0.0) {
      if (entering_only) {
        continue;
      }
      normal = -normal;
    }
    if (!math::is_zero(normal)) {
      return true;
    }
  }
  return false;
}

/** The speed in m/s at which pieces that overlap the contact distance are separated. */
constexpr double push_out_speed = 0.1;
/**
 * How far inside a closed volume, in contact distances, a point of another body may start a tick
 * and still be brought back out over the nearest face.
 */
constexpr double closed_depth = 2.0;
/**
 * The share of its depth by which a pinched point is moved back out in each pass: a point that
 * was already inside a closed surface at the start of the tick, because something keeps pushing
 * it in, like a moving collider crushing it against pinned points. The contact gives way
 * gradually instead of holding until the point snaps through, and once the push lets go, the
 * point comes back out over a few ticks.
 */
constexpr double pinched_share = 0.25;

/** A contact as a pass found it, to project again with the same weights and normal. */
struct KeptContact {
  /** The meshes of its first points and of the others, and how many points are first. */
  const ContactMesh *a, *b;
  int first_count;
  int4 indices;
  double4 weights;
  double3 normal;
  double clearance;
  double friction, static_friction;
  double share;
  int area_weight;
  double denominator;
  int face = 0;
  /* Accumulated multipliers times inverse effective mass, in meters. */
  double load = 0.0;
  double3 tangent = double3(0);
};

/** A pinched point against one face of a closed surface. */
struct PinchedContact {
  /** The meshes of the point and of the face. */
  const ContactMesh *a, *b;
  Points old, now;
  double4 masses;
  int4 indices;
  double4 weights;
  double3 normal;
  double friction, static_friction;
  double clearance;
  /** Its signed distance to the face, below zero. */
  double depth;
  int area_weight;
};

struct ContactPass {
  const ContactMesh &body;
  Span<double3> rest;
  Span<int> pieces;
  MutableSpan<double3> corrections;
  MutableSpan<int> counts;
  double distance, friction, static_friction;
  bool self;
  int area_weight = 1;
  int area_a = 1, area_b = 1;
  bool covered_edges = false;
  double3 layer_normal = double3(0);
  int face_a = 0, face_b = 0, support = 0;
  Span<int> previous_supports;
  MutableSpan<int> next_supports;
  /** How far a self contact between pieces may widen its gap in one tick. */
  double push_out = 0.0;
  /** Whether the two triangles of the current self contact belong to one connected piece. */
  bool same_piece = true;

  /** Whether the triangles of the current pair belong to closed volumes wound outward. */
  bool closed_a = false;
  bool closed_b = false;
  /**
   * Each pinched point's contact with the face it lies least deep under, keyed by its mesh and
   * index. A pinched point comes back out over its nearest face only.
   */
  Map<int64_t, PinchedContact> pinched;
  /** Between bodies: the body each point is attached to, and the bodies of the current pair. */
  Span<int> attached_to;
  int body_a = -1;
  int body_b = -1;
  /** When set, the contacts found are added to it. */
  Vector<KeptContact> *kept = nullptr;
  /** When set, the contacts found are only added to it, without moving anything. */
  Vector<KeptContact> *found = nullptr;
  Vector<Diagnostic> *diagnostics = nullptr;

  void feature(const ContactMesh &a,
               const ContactMesh &b,
               const int4 indices,
               const bool edges,
               const bool face_closed = false,
               const bool reversed = false)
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
        /* A fast face can pass the point and move completely out from under
         * it. Keep the entry plane at impact, never the opposite exit face. */
        if (!crossing(old, now, false, w, normal, true)) {
          return;
        }
      }
      else {
        normal = math::normalize(math::cross(now[2] - now[1], now[3] - now[1]));
      }
      if (math::is_zero(normal)) {
        return;
      }
      const double signed_now = math::dot(separation(now, w), normal);
      const double signed_old = math::dot(separation(old, w), normal);
      if (signed_now >= distance) {
        return;
      }
      const double3 own = a.normals.is_empty() ? double3(0) : a.normals[indices[0]];
      const int64_t key = (int64_t(&a == &body ? 0 : 1) << 32) | int64_t(indices[0]);
      this->closed_feature(
          a, b, old, now, masses, indices, w, normal, signed_now, signed_old, own, key);
      return;
    }
    /* A layer correction can itself cross the other sheet in an earlier
     * sweep. Do not send it back to the wrong side during the next sweep. */
    const double3 ordered = reversed ? -layer_normal : layer_normal;
    if (edges && !math::is_zero(ordered)) {
      if (covered_edges) {
        return;
      }
      w = edge_weights(now);
      const double3 delta = separation(now, w);
      const double side = math::dot(delta, ordered);
      if (math::length_squared(delta) >= distance * distance) {
        if (!crossing(old, now, true, w, normal)) {
          return;
        }
      }
      else {
        /* Adjacent diagonals on overlapping garments can be close tangentially.
         * They must not force a sheet back through its lining. */
        if (side * side + 1e-18 < 0.99 * math::length_squared(delta)) {
          return;
        }
        normal = ordered;
      }
    }
    else if (!edges && !math::is_zero(ordered) && face_weights(now, w) &&
        math::length_squared(separation(old, w)) < distance * distance &&
        math::length_squared(separation(now, w)) < distance * distance)
    {
      normal = ordered;
    }
    else if (!crossing(old, now, edges, w, normal)) {
      if (edges) {
        if (covered_edges) {
          return;
        }
        w = edge_weights(now);
      }
      else if (!face_weights(now, w)) {
        return;
      }
      const double3 delta = separation(now, w);
      if (math::length_squared(delta) >= distance * distance) {
        return;
      }
      /* Resolve close starts along the inner garment's normal. Leave
       * actual crossings and edge sweeps to continuous detection. */
      normal = !edges && !math::is_zero(layer_normal) ?
                   (reversed ? -layer_normal : layer_normal) :
                   math::normalize(delta);
      if (math::is_zero(normal)) {
        normal = math::normalize(separation(old, w));
        if (math::is_zero(normal)) {
          return;
        }
      }
      /* Without a crossing in this tick, the side is only a guess from where the feature is
       * now. A crossing keeps the side it had at the start of the tick. */
      if ((closed_a || closed_b) && !keeps_outside(a, b, indices, w, first_count, normal)) {
        return;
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
    /* Split a point on a shared edge between its two incident triangles. */
    if (body_a >= 0 && !edges && !closed_a && !closed_b &&
        std::min({-w[1], -w[2], -w[3]}) <= 1e-9)
    {
      area_weight = std::max(1, area_weight / 2);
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
      const double signed_gap = math::dot(separation(old, w), normal);
      const double start_gap = math::is_zero(ordered) ? std::max(0.0, signed_gap) : signed_gap;
      clearance = std::min(clearance, start_gap + push_out);
    }
    this->project(a, b, first_count, old, now, masses, indices, w, normal, clearance);
  }

  /**
   * Move the feature out to \a clearance along \a normal, or \a share of the way there, with
   * friction against its slip. Its first \a first_count points are of \a a, the others of \a b.
   */
  void project(const ContactMesh &a,
               const ContactMesh &b,
               const int first_count,
               const Points &old,
               const Points &now,
               const double4 &masses,
               const int4 indices,
               const double4 &w,
               const double3 &normal,
               const double clearance,
               const double share = 1.0,
               KeptContact *state = nullptr)
  {
    double denominator = state ? state->denominator : math::dot(masses, w * w);
    /* A fixed patch samples pressure, so a sample near the face center
     * must not be amplified relative to the same load near a corner. */
    if (found && covered_edges && denominator > 0 && first_count == 1 && masses[0] == 0)
    {
      denominator = std::max({masses[1], masses[2], masses[3]});
    }
    if (denominator == 0.0) {
      return;
    }
    if (found || kept) {
      const KeptContact contact{
          &a, &b, first_count, indices, w, normal, clearance, friction, static_friction, share,
          area_weight, denominator, state ? state->face : support};
      if (found) {
        found->append(contact);
        return;
      }
      kept->append(contact);
      state = &kept->last();
    }
    const double3 delta = separation(now, w);
    const double load = state ? state->load : 0.0;
    const double depth = std::max(0.0, share * (clearance - math::dot(delta, normal)));
    if (depth == 0.0 && load == 0.0) {
      return;
    }
    double3 motion = delta - separation(old, w);
    /* A sticking point follows the same material place on a moving face.
     * Reconstruct that place in the previous triangle. Its old separation
     * is normal to the old face, so it contributes no tangential motion. */
    const int face = state && first_count == 1 && share == 1.0 ? state->face : 0;
    if (face && !previous_supports.is_empty() && previous_supports[indices[0]] == face) {
      double4 anchor;
      if (face_weights(old, anchor) &&
          math::length_squared(separation(old, anchor)) <= 1.21 * clearance * clearance)
      {
        motion = separation(now, anchor);
      }
    }
    const double3 slip = motion - normal * math::dot(motion, normal);
    /* Project the total tangential multiplier into the Coulomb cone. A resting
     * contact still supports friction when the last sweep already closed the gap. */
    const double3 previous = state ? state->tangent : double3(0);
    const double3 trial = previous - slip;
    const double length = math::length(trial);
    const double limit = friction * (load + depth);
    const double threshold = static_friction * (load + depth);
    if (face && threshold > 0 && length <= threshold && !next_supports.is_empty()) {
      int &slot = next_supports[indices[0]];
      slot = std::max(slot, face);
    }
    const double3 tangent = length > threshold ? trial * (limit / length) : trial;
    const double3 correction = normal * depth + (tangent - previous);
    if (diagnostics && depth > 0 && diagnostics->size() < 2048) {
      double3 point(0);
      for (int j = 0; j < first_count; j++) {
        point += now[j] * w[j];
      }
      diagnostics->append({point, normal, tangent, depth});
    }
    if (state) {
      state->load = load + depth;
      state->tangent = tangent;
    }
    if (math::is_zero(correction)) {
      return;
    }
    for (const int i : IndexRange(4)) {
      if (masses[i] != 0.0 && std::abs(w[i]) > 1e-12) {
        corrections[indices[i]] += correction * (masses[i] * w[i] / denominator) * area_weight;
        counts[indices[i]] += area_weight;
      }
    }
  }

  /** Project contacts found earlier again, at the points' current positions. */
  void project_kept(const MutableSpan<KeptContact> contacts)
  {
    for (KeptContact &contact : contacts) {
      Points old, now;
      double4 masses;
      for (const int i : IndexRange(4)) {
        const ContactMesh &mesh = i < contact.first_count ? *contact.a : *contact.b;
        old[i] = mesh.previous[contact.indices[i]];
        now[i] = mesh.positions[contact.indices[i]];
        masses[i] = mesh.inverse_masses.is_empty() ? 0.0 : mesh.inverse_masses[contact.indices[i]];
      }
      area_weight = contact.area_weight;
      friction = contact.friction;
      static_friction = contact.static_friction;
      this->project(*contact.a,
                    *contact.b,
                    contact.first_count,
                    old,
                    now,
                    masses,
                    contact.indices,
                    contact.weights,
                    contact.normal,
                    contact.clearance,
                    contact.share,
                    &contact);
    }
  }

  /** Move each pinched point out over its nearest face, by a share of its depth. */
  void flush_pinched()
  {
    for (const PinchedContact &contact : pinched.values()) {
      area_weight = contact.area_weight;
      friction = contact.friction;
      static_friction = contact.static_friction;
      this->project(*contact.a,
                    *contact.b,
                    1,
                    contact.old,
                    contact.now,
                    contact.masses,
                    contact.indices,
                    contact.weights,
                    contact.normal,
                    contact.clearance,
                    pinched_share);
    }
    pinched.clear();
  }

  /**
   * Whether moving the feature's first side along \a normal, and its second side against it,
   * moves neither into a closed surface among them. Without a sign, an edge that crossed into a
   * closed surface, or a point that went through a sheet lying on one, would be pushed on to the
   * inside and held there.
   */
  static bool keeps_outside(const ContactMesh &a,
                            const ContactMesh &b,
                            const int4 indices,
                            const double4 &w,
                            const int first_count,
                            const double3 &normal)
  {
    const auto outward = [&](const ContactMesh &mesh, const int begin, const int end) {
      double3 sum(0);
      if (!mesh.normals.is_empty()) {
        for (int i = begin; i < end; i++) {
          sum += mesh.normals[indices[i]] * std::abs(w[i]);
        }
      }
      return sum;
    };
    /* The first side moves along the normal, so out of the second side's surface along its
     * outward normal, and the second side moves out of the first's against it. */
    return math::dot(normal, outward(b, first_count, 4)) >= 0.0 &&
           math::dot(normal, outward(a, 0, first_count)) <= 0.0;
  }

  /** A point against the outward face of a closed volume, from another piece. */
  void closed_feature(const ContactMesh &a,
                      const ContactMesh &b,
                      const Points &old,
                      const Points &now,
                      const double4 &masses,
                      const int4 indices,
                      const double4 &w,
                      const double3 &normal,
                      const double signed_now,
                      const double signed_old,
                      const double3 &own,
                      const int64_t key)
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
       * just now: it is pinched. One that was deep inside lies beyond another of the volume's
       * faces, or is lost. Otherwise it belongs out over a face it faces, as surfaces in
       * contact face each other: a point near the edge of the other volume also lies under its
       * side faces. */
      if (signed_old < -closed_depth * distance) {
        return;
      }
      if (!math::is_zero(own) && math::dot(own, normal) > -0.25) {
        return;
      }
      if (masses[0] == 0.0) {
        /* A point that can't move, like a collider's, doesn't come out by itself. Pushing the
         * face away from it would hold the face's body up inside the point's: only the points
         * of the face's body coming out of the other one resolve the two. */
        return;
      }
      const PinchedContact contact{&a,
                                   &b,
                                   old,
                                   now,
                                   masses,
                                   indices,
                                   w,
                                   normal,
                                   friction,
                                   static_friction,
                                   this->clearance_from(0.0),
                                   signed_now,
                                   area_weight};
      pinched.add_or_modify(
          key,
          [&](PinchedContact *value) { new (value) PinchedContact(contact); },
          [&](PinchedContact *value) {
            if (contact.depth > value->depth) {
              *value = contact;
            }
          });
      return;
    }
    const double start_gap = std::max(0.0, math::dot(separation(old, w), normal));
    this->project(
        a, b, 1, old, now, masses, indices, w, normal, this->clearance_from(start_gap));
  }

  /**
   * The gap a point against a closed surface is held to, after starting the tick \a start_gap
   * from it. Separate pieces and bodies closer than the contact distance at the start of a tick,
   * for example placed that way, separate at a limited speed instead of jumping apart. But a
   * point that ended a tick inside is always brought back to the surface, so a load can't sink
   * it through. Colliders don't move, so points keep the whole distance from them.
   */
  double clearance_from(const double start_gap) const
  {
    return self ? std::min(distance, start_gap + push_out) : distance;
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
    if (a_held || b_held) {
      /* Neither its points against the other, nor the other's points against it, nor its edges
       * collide. */
      return;
    }
    /* Parallel overlapping sheets already have a point-face manifold. Do
     * not count a triangulation diagonal again for each incident edge. */
    covered_edges = false;
    if (body_a >= 0 && !held(a.x, body_b) &&
        !held(a.y, body_b) && !held(a.z, body_b) && !held(b.x, body_a) &&
        !held(b.y, body_a) && !held(b.z, body_a))
    {
      const auto p = body.positions;
      const auto normal = [&](const int3 face) {
        return math::cross(p[face.y] - p[face.x], p[face.z] - p[face.x]);
      };
      const double3 na = normal(a), nb = normal(b);
      const double dot = math::dot(na, nb);
      if (dot * dot > 0.999999 * math::length_squared(na) * math::length_squared(nb)) {
        const auto covers = [&](const int3 face, const int point) {
          double4 w;
          const Points q = {p[point], p[face.x], p[face.y], p[face.z]};
          return face_weights(q, w) && math::length_squared(separation(q, w)) < distance * distance;
        };
        for (const int i : IndexRange(3)) {
          if (covers(a, b[i]) || covers(b, a[i])) {
            covered_edges = true;
            break;
          }
        }
      }
    }
    /* At a volume's crease, distinct normals constrain different directions.
     * Reserve area integration for face patches and keep those constraints separate. */
    const bool patch = body_a < 0 || covered_edges || (!closed_a && !closed_b);
    for (const int i : IndexRange(3)) {
      if (!held(a[i], body_b) && !b_held) {
        support = face_b;
        area_weight = patch ? area_a : 32;
        feature(body, other, int4(a[i], b.x, b.y, b.z), false, closed_b);
      }
      if (!held(b[i], body_a) && !a_held) {
        support = face_a;
        area_weight = patch ? area_b : 32;
        feature(other, body, int4(b[i], a.x, a.y, a.z), false, closed_a, true);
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
          area_weight = body_a < 0 ? 1 :
                        patch ? std::max(1, (area_a * area_b + 16) / 32) : 32;
          feature(body, other, int4(a[i], a[(i + 1) % 3], b[j], b[(j + 1) % 3]), true);
        }
      }
    }
  }
};

/**
 * Find contacts in fixed chunks. Project in pair order for external and self
 * contacts, or retain the chunks for repeated inter-body sweeps. Pinched
 * contacts stay in the pass for its ordered flush.
 */
template<typename FindPair>
static void find_and_project(ContactPass &pass,
                             const int64_t pair_count,
                             const FindPair &find_pair,
                             Array<Vector<KeptContact>> *retained = nullptr)
{
  constexpr int64_t chunk_size = 256;
  const int64_t chunk_count = (pair_count + chunk_size - 1) / chunk_size;
  Array<Vector<KeptContact>> found(chunk_count);
  Array<Map<int64_t, PinchedContact>> pinched(chunk_count);
  threading::parallel_for(IndexRange(chunk_count), 1, [&](const IndexRange chunks) {
    for (const int64_t c : chunks) {
      ContactPass local = pass;
      local.kept = nullptr;
      local.found = &found[c];
      local.pinched.clear();
      const int64_t start = c * chunk_size;
      for (const int64_t p : IndexRange(start, std::min(chunk_size, pair_count - start))) {
        find_pair(local, p);
      }
      pinched[c] = std::move(local.pinched);
    }
  });
  for (const int64_t c : IndexRange(chunk_count)) {
    if (!retained) {
      pass.project_kept(found[c]);
    }
    for (const auto item : pinched[c].items()) {
      pass.pinched.add_or_modify(
          item.key,
          [&](PinchedContact *value) { new (value) PinchedContact(item.value); },
          [&](PinchedContact *value) {
            if (item.value.depth > value->depth) {
              *value = item.value;
            }
          });
    }
  }
  if (retained) {
    *retained = std::move(found);
  }
}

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
                  const ApplyCorrections apply,
                  Vector<Diagnostic> *diagnostics) const
{
  const bool objects = !surface.object_faces.is_empty() && !colliders_.is_empty();
  Array<double3> corrections(positions.size(), double3(0));
  Array<int> counts(positions.size(), 0);
  /* A closed body and closed colliders keep the points of the other on their outside. */
  const bool body_closed = objects && !surface.outward_faces.is_empty();
  const Array<double3> body_normals = body_closed ? point_normals(surface.outward_faces,
                                                                  positions,
                                                                  int(positions.size())) :
                                                    Array<double3>();
  const ContactMesh body{previous, positions, inverse_masses, body_normals};
  ContactPass pass{body, rest, pieces, corrections, counts, settings.distance, 0.0, 0.0, false};
  pass.diagnostics = diagnostics;
  if (objects) {
    const Span<int3> body_faces = body_closed ? surface.outward_faces.as_span() :
                                                surface.object_faces.as_span();
    const Tree body_tree = surface_tree(
        surface.object_faces, positions, previous, settings.distance);
    for (const Motion &motion : colliders_) {
      const Collider &collider = *motion.to;
      const BVHTree *tree = motion.from ? motion.swept.get() : collider.tree.get();
      uint count = 0;
      BVHTreeOverlap *pairs = BLI_bvhtree_overlap_ex(
          body_tree.get(), tree, &count, nullptr, nullptr, 0, BVH_OVERLAP_RETURN_PAIRS);
      if (count == 0) {
        MEM_SAFE_DELETE(pairs);
        continue;
      }
      const Span<double3> collider_previous = motion.from ? motion.previous.as_span() :
                                                            collider.positions.as_span();
      const Span<double3> collider_positions = motion.from ? motion.current.as_span() :
                                                             collider.positions.as_span();
      const bool collider_closed = motion.outward != nullptr;
      const Array<double3> collider_normals = collider_closed ?
                                                  point_normals(*motion.outward,
                                                                collider_positions,
                                                                int(collider_positions.size())) :
                                                  Array<double3>();
      const ContactMesh other{collider_previous, collider_positions, {}, collider_normals};
      const Span<int3> collider_faces = collider_closed ? motion.outward->as_span() :
                                                          collider.faces->as_span();
      pass.distance = settings.distance + collider.thickness;
      pass.friction = collider.friction;
      pass.static_friction = 1.25 * collider.friction;
      pass.closed_a = body_closed;
      pass.closed_b = collider_closed;
      find_and_project(pass, count, [&](ContactPass &local, const int64_t p) {
        local.triangles(body_faces[pairs[p].indexA], collider_faces[pairs[p].indexB], other);
      });
      pass.flush_pinched();
      MEM_SAFE_DELETE(pairs);
    }
    pass.closed_a = false;
    pass.closed_b = false;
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
    pass.static_friction = settings.static_friction;
    pass.push_out = push_out_speed * dt;
    find_and_project(pass, count, [&](ContactPass &local, const int64_t p) {
      local.triangles(
          surface.self_faces[pairs[p].indexA], surface.self_faces[pairs[p].indexB], body);
    });
    MEM_SAFE_DELETE(pairs);
    apply(corrections, counts, settings.self_impulse_clamp * dt);
  }
}

Array<int> face_area_weights(const Span<int3> faces, const Span<double3> rest)
{
  /* Normalize within a body so that scaling the scene changes no weights.
   * Keep the accumulation bounded on very uneven meshes. Strands have no
   * area and keep a unit contribution relative to the average face. */
  Array<int> result(faces.size(), 32);
  Array<double> areas(faces.size());
  double sum = 0;
  int count = 0;
  for (const int i : faces.index_range()) {
    const int3 f = faces[i];
    areas[i] = math::length(math::cross(rest[f.y] - rest[f.x], rest[f.z] - rest[f.x]));
    if (areas[i] > 0) {
      sum += areas[i];
      count++;
    }
  }
  if (sum > 0) {
    for (const int i : faces.index_range()) {
      if (areas[i] > 0) {
        result[i] = int(std::clamp(32.0 * count * areas[i] / sum + 0.5, 1.0, 256.0));
      }
    }
  }
  return result;
}

/* Each block accumulates a Jacobi sweep independently. Fixed partitions
 * and a fixed merge order keep results independent of worker scheduling.
 * Limit scratch memory for sparse contacts in a large world. */
struct ContactBlock {
  Array<double3> corrections;
  Array<int> counts, supports;
  Vector<Diagnostic> samples;
};

static void project_blocks(ContactPass &pass,
                           MutableSpan<Vector<KeptContact>> chunks,
                           MutableSpan<ContactBlock> blocks)
{
  if (blocks.is_empty()) {
    for (Vector<KeptContact> &chunk : chunks) {
      pass.project_kept(chunk);
    }
    return;
  }
  threading::parallel_for(blocks.index_range(), 1, [&](const IndexRange range) {
    for (const int b : range) {
      ContactBlock &block = blocks[b];
      if (block.counts.is_empty()) {
        block.corrections = Array<double3>(pass.counts.size(), double3(0));
        block.counts = Array<int>(pass.counts.size(), 0);
        block.supports = Array<int>(pass.counts.size(), 0);
      }
      ContactPass local = pass;
      if (pass.diagnostics) {
        local.diagnostics = &block.samples;
      }
      local.corrections = block.corrections;
      local.counts = block.counts;
      if (!pass.next_supports.is_empty()) {
        local.next_supports = block.supports;
      }
      const int64_t begin = chunks.size() * b / blocks.size();
      const int64_t end = chunks.size() * (b + 1) / blocks.size();
      for (int64_t j = begin; j < end; j++) {
        local.project_kept(chunks[j]);
      }
    }
  });
  for (ContactBlock &block : blocks) {
    if (pass.diagnostics) {
      const int64_t available = 2048 - pass.diagnostics->size();
      pass.diagnostics->extend(block.samples.as_span().take_front(
          std::min(available, block.samples.size())));
      block.samples.clear();
    }
    for (const int i : block.counts.index_range()) {
      if (block.counts[i]) {
        pass.corrections[i] += block.corrections[i];
        pass.counts[i] += block.counts[i];
        block.corrections[i] = double3(0);
        block.counts[i] = 0;
      }
      if (!pass.next_supports.is_empty()) {
        pass.next_supports[i] = std::max(pass.next_supports[i], block.supports[i]);
      }
    }
  }
}

void solve_between_bodies(BetweenCache &cache,
                          const Span<BodyFaces> bodies,
                          const Span<double3> rest,
                          const Span<double3> previous,
                          const Span<double> inverse_masses,
                          const Span<int> pieces,
                          const Span<int> attached_to,
                          Array<int> &sticking_faces,
                          MutableSpan<double3> positions,
                          const double dt,
                          const ApplyCorrections apply,
                          Vector<Diagnostic> *diagnostics)
{
  auto &[trees, faces, wound, closed_faces, owners, weights, first_face] = cache;
  if (trees.is_empty()) {
    trees.reinitialize(bodies.size());
    first_face.append(0);
    for (const int b : bodies.index_range()) {
      const BodyFaces &body = bodies[b];
      faces.extend(body.faces);
      wound.extend(body.outward.is_empty() ? body.faces : body.outward);
      closed_faces.extend(body.outward);
      owners.append_n_times(b, body.faces.size());
      weights.extend(face_area_weights(body.faces, rest).as_span());
      first_face.append(int(faces.size()));
    }
  }
  double margin = 0.0;
  for (const BodyFaces &body : bodies) {
    margin = std::max(margin, body.distance);
  }
  /* Refit every swept leaf, including points displaced by earlier passes. */
  threading::parallel_for(bodies.index_range(), 1, [&](const IndexRange range) {
    for (const int b : range) {
      const Span<int3> surface = bodies[b].faces;
      if (surface.is_empty()) {
        continue;
      }
      if (!trees[b]) {
        trees[b] = surface_tree(surface, positions, previous, margin * 0.5);
        continue;
      }
      for (const int i : surface.index_range()) {
        float3 points[6];
        for (const int j : IndexRange(3)) {
          points[j] = float3(positions[surface[i][j]]);
          points[j + 3] = float3(previous[surface[i][j]]);
        }
        BLI_bvhtree_update_node(trees[b].get(), i, points[0], nullptr, 6);
      }
      BLI_bvhtree_update_tree(trees[b].get());
    }
  });
  /* A body whose collision faces are all attached to another doesn't collide with it, like a
   * sleeve bound to its arm. */
  const auto held_by = [&](const int body, const int other) {
    if (attached_to.is_empty()) {
      return false;
    }
    for (const int3 &face : bodies[body].faces) {
      for (const int i : IndexRange(3)) {
        if (attached_to[face[i]] != other) {
          return false;
        }
      }
    }
    return true;
  };
  Vector<BVHTreeOverlap> pairs;
  for (const int a : bodies.index_range()) {
    for (const int b : IndexRange(a + 1, bodies.size() - a - 1)) {
      if (!trees[a] || !trees[b] || !accepts(bodies[a].filter, bodies[b].filter) ||
          held_by(a, b) || held_by(b, a))
      {
        continue;
      }
      uint count = 0;
      BVHTreeOverlap *found = BLI_bvhtree_overlap_ex(
          trees[a].get(), trees[b].get(), &count, nullptr, nullptr, 0, BVH_OVERLAP_RETURN_PAIRS);
      for (const BVHTreeOverlap &pair : Span(found, count)) {
        pairs.append({pair.indexA + first_face[a], pair.indexB + first_face[b]});
      }
      MEM_SAFE_DELETE(found);
    }
  }
  if (pairs.is_empty()) {
    sticking_faces = {};
    return;
  }
  const int64_t count = pairs.size();
  Array<double3> corrections(positions.size(), double3(0));
  Array<int> counts(positions.size(), 0);
  /* The outward normals of the closed volumes' points. */
  const Array<double3> normals = closed_faces.is_empty() ?
                                     Array<double3>() :
                                     point_normals(closed_faces, positions, int(positions.size()));
  const ContactMesh body{previous, positions, inverse_masses, normals};
  /* Different bodies never share a piece, so these contacts keep the full gap. */
  ContactPass pass{body, rest, pieces, corrections, counts, 0.0, 0.0, 0.0, true};
  pass.diagnostics = diagnostics;
  pass.push_out = push_out_speed * dt;
  pass.attached_to = attached_to;
  pass.previous_supports = sticking_faces;
  Array<int> next(positions.size(), 0);
  Array<Vector<KeptContact>> chunks;
  find_and_project(pass, count, [&](ContactPass &local, const int64_t p) {
    const BVHTreeOverlap &pair = pairs[p];
    const BodyFaces &a = bodies[owners[pair.indexA]];
    const BodyFaces &b = bodies[owners[pair.indexB]];
    if (&a == &b) {
      return;
    }
    /* Each incident triangle samples its three corners. Use the source
     * triangle's area for a point and both incident areas for edge crossings. */
    local.face_a = pair.indexA + 1;
    local.face_b = pair.indexB + 1;
    local.area_a = weights[pair.indexA];
    local.area_b = weights[pair.indexB];
    local.distance = std::max(a.distance, b.distance);
    local.friction = mix_friction(a.friction, b.friction);
    local.static_friction = mix_friction(a.static_friction, b.static_friction);
    local.body_a = owners[pair.indexA];
    local.body_b = owners[pair.indexB];
    local.closed_a = !a.outward.is_empty();
    local.closed_b = !b.outward.is_empty();
    const int order = layer_order(a.filter, b.filter);
    local.layer_normal = double3(0);
    if (order && !local.closed_a && !local.closed_b) {
      const int3 face = faces[order < 0 ? pair.indexA : pair.indexB];
      const double3 n = math::normalize(math::cross(positions[face.y] - positions[face.x],
                                                    positions[face.z] - positions[face.x]));
      local.layer_normal = order < 0 ? -n : n;
    }
    if (local.closed_a || local.closed_b) {
      local.triangles(wound[pair.indexA], wound[pair.indexB], body);
    }
    else {
      local.triangles(faces[pair.indexA], faces[pair.indexB], body);
    }
  }, &chunks);
  /* Keep the narrow-phase buffers in place for all sweeps. Pinched
   * contacts have a separate, ordered reduction and are projected last. */
  int64_t contacts = 0;
  for (const auto &chunk : chunks) {
    contacts += chunk.size();
  }
  const int64_t limit = (32 * 1024 * 1024) /
                        (positions.size() * (sizeof(double3) + 2 * sizeof(int)));
  const int64_t partitions = std::min({int64_t(32), limit, chunks.size(), contacts / 1024});
  Array<ContactBlock> blocks(partitions < 2 ? 0 : partitions);
  /* The workers need only the contacts in their own chunks. Keep the
   * pinched map out of their pass copies. */
  auto pinched = std::move(pass.pinched);
  project_blocks(pass, chunks, blocks);
  pass.pinched = std::move(pinched);
  Vector<KeptContact> kept;
  pass.kept = &kept;
  pass.flush_pinched();
  apply(corrections, counts, 0.0);
  pass.kept = nullptr;
  for (int sweep = 1; sweep < between_sweeps; sweep++) {
    if (sweep == between_sweeps - 1) {
      pass.next_supports = next;
    }
    project_blocks(pass, chunks, blocks);
    pass.project_kept(kept);
    apply(corrections, counts, 0.0);
  }
  sticking_faces = std::move(next);
}

}  // namespace blender::xpbd::contact
