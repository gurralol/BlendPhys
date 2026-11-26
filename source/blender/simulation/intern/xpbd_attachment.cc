/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup sim
 *
 * Attachments: points held to the surface of a body, found once at rest.
 */

#include <algorithm>

#include "BLI_kdopbvh.hh"
#include "BLI_math_vector.hh"

#include "SIM_xpbd_world.hh"

namespace blender::xpbd {

void AttachmentSet::update_coloring()
{
  Array<int> points(this->attachments.size() * 4);
  for (const int i : this->attachments.index_range()) {
    const Attachment &attachment = this->attachments[i];
    points[i * 4] = attachment.point;
    for (const int j : IndexRange(3)) {
      points[i * 4 + 1 + j] = attachment.triangle[j];
    }
  }
  this->coloring = color_constraints(points, 4);
}

void AttachmentSet::begin_substep()
{
  for (Attachment &attachment : this->attachments) {
    attachment.lambda = double3(0);
  }
}

static void solve_attachment(Particles &sim, Attachment &attachment, const double inv_dt2)
{
  if (attachment.strength <= 0.0) {
    return;
  }
  const auto [a, b, c] = attachment.triangle;
  const double3 &w = attachment.weights;
  const double3 target = sim.positions[a] * w.x + sim.positions[b] * w.y +
                         sim.positions[c] * w.z;
  const double3 delta = sim.positions[attachment.point] - target;
  const double point_weight = sim.inverse_masses[attachment.point];
  const double weight = point_weight + w.x * w.x * sim.inverse_masses[a] +
                        w.y * w.y * sim.inverse_masses[b] + w.z * w.z * sim.inverse_masses[c];
  if (weight == 0.0) {
    return;
  }
  /* The same normalized compliance as pins: at 60 Hz, strength is the correction fraction of
   * an isolated attachment, independent of iterations and the substep duration. */
  const double alpha = weight * (1.0 - attachment.strength) / attachment.strength *
                       (inv_dt2 / (60.0 * 60.0));
  double3 correction;
  if (attachment.rest_length <= 0.0) {
    /* Hold the point on the surface: a vector constraint, smooth at zero distance. */
    correction = -(delta + alpha * attachment.lambda) / (weight + alpha);
    attachment.lambda += correction;
  }
  else {
    const double length = math::length(delta);
    if (length == 0.0) {
      return;
    }
    const double3 normal = delta / length;
    const double step = -(length - attachment.rest_length + alpha * attachment.lambda.x) /
                        (weight + alpha);
    attachment.lambda.x += step;
    correction = normal * step;
  }
  sim.positions[attachment.point] += correction * point_weight;
  sim.positions[a] -= correction * (w.x * sim.inverse_masses[a]);
  sim.positions[b] -= correction * (w.y * sim.inverse_masses[b]);
  sim.positions[c] -= correction * (w.z * sim.inverse_masses[c]);
}

void AttachmentSet::solve(Particles &particles, const double inverse_dt_squared)
{
  this->coloring.for_each([&](const int i) {
    solve_attachment(particles, this->attachments[i], inverse_dt_squared);
  });
}

/** Barycentric weights of the point of triangle abc nearest to \a p. */
static double3 closest_weights(const double3 &p,
                               const double3 &a,
                               const double3 &b,
                               const double3 &c)
{
  /* Ericson, Real-Time Collision Detection, 5.1.5. */
  const double3 ab = b - a, ac = c - a, ap = p - a;
  const double d1 = math::dot(ab, ap), d2 = math::dot(ac, ap);
  if (d1 <= 0.0 && d2 <= 0.0) {
    return {1, 0, 0};
  }
  const double3 bp = p - b;
  const double d3 = math::dot(ab, bp), d4 = math::dot(ac, bp);
  if (d3 >= 0.0 && d4 <= d3) {
    return {0, 1, 0};
  }
  const double vc = d1 * d4 - d3 * d2;
  if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) {
    const double v = d1 / (d1 - d3);
    return {1 - v, v, 0};
  }
  const double3 cp = p - c;
  const double d5 = math::dot(ab, cp), d6 = math::dot(ac, cp);
  if (d6 >= 0.0 && d5 <= d6) {
    return {0, 0, 1};
  }
  const double vb = d5 * d2 - d1 * d6;
  if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) {
    const double w = d2 / (d2 - d6);
    return {1 - w, 0, w};
  }
  const double va = d3 * d6 - d5 * d4;
  if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0) {
    const double w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
    return {0, 1 - w, w};
  }
  const double denominator = 1.0 / (va + vb + vc);
  const double v = vb * denominator, w = vc * denominator;
  return {1 - v - w, v, w};
}

struct NearestSearch {
  Span<double3> rest;
  Span<int3> faces;
  Span<int> pieces;
  int point;
  /** Only triangles of other pieces, when attaching a body to itself. */
  bool other_pieces;
};

static void nearest_face(void *userdata, const int index, const float co[3], BVHTreeNearest *nearest)
{
  const NearestSearch &search = *static_cast<const NearestSearch *>(userdata);
  const int3 &face = search.faces[index];
  if (ELEM(search.point, face.x, face.y, face.z) ||
      (search.other_pieces && search.pieces[face.x] == search.pieces[search.point]))
  {
    return;
  }
  const double3 p(float3(co[0], co[1], co[2]));
  const double3 w = closest_weights(
      p, search.rest[face.x], search.rest[face.y], search.rest[face.z]);
  const double3 closest = search.rest[face.x] * w.x + search.rest[face.y] * w.y +
                          search.rest[face.z] * w.z;
  const float distance_sq = float(math::length_squared(p - closest));
  if (distance_sq < nearest->dist_sq) {
    nearest->index = index;
    nearest->dist_sq = distance_sq;
  }
}

int add_attachments(World &world,
                    Body &body,
                    const Span<int> points,
                    const Body &target,
                    const double max_distance,
                    const double strength)
{
  const Particles &sim = world.particles;
  Vector<int3> faces;
  faces.extend(target.boundary_faces);
  faces.extend(target.shell_faces);
  if (faces.is_empty() || points.is_empty()) {
    return 0;
  }
  contact::Tree tree(BLI_bvhtree_new(faces.size(), 0.0f, 4, 6));
  for (const int i : faces.index_range()) {
    float3 corners[3] = {float3(sim.rest[faces[i].x]),
                         float3(sim.rest[faces[i].y]),
                         float3(sim.rest[faces[i].z])};
    BLI_bvhtree_insert(tree.get(), i, corners[0], 3);
  }
  BLI_bvhtree_balance(tree.get());

  AttachmentSet *set = body.attachments;
  if (!set) {
    auto created = std::make_unique<AttachmentSet>();
    set = created.get();
    body.attachments = set;
    /* Solved after the material, like pins. */
    body.constraints.append(std::move(created));
  }

  NearestSearch search{sim.rest, faces, sim.pieces, 0, &target == &body};
  int attached = 0;
  for (const int point : points) {
    search.point = point;
    const float3 co(sim.rest[point]);
    BVHTreeNearest nearest;
    nearest.index = -1;
    nearest.dist_sq = float(max_distance * max_distance);
    BLI_bvhtree_find_nearest(tree.get(), co, &nearest, nearest_face, &search);
    if (nearest.index == -1) {
      continue;
    }
    const int3 &face = faces[nearest.index];
    const double3 w = closest_weights(
        sim.rest[point], sim.rest[face.x], sim.rest[face.y], sim.rest[face.z]);
    const double3 closest = sim.rest[face.x] * w.x + sim.rest[face.y] * w.y +
                            sim.rest[face.z] * w.z;
    /* Points that touch the surface at rest are held onto it. */
    double rest_length = math::length(sim.rest[point] - closest);
    if (rest_length < 1e-6) {
      rest_length = 0.0;
    }
    set->attachments.append({point, {face.x, face.y, face.z}, w, rest_length, strength});
    attached++;
  }
  set->update_coloring();
  return attached;
}

}  // namespace blender::xpbd
