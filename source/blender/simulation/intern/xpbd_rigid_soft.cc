/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup sim
 *
 * Contact between the deformable and the rigid bodies of a world, both ways: the points of a
 * flesh, cloth or strand body against a rigid body's distance field, and the surface points of
 * a rigid body against a deformable body's collision faces. Each contact moves the deformable
 * points by their inverse masses and the rigid body by its generalized inverse mass, one
 * contact after another.
 */

#include <algorithm>
#include <cmath>

#include "BLI_math_vector.hh"
#include "BLI_set.hh"

#include "RBI_api.h"

#include "SIM_xpbd_world.hh"

namespace blender::xpbd {

using math::cross;
using math::dot;
using math::length;

/** Contacts start this close, in meters, so that a resting body keeps touching. */
constexpr double contact_margin = 0.002;

RigidContents::~RigidContents()
{
  for (rbConstraint *joint : this->joints) {
    RB_constraint_delete(joint);
  }
  for (RigidMember &member : this->members) {
    if (member.body) {
      RB_body_delete(member.body);
    }
    if (member.shape) {
      RB_shape_delete(member.shape);
    }
  }
}

rigid::RigidBody &RigidContents::body(const int member) const
{
  return RB_xpbd_body(this->members[member].body);
}

void reset_rigid(RigidContents &rigid)
{
  rigid.supports.clear();
  for (const int i : rigid.members.index_range()) {
    const RigidMember &member = rigid.members[i];
    rigid::RigidBody &body = rigid.body(i);
    body.state.position = member.rest_position;
    body.state.rotation = member.rest_rotation;
    body.state.previous_position = member.rest_position;
    body.state.previous_rotation = member.rest_rotation;
    body.state.velocity = double3(0);
    body.state.angular_velocity = double3(0);
    body.velocity_before = double3(0);
    body.angular_velocity_before = double3(0);
    body.force = double3(0);
    body.sleeping = false;
    body.still_time = 0.0;
  }
  for (rbConstraint *joint : rigid.joints) {
    RB_xpbd_joint(joint).broken = false;
  }
  for (JiggleLink &link : rigid.jiggle) {
    link.has_previous = false;
  }
}

/** The points of a deformable body that touch rigid bodies: those of its collision faces and
 * its strands. */
static Vector<int> contact_points_of(const Body &body)
{
  Set<int> points;
  for (const int3 &face : body.surface.object_faces) {
    points.add_multiple({face.x, face.y, face.z});
  }
  for (const int2 &edge : body.strand_edges) {
    points.add_multiple({edge.x, edge.y});
  }
  Vector<int> result(points.begin(), points.end());
  std::sort(result.begin(), result.end());
  return result;
}

static double3 closest_on_triangle(const double3 &p,
                                   const double3 &a,
                                   const double3 &b,
                                   const double3 &c,
                                   double3 &r_weights)
{
  const double3 ab = b - a, ac = c - a, ap = p - a;
  const double d1 = dot(ab, ap), d2 = dot(ac, ap);
  if (d1 <= 0.0 && d2 <= 0.0) {
    r_weights = double3(1.0, 0.0, 0.0);
    return a;
  }
  const double3 bp = p - b;
  const double d3 = dot(ab, bp), d4 = dot(ac, bp);
  if (d3 >= 0.0 && d4 <= d3) {
    r_weights = double3(0.0, 1.0, 0.0);
    return b;
  }
  const double vc = d1 * d4 - d3 * d2;
  if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) {
    const double t = d1 / (d1 - d3);
    r_weights = double3(1.0 - t, t, 0.0);
    return a + ab * t;
  }
  const double3 cp = p - c;
  const double d5 = dot(ab, cp), d6 = dot(ac, cp);
  if (d6 >= 0.0 && d5 <= d6) {
    r_weights = double3(0.0, 0.0, 1.0);
    return c;
  }
  const double vb = d5 * d2 - d1 * d6;
  if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) {
    const double t = d2 / (d2 - d6);
    r_weights = double3(1.0 - t, 0.0, t);
    return a + ac * t;
  }
  const double va = d3 * d6 - d5 * d4;
  if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0) {
    const double t = (d4 - d3) / ((d4 - d3) + (d5 - d6));
    r_weights = double3(0.0, 1.0 - t, t);
    return b + (c - b) * t;
  }
  const double denominator = 1.0 / (va + vb + vc);
  const double v = vb * denominator, w = vc * denominator;
  r_weights = double3(1.0 - v - w, v, w);
  return a + ab * v + ac * w;
}

struct NearestFace {
  Span<int3> faces;
  Span<double3> positions;
  double3 point;
  double distance_squared;
  int face = -1;
};

static void nearest_face_callback(void *userdata,
                                  const int index,
                                  const float /*co*/[3],
                                  BVHTreeNearest *nearest)
{
  NearestFace &data = *static_cast<NearestFace *>(userdata);
  const int3 &face = data.faces[index];
  double3 weights;
  const double3 closest = closest_on_triangle(
      data.point, data.positions[face.x], data.positions[face.y], data.positions[face.z], weights);
  const double distance_squared = math::length_squared(data.point - closest);
  if (distance_squared < data.distance_squared) {
    data.distance_squared = distance_squared;
    data.face = index;
    nearest->index = index;
    nearest->dist_sq = float(distance_squared);
    nearest->co[0] = float(closest.x);
    nearest->co[1] = float(closest.y);
    nearest->co[2] = float(closest.z);
  }
}

static double3 face_normal(const Span<double3> positions, const int3 &face)
{
  const double3 normal = cross(positions[face.y] - positions[face.x],
                               positions[face.z] - positions[face.x]);
  const double l = length(normal);
  return l > 0.0 ? normal / l : double3(0.0, 0.0, 1.0);
}

/* Trace the point's relative segment in the rigid body's current frame. The
 * distance is a conservative step for convex shapes. Keep the first supporting
 * plane when the endpoint has already passed through to the opposite side. */
static bool swept_convex(const rigid::RigidBody &body,
                         const double3 &before,
                         const double3 &now,
                         double gap,
                         SoftRigidContact &contact)
{
  const rigid::Body &state = body.state;
  const double3 start = state.to_world(
      rotate(conjugate(state.previous_rotation), before - state.previous_position));
  const double3 travel = now - start;
  const double speed = length(travel);
  if (speed <= contact_margin || gap > speed) {
    return false;
  }
  double t = 0.0;
  for (int i = 0; i < 32; i++) {
    t += gap / speed;
    if (t > 1.0) {
      return false;
    }
    const double3 p = start + travel * t;
    double side = 0.0;
    double3 normal;
    gap = rigid::surface_distance(body, p, side, normal) - contact.distance;
    if (gap < 1e-8) {
      if (side != 0.0 || dot(normal, travel) >= 0.0) {
        return false;
      }
      contact.entry_normal = rotate(conjugate(state.rotation), normal);
      contact.entry_offset = dot(p - state.position, normal) - gap - contact.distance;
      return true;
    }
  }
  return false;
}

static double point_distance(const rigid::RigidBody &body,
                             const double3 &p,
                             const SoftRigidContact &contact,
                             double3 &normal)
{
  if (!math::is_zero(contact.entry_normal)) {
    normal = rotate(body.state.rotation, contact.entry_normal);
    return dot(p - body.state.position, normal) - contact.entry_offset;
  }
  double side = contact.side;
  return rigid::surface_distance(body, p, side, normal);
}

Vector<SoftRigidContact> find_soft_rigid_contacts(World &world,
                                                  const FrameInputs &inputs,
                                                  const double dt)
{
  Vector<SoftRigidContact> contacts;
  int64_t cursor = 0;
  RigidContents &rigid = *world.rigid;
  const Particles &sim = world.particles;
  Vector<int2> excluded = rigid.no_contact;
  for (const RigidAttachment &link : rigid.attachments) {
    if (link.binding.capacity > 0 && link.binding.damage < 1.0) {
      for (const int b : world.bodies.index_range()) {
        if (world.bodies[b].points.contains(link.points.x)) {
          excluded.append_non_duplicates(int2(link.member, b));
          break;
        }
      }
    }
  }
  if (rigid.contact_points.size() != world.bodies.size()) {
    rigid.contact_points.clear();
    for (const Body &body : world.bodies) {
      rigid.contact_points.append(contact_points_of(body));
    }
  }
  for (const int b : world.bodies.index_range()) {
    const Body &body = world.bodies[b];
    if (rigid.contact_points[b].is_empty()) {
      continue;
    }
    const contact::Settings &settings = inputs.bodies[b].collision;
    const double distance = settings.distance;
    contact::Tree tree;
    for (const int m : rigid.members.index_range()) {
      if (!rigid.members[m].use_collision || excluded.contains(int2(m, b))) {
        continue;
      }
      rigid::RigidBody &body_r = rigid.body(m);
      if (!body_r.geometry ||
          (rigid.members[m].object &&
           !contact::accepts(settings.filter, {rigid.members[m].object, body_r.collision_groups})))
      {
        continue;
      }
      const double friction = body_r.friction;
      const double3 center = body_r.state.position;
      const double rigid_speed = length(body_r.state.velocity) +
                                 length(body_r.state.angular_velocity) * rigid::reach(body_r);
      const double reach = rigid::reach(body_r) + distance + contact_margin + rigid_speed * dt;
      /* The deformable body's points against the rigid body. */
      for (const int point : rigid.contact_points[b]) {
        const double3 &position = sim.positions[point];
        const double speculative = contact_margin + (rigid_speed + length(sim.velocities[point])) *
                                                        dt;
        if (length(position - center) > reach + speculative) {
          continue;
        }
        double side = 0.0;
        double3 normal;
        /* Keep the point on the side of a mesh or flat shape that it came from. */
        const double start = rigid::previous_surface_distance(
                                 body_r, sim.previous[point], side, normal) - distance;
        const double end = rigid::surface_distance(body_r, position, side, normal) - distance;
        SoftRigidContact contact{m};
        contact.point = point;
        contact.body = b;
        contact.distance = distance;
        contact.friction = friction;
        contact.side = side;
        const bool swept = start > 0.0 && side == 0.0 &&
                           body_r.shape->type != rigid::ShapeType::Compound &&
                           swept_convex(body_r, sim.previous[point], position, start, contact);
        if (swept || end <= speculative) {
          contacts.append(contact);
        }
      }
      /* The rigid body's surface points against the deformable body's faces. */
      const Span<int3> faces = body.surface.object_faces;
      if (faces.is_empty()) {
        continue;
      }
      const Span<double3> samples = rigid::surface_points(body_r);
      const Span<double> radii = rigid::surface_point_radii(body_r);
      double max_radius = 0.0;
      for (const double r : radii) {
        max_radius = std::max(max_radius, r);
      }
      if (!tree) {
        tree = contact::surface_tree(
            faces, sim.positions, sim.previous, distance + max_radius + contact_margin);
      }
      for (const int s : samples.index_range()) {
        const double3 point = body_r.state.to_world(samples[s]);
        const double limit = distance + radii[s] + contact_margin + rigid_speed * dt;
        NearestFace data{faces, sim.positions, point, limit * limit};
        BVHTreeNearest nearest;
        nearest.index = -1;
        nearest.dist_sq = float(limit * limit);
        /* Stable ties at seams. Seed the search with the previous supporting
         * face and let any materially closer face replace it. A moving or
         * separating sample outside the contact band starts a new search. */
        const std::array<int, 3> key = {b, m, s};
        while (cursor < rigid.supports.size() && rigid.supports[cursor].key < key) {
          cursor++;
        }
        int retained = -1;
        if (cursor < rigid.supports.size() && rigid.supports[cursor].key == key) {
          const RigidContents::Support &support = rigid.supports[cursor];
          const int3 f = faces[support.face];
          const double3 n = face_normal(sim.positions, f) * support.side;
          double3 w;
          const double3 closest = closest_on_triangle(
              point, sim.positions[f.x], sim.positions[f.y], sim.positions[f.z], w);
          const double gap = length(point - closest);
          const double band = distance + radii[s] + contact_margin;
          if (gap <= band && dot(point - closest, n) >= -contact_margin) {
            retained = support.face;
            data.face = retained;
            const double tolerance = std::min(0.05 * contact_margin, 0.01 * gap);
            data.distance_squared = (gap - tolerance) * (gap - tolerance);
            nearest.index = retained;
            nearest.dist_sq = float(data.distance_squared);
            for (const int axis : IndexRange(3)) {
              nearest.co[axis] = float(closest[axis]);
            }
          }
        }
        BLI_bvhtree_find_nearest(tree.get(), float3(point), &nearest, nearest_face_callback, &data);
        if (data.face < 0) {
          continue;
        }
        const int3 &face = faces[data.face];
        /* The side of the face that the point came from. */
        const double3 before = body_r.state.previous_position +
                               rotate(body_r.state.previous_rotation, samples[s]);
        double3 weights;
        const double3 closest_before = closest_on_triangle(before,
                                                           sim.previous[face.x],
                                                           sim.previous[face.y],
                                                           sim.previous[face.z],
                                                           weights);
        const double3 normal_before = face_normal(sim.previous, face);
        const double side = dot(before - closest_before, normal_before) >= 0.0 ? 1.0 : -1.0;
        SoftRigidContact contact{m};
        contact.face = data.face;
        contact.body = b;
        contact.sample = s;
        contact.distance = distance;
        contact.friction = friction;
        contact.side = data.face == retained ? rigid.supports[cursor].side : side;
        contacts.append(contact);
      }
    }
  }
  return contacts;
}

/** Positional Coulomb friction: hold two points together along the contact plane, up to the
 * friction cone of the contact's normal multiplier. */
template<typename MoveSoft>
static void hold(SoftRigidContact &c,
                 rigid::RigidBody &body,
                 const double3 &normal,
                 const double3 &soft_motion,
                 const double3 &rigid_local,
                 const double soft_weight,
                 const MoveSoft &move_soft)
{
  if (c.friction <= 0.0) {
    return;
  }
  const rigid::Body &state = body.state;
  const double3 rigid_now = state.to_world(rigid_local);
  const double3 rigid_before = state.previous_position +
                               rotate(state.previous_rotation, rigid_local);
  const double3 motion = soft_motion - (rigid_now - rigid_before);
  const double3 slip = motion - normal * dot(motion, normal);
  const double slip_length = length(slip);
  if (slip_length < 1e-12) {
    return;
  }
  const double3 tangent = slip / slip_length;
  const double3 arm = rigid_now - state.position;
  const double weight = soft_weight + state.positional_weight(arm, tangent);
  if (!(weight > 0.0)) {
    return;
  }
  const double step = std::min(slip_length / weight,
                               c.friction * c.lambda_normal - c.lambda_tangent);
  if (step <= 0.0) {
    return;
  }
  move_soft(-tangent * step);
  rigid::apply_position_impulse(body, tangent * step, arm);
  c.lambda_tangent += step;
}

void solve_soft_rigid_contacts(World &world, MutableSpan<SoftRigidContact> contacts)
{
  RigidContents &rigid = *world.rigid;
  Particles &sim = world.particles;
  for (SoftRigidContact &c : contacts) {
    rigid::RigidBody &body = rigid.body(c.member);
    const rigid::Body &state = body.state;
    if (c.point >= 0) {
      const int point = c.point;
      double3 normal;
      const double distance = point_distance(body, sim.positions[point], c, normal);
      const double penetration = c.distance - distance;
      if (penetration <= 0.0) {
        continue;
      }
      const double3 surface = sim.positions[point] - normal * distance;
      const double3 arm = surface - state.position;
      const double soft_weight = sim.inverse_masses[point];
      const double weight = soft_weight + state.positional_weight(arm, normal);
      if (!(weight > 0.0)) {
        continue;
      }
      const double3 rigid_local = rotate(conjugate(state.rotation), surface - state.position);
      const double step = penetration / weight;
      sim.positions[point] += normal * (soft_weight * step);
      rigid::apply_position_impulse(body, -normal * step, arm);
      c.lambda_normal += step;
      hold(c,
           body,
           normal,
           sim.positions[point] - sim.previous[point],
           rigid_local,
           soft_weight,
           [&](const double3 &impulse) { sim.positions[point] += impulse * soft_weight; });
      continue;
    }
    const int3 &face = world.bodies[c.body].surface.object_faces[c.face];
    const double3 point = state.to_world(rigid::surface_points(body)[c.sample]);
    const double radius = rigid::surface_point_radii(body)[c.sample];
    double3 weights;
    const double3 closest = closest_on_triangle(
        point, sim.positions[face.x], sim.positions[face.y], sim.positions[face.z], weights);
    const double3 normal = face_normal(sim.positions, face) * c.side;
    /* A speculative sample can slide past the edge or the triangle can turn away
     * during the solve. Its infinite supporting plane must not push a distant sample. */
    const double height = dot(point - closest, normal);
    const double reach = radius + c.distance + contact_margin;
    if (math::length_squared(point - closest - height * normal) > reach * reach) {
      continue;
    }
    const double distance = height - radius;
    const double penetration = c.distance - distance;
    if (penetration <= 0.0) {
      continue;
    }
    const std::array<int, 3> corners = {face.x, face.y, face.z};
    double soft_weight = 0.0;
    for (const int i : IndexRange(3)) {
      soft_weight += weights[i] * weights[i] * sim.inverse_masses[corners[i]];
    }
    const double3 touching = point - normal * radius;
    const double3 arm = touching - state.position;
    const double weight = soft_weight + state.positional_weight(arm, normal);
    if (!(weight > 0.0)) {
      continue;
    }
    const double3 rigid_local = rotate(conjugate(state.rotation), touching - state.position);
    double3 before(0), after(0);
    for (const int i : IndexRange(3)) {
      before += sim.previous[corners[i]] * weights[i];
    }
    const double step = penetration / weight;
    const auto move_face = [&](const double3 &impulse) {
      for (const int i : IndexRange(3)) {
        sim.positions[corners[i]] += impulse * (weights[i] * sim.inverse_masses[corners[i]]);
      }
    };
    move_face(-normal * step);
    rigid::apply_position_impulse(body, normal * step, arm);
    c.lambda_normal += step;
    for (const int i : IndexRange(3)) {
      after += sim.positions[corners[i]] * weights[i];
    }
    hold(c, body, normal, after - before, rigid_local, soft_weight, move_face);
  }
}

void solve_soft_rigid_velocities(World &world, const Span<SoftRigidContact> contacts)
{
  RigidContents &rigid = *world.rigid;
  Particles &sim = world.particles;
  rigid.supports.clear();
  for (const SoftRigidContact &c : contacts) {
    if (c.lambda_normal <= 0.0) {
      continue;
    }
    rigid::RigidBody &body = rigid.body(c.member);
    const rigid::Body &state = body.state;
    if (c.point >= 0) {
      const int point = c.point;
      double3 normal;
      const double distance = point_distance(body, sim.positions[point], c, normal);
      const double3 arm = sim.positions[point] - normal * distance - state.position;
      const double soft_weight = sim.inverse_masses[point];
      const double weight = soft_weight + state.positional_weight(arm, normal);
      const double separating = dot(sim.velocities[point] - rigid::velocity_at(body, arm), normal);
      if (separating <= 0.0 || !(weight > 0.0)) {
        continue;
      }
      const double impulse = separating / weight;
      sim.velocities[point] -= normal * (impulse * soft_weight);
      rigid::apply_velocity_impulse(body, normal * impulse, arm);
      continue;
    }
    rigid.supports.append({{c.body, c.member, c.sample}, c.face, c.side});
    const int3 &face = world.bodies[c.body].surface.object_faces[c.face];
    const double3 point = state.to_world(rigid::surface_points(body)[c.sample]);
    double3 weights;
    closest_on_triangle(
        point, sim.positions[face.x], sim.positions[face.y], sim.positions[face.z], weights);
    const double3 normal = face_normal(sim.positions, face) * c.side;
    const std::array<int, 3> corners = {face.x, face.y, face.z};
    double soft_weight = 0.0;
    double3 face_velocity(0);
    for (const int i : IndexRange(3)) {
      soft_weight += weights[i] * weights[i] * sim.inverse_masses[corners[i]];
      face_velocity += sim.velocities[corners[i]] * weights[i];
    }
    const double3 arm = point - state.position;
    const double weight = soft_weight + state.positional_weight(arm, normal);
    const double separating = dot(rigid::velocity_at(body, arm) - face_velocity, normal);
    if (separating <= 0.0 || !(weight > 0.0)) {
      continue;
    }
    const double impulse = separating / weight;
    rigid::apply_velocity_impulse(body, -normal * impulse, arm);
    for (const int i : IndexRange(3)) {
      sim.velocities[corners[i]] += normal * (impulse * weights[i] * sim.inverse_masses[corners[i]]);
    }
  }
}

void solve_rigid_attachments(World &world, const double inverse_dt_squared)
{
  RigidContents &rigid = *world.rigid;
  Particles &sim = world.particles;
  for (auto &attachment : rigid.body_attachments) {
    rigid::Body &a = rigid.body(attachment.a).state;
    rigid::Body &b = rigid.body(attachment.b).state;
    const double3 arm_a = rigid::rotate(a.rotation, attachment.local_a);
    const double3 arm_b = rigid::rotate(b.rotation, attachment.local_b);
    const double3 delta = (b.position + arm_b) - (a.position + arm_a);
    const double3 direction = math::normalize(delta);
    const double weight = a.positional_weight(arm_a, direction) +
                          b.positional_weight(arm_b, direction);
    if (weight > 0.0 && attachment.strength > 0.0 && attachment.binding.damage < 1.0) {
      const double alpha = attachment.binding.compliance(
          attachment.strength, weight, inverse_dt_squared);
      rigid::correct_position(a, arm_a, &b, arm_b, delta, alpha, attachment.lambda);
    }
  }
  for (RigidAttachment &attachment : rigid.attachments) {
    if (attachment.strength <= 0.0 || attachment.binding.damage >= 1.0) {
      continue;
    }
    rigid::RigidBody &body = rigid.body(attachment.member);
    const double3 anchor = body.state.to_world(attachment.local);
    const int3 &points = attachment.points;
    const double3 &w = attachment.weights;
    const double3 offset = sim.positions[points.x] * w.x + sim.positions[points.y] * w.y +
                           sim.positions[points.z] * w.z - anchor;
    const double distance = length(offset);
    if (distance < 1e-12) {
      continue;
    }
    const double3 direction = offset / distance;
    const double3 arm = anchor - body.state.position;
    const double soft_weight = w.x * w.x * sim.inverse_masses[points.x] +
                               w.y * w.y * sim.inverse_masses[points.y] +
                               w.z * w.z * sim.inverse_masses[points.z];
    const double weight = soft_weight + body.state.positional_weight(arm, direction);
    if (!(weight > 0.0)) {
      continue;
    }
    const double alpha = attachment.binding.compliance(
        attachment.strength, weight, inverse_dt_squared);
    const double step = (distance - alpha * attachment.lambda) / (weight + alpha);
    attachment.lambda += step;
    for (const int i : IndexRange(3)) {
      sim.positions[points[i]] -= direction * (sim.inverse_masses[points[i]] * w[i] * step);
    }
    rigid::apply_position_impulse(body, direction * step, arm);
  }
}

rigid::Rotation jiggle_body_to_bone()
{
  /* A quarter turn about X takes the bone's Y axis to the body's Z axis. */
  return rigid::Rotation{std::sqrt(0.5), -std::sqrt(0.5), 0.0, 0.0};
}

RigidMember make_capsule_member(const double radius,
                                const double length,
                                const double mass,
                                const double3 &position,
                                const rigid::Rotation &rotation)
{
  RigidMember member;
  member.shape = RB_shape_new_capsule(float(radius), float(length));
  const float loc[3] = {float(position.x), float(position.y), float(position.z)};
  const float rot[4] = {
      float(rotation.w), float(rotation.x), float(rotation.y), float(rotation.z)};
  member.body = RB_body_new(member.shape, loc, rot);
  RB_body_set_mass(member.body, float(mass));
  rigid::RigidBody &body = RB_xpbd_body(member.body);
  /* Keep the pose in double precision. */
  body.state.position = position;
  body.state.rotation = rotation;
  body.state.previous_position = position;
  body.state.previous_rotation = rotation;
  member.rest_position = position;
  member.rest_rotation = rotation;
  return member;
}

/** The world pose of a jiggle bone's body that follows its anchor exactly. */
static void place_exactly(rigid::RigidBody &body,
                          const rigid::JointFrame &anchor,
                          const double length)
{
  const rigid::Rotation bone = anchor.world_rotation();
  body.state.rotation = bone * jiggle_body_to_bone();
  body.state.position = anchor.world_point() + rigid::rotate(bone, double3(0.0, 0.5 * length, 0.0));
}

void solve_jiggle_links(World &world, const double inverse_dt_squared)
{
  RigidContents &rigid = *world.rigid;
  const rigid::Rotation to_bone = rigid::conjugate(jiggle_body_to_bone());
  /* The bone's head, in its body's frame at the center, and the bone's frame there. */
  const auto own_of = [&](const JiggleLink &link) {
    return rigid::JointFrame{
        &rigid.body(link.member).state, double3(0.0, 0.0, -0.5 * link.length), to_bone};
  };
  const auto anchor_of = [&](const JiggleLink &link) {
    if (link.parent < 0) {
      return rigid::JointFrame{nullptr, link.head, link.rotation};
    }
    /* The animated pose relative to the parent's animated body. */
    const JiggleLink &parent = rigid.jiggle[link.parent];
    const rigid::Rotation parent_body = parent.rotation * jiggle_body_to_bone();
    const double3 parent_center = parent.head +
                                  rigid::rotate(parent.rotation,
                                                double3(0.0, 0.5 * parent.length, 0.0));
    rigid::JointFrame anchor{&rigid.body(parent.member).state,
                             rigid::rotate(rigid::conjugate(parent_body), link.head - parent_center),
                             rigid::conjugate(parent_body) * link.rotation};
    if (parent.stiffness >= 1.0) {
      /* A parent that follows its animation exactly holds its children like the world does. */
      anchor = {nullptr, anchor.world_point(), anchor.world_rotation()};
    }
    return anchor;
  };
  for (JiggleLink &link : rigid.jiggle) {
    if (link.stiffness >= 1.0) {
      place_exactly(rigid.body(link.member), anchor_of(link), link.length);
    }
  }
  const int count = rigid.jiggle.size();
  /* The heads stay on their parents and the bones follow their animation, all at once. */
  Vector<rigid::BallJoint> joints;
  Vector<rigid::FollowSpring> springs;
  for (const int i : IndexRange(count)) {
    JiggleLink &link = rigid.jiggle[i];
    if (link.stiffness < 1.0) {
      joints.append({own_of(link), anchor_of(link)});
      springs.append({own_of(link),
                      anchor_of(link),
                      link.stiffness,
                      rigid::swing_weight(
                          rigid.body(link.member).state, link.length, link.use_frequency),
                      &link.turned});
    }
  }
  rigid::solve_joints(joints, springs, inverse_dt_squared, rigid.world.device);
  for (const int i : IndexRange(count)) {
    JiggleLink &link = rigid.jiggle[i];
    if (link.stiffness >= 1.0) {
      continue;
    }
    rigid::RigidBody &body = rigid.body(link.member);
    const rigid::JointFrame own = own_of(link);
    const rigid::JointFrame anchor = anchor_of(link);
    if (link.hinge) {
      rigid::solve_hinge(body.state,
                         own,
                         anchor,
                         -link.max_angle,
                         link.max_angle,
                         link.lambdas[0],
                         link.lambdas[1]);
    }
    else {
      rigid::solve_swing_limit(body.state, own, anchor, link.max_angle, link.lambdas[0]);
      rigid::solve_twist_limit(body.state, own, anchor, link.max_twist, link.lambdas[1]);
    }
  }
}

void damp_jiggle_links(World &world, const double dt)
{
  if (!world.rigid) {
    return;
  }
  RigidContents &rigid = *world.rigid;
  for (const JiggleLink &link : rigid.jiggle) {
    if (link.stiffness >= 1.0 || !(link.damping > 0.0)) {
      continue;
    }
    /* The animated motion of the bone's center. */
    const double3 offset(0.0, 0.5 * link.length, 0.0);
    const double3 start = link.previous_head + rigid::rotate(link.previous_rotation, offset);
    const double3 end = link.head + rigid::rotate(link.rotation, offset);
    rigid::damp_swing(rigid.body(link.member).state,
                      (end - start) / dt,
                      rigid::rotation_vector(link.previous_rotation, link.rotation) / dt,
                      std::exp(-link.damping * dt));
  }
}

}  // namespace blender::xpbd
