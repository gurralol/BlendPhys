/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup sim
 */

#include <algorithm>
#include <cmath>
#include <limits>

#include "BLI_map.hh"
#include "BLI_math_base_c.hh"
#include "BLI_multi_value_map.hh"
#include "BLI_vector.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_vector.hh"

#include "SIM_xpbd_rigid.hh"

namespace blender::xpbd::rigid {

Rotation operator*(const Rotation &a, const Rotation &b)
{
  return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
          a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
          a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
          a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}

Rotation conjugate(const Rotation &q)
{
  return {q.w, -q.x, -q.y, -q.z};
}

Rotation normalize(const Rotation &q)
{
  const double length = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
  if (!(length > 0.0)) {
    return {};
  }
  return {q.w / length, q.x / length, q.y / length, q.z / length};
}

double3 rotate(const Rotation &q, const double3 &v)
{
  const double3 axis(q.x, q.y, q.z);
  const double3 t = 2.0 * math::cross(axis, v);
  return v + q.w * t + math::cross(axis, t);
}

Rotation from_matrix(const double3x3 &m)
{
  /* Element (row, column). Blender matrices store columns. */
  const auto r = [&](const int row, const int column) { return m[column][row]; };
  const double trace = r(0, 0) + r(1, 1) + r(2, 2);
  Rotation q;
  if (trace > 0.0) {
    const double s = std::sqrt(trace + 1.0) * 2.0;
    q = {0.25 * s, (r(2, 1) - r(1, 2)) / s, (r(0, 2) - r(2, 0)) / s, (r(1, 0) - r(0, 1)) / s};
  }
  else if (r(0, 0) > r(1, 1) && r(0, 0) > r(2, 2)) {
    const double s = std::sqrt(1.0 + r(0, 0) - r(1, 1) - r(2, 2)) * 2.0;
    q = {(r(2, 1) - r(1, 2)) / s, 0.25 * s, (r(0, 1) + r(1, 0)) / s, (r(0, 2) + r(2, 0)) / s};
  }
  else if (r(1, 1) > r(2, 2)) {
    const double s = std::sqrt(1.0 + r(1, 1) - r(0, 0) - r(2, 2)) * 2.0;
    q = {(r(0, 2) - r(2, 0)) / s, (r(0, 1) + r(1, 0)) / s, 0.25 * s, (r(1, 2) + r(2, 1)) / s};
  }
  else {
    const double s = std::sqrt(1.0 + r(2, 2) - r(0, 0) - r(1, 1)) * 2.0;
    q = {(r(1, 0) - r(0, 1)) / s, (r(0, 2) + r(2, 0)) / s, (r(1, 2) + r(2, 1)) / s, 0.25 * s};
  }
  return normalize(q);
}

double3x3 to_matrix(const Rotation &q)
{
  double3x3 result;
  result[0] = rotate(q, double3(1, 0, 0));
  result[1] = rotate(q, double3(0, 1, 0));
  result[2] = rotate(q, double3(0, 0, 1));
  return result;
}

double3 rotation_vector(const Rotation &from, const Rotation &to)
{
  Rotation d = to * conjugate(from);
  if (d.w < 0.0) {
    d = {-d.w, -d.x, -d.y, -d.z};
  }
  const double3 axis(d.x, d.y, d.z);
  const double sine = math::length(axis);
  if (sine < 1e-12) {
    return 2.0 * axis;
  }
  return axis * (2.0 * std::atan2(sine, d.w) / sine);
}

Rotation turn(const Rotation &q, const double3 &v)
{
  const Rotation d = Rotation{0.0, v.x, v.y, v.z} * q;
  return normalize({q.w + 0.5 * d.w, q.x + 0.5 * d.x, q.y + 0.5 * d.y, q.z + 0.5 * d.z});
}

Rotation turn_exactly(const Rotation &q, const double3 &v)
{
  const double angle = math::length(v);
  if (angle < 1e-9) {
    return turn(q, v);
  }
  const double3 axis = v * (std::sin(0.5 * angle) / angle);
  return normalize(Rotation{std::cos(0.5 * angle), axis.x, axis.y, axis.z} * q);
}

Rotation slerp(const Rotation &a, const Rotation &b_in, const double factor)
{
  Rotation b = b_in;
  double cosine = a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z;
  if (cosine < 0.0) {
    b = {-b.w, -b.x, -b.y, -b.z};
    cosine = -cosine;
  }
  double wa = 1.0 - factor;
  double wb = factor;
  if (cosine < 0.9999) {
    const double angle = std::acos(std::min(cosine, 1.0));
    const double sine = std::sin(angle);
    wa = std::sin((1.0 - factor) * angle) / sine;
    wb = std::sin(factor * angle) / sine;
  }
  return normalize(
      {wa * a.w + wb * b.w, wa * a.x + wb * b.x, wa * a.y + wb * b.y, wa * a.z + wb * b.z});
}

double3 Body::to_world(const double3 &local) const
{
  return this->position + rotate(this->rotation, local);
}

double3 Body::apply_inverse_inertia(const double3 &v) const
{
  const double3 local = rotate(conjugate(this->rotation), v);
  return rotate(this->rotation, local * this->inverse_inertia);
}

double Body::positional_weight(const double3 &arm, const double3 &normal) const
{
  if (!this->is_dynamic()) {
    return 0.0;
  }
  const double3 lever = math::cross(arm, normal);
  return this->inverse_mass + math::dot(lever, this->apply_inverse_inertia(lever));
}

double Body::angular_weight(const double3 &axis) const
{
  if (!this->is_dynamic()) {
    return 0.0;
  }
  return math::dot(axis, this->apply_inverse_inertia(axis));
}

void set_capsule_mass(Body &body, const double mass, const double length, const double radius)
{
  if (!(mass > 0.0)) {
    body.inverse_mass = 0.0;
    body.inverse_inertia = double3(0);
    return;
  }
  /* A solid cylinder. The rounded ends change little for a bone. */
  const double r = std::max(radius, 1e-6 * std::max(length, 1e-6));
  const double axial = 0.5 * mass * r * r;
  const double across = mass * (3.0 * r * r + length * length) / 12.0;
  body.inverse_mass = 1.0 / mass;
  body.inverse_inertia = double3(1.0 / across, 1.0 / axial, 1.0 / across);
}

double3 spin_freely(const Body &body, const double dt)
{
  const double3 &inverse_inertia = body.inverse_inertia;
  if (!(inverse_inertia.x > 0.0 && inverse_inertia.y > 0.0 && inverse_inertia.z > 0.0)) {
    return body.angular_velocity;
  }
  const double3 inertia = 1.0 / inverse_inertia;
  /* Euler's equations in the body frame, I * (end - start) = -dt * mid x (I * mid) with mid
   * halfway between start and end, solved for the end by Newton's method. The angular velocity
   * of the previous substep is already halfway through it in the body frame, since the body
   * turned about it, so a body spinning freely keeps its energy and angular momentum. */
  const double3 start = rotate(conjugate(body.rotation), body.angular_velocity);
  const double3 start_momentum = start * inertia;
  double3 end = start;
  for (int iteration = 0; iteration < 8; iteration++) {
    const double3 mid = 0.5 * (start + end);
    const double3 mid_momentum = mid * inertia;
    const double3 residual = end * inertia - start_momentum + dt * math::cross(mid, mid_momentum);
    double3x3 jacobian;
    for (const int j : IndexRange(3)) {
      double3 unit(0);
      unit[j] = 1.0;
      jacobian[j] = unit * inertia[j] +
                    0.5 * dt *
                        (math::cross(unit, mid_momentum) + math::cross(mid, unit * inertia[j]));
    }
    bool invertible = false;
    const double3 step = math::invert(jacobian, invertible) * residual;
    if (!invertible) {
      break;
    }
    end -= step;
    if (math::length(step) <= 1e-12 * (1.0 + math::length(end))) {
      break;
    }
  }
  return rotate(body.rotation, end);
}

void integrate(Body &body, const double3 &gravity, const double dt)
{
  body.previous_position = body.position;
  body.previous_rotation = body.rotation;
  if (!body.is_dynamic()) {
    return;
  }
  body.velocity += gravity * dt;
  body.position += body.velocity * dt;
  body.angular_velocity = spin_freely(body, dt);
  /* Exactly, so a body spinning freely turns as fast as its angular velocity says, and
   * #update_velocities gets that angular velocity back. */
  body.rotation = turn_exactly(body.rotation, body.angular_velocity * dt);
}

void update_velocities(Body &body, const double dt, const double decay)
{
  if (!body.is_dynamic()) {
    return;
  }
  body.velocity = (body.position - body.previous_position) / dt * decay;
  body.angular_velocity = rotation_vector(body.previous_rotation, body.rotation) / dt * decay;
}

void damp_swing(Body &body,
                const double3 &animated_velocity,
                const double3 &animated_turning,
                const double decay)
{
  if (!body.is_dynamic() || !(decay < 1.0)) {
    return;
  }
  /* A rate, like the damping of the other bodies: a heavy body's swing dies out as fast. */
  const double loss = 1.0 - decay;
  body.velocity -= (body.velocity - animated_velocity) * loss;
  body.angular_velocity -= (body.angular_velocity - animated_turning) * loss;
}

static void apply_position(Body &body, const double3 &arm, const double3 &impulse)
{
  if (!body.is_dynamic()) {
    return;
  }
  body.position += impulse * body.inverse_mass;
  body.rotation = turn(body.rotation, body.apply_inverse_inertia(math::cross(arm, impulse)));
}

void correct_position(Body &a,
                      const double3 &arm_a,
                      Body *b,
                      const double3 &arm_b,
                      const double3 &delta,
                      const double compliance,
                      double &lambda)
{
  const double distance = math::length(delta);
  if (!(distance > 0.0)) {
    return;
  }
  const double3 normal = delta / distance;
  const double weight = a.positional_weight(arm_a, normal) +
                        (b ? b->positional_weight(arm_b, normal) : 0.0);
  if (!(weight + compliance > 0.0)) {
    return;
  }
  const double step = (distance - compliance * lambda) / (weight + compliance);
  lambda += step;
  const double3 impulse = normal * step;
  apply_position(a, arm_a, impulse);
  if (b) {
    apply_position(*b, arm_b, -impulse);
  }
}

void correct_rotation(
    Body &a, Body *b, const double3 &rotation, const double compliance, double &lambda)
{
  const double angle = math::length(rotation);
  if (!(angle > 0.0)) {
    return;
  }
  const double3 axis = rotation / angle;
  const double weight = a.angular_weight(axis) + (b ? b->angular_weight(axis) : 0.0);
  if (!(weight + compliance > 0.0)) {
    return;
  }
  const double step = (angle - compliance * lambda) / (weight + compliance);
  lambda += step;
  const double3 impulse = axis * step;
  if (a.is_dynamic()) {
    a.rotation = turn(a.rotation, a.apply_inverse_inertia(impulse));
  }
  if (b && b->is_dynamic()) {
    b->rotation = turn(b->rotation, -b->apply_inverse_inertia(impulse));
  }
}

double3 JointFrame::world_point() const
{
  return this->body ? this->body->to_world(this->point) : this->point;
}

Rotation JointFrame::world_rotation() const
{
  return this->body ? this->body->rotation * this->rotation : this->rotation;
}

double strength_compliance(const double strength, const double weight, const double inverse_dt_squared)
{
  if (strength >= 1.0) {
    return 0.0;
  }
  return weight * (1.0 - strength) / strength * (inverse_dt_squared / (60.0 * 60.0));
}

void solve_ball(Body &a, const JointFrame &frame_a, const JointFrame &b, double &lambda)
{
  const double3 point_a = frame_a.world_point();
  const double3 point_b = b.world_point();
  correct_position(a,
                   point_a - a.position,
                   b.body,
                   b.body ? point_b - b.body->position : double3(0),
                   point_b - point_a,
                   0.0,
                   lambda);
}

/**
 * Solve the symmetric positive definite \a matrix (\a size by \a size, row by row) for
 * \a values in place, by its Cholesky factorization. False when it isn't positive definite.
 */
static bool cholesky_solve(MutableSpan<double> matrix, MutableSpan<double> values, const int size)
{
  for (int j = 0; j < size; j++) {
    double diagonal = matrix[j * size + j];
    for (int k = 0; k < j; k++) {
      diagonal -= matrix[j * size + k] * matrix[j * size + k];
    }
    if (!(diagonal > 0.0)) {
      return false;
    }
    diagonal = std::sqrt(diagonal);
    matrix[j * size + j] = diagonal;
    for (int i = j + 1; i < size; i++) {
      double sum = matrix[i * size + j];
      for (int k = 0; k < j; k++) {
        sum -= matrix[i * size + k] * matrix[j * size + k];
      }
      matrix[i * size + j] = sum / diagonal;
    }
  }
  for (int i = 0; i < size; i++) {
    double sum = values[i];
    for (int k = 0; k < i; k++) {
      sum -= matrix[i * size + k] * values[k];
    }
    values[i] = sum / matrix[i * size + i];
  }
  for (int i = size - 1; i >= 0; i--) {
    double sum = values[i];
    for (int k = i + 1; k < size; k++) {
      sum -= matrix[k * size + i] * values[k];
    }
    values[i] = sum / matrix[i * size + i];
  }
  return true;
}

/** The most, in radians, that one solve of the joints turns any body. */
constexpr double max_joint_turn = 0.25;

void solve_joints(const Span<BallJoint> joints,
                  const Span<FollowSpring> springs,
                  const double inverse_dt_squared,
                  Device *device)
{
  /* Each constraint's sides: the moving body, if any, the world offset of a joint's point from
   * the body's center, and the sign of an impulse that corrects the constraint. */
  struct Side {
    Body *body = nullptr;
    double3 arm = double3(0);
    double sign = 1.0;
  };
  /* Three rows each: a joint's points, or a spring's rotation. */
  struct Constraint {
    bool turn = false;
    std::array<Side, 2> sides;
    double3 rhs = double3(0);
    double compliance = 0.0;
    double3 *impulse_sum = nullptr;
    /* The joint this is, to measure its gap again. */
    const BallJoint *joint = nullptr;
  };
  Vector<Constraint> constraints;
  for (const BallJoint &joint : joints) {
    const double3 point_a = joint.a.world_point();
    const double3 point_b = joint.b.world_point();
    Constraint constraint;
    if (joint.a.body && joint.a.body->is_dynamic()) {
      constraint.sides[0] = {joint.a.body, point_a - joint.a.body->position, 1.0};
    }
    if (joint.b.body && joint.b.body->is_dynamic()) {
      constraint.sides[1] = {joint.b.body, point_b - joint.b.body->position, -1.0};
    }
    constraint.rhs = point_b - point_a;
    constraint.joint = &joint;
    constraints.append(constraint);
  }
  for (const FollowSpring &spring : springs) {
    if (!(spring.strength > 0.0)) {
      continue;
    }
    Constraint constraint;
    constraint.turn = true;
    if (spring.a.body && spring.a.body->is_dynamic()) {
      constraint.sides[0] = {spring.a.body, double3(0), 1.0};
    }
    if (spring.target.body && spring.target.body->is_dynamic()) {
      constraint.sides[1] = {spring.target.body, double3(0), -1.0};
    }
    /* The compliance doesn't depend on how the bodies are turned, so the spring stores energy
     * like a spring. Its multiplier is the angular
     * impulse summed over the step, as a vector: the error's axis turns between iterations, and
     * a multiplier along it would push an overshoot on once the axis flips. */
    constraint.compliance = strength_compliance(
        spring.strength, spring.load_weight, inverse_dt_squared);
    constraint.impulse_sum = spring.impulse_sum;
    constraint.rhs = rotation_vector(spring.a.world_rotation(), spring.target.world_rotation()) -
                     *spring.impulse_sum * constraint.compliance;
    constraints.append(constraint);
  }
  constraints.remove_if([](const Constraint &constraint) {
    return !constraint.sides[0].body && !constraint.sides[1].body;
  });

  /* How a side's body answers a unit impulse of another constraint on it: the motion of a
   * joint's point, or the turn of a spring. One column for each direction of the impulse. */
  const auto response = [](const Constraint &row,
                           const Side &row_side,
                           const Constraint &column,
                           const Side &column_side) {
    const Body &body = *row_side.body;
    double3x3 result = double3x3::zero();
    for (const int i : IndexRange(3)) {
      double3 unit(0);
      unit[i] = 1.0;
      const double3 move = column.turn ? double3(0) : unit * body.inverse_mass;
      const double3 turn = body.apply_inverse_inertia(
          column.turn ? unit : math::cross(column_side.arm, unit));
      result[i] = row.turn ? turn : move + math::cross(turn, row_side.arm);
    }
    return result * (row_side.sign * column_side.sign);
  };

  /* Constraints that share a moving body pull on each other, and are solved together. */
  const int count = constraints.size();
  Array<int> group(count);
  for (const int j : IndexRange(count)) {
    group[j] = j;
  }
  const auto find = [&](int j) {
    while (group[j] != j) {
      group[j] = group[group[j]];
      j = group[j];
    }
    return j;
  };
  Map<const Body *, int> constraint_of_body;
  for (const int j : IndexRange(count)) {
    for (const Side &side : constraints[j].sides) {
      if (!side.body) {
        continue;
      }
      const int root_a = find(j);
      const int root_b = find(constraint_of_body.lookup_or_add(side.body, j));
      group[std::max(root_a, root_b)] = std::min(root_a, root_b);
    }
  }
  MultiValueMap<int, int> members;
  for (const int j : IndexRange(count)) {
    members.add(find(j), j);
  }
  for (const Span<int> group_constraints : members.values()) {
    const int size = 3 * int(group_constraints.size());
    Array<double> matrix(size * size, 0.0);
    Array<double> impulses(size);
    for (const int row : group_constraints.index_range()) {
      const Constraint &a = constraints[group_constraints[row]];
      for (const int axis : IndexRange(3)) {
        impulses[3 * row + axis] = a.rhs[axis];
        matrix[(3 * row + axis) * size + 3 * row + axis] += a.compliance;
      }
      for (const int column : group_constraints.index_range()) {
        const Constraint &b = constraints[group_constraints[column]];
        for (const Side &side_a : a.sides) {
          for (const Side &side_b : b.sides) {
            if (!side_a.body || side_a.body != side_b.body) {
              continue;
            }
            const double3x3 block = response(a, side_a, b, side_b);
            for (const int r : IndexRange(3)) {
              for (const int c : IndexRange(3)) {
                matrix[(3 * row + r) * size + 3 * column + c] += block[c][r];
              }
            }
          }
        }
      }
    }
    if (!(device && device->solve_coupling(matrix, impulses)) &&
        !cholesky_solve(matrix, impulses, size))
    {
      continue;
    }
    /* The solve is linear in the bodies' turns. Where a light body would turn far in one go,
     * take part of the step: the next iteration goes on from a closer pose instead of
     * overshooting from a wrong one. */
    Map<const Body *, double3> turns;
    for (const int row : group_constraints.index_range()) {
      const Constraint &constraint = constraints[group_constraints[row]];
      const double3 impulse(impulses[3 * row], impulses[3 * row + 1], impulses[3 * row + 2]);
      for (const Side &side : constraint.sides) {
        if (side.body) {
          const double3 push = impulse * side.sign;
          turns.lookup_or_add(side.body, double3(0)) += side.body->apply_inverse_inertia(
              constraint.turn ? push : math::cross(side.arm, push));
        }
      }
    }
    double largest_turn = 0.0;
    for (const double3 &turn : turns.values()) {
      largest_turn = std::max(largest_turn, math::length(turn));
    }
    double scale = largest_turn > max_joint_turn ? max_joint_turn / largest_turn : 1.0;
    /* The widest gap among the group's joints. */
    const auto joint_error = [&]() {
      double error = 0.0;
      for (const int j : group_constraints) {
        if (const BallJoint *joint = constraints[j].joint) {
          error = std::max(error, math::length(joint->a.world_point() - joint->b.world_point()));
        }
      }
      return error;
    };
    Vector<std::pair<Body *, Body>> saved;
    for (const auto item : turns.items()) {
      Body *body = const_cast<Body *>(item.key);
      saved.append({body, *body});
    }
    const double error_before = joint_error();
    /* Each body moves and turns by the sum of what the impulses give it, applied at once. A
     * light body between a heavy one and a fixed one takes large impulses from both sides that
     * nearly cancel. Turned by each in turn, it would end up far from where their sum puts it. */
    Map<const Body *, double3> moves;
    for (const int row : group_constraints.index_range()) {
      const Constraint &constraint = constraints[group_constraints[row]];
      if (constraint.turn) {
        continue;
      }
      const double3 impulse(impulses[3 * row], impulses[3 * row + 1], impulses[3 * row + 2]);
      for (const Side &side : constraint.sides) {
        if (side.body) {
          moves.lookup_or_add(side.body, double3(0)) += impulse * side.sign *
                                                         side.body->inverse_mass;
        }
      }
    }
    const auto apply = [&](const double factor) {
      for (const auto item : turns.items()) {
        Body &body = *const_cast<Body *>(item.key);
        body.position += moves.lookup_default(item.key, double3(0)) * factor;
        body.rotation = turn(body.rotation, item.value * factor);
      }
    };
    /* A step must not open the joints further. Far from its linearization, as when a bone many
     * times heavier than the one holding it swings far, the full step can, and the chain would
     * fly apart. Then take half as much, a few times. */
    for (int attempt = 0; attempt < 4; attempt++) {
      apply(scale);
      if (attempt == 3 || joint_error() <= std::max(error_before, 1e-6)) {
        break;
      }
      for (const auto &[body, state] : saved) {
        *body = state;
      }
      scale *= 0.5;
    }
    for (const int row : group_constraints.index_range()) {
      const Constraint &constraint = constraints[group_constraints[row]];
      if (constraint.impulse_sum) {
        *constraint.impulse_sum += double3(impulses[3 * row],
                                           impulses[3 * row + 1],
                                           impulses[3 * row + 2]) *
                                   scale;
      }
    }
  }
}

double spring_weight(const Body &body)
{
  if (!body.is_dynamic()) {
    return 0.0;
  }
  /* The moment of inertia across a body, its largest principal one, scales with its mass. */
  const double across = std::min({body.inverse_inertia.x,
                                  body.inverse_inertia.y,
                                  body.inverse_inertia.z});
  return across / body.inverse_mass / spring_reference_mass;
}

double swing_strength(const double frequency)
{
  /* Invert strength_compliance for k = inertia * omega squared. */
  const double omega = 2.0 * M_PI * frequency;
  return omega * omega / (60.0 * 60.0 + omega * omega);
}

double swing_damping(const double frequency, const double ratio)
{
  return 4.0 * M_PI * frequency * ratio;
}

double swing_weight(const Body &body, const double length, const bool use_frequency)
{
  if (!use_frequency) {
    return spring_weight(body);
  }
  /* Both capsule conventions (Y or Z long axis) swing about local X. */
  return body.is_dynamic() ?
             1.0 / (1.0 / body.inverse_inertia.x + 0.25 * length * length / body.inverse_mass) :
             0.0;
}

void solve_twist_limit(
    Body &a, const JointFrame &frame_a, const JointFrame &b, const double max_twist, double &lambda)
{
  if (max_twist >= M_PI) {
    return;
  }
  /* The twist part of the swing-twist decomposition about the local Y axis
   * is undefined at a half-turn of swing. */
  const Rotation relative = conjugate(b.world_rotation()) * frame_a.world_rotation();
  if (relative.w * relative.w + relative.y * relative.y < 1e-20) {
    return;
  }
  const double angle = std::remainder(2.0 * std::atan2(relative.y, relative.w), 2.0 * M_PI);
  if (std::abs(angle) > max_twist) {
    const double3 axis = rotate(frame_a.world_rotation(), double3(0, 1, 0));
    const double change = std::clamp(angle, -max_twist, max_twist) - angle;
    correct_rotation(a, b.body, axis * change, 0.0, lambda);
  }
}

static double3 any_perpendicular(const double3 &v)
{
  const double3 other = std::abs(v.x) < 0.9 ? double3(1, 0, 0) : double3(0, 1, 0);
  return math::normalize(math::cross(v, other));
}

void solve_swing_limit(
    Body &a, const JointFrame &frame_a, const JointFrame &b, const double max_angle, double &lambda)
{
  if (max_angle >= M_PI) {
    return;
  }
  const double3 axis_a = rotate(frame_a.world_rotation(), double3(0, 1, 0));
  const double3 axis_b = rotate(b.world_rotation(), double3(0, 1, 0));
  const double angle = std::acos(std::clamp(math::dot(axis_a, axis_b), -1.0, 1.0));
  if (angle <= max_angle) {
    return;
  }
  double3 axis = math::cross(axis_a, axis_b);
  axis = math::length_squared(axis) > 1e-24 ? math::normalize(axis) : any_perpendicular(axis_a);
  correct_rotation(a, b.body, axis * (angle - max_angle), 0.0, lambda);
}

void solve_hinge(Body &a,
                 const JointFrame &frame_a,
                 const JointFrame &b,
                 const double min_angle,
                 const double max_angle,
                 double &align_lambda,
                 double &limit_lambda)
{
  const double3 hinge_a = rotate(frame_a.world_rotation(), double3(1, 0, 0));
  const double3 hinge_b = rotate(b.world_rotation(), double3(1, 0, 0));
  const double3 cross = math::cross(hinge_a, hinge_b);
  const double sine = math::length(cross);
  if (sine > 1e-12) {
    const double angle = std::atan2(sine, math::dot(hinge_a, hinge_b));
    correct_rotation(a, b.body, cross * (angle / sine), 0.0, align_lambda);
  }
  /* The angle about the now shared axis, from b's Y axis to a's. */
  const Rotation rotation_a = frame_a.world_rotation();
  const Rotation rotation_b = b.world_rotation();
  const double3 axis = rotate(rotation_b, double3(1, 0, 0));
  const double3 y_a = rotate(rotation_a, double3(0, 1, 0));
  const double3 y_b = rotate(rotation_b, double3(0, 1, 0));
  const double angle = std::atan2(math::dot(math::cross(y_b, y_a), axis), math::dot(y_b, y_a));
  if (angle < min_angle) {
    correct_rotation(a, b.body, axis * (min_angle - angle), 0.0, limit_lambda);
  }
  else if (angle > max_angle) {
    correct_rotation(a, b.body, axis * (max_angle - angle), 0.0, limit_lambda);
  }
}

void closest_segment_parameters(const double3 &p0,
                                const double3 &p1,
                                const double3 &q0,
                                const double3 &q1,
                                double &r_s,
                                double &r_t)
{
  /* Ericson, Real-Time Collision Detection, 5.1.9. */
  const double3 d1 = p1 - p0, d2 = q1 - q0, r = p0 - q0;
  const double a = math::dot(d1, d1), e = math::dot(d2, d2), f = math::dot(d2, r);
  if (a <= 1e-24 && e <= 1e-24) {
    r_s = r_t = 0.0;
    return;
  }
  if (a <= 1e-24) {
    r_s = 0.0;
    r_t = std::clamp(f / e, 0.0, 1.0);
    return;
  }
  const double c = math::dot(d1, r);
  if (e <= 1e-24) {
    r_t = 0.0;
    r_s = std::clamp(-c / a, 0.0, 1.0);
    return;
  }
  const double b = math::dot(d1, d2);
  const double denominator = a * e - b * b;
  double s = denominator > 1e-24 ? std::clamp((b * f - c * e) / denominator, 0.0, 1.0) : 0.0;
  double t = (b * s + f) / e;
  if (t < 0.0) {
    t = 0.0;
    s = std::clamp(-c / a, 0.0, 1.0);
  }
  else if (t > 1.0) {
    t = 1.0;
    s = std::clamp((b - c) / a, 0.0, 1.0);
  }
  r_s = s;
  r_t = t;
}

void solve_capsules(const Capsule &a, const Capsule &b)
{
  const double3 a0 = a.body->to_world(a.start), a1 = a.body->to_world(a.end);
  const double3 b0 = b.body->to_world(b.start), b1 = b.body->to_world(b.end);
  double s, t;
  closest_segment_parameters(a0, a1, b0, b1, s, t);
  const double3 point_a = math::interpolate(a0, a1, s);
  const double3 point_b = math::interpolate(b0, b1, t);
  const double3 offset = point_a - point_b;
  const double distance = math::length(offset);
  const double overlap = a.radius + b.radius - distance;
  if (overlap <= 0.0) {
    return;
  }
  const double3 normal = distance > 1e-12 ? offset / distance : any_perpendicular(a1 - a0);
  double lambda = 0.0;
  correct_position(*a.body,
                   point_a - a.body->position,
                   b.body,
                   point_b - b.body->position,
                   normal * overlap,
                   0.0,
                   lambda);
}

/** The point of triangle abc nearest to \a p. */
static double3 closest_on_triangle(const double3 &p,
                                   const double3 &a,
                                   const double3 &b,
                                   const double3 &c)
{
  /* Ericson, Real-Time Collision Detection, 5.1.5. */
  const double3 ab = b - a, ac = c - a, ap = p - a;
  const double d1 = math::dot(ab, ap), d2 = math::dot(ac, ap);
  if (d1 <= 0.0 && d2 <= 0.0) {
    return a;
  }
  const double3 bp = p - b;
  const double d3 = math::dot(ab, bp), d4 = math::dot(ac, bp);
  if (d3 >= 0.0 && d4 <= d3) {
    return b;
  }
  const double vc = d1 * d4 - d3 * d2;
  if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) {
    return a + ab * (d1 / (d1 - d3));
  }
  const double3 cp = p - c;
  const double d5 = math::dot(ab, cp), d6 = math::dot(ac, cp);
  if (d6 >= 0.0 && d5 <= d6) {
    return c;
  }
  const double vb = d5 * d2 - d1 * d6;
  if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) {
    return a + ac * (d2 / (d2 - d6));
  }
  const double va = d3 * d6 - d5 * d4;
  if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0) {
    return b + (c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6)));
  }
  const double denominator = 1.0 / (va + vb + vc);
  return a + ab * (vb * denominator) + ac * (vc * denominator);
}

void solve_capsule_triangle(const Capsule &capsule,
                            const double3 &t0,
                            const double3 &t1,
                            const double3 &t2,
                            const double thickness)
{
  const double3 p0 = capsule.body->to_world(capsule.start);
  const double3 p1 = capsule.body->to_world(capsule.end);
  /* The closest pair is between an end of the segment and the triangle, or between the segment
   * and an edge of the triangle. */
  double best = std::numeric_limits<double>::max();
  double3 on_segment(0), on_triangle(0);
  const auto consider = [&](const double3 &segment_point, const double3 &triangle_point) {
    const double distance = math::distance_squared(segment_point, triangle_point);
    if (distance < best) {
      best = distance;
      on_segment = segment_point;
      on_triangle = triangle_point;
    }
  };
  consider(p0, closest_on_triangle(p0, t0, t1, t2));
  consider(p1, closest_on_triangle(p1, t0, t1, t2));
  const double3 corners[3] = {t0, t1, t2};
  for (const int i : IndexRange(3)) {
    double s, t;
    closest_segment_parameters(p0, p1, corners[i], corners[(i + 1) % 3], s, t);
    consider(math::interpolate(p0, p1, s),
             math::interpolate(corners[i], corners[(i + 1) % 3], t));
  }
  const double distance = std::sqrt(best);
  const double overlap = capsule.radius + thickness - distance;
  if (overlap <= 0.0) {
    return;
  }
  double3 normal;
  if (distance > 1e-12) {
    normal = (on_segment - on_triangle) / distance;
  }
  else {
    /* The segment crosses the triangle: push toward the side its center is on. */
    normal = math::normalize(math::cross(t1 - t0, t2 - t0));
    if (math::dot(capsule.body->position - t0, normal) < 0.0) {
      normal = -normal;
    }
  }
  double lambda = 0.0;
  correct_position(*capsule.body,
                   on_segment - capsule.body->position,
                   nullptr,
                   double3(0),
                   normal * overlap,
                   0.0,
                   lambda);
}

}  // namespace blender::xpbd::rigid
