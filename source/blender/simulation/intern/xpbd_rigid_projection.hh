/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/* Share projection order, load accounting and friction between CPU and CUDA.
 * Geometry queries and body operations are supplied by the backend. */
#ifdef __CUDACC__
#  define XPBD_INLINE __device__ inline
#else
#  define XPBD_INLINE inline
#endif

namespace blender::xpbd::rigid::projection {
#ifndef __CUDACC__
using math::dot;
using math::length;
#endif

template<typename Contact, typename Body>
XPBD_INLINE void contact(Contact &c, Body &a, Body &b)
{
  using Vec = decltype(a.state.position);
  if (!a.state.is_dynamic() && !b.state.is_dynamic()) {
    return;
  }
  const Vec point = a.state.to_world(c.local);
  Vec normal_local;
  const Vec hint = rotate(conjugate(b.state.rotation),
                              rotate(a.state.rotation, c.local_normal));
  const double distance = contact_distance(b, point, hint, c, normal_local);
  const double penetration = c.radius - distance - c.allowed_overlap;
  if (penetration <= 0.0) {
    return;
  }
  const Vec normal = rotate(b.state.rotation, normal_local);
  const Vec on_a = point - normal * c.radius;
  const Vec on_b = point - normal * (distance + c.allowed_overlap);
  const Vec arm_a = on_a - a.state.position;
  const Vec arm_b = on_b - b.state.position;
  const double weight = a.state.positional_weight(arm_a, normal) +
                        b.state.positional_weight(arm_b, normal);
  if (!(weight > 0.0)) {
    return;
  }
  const Vec local_a = to_local(a.state, on_a);
  const Vec local_b = to_local(b.state, on_b);
  const double step = penetration / weight;
  push(a, normal * step, arm_a);
  push(b, -normal * step, arm_b);
  c.lambda_normal += step;

  /* Static friction holds the contact points together while the normal force allows it. */
  const Vec now_a = a.state.to_world(local_a);
  const Vec now_b = b.state.to_world(local_b);
  const Vec motion = (now_a - previous_to_world(a.state, local_a)) -
                         (now_b - previous_to_world(b.state, local_b));
  const Vec slip = motion - normal * dot(motion, normal);
  c.normal = normal;
  c.arm_a = now_a - a.state.position;
  c.arm_b = now_b - b.state.position;
  const double slip_length = length(slip);
  if (slip_length < 1e-12 || c.friction <= 0.0) {
    return;
  }
  const Vec tangent = slip / slip_length;
  const double tangent_weight = a.state.positional_weight(c.arm_a, tangent) +
                                b.state.positional_weight(c.arm_b, tangent);
  if (!(tangent_weight > 0.0)) {
    return;
  }
  /* Each point of a resting face holds its share: up to the friction cone of its own load. */
  const double remaining = c.friction * c.lambda_normal - c.lambda_tangent;
  const double desired = slip_length / tangent_weight;
  const double tangent_step = desired < remaining ? desired : remaining;
  if (tangent_step > 0.0) {
    push(a, -tangent * tangent_step, c.arm_a);
    push(b, tangent * tangent_step, c.arm_b);
    c.lambda_tangent += tangent_step;
  }
}

template<typename Axis> XPBD_INLINE double clamp_error(const Axis &axis, const double value)
{
  if (axis.lower == axis.upper) {
    return value - axis.lower;
  }
  if (axis.lower > axis.upper) {
    return 0.0;
  }
  if (value < axis.lower) {
    return value - axis.lower;
  }
  if (value > axis.upper) {
    return value - axis.upper;
  }
  return 0.0;
}

template<typename Joint, typename Body>
XPBD_INLINE void joint(Joint &joint, Body &a, Body &b, const double dt)
{
  using Vec = decltype(a.state.position);
  if (!a.state.is_dynamic() && !b.state.is_dynamic()) {
    return;
  }
  const double inverse_dt_squared = 1.0 / (dt * dt);
  /* Linear axes, in the first body's joint frame. */
  {
    const auto pose = joint_pose(joint, a, b);
    const Vec offset = pose.point_b - pose.point_a;
    Vec correction = offset * 0.0;
    for (int i = 0; i < 3; i++) {
      const Vec axis = axis_of(pose.frame_a, i);
      correction += axis * clamp_error(joint.axes[i], dot(offset, axis));
    }
    const double error = length(correction);
    if (error > 1e-12) {
      const Vec direction = correction / error;
      const Vec arm_a = pose.point_a - a.state.position;
      const Vec arm_b = pose.point_b - b.state.position;
      const double weight = a.state.positional_weight(arm_a, direction) +
                            b.state.positional_weight(arm_b, direction);
      if (weight > 0.0) {
        const double step = error / weight;
        push(a, direction * step, arm_a);
        push(b, -direction * step, arm_b);
        joint.linear_lambda += step;
        joint.linear_load += direction * step;
      }
    }
    for (int i = 0; i < 3; i++) {
      const auto &axis_settings = joint.axes[i];
      if (!axis_settings.spring || axis_settings.lower == axis_settings.upper || axis_settings.stiffness <= 0.0) {
        continue;
      }
      const auto now = joint_pose(joint, a, b);
      const Vec axis = axis_of(now.frame_a, i);
      const double value = dot(now.point_b - now.point_a, axis) - axis_settings.equilibrium;
      const Vec arm_a = now.point_a - a.state.position;
      const Vec arm_b = now.point_b - b.state.position;
      const double weight = a.state.positional_weight(arm_a, axis) +
                            b.state.positional_weight(arm_b, axis);
      const double alpha = inverse_dt_squared / axis_settings.stiffness;
      double &lambda = joint.spring_lambdas[i];
      const double step = (value - alpha * lambda) / (weight + alpha);
      joint.linear_load += axis * step;
      lambda += step;
      push(a, axis * step, arm_a);
      push(b, -axis * step, arm_b);
    }
  }
  /* Angular axes: Euler angles of the second frame in the first. */
  {
    const auto pose = joint_pose(joint, a, b);
    const Vec angles = to_euler(conjugate(pose.frame_a) * pose.frame_b);
    Vec target = angles;
    bool limited = false;
    for (int i = 0; i < 3; i++) {
      const double error = clamp_error(joint.axes[3 + i], angles[i]);
      if (error != 0.0) {
        target[i] -= error;
        limited = true;
      }
    }
    if (limited) {
      const Vec error = rotation_vector(pose.frame_b, pose.frame_a * from_euler(target, pose.frame_a));
      const double angle = length(error);
      if (angle > 1e-12) {
        const Vec direction = error / angle;
        const double weight = a.state.angular_weight(direction) +
                              b.state.angular_weight(direction);
        if (weight > 0.0) {
          const double step = angle / weight;
          twist(b, direction * step);
          twist(a, -direction * step);
          joint.angular_lambda += step;
          joint.angular_load += -direction * step;
        }
      }
    }
    for (int i = 0; i < 3; i++) {
      const auto &axis_settings = joint.axes[3 + i];
      if (!axis_settings.spring || axis_settings.lower == axis_settings.upper || axis_settings.stiffness <= 0.0) {
        continue;
      }
      const auto now = joint_pose(joint, a, b);
      const double value = to_euler(conjugate(now.frame_a) * now.frame_b)[i] -
                           axis_settings.equilibrium;
      const Vec axis = axis_of(now.frame_a, i);
      const double weight = a.state.angular_weight(axis) + b.state.angular_weight(axis);
      const double alpha = inverse_dt_squared / axis_settings.stiffness;
      double &lambda = joint.spring_lambdas[3 + i];
      const double step = (value - alpha * lambda) / (weight + alpha);
      joint.angular_load += axis * step;
      lambda += step;
      twist(b, -axis * step);
      twist(a, axis * step);
    }
  }
}

}  // namespace blender::xpbd::rigid::projection

#undef XPBD_INLINE
