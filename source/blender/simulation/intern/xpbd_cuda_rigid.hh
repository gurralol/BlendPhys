/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/* Plain, pointer-free records shared by NVCC and the driver adapter. */
namespace xpbd_gpu {

struct Vector {
  double x, y, z;
#ifdef __CUDACC__
  __device__ Vector() : x(0), y(0), z(0) {}
  __device__ Vector(double x, double y, double z) : x(x), y(y), z(z) {}
  __device__ double &operator[](int i) { return i == 0 ? x : i == 1 ? y : z; }
  __device__ double operator[](int i) const { return i == 0 ? x : i == 1 ? y : z; }
#endif
};
struct Rotation {
  double w, x, y, z;
};
struct State {
  Vector position, previous_position;
  Rotation rotation, previous_rotation;
  Vector inverse_inertia;
  double inverse_mass;
#ifdef __CUDACC__
  __device__ bool is_dynamic() const { return inverse_mass > 0; }
  __device__ Vector to_world(const Vector &local) const;
  __device__ Vector apply_inverse_inertia(const Vector &v) const;
  __device__ double positional_weight(const Vector &arm, const Vector &normal) const;
  __device__ double angular_weight(const Vector &axis) const;
#endif
};
struct Body {
  State state;
  Vector linear_factor, angular_factor;
  Vector velocity, angular_velocity, acceleration;
  double linear_decay, angular_decay;
};
struct Axis {
  double lower, upper, stiffness, equilibrium;
  int spring;
};
struct Joint {
  int a, b;
  Vector point_a, point_b;
  Rotation frame_a, frame_b;
  Axis axes[6];
  Vector linear_load, angular_load;
  double linear_lambda, angular_lambda, spring_lambdas[6];
};
struct Island { int first_joint, end_joint, first_contact, end_contact; };
enum Shape : int { Box, Sphere, Capsule, Cone, Cylinder, Hull };
struct Plane {
  Vector normal;
  double offset;
};
struct Contact {
  int a, b;
  Vector local, local_normal, normal, arm_a, arm_b;
  double radius, allowed_overlap, friction, lambda_normal, lambda_tangent;
  Shape shape;
  Vector half_extents;
  double shape_radius, half_height, tolerance, skin;
  int first_plane, plane_count, thin_axis;
  double thin_center, thin_half, side;

};

}  // namespace xpbd_gpu
