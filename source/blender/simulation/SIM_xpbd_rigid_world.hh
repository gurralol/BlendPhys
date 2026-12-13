/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/** \file
 * \ingroup sim
 *
 * A world of rigid bodies for the XPBD solver: collision shapes, contacts with friction and
 * bounciness, joints with limits, springs and motors, and sleeping. Blender's Rigid Body World
 * steps one through the rigid body API (`RBI_api.h`) in place of Bullet.
 *
 * Contacts come from points on each shape's surface tested against the other shape's distance
 * field, both ways. A sphere is its center with its radius, so it rolls smoothly. Each substep
 * runs Müller et al.'s scheme: integrate, project contacts and joints a few times, derive the
 * velocities, then apply restitution, dynamic friction, joint damping and motors to them.
 */

#include <array>
#include <memory>

#include "BLI_math_vector_types.hh"
#include "BLI_vector.hh"

#include "SIM_xpbd_rigid.hh"

struct rbDynamicsWorld;
struct rbConstraint;
struct rbRigidBody;

namespace blender::xpbd::rigid {

enum class ShapeType : int8_t {
  Box,
  Sphere,
  /** Along Z. */
  Capsule,
  /** Along Z, with the apex at +height / 2. */
  Cone,
  /** Along Z. */
  Cylinder,
  ConvexHull,
  /** A triangle surface, closed or not. */
  Mesh,
  /** The union of child shapes. */
  Compound,
};

/** A collision shape in its own frame, before the body's scale. */
struct Shape {
  ShapeType type = ShapeType::Box;
  double3 half_extents = double3(1.0);
  double radius = 1.0;
  /** Capsule: the distance between the centers of its caps. Cone and cylinder: full height. */
  double height = 1.0;
  /** Convex hull: its corners and its faces as loops of corner indices. */
  Vector<double3> vertices;
  Vector<Vector<int>> faces;
  /** Mesh: triangles of #vertices. */
  Vector<int3> triangles;
  struct Child {
    const Shape *shape;
    double3 location;
    Rotation rotation;
  };
  Vector<Child> children;
  double margin = 0.04;
  /** Margin that the shape already holds inside its outline, as Bullet embeds it in hulls. */
  double embedded_margin = 0.0;
  /** Counts edits of the vertices, so that bodies rebuild what they derive from them. */
  int version = 0;

  /** How far the collision surface lies outside the shape's outline. */
  double skin() const;
};

/** What a body derives from its shape at its scale. */
struct ShapeGeometry;

struct RigidWorld;

struct RigidBody {
  /** The object origin is the center of mass, as in Blender. */
  Body state;
  const Shape *shape = nullptr;
  double3 scale = double3(1.0);

  double mass = 1.0;
  double friction = 0.5;
  double rolling_resistance = 0.0;
  double restitution = 0.0;
  double linear_damping = 0.04;
  double angular_damping = 0.1;
  double linear_sleep_threshold = 0.4;
  double angular_sleep_threshold = 0.5;
  /** Zero locks motion along a world axis. */
  double3 linear_factor = double3(1.0);
  double3 angular_factor = double3(1.0);
  /** Moved by its owner rather than simulated. Bodies without mass don't move either. */
  bool kinematic = false;
  int collision_groups = 1;

  /** Without deactivation a body never sleeps. */
  bool use_deactivation = false;
  bool sleeping = false;
  double still_time = 0.0;

  /** How much of the world's gravity pulls on the body. */
  double gravity_factor = 1.0;
  /** Force on the center of mass for the next step only. */
  double3 force = double3(0);
  /** The velocities at the start of the current step, for restitution. */
  double3 velocity_before = double3(0);
  double3 angular_velocity_before = double3(0);

  RigidWorld *world = nullptr;

  /* Derived from the shape, its scale and the mass. */
  std::unique_ptr<ShapeGeometry> geometry;
  const Shape *geometry_shape = nullptr;
  int geometry_version = -1;
  double3 geometry_scale = double3(0);

  RigidBody();
  ~RigidBody();

  /** Whether the solver moves this body this step. */
  bool is_moving() const
  {
    return !kinematic && mass > 0.0 && !sleeping;
  }
  /** Rebuild the derived geometry and inertia if the shape, scale or mass changed. */
  void update_geometry();
  void set_mass(double value);
};

enum class JointType : int8_t {
  Point,
  Fixed,
  Hinge,
  Slider,
  Piston,
  Generic,
  GenericSpring,
  Motor,
};

/** The axes of a joint frame: linear X, Y and Z, then angular X, Y and Z. */
struct JointAxis {
  /** Bullet's convention: equal locks the axis, lower above upper leaves it free. */
  double lower = 0.0;
  double upper = 0.0;
  bool spring = false;
  /** Per unit of offset (N/m or N m/rad). */
  double stiffness = 0.0;
  double damping = 0.0;
  double equilibrium = 0.0;

  bool is_free() const
  {
    return lower > upper;
  }
  bool is_locked() const
  {
    return lower == upper;
  }
};

struct RigidJoint {
  JointType type = JointType::Point;
  RigidBody *a = nullptr;
  RigidBody *b = nullptr;
  /** The joint frame in each body's frame. */
  double3 point_a = double3(0);
  double3 point_b = double3(0);
  Rotation frame_a;
  Rotation frame_b;
  std::array<JointAxis, 6> axes;
  /** Bullet's first spring type takes damping as a fraction kept, the second as a rate. */
  bool spring_damping_is_fraction = false;
  bool enabled = true;
  bool broken = false;
  bool disable_collisions = false;
  /** Impulse per step that breaks the joint. */
  double breaking_threshold = 1e300;
  double breaking_force = 0.0;
  double breaking_torque = 0.0;
  double3 linear_load = double3(0);
  double3 angular_load = double3(0);
  bool linear_motor = false;
  bool angular_motor = false;
  double linear_motor_velocity = 0.0;
  double angular_motor_velocity = 0.0;
  /** Bullet's "max impulse" is a force limit. */
  double linear_motor_max_force = 0.0;
  double angular_motor_max_force = 0.0;

  RigidWorld *world = nullptr;
  /* Multipliers of the current substep: the locked and limited axes, then each spring. */
  double linear_lambda = 0.0;
  double angular_lambda = 0.0;
  std::array<double, 6> spring_lambdas = {};

  /** Build the frames from a world-space pivot and orientation and the bodies' poses. */
  void set_frames(const double3 &pivot, const Rotation &orientation);
  /** Make the current relative pose the springs' rest pose. */
  void set_equilibrium();
};

/** A point on one body's surface that touches, or may touch, another body this step. */
struct Contact {
  /** The point is on \a a, the surface it touches on \a b. */
  RigidBody *a;
  RigidBody *b;
  /** In \a a's frame, with how far around it \a a reaches. */
  double3 local;
  double radius;
  /** Which side of a mesh surface the point is on. */
  double side;
  double friction;
  double restitution;
  double lambda_normal = 0.0;
  double lambda_tangent = 0.0;
  /* From the last projection that touched. */
  double3 normal = double3(0);
  double3 arm_a = double3(0);
  double3 arm_b = double3(0);
  /** The outward direction of \a a's surface at the point, in its frame, or zero. */
  double3 local_normal = double3(0);
  /** How deep the point may stay this step, for bodies that overlapped before it. */
  double allowed_overlap = 0.0;
};

/** Analytic contact geometry without host pointers. */
struct ContactShape {
  ShapeType type;
  double3 half_extents;
  double radius, half_height, skin, face_tolerance;
  Span<double4> planes;
  int thin_axis;
  double thin_center, thin_half;
};
bool contact_shape(const RigidBody &body, ContactShape &shape);

struct RigidWorld {
  Device *device = nullptr;
  double3 gravity = double3(0.0, 0.0, -9.81);
  /** Position passes per step. */
  int iterations = 10;
  Vector<RigidBody *> bodies;
  Vector<RigidJoint *> joints;

  RigidWorld();
  ~RigidWorld();

  void add_body(RigidBody &body);
  void remove_body(RigidBody &body);
  void add_joint(RigidJoint &joint);
  void remove_joint(RigidJoint &joint);
  /** Never let these two bodies touch, as if a joint between them disabled its collisions. */
  void ignore_pair(const RigidBody &a, const RigidBody &b);
  /** Rebuilt before each tick from the surviving breakable attachments. */
  Vector<std::pair<const RigidBody *, const RigidBody *>> bound_pairs;

  /** Advance every body by one substep of \a dt seconds. */
  void step(double dt);

  /* The parts of a step, so that a world of deformable bodies can interleave its own passes:
   * integrate and find contacts, project joints and contacts once per pass, then derive and
   * correct the velocities. */
  void begin_step(double dt);
  void solve_pass(double dt);
  void end_step(double dt);
  /* The two halves of #end_step, for velocity passes of the deformable bodies in between. */
  void end_velocities(double dt);
  void finish_step(double dt);

  /**
   * Sweep \a body's shape along a straight line from \a start to \a end, keeping its rotation.
   * \return Whether it hits another body, and where it stops.
   */
  bool sweep(const RigidBody &body,
             const double3 &start,
             const double3 &end,
             double3 &r_location,
             double3 &r_hit_point,
             double3 &r_normal) const;

 private:
  Vector<Contact> contacts_;
  Vector<std::pair<const RigidBody *, const RigidBody *>> ignored_;
  void find_contacts(double dt);
  void solve_velocities(double dt);
  void update_sleep(double dt);
};

/**
 * The same at the body's pose at the start of the current step, to tell which side of a mesh
 * or flat shape a point came from.
 */
double previous_surface_distance(const RigidBody &body,
                                 const double3 &point,
                                 double &side,
                                 double3 &r_normal);

/**
 * Signed distance from a world-space point to the body's collision surface, with the outward
 * normal there. Meshes and flat shapes have two sides: \a side keeps a point on the side it
 * came from, and 0 picks the side it is on. The body's geometry must be up to date.
 */
double surface_distance(const RigidBody &body, const double3 &point, double &side, double3 &r_normal);
/** Points on the body's surface in its frame, and how far around each the body reaches. */
Span<double3> surface_points(const RigidBody &body);
Span<double> surface_point_radii(const RigidBody &body);
/** The radius around the body's origin that holds its collision surface. */
double reach(const RigidBody &body);
/** Move a body that the solver moves this step by a positional impulse at a world offset. */
void apply_position_impulse(RigidBody &body, const double3 &impulse, const double3 &arm);
/** Change a body's velocities by an impulse at a world offset. */
void apply_velocity_impulse(RigidBody &body, const double3 &impulse, const double3 &arm);
/** The velocity of the body's point at a world offset from its center. */
double3 velocity_at(const RigidBody &body, const double3 &arm);

}  // namespace blender::xpbd::rigid

/** The solver's body and joint behind the handles of the rigid body API. */
bool RB_xpbd_used_cuda(const rbDynamicsWorld *world);
void RB_xpbd_set_cuda(rbDynamicsWorld *world, bool enabled);
blender::xpbd::rigid::RigidBody &RB_xpbd_body(rbRigidBody *body);
blender::xpbd::rigid::RigidJoint &RB_xpbd_joint(rbConstraint *constraint);
