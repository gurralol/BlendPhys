/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/** \file
 * \ingroup sim
 *
 * Rigid bodies and joints for the XPBD solver, after Müller et al., "Detailed Rigid Body
 * Simulation with Extended Position Based Dynamics". Constraints move bodies by positional and
 * angular corrections weighted by their generalized inverse masses, and velocities come from
 * the motion of each substep. Bodies with zero inverse mass follow their targets only.
 */

#include <memory>

#include "BLI_array.hh"
#include "BLI_math_matrix_types.hh"
#include "BLI_math_vector_types.hh"
#include "BLI_span.hh"

namespace blender::xpbd::rigid {

struct RigidBody;
struct RigidJoint;
struct Contact;

/** Synchronous boundaries with the ordered rigid solver. A failed operation
 * leaves its inputs untouched so the host can solve the same pass. */
class Device {
 public:
  virtual ~Device() = default;
  /** A device can be allocated before its first successful rigid pass. */
  bool executed = false;
  bool failed = false;
  virtual bool integrate(Span<RigidBody *> bodies, const double3 &gravity, double dt) = 0;
  virtual bool project(Span<RigidBody *> bodies,
                       Span<RigidJoint *> joints,
                       MutableSpan<Contact> contacts,
                       double dt) = 0;
  virtual bool solve_coupling(Span<double> matrix, MutableSpan<double> impulses) = 0;
};

std::unique_ptr<Device> create_cuda_device();

/** A rotation as a unit quaternion. */
struct Rotation {
  double w = 1.0;
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
};

Rotation operator*(const Rotation &a, const Rotation &b);
Rotation conjugate(const Rotation &q);
Rotation normalize(const Rotation &q);
double3 rotate(const Rotation &q, const double3 &v);
/** The rotation of an orthonormal matrix with positive determinant. */
Rotation from_matrix(const double3x3 &matrix);
double3x3 to_matrix(const Rotation &q);
/** The rotation vector (axis times angle, at most pi) that turns \a from into \a to. */
double3 rotation_vector(const Rotation &from, const Rotation &to);
/** Turn \a q by the rotation vector \a v, to first order, and normalize. */
Rotation turn(const Rotation &q, const double3 &v);
/** Turn \a q by the rotation vector \a v exactly: by its length, about its direction. */
Rotation turn_exactly(const Rotation &q, const double3 &v);
/** Spherical interpolation along the shorter arc. */
Rotation slerp(const Rotation &a, const Rotation &b, double factor);

/** A rigid body: the world-space center of mass and orientation, and their velocities. */
struct Body {
  double3 position = double3(0);
  Rotation rotation;
  double3 velocity = double3(0);
  double3 angular_velocity = double3(0);
  /** Zero for a body that only follows its targets. */
  double inverse_mass = 0.0;
  /** Inverse principal moments of inertia about the center of mass, in the body frame. */
  double3 inverse_inertia = double3(0);

  double3 previous_position = double3(0);
  Rotation previous_rotation;

  bool is_dynamic() const
  {
    return inverse_mass > 0.0;
  }
  /** The world-space position of a point given in the body frame. */
  double3 to_world(const double3 &local) const;
  /** The inverse inertia applied to a world-space vector. */
  double3 apply_inverse_inertia(const double3 &v) const;
  /** Generalized inverse mass of a correction along \a normal at the world offset \a arm. */
  double positional_weight(const double3 &arm, const double3 &normal) const;
  /** Generalized inverse mass of a rotation about the unit \a axis. */
  double angular_weight(const double3 &axis) const;
};

/** Mass properties of a solid capsule (a cylinder with hemispherical ends) along its Y axis. */
void set_capsule_mass(Body &body, double mass, double length, double radius);

/**
 * The angular velocity of \a body after \a dt of spinning freely. Its angular momentum stays,
 * so the angular velocity turns in a body spinning about a tilted axis (the gyroscopic torque).
 * Solved with the midpoint rule, which keeps the spin's energy and angular momentum exactly.
 */
double3 spin_freely(const Body &body, double dt);
/** Remember the state, then integrate gravity and the velocities over one substep. */
void integrate(Body &body, const double3 &gravity, double dt);
/** Derive the velocities from this substep's motion, then keep \a decay of them. */
void update_velocities(Body &body, double dt, double decay);


/**
 * Move the point at world offset \a arm_a of \a a by \a delta, and the point at \a arm_b of
 * \a b the opposite way, by their generalized inverse masses. \a b may be null for the world.
 * \param compliance: Already divided by the squared substep length.
 * \param lambda: The constraint's accumulated multiplier for this substep.
 */
void correct_position(Body &a,
                      const double3 &arm_a,
                      Body *b,
                      const double3 &arm_b,
                      const double3 &delta,
                      double compliance,
                      double &lambda);
/** Turn \a a by the rotation vector \a rotation and \a b the opposite way, as above. */
void correct_rotation(
    Body &a, Body *b, const double3 &rotation, double compliance, double &lambda);

/** A body's frame and the reference it is jointed to: another body, or a kinematic target. */
struct JointFrame {
  /** Null for a world-space target. */
  Body *body = nullptr;
  /** In the body frame, or in world space without a body. */
  double3 point = double3(0);
  /** The rotation of the joint frame relative to the body, or in world space without one. */
  Rotation rotation;

  double3 world_point() const;
  Rotation world_rotation() const;
};

/** Normalized compliance like the solver's pins: at 60 Hz, \a strength is the fraction of an
 * isolated error that one step corrects. One is rigid. */
double strength_compliance(double strength, double weight, double inverse_dt_squared);

/** Hold the joint points of \a a and \a b together (a ball joint). */
void solve_ball(Body &a, const JointFrame &frame_a, const JointFrame &b, double &lambda);

/** A ball joint between the point of #a, which has a body, and the point of #b. */
struct BallJoint {
  JointFrame a;
  JointFrame b;
};

/**
 * A spring that turns the body of #a toward the orientation of its joint frame matching
 * #target, with a normalized #strength. Used to make a bone follow its animation.
 */
struct FollowSpring {
  JointFrame a;
  JointFrame target;
  double strength;
  /** The body's inverse moment of inertia at #spring_reference_mass, see #spring_weight. */
  double load_weight;
  /** The spring's angular impulse summed over the current step. Zero it at each step. */
  double3 *impulse_sum;
};

/**
 * Hold the points of all \a joints together, and turn the bodies of \a springs toward their
 * targets, at once. The joints and springs that share a moving body are solved as one linear
 * system. One after another, a light bone holding a heavy one converges slowly across the mass
 * ratio, and a stiff spring turning a bone about its center fights the joint at its head.
 */
void solve_joints(Span<BallJoint> joints,
                  Span<FollowSpring> springs,
                  double inverse_dt_squared,
                  Device *device = nullptr);

/** The mass, in kilograms, that a follow spring's strength is tuned for. */
constexpr double spring_reference_mass = 0.5;

/**
 * What a follow spring's strength is relative to: the inverse moment of inertia across \a body
 * as if it weighed #spring_reference_mass. The spring is then a real spring, of a strength that
 * doesn't change with the body's mass: a heavier bone sags further and swings slower, and weighs
 * down the bones holding it.
 */
double spring_weight(const Body &body);

/** Swing about the head of a single bone, with inertia measured at that pivot. */
double swing_strength(double frequency);
double swing_damping(double frequency, double ratio);
double swing_weight(const Body &body, double length, bool use_frequency);

void solve_twist_limit(
    Body &a, const JointFrame &frame_a, const JointFrame &b, double max_twist, double &lambda);

/**
 * Slow \a body's motion relative to its animated motion, as if a damper held it to its animated
 * pose: the body's swinging dies out, while what the animation carries it along with goes on.
 * \param decay: The share of its relative motion that the body keeps, whatever its mass.
 */
void damp_swing(Body &body,
                const double3 &animated_velocity,
                const double3 &animated_turning,
                double decay);

/**
 * Keep the angle between the Y axes of the two joint frames at most \a max_angle (a swing
 * limit). Does nothing for a limit of pi or more.
 */
void solve_swing_limit(
    Body &a, const JointFrame &frame_a, const JointFrame &b, double max_angle, double &lambda);

/**
 * A hinge: keep the X axes of the two joint frames aligned, and the rotation about it between
 * \a min_angle and \a max_angle.
 */
void solve_hinge(Body &a,
                 const JointFrame &frame_a,
                 const JointFrame &b,
                 double min_angle,
                 double max_angle,
                 double &align_lambda,
                 double &limit_lambda);

/** A capsule: a segment from \a start to \a end in the body frame, with a radius. */
struct Capsule {
  Body *body = nullptr;
  double3 start = double3(0);
  double3 end = double3(0);
  double radius = 0.0;
};

/** Push two overlapping capsules apart, by their generalized inverse masses. */
void solve_capsules(const Capsule &a, const Capsule &b);

/** Push a capsule out of a triangle that is \a thickness thick. The triangle doesn't move. */
void solve_capsule_triangle(const Capsule &capsule,
                            const double3 &t0,
                            const double3 &t1,
                            const double3 &t2,
                            double thickness);

/** The closest points of two segments, as parameters along each. */
void closest_segment_parameters(const double3 &p0,
                                const double3 &p1,
                                const double3 &q0,
                                const double3 &q1,
                                double &r_s,
                                double &r_t);

}  // namespace blender::xpbd::rigid
