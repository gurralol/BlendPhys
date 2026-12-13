/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup sim
 *
 * Blender's rigid body API (`RBI_api.h`) on the unified XPBD rigid body world, in place of
 * Bullet. The rigid body code of the kernel, its RNA and its operators call these functions.
 * Only the convex hull of a mesh is still computed by Bullet's hull code, as Blender's Convex
 * Hull node and operator do.
 */

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "BLI_math_vector.hh"
#include "BLI_vector.hh"

#include "RBI_api.h"
#include "RBI_hull_api.h"

#include "SIM_xpbd_rigid_world.hh"

using namespace blender;
using namespace blender::xpbd::rigid;

struct rbDynamicsWorld {
  std::unique_ptr<Device> device;
  bool cuda_requested = false;
  RigidWorld world;
};

struct rbRigidBody : RigidBody {};

struct rbMeshData {
  Vector<double3> vertices;
  Vector<int3> triangles;
};

struct rbCollisionShape {
  Shape shape;
  /** Owned children of a compound shape. */
  Vector<rbCollisionShape *> children;
};

struct rbConstraint : RigidJoint {};

RigidBody &RB_xpbd_body(rbRigidBody *body)
{
  return *body;
}

RigidJoint &RB_xpbd_joint(rbConstraint *constraint)
{
  return *constraint;
}

static double3 to_double3(const float v[3])
{
  return double3(v[0], v[1], v[2]);
}

static void copy_to_float3(float r[3], const double3 &v)
{
  r[0] = float(v.x);
  r[1] = float(v.y);
  r[2] = float(v.z);
}

/** Blender stores quaternions as W, X, Y, Z. */
static Rotation to_rotation(const float q[4])
{
  return normalize(Rotation{q[0], q[1], q[2], q[3]});
}

/* -------------------------------------------------------------------- */
/** \name Dynamics World
 * \{ */

rbDynamicsWorld *RB_dworld_new(const float gravity[3])
{
  rbDynamicsWorld *world = new rbDynamicsWorld;
  world->world.gravity = to_double3(gravity);
  return world;
}

bool RB_xpbd_used_cuda(const rbDynamicsWorld *world)
{
  return world->device && world->device->executed && !world->device->failed;
}

void RB_xpbd_set_cuda(rbDynamicsWorld *world, const bool enabled)
{
  if (world->cuda_requested == enabled) {
    return;
  }
  world->cuda_requested = enabled;
  world->device = enabled ? create_cuda_device() : nullptr;
  world->world.device = world->device.get();
}

void RB_dworld_delete(rbDynamicsWorld *world)
{
  delete world;
}

void RB_dworld_get_gravity(rbDynamicsWorld *world, float g_out[3])
{
  copy_to_float3(g_out, world->world.gravity);
}

void RB_dworld_set_gravity(rbDynamicsWorld *world, const float g_in[3])
{
  world->world.gravity = to_double3(g_in);
}

void RB_dworld_set_solver_iterations(rbDynamicsWorld *world, int num_solver_iterations)
{
  world->world.iterations = std::max(num_solver_iterations, 1);
}

void RB_dworld_set_split_impulse(rbDynamicsWorld * /*world*/, int /*split_impulse*/)
{
  /* Position based contacts never add the energy that split impulses avoid. */
}

void RB_dworld_step_simulation(rbDynamicsWorld *world,
                               float timeStep,
                               int maxSubSteps,
                               float timeSubStep)
{
  if (maxSubSteps <= 0 || timeSubStep <= 0.0f) {
    world->world.step(timeStep);
    return;
  }
  const int steps = std::clamp(int(std::lround(timeStep / timeSubStep)), 1, maxSubSteps);
  for (int i = 0; i < steps; i++) {
    world->world.step(timeSubStep);
  }
}

void RB_dworld_export(rbDynamicsWorld * /*world*/, const char *filename)
{
  fprintf(stderr,
          "Rigid body export to \"%s\" skipped: Bullet files need the Bullet solver\n",
          filename);
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Rigid Bodies
 * \{ */

void RB_dworld_add_body(rbDynamicsWorld *world, rbRigidBody *object, int col_groups)
{
  object->collision_groups = col_groups;
  world->world.add_body(*object);
}

void RB_dworld_remove_body(rbDynamicsWorld *world, rbRigidBody *object)
{
  world->world.remove_body(*object);
}

void RB_world_convex_sweep_test(rbDynamicsWorld *world,
                                rbRigidBody *object,
                                const float loc_start[3],
                                const float loc_end[3],
                                float v_location[3],
                                float v_hitpoint[3],
                                float v_normal[3],
                                int *r_hit)
{
  if (!object->shape || object->shape->type == ShapeType::Mesh ||
      object->shape->type == ShapeType::Compound)
  {
    /* Like Bullet, only convex shapes sweep. */
    *r_hit = -2;
    return;
  }
  object->update_geometry();
  double3 location, hit_point, normal;
  if (world->world.sweep(
          *object, to_double3(loc_start), to_double3(loc_end), location, hit_point, normal))
  {
    *r_hit = 1;
    copy_to_float3(v_location, location);
    copy_to_float3(v_hitpoint, hit_point);
    copy_to_float3(v_normal, normal);
  }
  else {
    *r_hit = 0;
  }
}

rbRigidBody *RB_body_new(rbCollisionShape *shape, const float loc[3], const float rot[4])
{
  rbRigidBody *object = new rbRigidBody;
  object->shape = shape ? &shape->shape : nullptr;
  object->state.position = to_double3(loc);
  object->state.rotation = to_rotation(rot);
  object->state.previous_position = object->state.position;
  object->state.previous_rotation = object->state.rotation;
  return object;
}

void RB_body_delete(rbRigidBody *object)
{
  if (RigidWorld *world = object->world) {
    /* Joints can't outlive their bodies in the world. */
    for (int64_t i = world->joints.size() - 1; i >= 0; i--) {
      RigidJoint *joint = world->joints[i];
      if (joint->a == object || joint->b == object) {
        world->remove_joint(*joint);
      }
    }
    world->remove_body(*object);
  }
  delete object;
}

void RB_body_set_type(rbRigidBody *object, int /*type*/, float mass)
{
  object->set_mass(mass);
}

void RB_body_set_collision_shape(rbRigidBody *object, rbCollisionShape *shape)
{
  object->shape = shape ? &shape->shape : nullptr;
}

float RB_body_get_mass(rbRigidBody *object)
{
  return float(object->mass);
}

void RB_body_set_mass(rbRigidBody *object, float value)
{
  object->set_mass(value);
}

float RB_body_get_friction(rbRigidBody *object)
{
  return float(object->friction);
}

void RB_body_set_friction(rbRigidBody *object, float value)
{
  object->friction = value;
}

float RB_body_get_restitution(rbRigidBody *object)
{
  return float(object->restitution);
}

void RB_body_set_restitution(rbRigidBody *object, float value)
{
  object->restitution = value;
}

float RB_body_get_linear_damping(rbRigidBody *object)
{
  return float(object->linear_damping);
}

void RB_body_set_linear_damping(rbRigidBody *object, float value)
{
  object->linear_damping = value;
}

float RB_body_get_angular_damping(rbRigidBody *object)
{
  return float(object->angular_damping);
}

void RB_body_set_angular_damping(rbRigidBody *object, float value)
{
  object->angular_damping = value;
}

void RB_body_set_damping(rbRigidBody *object, float linear, float angular)
{
  object->linear_damping = linear;
  object->angular_damping = angular;
}

float RB_body_get_linear_sleep_thresh(rbRigidBody *object)
{
  return float(object->linear_sleep_threshold);
}

void RB_body_set_linear_sleep_thresh(rbRigidBody *object, float value)
{
  object->linear_sleep_threshold = value;
}

float RB_body_get_angular_sleep_thresh(rbRigidBody *object)
{
  return float(object->angular_sleep_threshold);
}

void RB_body_set_angular_sleep_thresh(rbRigidBody *object, float value)
{
  object->angular_sleep_threshold = value;
}

void RB_body_set_sleep_thresh(rbRigidBody *object, float linear, float angular)
{
  object->linear_sleep_threshold = linear;
  object->angular_sleep_threshold = angular;
}

void RB_body_get_linear_velocity(rbRigidBody *object, float v_out[3])
{
  copy_to_float3(v_out, object->state.velocity);
}

void RB_body_set_linear_velocity(rbRigidBody *object, const float v_in[3])
{
  object->state.velocity = to_double3(v_in);
}

void RB_body_get_angular_velocity(rbRigidBody *object, float v_out[3])
{
  copy_to_float3(v_out, object->state.angular_velocity);
}

void RB_body_set_angular_velocity(rbRigidBody *object, const float v_in[3])
{
  object->state.angular_velocity = to_double3(v_in);
}

void RB_body_set_linear_factor(rbRigidBody *object, float x, float y, float z)
{
  object->linear_factor = double3(x, y, z);
}

void RB_body_set_angular_factor(rbRigidBody *object, float x, float y, float z)
{
  object->angular_factor = double3(x, y, z);
}

void RB_body_set_kinematic_state(rbRigidBody *object, int kinematic)
{
  object->kinematic = kinematic != 0;
}

/* Bullet's activation states. */
enum {
  ACTIVE_TAG = 1,
  ISLAND_SLEEPING = 2,
  DISABLE_DEACTIVATION = 4,
};

int RB_body_get_activation_state(rbRigidBody *object)
{
  if (object->sleeping) {
    return ISLAND_SLEEPING;
  }
  return object->use_deactivation ? ACTIVE_TAG : DISABLE_DEACTIVATION;
}

void RB_body_set_activation_state(rbRigidBody *object, int use_deactivation)
{
  object->use_deactivation = use_deactivation != 0;
  object->sleeping = false;
  object->still_time = 0.0;
}

void RB_body_activate(rbRigidBody *object)
{
  object->sleeping = false;
  object->still_time = 0.0;
}

void RB_body_deactivate(rbRigidBody *object)
{
  /* Bullet ignores this for a body that may never sleep. */
  if (object->use_deactivation) {
    object->sleeping = true;
    object->state.velocity = double3(0);
    object->state.angular_velocity = double3(0);
  }
}

void RB_body_get_transform_matrix(rbRigidBody *object, float m_out[4][4])
{
  const Body &state = object->state;
  for (int i = 0; i < 3; i++) {
    double3 axis(0);
    axis[i] = 1.0;
    copy_to_float3(m_out[i], rotate(state.rotation, axis));
    m_out[i][3] = 0.0f;
  }
  copy_to_float3(m_out[3], state.position);
  m_out[3][3] = 1.0f;
}

void RB_body_set_loc_rot(rbRigidBody *object, const float loc[3], const float rot[4])
{
  /* Like Bullet's motion state, this only moves bodies that the solver doesn't. */
  if (object->world && !object->kinematic && object->mass > 0.0) {
    return;
  }
  object->state.position = to_double3(loc);
  object->state.rotation = to_rotation(rot);
  if (!object->world) {
    object->state.previous_position = object->state.position;
    object->state.previous_rotation = object->state.rotation;
  }
}

void RB_body_set_scale(rbRigidBody *object, const float scale[3])
{
  object->scale = to_double3(scale);
}

void RB_body_get_position(rbRigidBody *object, float v_out[3])
{
  copy_to_float3(v_out, object->state.position);
}

void RB_body_get_orientation(rbRigidBody *object, float v_out[4])
{
  const Rotation &q = object->state.rotation;
  v_out[0] = float(q.w);
  v_out[1] = float(q.x);
  v_out[2] = float(q.y);
  v_out[3] = float(q.z);
}

void RB_body_get_scale(rbRigidBody *object, float v_out[3])
{
  copy_to_float3(v_out, object->scale);
}

void RB_body_apply_central_force(rbRigidBody *object, const float v_in[3])
{
  object->force += to_double3(v_in);
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Collision Shapes
 * \{ */

static rbCollisionShape *new_shape(const ShapeType type)
{
  rbCollisionShape *shape = new rbCollisionShape;
  shape->shape.type = type;
  return shape;
}

rbCollisionShape *RB_shape_new_box(float x, float y, float z)
{
  rbCollisionShape *shape = new_shape(ShapeType::Box);
  shape->shape.half_extents = double3(x, y, z);
  return shape;
}

rbCollisionShape *RB_shape_new_sphere(float radius)
{
  rbCollisionShape *shape = new_shape(ShapeType::Sphere);
  shape->shape.radius = radius;
  return shape;
}

rbCollisionShape *RB_shape_new_capsule(float radius, float height)
{
  /* The height is the distance between the centers of the caps. */
  rbCollisionShape *shape = new_shape(ShapeType::Capsule);
  shape->shape.radius = radius;
  shape->shape.height = height;
  return shape;
}

rbCollisionShape *RB_shape_new_cone(float radius, float height)
{
  rbCollisionShape *shape = new_shape(ShapeType::Cone);
  shape->shape.radius = radius;
  shape->shape.height = height;
  return shape;
}

rbCollisionShape *RB_shape_new_cylinder(float radius, float height)
{
  /* Bullet takes the half height here. */
  rbCollisionShape *shape = new_shape(ShapeType::Cylinder);
  shape->shape.radius = radius;
  shape->shape.height = 2.0 * height;
  return shape;
}

rbCollisionShape *RB_shape_new_convex_hull(
    const float *verts, int stride, int count, float margin, bool *can_embed)
{
  rbCollisionShape *shape = new_shape(ShapeType::ConvexHull);
  Shape &hull = shape->shape;
  Vector<float3> points(count);
  for (int i = 0; i < count; i++) {
    const float *v = reinterpret_cast<const float *>(reinterpret_cast<const char *>(verts) +
                                                     i * stride);
    points[i] = float3(v[0], v[1], v[2]);
  }
  plConvexHull computed = count > 0 ?
                              plConvexHullCompute(reinterpret_cast<float(*)[3]>(points.data()),
                                                  count) :
                              nullptr;
  if (computed) {
    const int vertices_num = plConvexHullNumVertices(computed);
    for (int i = 0; i < vertices_num; i++) {
      float co[3];
      int original;
      plConvexHullGetVertex(computed, i, co, &original);
      hull.vertices.append(double3(co[0], co[1], co[2]));
    }
    const int faces_num = plConvexHullNumFaces(computed);
    for (int i = 0; i < faces_num; i++) {
      Vector<int> face(plConvexHullGetFaceSize(computed, i));
      plConvexHullGetFaceVertices(computed, i, face.data());
      hull.faces.append(std::move(face));
    }
    plConvexHullDelete(computed);
  }
  else {
    for (const float3 &p : points) {
      hull.vertices.append(double3(p));
    }
  }
  /* Bullet shrinks a hull by the margin and adds it back around it, when there is room. */
  double3 min(1e300), max(-1e300);
  for (const double3 &v : hull.vertices) {
    min = blender::math::min(min, v);
    max = blender::math::max(max, v);
  }
  const double3 size = max - min;
  const bool fits = !hull.faces.is_empty() &&
                    std::min({size.x, size.y, size.z}) > 2.0 * double(margin);
  if (can_embed) {
    *can_embed = fits || margin <= 0.0f;
  }
  hull.embedded_margin = fits ? double(margin) : 0.0;
  hull.margin = margin;
  return shape;
}

rbMeshData *RB_trimesh_data_new(int num_tris, int num_verts)
{
  rbMeshData *mesh = new rbMeshData;
  mesh->vertices.resize(num_verts, double3(0));
  mesh->triangles.resize(num_tris, int3(0));
  return mesh;
}

void RB_trimesh_add_vertices(rbMeshData *mesh, float *vertices, int num_verts, int vert_stride)
{
  for (int i = 0; i < num_verts && i < mesh->vertices.size(); i++) {
    const float *v = reinterpret_cast<const float *>(reinterpret_cast<const char *>(vertices) +
                                                     i * vert_stride);
    mesh->vertices[i] = double3(v[0], v[1], v[2]);
  }
}

void RB_trimesh_add_triangle_indices(
    rbMeshData *mesh, int num, int index0, int index1, int index2)
{
  if (num >= 0 && num < mesh->triangles.size()) {
    mesh->triangles[num] = int3(index0, index1, index2);
  }
}

void RB_trimesh_finish(rbMeshData * /*mesh*/) {}

static rbCollisionShape *new_mesh_shape(rbMeshData *mesh)
{
  rbCollisionShape *shape = new_shape(ShapeType::Mesh);
  shape->shape.vertices = std::move(mesh->vertices);
  shape->shape.triangles = std::move(mesh->triangles);
  /* Like Bullet, the shape takes over the mesh data. */
  delete mesh;
  return shape;
}

rbCollisionShape *RB_shape_new_trimesh(rbMeshData *mesh)
{
  return new_mesh_shape(mesh);
}

rbCollisionShape *RB_shape_new_gimpact_mesh(rbMeshData *mesh)
{
  return new_mesh_shape(mesh);
}

rbCollisionShape *RB_shape_new_compound()
{
  return new_shape(ShapeType::Compound);
}

void RB_compound_add_child_shape(rbCollisionShape *parentShape,
                                 rbCollisionShape *shape,
                                 const float loc[3],
                                 const float rot[4])
{
  parentShape->children.append(shape);
  parentShape->shape.children.append({&shape->shape, to_double3(loc), to_rotation(rot)});
  parentShape->shape.version++;
}

void RB_shape_delete(rbCollisionShape *shape)
{
  for (rbCollisionShape *child : shape->children) {
    RB_shape_delete(child);
  }
  delete shape;
}

float RB_shape_get_margin(rbCollisionShape *shape)
{
  return float(shape->shape.margin);
}

void RB_shape_set_margin(rbCollisionShape *shape, float value)
{
  shape->shape.margin = value;
  shape->shape.version++;
}

void RB_shape_trimesh_update(rbCollisionShape *shape,
                             const float *vertices,
                             int num_verts,
                             int vert_stride,
                             const float /*min*/[3],
                             const float /*max*/[3])
{
  Shape &mesh = shape->shape;
  if (mesh.type != ShapeType::Mesh || num_verts != mesh.vertices.size()) {
    return;
  }
  for (int i = 0; i < num_verts; i++) {
    const float *v = reinterpret_cast<const float *>(reinterpret_cast<const char *>(vertices) +
                                                     i * vert_stride);
    mesh.vertices[i] = double3(v[0], v[1], v[2]);
  }
  mesh.version++;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Constraints
 * \{ */

void RB_dworld_add_constraint(rbDynamicsWorld *world, rbConstraint *con, int disable_collisions)
{
  con->disable_collisions = disable_collisions != 0;
  world->world.add_joint(*con);
}

void RB_dworld_remove_constraint(rbDynamicsWorld *world, rbConstraint *con)
{
  world->world.remove_joint(*con);
}

/** Free axes are lower above upper, locked ones equal. */
static void set_axes(rbConstraint &con, const char *pattern)
{
  for (int i = 0; i < 6; i++) {
    con.axes[i].lower = 0.0;
    con.axes[i].upper = pattern[i] == 'f' ? -1.0 : 0.0;
  }
}

static rbConstraint *new_constraint(const JointType type,
                                    const float pivot[3],
                                    const float orn[4],
                                    rbRigidBody *rb1,
                                    rbRigidBody *rb2,
                                    const char *axes)
{
  rbConstraint *con = new rbConstraint;
  con->type = type;
  con->a = rb1;
  con->b = rb2;
  con->set_frames(to_double3(pivot), orn ? to_rotation(orn) : Rotation());
  set_axes(*con, axes);
  return con;
}

rbConstraint *RB_constraint_new_point(const float pivot[3], rbRigidBody *rb1, rbRigidBody *rb2)
{
  return new_constraint(JointType::Point, pivot, nullptr, rb1, rb2, "lllfff");
}

rbConstraint *RB_constraint_new_fixed(float pivot[3],
                                      float orn[4],
                                      rbRigidBody *rb1,
                                      rbRigidBody *rb2)
{
  return new_constraint(JointType::Fixed, pivot, orn, rb1, rb2, "llllll");
}

rbConstraint *RB_constraint_new_hinge(float pivot[3],
                                      float orn[4],
                                      rbRigidBody *rb1,
                                      rbRigidBody *rb2)
{
  /* Bullet's hinges turn about the Z axis of the constraint. */
  return new_constraint(JointType::Hinge, pivot, orn, rb1, rb2, "lllllf");
}

rbConstraint *RB_constraint_new_slider(float pivot[3],
                                       float orn[4],
                                       rbRigidBody *rb1,
                                       rbRigidBody *rb2)
{
  return new_constraint(JointType::Slider, pivot, orn, rb1, rb2, "flllll");
}

rbConstraint *RB_constraint_new_piston(float pivot[3],
                                       float orn[4],
                                       rbRigidBody *rb1,
                                       rbRigidBody *rb2)
{
  return new_constraint(JointType::Piston, pivot, orn, rb1, rb2, "fllfll");
}

rbConstraint *RB_constraint_new_6dof(float pivot[3],
                                     float orn[4],
                                     rbRigidBody *rb1,
                                     rbRigidBody *rb2)
{
  return new_constraint(JointType::Generic, pivot, orn, rb1, rb2, "llllll");
}

rbConstraint *RB_constraint_new_6dof_spring(float pivot[3],
                                            float orn[4],
                                            rbRigidBody *rb1,
                                            rbRigidBody *rb2)
{
  rbConstraint *con = new_constraint(JointType::GenericSpring, pivot, orn, rb1, rb2, "llllll");
  con->spring_damping_is_fraction = true;
  return con;
}

rbConstraint *RB_constraint_new_6dof_spring2(float pivot[3],
                                             float orn[4],
                                             rbRigidBody *rb1,
                                             rbRigidBody *rb2)
{
  return new_constraint(JointType::GenericSpring, pivot, orn, rb1, rb2, "llllll");
}

rbConstraint *RB_constraint_new_motor(float pivot[3],
                                      float orn[4],
                                      rbRigidBody *rb1,
                                      rbRigidBody *rb2)
{
  return new_constraint(JointType::Motor, pivot, orn, rb1, rb2, "ffffff");
}

void RB_constraint_delete(rbConstraint *con)
{
  if (con->world) {
    con->world->remove_joint(*con);
  }
  delete con;
}

void RB_constraint_set_enabled(rbConstraint *con, int enabled)
{
  con->enabled = enabled != 0;
}

static void set_limit(rbConstraint &con, const int axis, const float lower, const float upper)
{
  con.axes[axis].lower = lower;
  con.axes[axis].upper = upper;
}

void RB_constraint_set_limits_hinge(rbConstraint *con, float lower, float upper)
{
  set_limit(*con, RB_LIMIT_ANG_Z, lower, upper);
}

void RB_constraint_set_limits_slider(rbConstraint *con, float lower, float upper)
{
  set_limit(*con, RB_LIMIT_LIN_X, lower, upper);
}

void RB_constraint_set_limits_piston(
    rbConstraint *con, float lin_lower, float lin_upper, float ang_lower, float ang_upper)
{
  set_limit(*con, RB_LIMIT_LIN_X, lin_lower, lin_upper);
  set_limit(*con, RB_LIMIT_ANG_X, ang_lower, ang_upper);
}

void RB_constraint_set_limits_6dof(rbConstraint *con, int axis, float lower, float upper)
{
  set_limit(*con, axis, lower, upper);
}

void RB_constraint_set_stiffness_6dof_spring(rbConstraint *con, int axis, float stiffness)
{
  con->axes[axis].stiffness = stiffness;
}

void RB_constraint_set_damping_6dof_spring(rbConstraint *con, int axis, float damping)
{
  /* Zero is no damping and one is critical damping. */
  con->axes[axis].damping = std::clamp(damping, 0.0f, 1.0f);
}

void RB_constraint_set_spring_6dof_spring(rbConstraint *con, int axis, int enable)
{
  con->axes[axis].spring = enable != 0;
}

void RB_constraint_set_equilibrium_6dof_spring(rbConstraint *con)
{
  con->set_equilibrium();
}

void RB_constraint_set_limits_6dof_spring2(rbConstraint *con, int axis, float lower, float upper)
{
  set_limit(*con, axis, lower, upper);
}

void RB_constraint_set_stiffness_6dof_spring2(rbConstraint *con, int axis, float stiffness)
{
  con->axes[axis].stiffness = stiffness;
}

void RB_constraint_set_damping_6dof_spring2(rbConstraint *con, int axis, float damping)
{
  con->axes[axis].damping = std::max(damping, 0.0f);
}

void RB_constraint_set_spring_6dof_spring2(rbConstraint *con, int axis, int enable)
{
  con->axes[axis].spring = enable != 0;
}

void RB_constraint_set_equilibrium_6dof_spring2(rbConstraint *con)
{
  con->set_equilibrium();
}

void RB_constraint_set_enable_motor(rbConstraint *con, int enable_lin, int enable_ang)
{
  con->linear_motor = enable_lin != 0;
  con->angular_motor = enable_ang != 0;
}

void RB_constraint_set_max_impulse_motor(rbConstraint *con,
                                         float max_impulse_lin,
                                         float max_impulse_ang)
{
  con->linear_motor_max_force = max_impulse_lin;
  con->angular_motor_max_force = max_impulse_ang;
}

void RB_constraint_set_target_velocity_motor(rbConstraint *con,
                                             float velocity_lin,
                                             float velocity_ang)
{
  con->linear_motor_velocity = velocity_lin;
  con->angular_motor_velocity = velocity_ang;
}

void RB_constraint_set_solver_iterations(rbConstraint * /*con*/, int /*num_solver_iterations*/)
{
  /* Every joint is projected in each of the world's passes. */
}

void RB_constraint_set_breaking_threshold(rbConstraint *con, float threshold)
{
  con->breaking_threshold = threshold;
}

/** \} */
