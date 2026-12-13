/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * The jiggle solver step. It reads the animated matrices of the jiggle bones once their
 * constraint stacks are done, simulates the bones with the XPBD rigid body solver in world
 * space, and writes the result back before the bones' final matrices are made. A frame history
 * per armature replays the simulation when scrubbing and re-solves it after edits.
 */

#include <algorithm>
#include <cmath>
#include <cstring>
#include <iterator>
#include <map>
#include <memory>
#include <string>

#include "BLI_array.hh"
#include "BLI_kdopbvh.hh"
#include "BLI_listbase_iterator.hh"
#include "BLI_map.hh"
#include "BLI_math_matrix_c.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_vector_c.hh"
#include "BLI_math_vector.hh"

#include "BKE_action.hh"
#include "BKE_armature.hh"
#include "BKE_armature_jiggle.hh"
#include "BKE_collision.h"
#include "BKE_modifier.hh"
#include "BKE_scene.hh"

#include "DEG_depsgraph.hh"
#include "DEG_depsgraph_query.hh"
#include "DEG_physics_mesh.hh"

#include "DNA_action_types.h"
#include "DNA_armature_types.h"
#include "DNA_constraint_types.h"
#include "DNA_modifier_types.h"
#include "DNA_object_force_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"

#include "SIM_xpbd_rigid.hh"

namespace blender {

namespace rigid = xpbd::rigid;

static bJiggleConstraint *jiggle_data(const bPoseChannel &pchan, const bool include_muted)
{
  for (const bConstraint &con : pchan.constraints) {
    if (con.type != CONSTRAINT_TYPE_JIGGLE || !con.data) {
      continue;
    }
    if (!include_muted && (con.flag & (CONSTRAINT_DISABLE | CONSTRAINT_OFF))) {
      continue;
    }
    return static_cast<bJiggleConstraint *>(con.data);
  }
  return nullptr;
}

static float jiggle_influence(const bPoseChannel &pchan)
{
  for (const bConstraint &con : pchan.constraints) {
    if (con.type == CONSTRAINT_TYPE_JIGGLE && !(con.flag & (CONSTRAINT_DISABLE | CONSTRAINT_OFF)))
    {
      return std::clamp(con.enforce, 0.0f, 1.0f);
    }
  }
  return 0.0f;
}

static JiggleWorldFn world_fn = nullptr;

void BKE_pose_jiggle_set_world_fn(JiggleWorldFn fn)
{
  world_fn = fn;
}

bool BKE_pose_jiggle_uses_world(const Object &object)
{
  if (!object.pose) {
    return false;
  }
  for (const bPoseChannel &pchan : object.pose->chanbase) {
    const bJiggleConstraint *data = jiggle_data(pchan, false);
    if (data && (data->flag & JIGGLE_USE_WORLD)) {
      return true;
    }
  }
  return false;
}

Vector<JiggleBone> BKE_pose_jiggle_bones(Object &object)
{
  Vector<JiggleBone> result;
  Map<const bPoseChannel *, int> index;
  for (bPoseChannel *pchan : BKE_pose_jiggle_moved_bones(object)) {
    const bJiggleConstraint *data = jiggle_data(*pchan, false);
    if (!data) {
      continue;
    }
    const int parent = pchan->parent ? index.lookup_default(pchan->parent, -1) : -1;
    index.add(pchan, result.size());
    result.append({pchan, data, parent});
  }
  return result;
}

bool BKE_pose_has_jiggle_bones(const Object &object)
{
  if (!object.pose) {
    return false;
  }
  for (const bPoseChannel &pchan : object.pose->chanbase) {
    if (jiggle_data(pchan, true)) {
      return true;
    }
  }
  return false;
}

Vector<bPoseChannel *> BKE_pose_jiggle_moved_bones(Object &object)
{
  Vector<bPoseChannel *> result;
  if (!object.pose) {
    return result;
  }
  for (bPoseChannel &pchan : object.pose->chanbase) {
    for (const bPoseChannel *bone = &pchan; bone; bone = bone->parent) {
      if (jiggle_data(*bone, true)) {
        result.append(&pchan);
        break;
      }
    }
  }
  /* Parents before children, whatever the order of the pose's channels. */
  const auto depth = [](const bPoseChannel *pchan) {
    int result = 0;
    for (; pchan->parent; pchan = pchan->parent) {
      result++;
    }
    return result;
  };
  std::stable_sort(result.begin(), result.end(), [&](const bPoseChannel *a, const bPoseChannel *b) {
    return depth(a) < depth(b);
  });
  return result;
}

bool BKE_pose_jiggle_collider_depends_on(const Object &collider, const Object &armature)
{
  for (const Object *parent = collider.parent; parent; parent = parent->parent) {
    if (parent == &armature) {
      return true;
    }
  }
  for (const ModifierData &md : collider.modifiers) {
    if (md.type == eModifierType_Armature &&
        reinterpret_cast<const ArmatureModifierData &>(md).object == &armature)
    {
      return true;
    }
  }
  return false;
}

namespace jiggle {

/** A rigid transform with the scale it had. */
struct Transform {
  double3 location = double3(0);
  rigid::Rotation rotation;
  double3 scale = double3(1);
};

static Transform decompose(const float4x4 &matrix)
{
  Transform result;
  double3x3 axes;
  for (const int i : IndexRange(3)) {
    const double3 axis = double3(float3(matrix[i].xyz()));
    result.scale[i] = math::length(axis);
    axes[i] = result.scale[i] > 0.0 ? axis / result.scale[i] : double3(0);
  }
  result.location = double3(float3(matrix.location()));
  result.rotation = rigid::from_matrix(axes);
  return result;
}

static float4x4 compose(const Transform &transform)
{
  const double3x3 axes = rigid::to_matrix(transform.rotation);
  float4x4 result = float4x4::identity();
  for (const int i : IndexRange(3)) {
    result[i] = float4(float3(axes[i] * transform.scale[i]), 0.0f);
  }
  result.location() = float3(transform.location);
  return result;
}

static Transform relative(const Transform &parent, const Transform &child)
{
  /* The child's rigid transform in the parent's frame, ignoring the parent's scale. */
  Transform result;
  const rigid::Rotation inverse = rigid::conjugate(parent.rotation);
  result.location = rigid::rotate(inverse, child.location - parent.location);
  result.rotation = inverse * child.rotation;
  result.scale = child.scale;
  return result;
}

static Transform apply(const Transform &parent, const Transform &local)
{
  Transform result;
  result.location = parent.location + rigid::rotate(parent.rotation, local.location);
  result.rotation = parent.rotation * local.rotation;
  result.scale = local.scale;
  return result;
}

static Transform interpolate(const Transform &a, const Transform &b, const double factor)
{
  Transform result;
  result.location = math::interpolate(a.location, b.location, factor);
  result.rotation = rigid::slerp(a.rotation, b.rotation, factor);
  result.scale = math::interpolate(a.scale, b.scale, factor);
  return result;
}

/** One Collision object as it was at a frame. Unchanged colliders share their sample. */
struct Collider {
  Array<double3> positions;
  std::shared_ptr<const Array<int3>> triangles;
  double thickness = 0.0;
};

/** What one frame of the rig gives the solver. */
struct Inputs {
  /** The animated world transforms of the bones the step moves, in their order. */
  Array<Transform> moved;
  /** The world transforms of the kinematic bones that jiggle bones collide with. */
  Array<Transform> obstacles;
  Vector<std::shared_ptr<const Collider>> colliders;

  bool operator==(const Inputs &other) const
  {
    if (this->moved.size() != other.moved.size() ||
        this->obstacles.size() != other.obstacles.size() ||
        this->colliders.as_span() != other.colliders.as_span())
    {
      return false;
    }
    const auto same = [](const Transform &a, const Transform &b) {
      return a.location == b.location && a.scale == b.scale && a.rotation.w == b.rotation.w &&
             a.rotation.x == b.rotation.x && a.rotation.y == b.rotation.y &&
             a.rotation.z == b.rotation.z;
    };
    for (const int i : this->moved.index_range()) {
      if (!same(this->moved[i], other.moved[i])) {
        return false;
      }
    }
    for (const int i : this->obstacles.index_range()) {
      if (!same(this->obstacles[i], other.obstacles[i])) {
        return false;
      }
    }
    return true;
  }
};

/** One jiggle bone, in the order of the moved bones. */
struct Bone {
  int moved_index;
  /** The parent's jiggle bone index, or -1 when the parent is kinematic. */
  int parent = -1;
  bJiggleConstraint settings;
  double length = 0.0;
  double radius = 0.0;
};

/** A kinematic bone that jiggle bones collide with. */
struct Obstacle {
  double length = 0.0;
  double radius = 0.0;
};

/** The simulated bodies of the jiggle bones at the end of a frame. */
struct State {
  Array<rigid::Body> bodies;
};

/** The layout and settings that a history was simulated with. */
struct Setup {
  Vector<std::string> moved;
  Vector<std::string> obstacles;
  Vector<Bone> bones;
  Vector<Obstacle> obstacle_shapes;
  /** Pairs of capsules that may touch: a jiggle bone, then a jiggle bone or -1 - obstacle. */
  Vector<int2> pairs;
  bool use_collision = false;
  bool cuda = false;
  bool preview = false;
  int steps = 1;
  double frame_seconds = 1.0 / 24.0;
  double3 gravity = double3(0);
  int start_frame = 1;

  /** Whether the recorded inputs still fit, though the settings may differ. */
  bool same_layout(const Setup &other) const
  {
    return this->moved == other.moved && this->obstacles == other.obstacles;
  }

  bool operator==(const Setup &other) const
  {
    if (cuda != other.cuda || preview != other.preview || !this->same_layout(other) ||
        this->bones.size() != other.bones.size() ||
        this->pairs != other.pairs || this->use_collision != other.use_collision ||
        this->steps != other.steps || this->frame_seconds != other.frame_seconds ||
        this->gravity != other.gravity || this->start_frame != other.start_frame)
    {
      return false;
    }
    for (const int i : this->bones.index_range()) {
      const Bone &a = this->bones[i], &b = other.bones[i];
      if (a.moved_index != b.moved_index || a.parent != b.parent || a.length != b.length ||
          a.radius != b.radius ||
          std::memcmp(&a.settings, &b.settings, sizeof(bJiggleConstraint)) != 0)
      {
        return false;
      }
    }
    for (const int i : this->obstacle_shapes.index_range()) {
      if (this->obstacle_shapes[i].length != other.obstacle_shapes[i].length ||
          this->obstacle_shapes[i].radius != other.obstacle_shapes[i].radius)
      {
        return false;
      }
    }
    return true;
  }
};

/** The frame history of one armature. */
struct History {
  Setup setup;
  std::unique_ptr<rigid::Device> device;
  std::map<int, Inputs> inputs;
  std::map<int, State> states;
};

/** The center of mass of a bone of the given length, in its own frame at its head. */
static double3 center(const double length)
{
  return double3(0.0, 0.5 * length, 0.0);
}

/** Whether the bone follows its animation exactly rather than being simulated. */
static bool follows_exactly(const Bone &bone)
{
  return bone.settings.stiffness >= 1.0f;
}

static rigid::Body rest_body(const Bone &bone, const Transform &animated)
{
  rigid::Body body;
  /* At full stiffness the bone follows its animation rigidly, so it moves kinematically. */
  rigid::set_capsule_mass(
      body, follows_exactly(bone) ? 0.0 : bone.settings.mass, bone.length, bone.radius);
  body.rotation = animated.rotation;
  body.position = animated.location + rigid::rotate(animated.rotation, center(bone.length));
  body.previous_position = body.position;
  body.previous_rotation = body.rotation;
  return body;
}

static State rest_state(const Setup &setup, const Inputs &inputs)
{
  State state;
  state.bodies.reinitialize(setup.bones.size());
  for (const int i : setup.bones.index_range()) {
    state.bodies[i] = rest_body(setup.bones[i], inputs.moved[setup.bones[i].moved_index]);
  }
  return state;
}

/** A tree over a collider's triangles, built once per frame. */
struct ColliderTree {
  const Collider *collider;
  std::unique_ptr<BVHTree, BVHTreeDeleter> tree;
};

static Vector<ColliderTree> collider_trees(const Inputs &inputs)
{
  Vector<ColliderTree> result;
  for (const std::shared_ptr<const Collider> &collider : inputs.colliders) {
    const Array<int3> &triangles = *collider->triangles;
    std::unique_ptr<BVHTree, BVHTreeDeleter> tree(
        BLI_bvhtree_new(triangles.size(), float(collider->thickness), 4, 6));
    for (const int i : triangles.index_range()) {
      const float3 corners[3] = {float3(collider->positions[triangles[i].x]),
                                 float3(collider->positions[triangles[i].y]),
                                 float3(collider->positions[triangles[i].z])};
      BLI_bvhtree_insert(tree.get(), i, &corners[0].x, 3);
    }
    BLI_bvhtree_balance(tree.get());
    result.append({collider.get(), std::move(tree)});
  }
  return result;
}

/** Joint passes per substep. The bones of a chain correct each other in turn. */
constexpr int iterations = 4;

/** Advance \a state by one frame, from the inputs of the previous frame to those of this one. */
static void step(const Setup &setup,
                 const Inputs &from,
                 const Inputs &to,
                 State &state,
                 rigid::Device *device)
{
  const int bones_num = setup.bones.size();
  const double dt = setup.frame_seconds / setup.steps;
  const double inverse_dt_squared = 1.0 / (dt * dt);
  const Vector<ColliderTree> trees = setup.use_collision ? collider_trees(to) :
                                                           Vector<ColliderTree>();
  Array<rigid::Body> obstacles(setup.obstacles.size());
  Array<Transform> moved(from.moved.size());
  Array<double> lambdas(bones_num * 2);
  Array<double3> turned(bones_num);
  Vector<rigid::BallJoint> joints;
  Vector<rigid::FollowSpring> springs;
  for (const int substep : IndexRange(setup.steps)) {
    /* The animation moves the kinematic parts smoothly through the frame. */
    const double factor = double(substep + 1) / setup.steps;
    for (const int i : moved.index_range()) {
      moved[i] = interpolate(from.moved[i], to.moved[i], factor);
    }
    for (const int i : obstacles.index_range()) {
      const Transform transform = interpolate(from.obstacles[i], to.obstacles[i], factor);
      obstacles[i].position = transform.location;
      obstacles[i].rotation = transform.rotation;
    }
    for (const int b : IndexRange(bones_num)) {
      rigid::integrate(state.bodies[b], setup.gravity * setup.bones[b].settings.gravity, dt);
    }
    /* Where each bone's head and orientation should be: its animated pose relative to the
     * simulated parent, or its animated pose when the parent is kinematic. */
    const auto anchor_of = [&](const int b) {
      const Bone &bone = setup.bones[b];
      const Transform &animated = moved[bone.moved_index];
      if (bone.parent < 0) {
        return rigid::JointFrame{nullptr, animated.location, animated.rotation};
      }
      /* The animated pose relative to the parent's center of mass and orientation. */
      const Bone &parent = setup.bones[bone.parent];
      const Transform &parent_animated = moved[parent.moved_index];
      Transform parent_frame = parent_animated;
      parent_frame.location += rigid::rotate(parent_animated.rotation, center(parent.length));
      const Transform local = relative(parent_frame, animated);
      return rigid::JointFrame{&state.bodies[bone.parent], local.location, local.rotation};
    };
    /* Bones at full stiffness move with their anchors, in parent before child order. */
    const auto place_exact_bones = [&]() {
      for (const int b : IndexRange(bones_num)) {
        if (!follows_exactly(setup.bones[b])) {
          continue;
        }
        const rigid::JointFrame anchor = anchor_of(b);
        rigid::Body &body = state.bodies[b];
        body.rotation = anchor.world_rotation();
        body.position = anchor.world_point() +
                        rigid::rotate(body.rotation, center(setup.bones[b].length));
      }
    };
    lambdas.fill(0.0);
    turned.fill(double3(0));
    for ([[maybe_unused]] const int iteration : IndexRange(iterations)) {
      place_exact_bones();
      /* The bone's head, in its own frame at its center of mass. */
      const auto own_of = [&](const int b) {
        return rigid::JointFrame{
            &state.bodies[b], -center(setup.bones[b].length), rigid::Rotation()};
      };
      /* The heads stay on their parents and the bones follow their animation, all at once. */
      joints.clear();
      springs.clear();
      for (const int b : IndexRange(bones_num)) {
        if (!follows_exactly(setup.bones[b])) {
          joints.append({own_of(b), anchor_of(b)});
          springs.append({own_of(b),
                          anchor_of(b),
                          setup.bones[b].settings.stiffness,
                          rigid::swing_weight(state.bodies[b],
                                              setup.bones[b].length,
                                              setup.bones[b].settings.use_frequency),
                          &turned[b]});
        }
      }
      rigid::solve_joints(joints, springs, inverse_dt_squared, device);
      for (const int b : IndexRange(bones_num)) {
        const Bone &bone = setup.bones[b];
        if (follows_exactly(bone)) {
          continue;
        }
        rigid::Body &body = state.bodies[b];
        const rigid::JointFrame own = own_of(b);
        const rigid::JointFrame anchor = anchor_of(b);
        if (bone.settings.joint == JIGGLE_JOINT_HINGE) {
          rigid::solve_hinge(body,
                             own,
                             anchor,
                             -bone.settings.max_angle,
                             bone.settings.max_angle,
                             lambdas[b * 2],
                             lambdas[b * 2 + 1]);
        }
        else {
          rigid::solve_swing_limit(body, own, anchor, bone.settings.max_angle, lambdas[b * 2]);
          rigid::solve_twist_limit(
              body, own, anchor, bone.settings.max_twist, lambdas[b * 2 + 1]);
        }
      }
      const auto capsule = [&](const int b) {
        const Bone &bone = setup.bones[b];
        return rigid::Capsule{
            &state.bodies[b], -center(bone.length), center(bone.length), bone.radius};
      };
      for (const int2 &pair : setup.pairs) {
        if (pair.y >= 0) {
          rigid::solve_capsules(capsule(pair.x), capsule(pair.y));
        }
        else {
          const int obstacle = -1 - pair.y;
          const Obstacle &shape = setup.obstacle_shapes[obstacle];
          rigid::solve_capsules(capsule(pair.x),
                                rigid::Capsule{&obstacles[obstacle],
                                               double3(0),
                                               double3(0, shape.length, 0),
                                               shape.radius});
        }
      }
      for (const int b : IndexRange(bones_num)) {
        if (!(setup.bones[b].settings.flag & JIGGLE_USE_COLLISION)) {
          continue;
        }
        const rigid::Capsule bone_capsule = capsule(b);
        const double reach = 0.5 * setup.bones[b].length + setup.bones[b].radius;
        for (const ColliderTree &tree : trees) {
          const Collider &collider = *tree.collider;
          BLI_bvhtree_range_query_cpp(
              *tree.tree,
              float3(state.bodies[b].position),
              float(reach + collider.thickness),
              [&](const int index, const float3 & /*co*/, const float /*dist_sq*/) {
                const int3 &triangle = (*collider.triangles)[index];
                rigid::solve_capsule_triangle(bone_capsule,
                                              collider.positions[triangle.x],
                                              collider.positions[triangle.y],
                                              collider.positions[triangle.z],
                                              collider.thickness);
              });
        }
      }
    }
    place_exact_bones();
    for (const int b : IndexRange(bones_num)) {
      rigid::update_velocities(state.bodies[b], dt, 1.0);
    }
    /* Damping slows a bone's motion relative to its animated motion: its swinging dies out,
     * while a bone carried at a steady speed, or turning with the character, doesn't lag. */
    const double start_factor = double(substep) / setup.steps;
    for (const int b : IndexRange(bones_num)) {
      const Bone &bone = setup.bones[b];
      if (follows_exactly(bone)) {
        continue;
      }
      const int i = bone.moved_index;
      const Transform start = interpolate(from.moved[i], to.moved[i], start_factor);
      const Transform &end = moved[i];
      const double3 start_center = start.location +
                                   rigid::rotate(start.rotation, center(bone.length));
      const double3 end_center = end.location + rigid::rotate(end.rotation, center(bone.length));
      rigid::damp_swing(state.bodies[b],
                        (end_center - start_center) / dt,
                        rigid::rotation_vector(start.rotation, end.rotation) / dt,
                        std::exp(-double(bone.settings.damping) * dt));
    }
  }
}

/** Mean scale of an object's transform. */
static double object_scale(const Object &object)
{
  const float4x4 &matrix = object.object_to_world();
  return (math::length(matrix.x_axis()) + math::length(matrix.y_axis()) +
          math::length(matrix.z_axis())) /
         3.0;
}

static Setup make_setup(const Scene &scene,
                        const Depsgraph *depsgraph,
                        Object &object,
                        const Span<bPoseChannel *> moved,
                        Vector<bPoseChannel *> &r_obstacles)
{
  Setup setup;
  setup.cuda = scene.physics_settings.device == PHYS_DEVICE_CUDA;
  const double scale = object_scale(object);
  Map<const bPoseChannel *, int> moved_index;
  for (const int i : moved.index_range()) {
    setup.moved.append(moved[i]->name);
    moved_index.add(moved[i], i);
  }
  Map<const bPoseChannel *, int> bone_index;
  int substeps = 1;
  bool use_bone_collision = false;
  for (const int i : moved.index_range()) {
    const bJiggleConstraint *data = jiggle_data(*moved[i], false);
    if (!data) {
      continue;
    }
    const blender::Bone *rest = moved[i]->bone_get(object);
    Bone bone;
    bone.moved_index = i;
    bone.parent = moved[i]->parent ? bone_index.lookup_default(moved[i]->parent, -1) : -1;
    bone.settings = *data;
    if (data->use_frequency) {
      bone.settings.stiffness = rigid::swing_strength(data->frequency);
      bone.settings.damping = rigid::swing_damping(data->frequency, data->damping_ratio);
    }
    /* Outgoing attachments belong to the scene group, not the standalone pose solver. */
    bone.settings.attachments = {nullptr, nullptr};
    bone.length = std::max(double(rest ? rest->length : 1.0f) * scale, 1e-6);
    bone.radius = data->radius * scale;
    bone_index.add(moved[i], setup.bones.size());
    setup.bones.append(bone);
    substeps = std::max(substeps, data->substeps);
    setup.use_collision |= (data->flag & JIGGLE_USE_COLLISION) != 0;
    use_bone_collision |= (data->flag & JIGGLE_USE_BONE_COLLISION) != 0;
  }
  if (use_bone_collision) {
    /* The bones the jiggle bones hang from. */
    for (const Bone &bone : setup.bones) {
      for (bPoseChannel *ancestor = moved[bone.moved_index]->parent; ancestor;
           ancestor = ancestor->parent)
      {
        if (!moved_index.contains(ancestor) && !r_obstacles.contains(ancestor)) {
          r_obstacles.append(ancestor);
        }
      }
    }
    for (const bPoseChannel *pchan : r_obstacles) {
      const blender::Bone *rest = pchan->bone_get(object);
      setup.obstacles.append(pchan->name);
      setup.obstacle_shapes.append(
          {double(rest ? rest->length : 1.0f) * scale,
           0.5 * double(rest ? rest->rad_head + rest->rad_tail : 0.0f) * scale});
    }
    /* Pairs that don't touch at rest, and aren't a bone and its parent. */
    const auto rest_segment = [&](const bPoseChannel &pchan, double3 &r_head, double3 &r_tail) {
      const blender::Bone *rest = pchan.bone_get(object);
      r_head = rest ? double3(float3(rest->arm_head)) * scale : double3(0);
      r_tail = rest ? double3(float3(rest->arm_tail)) * scale : double3(0);
    };
    const auto apart = [&](const bPoseChannel &a,
                           const double radius_a,
                           const bPoseChannel &b,
                           const double radius_b) {
      double3 a0, a1, b0, b1;
      rest_segment(a, a0, a1);
      rest_segment(b, b0, b1);
      double s, t;
      rigid::closest_segment_parameters(a0, a1, b0, b1, s, t);
      return math::distance(math::interpolate(a0, a1, s), math::interpolate(b0, b1, t)) >
             radius_a + radius_b;
    };
    for (const int a : setup.bones.index_range()) {
      const Bone &bone_a = setup.bones[a];
      if (!(bone_a.settings.flag & JIGGLE_USE_BONE_COLLISION)) {
        continue;
      }
      const bPoseChannel &pchan_a = *moved[bone_a.moved_index];
      for (const int b : IndexRange(a + 1, setup.bones.size() - a - 1)) {
        const Bone &bone_b = setup.bones[b];
        const bPoseChannel &pchan_b = *moved[bone_b.moved_index];
        if (bone_a.parent == b || bone_b.parent == a ||
            !apart(pchan_a, bone_a.radius, pchan_b, bone_b.radius))
        {
          continue;
        }
        setup.pairs.append({a, b});
      }
      for (const int o : r_obstacles.index_range()) {
        if (pchan_a.parent == r_obstacles[o] ||
            !apart(pchan_a, bone_a.radius, *r_obstacles[o], setup.obstacle_shapes[o].radius))
        {
          continue;
        }
        setup.pairs.append({a, -1 - o});
      }
    }
  }
  const double fps = double(scene.r.frs_sec) / double(scene.r.frs_sec_base);
  setup.frame_seconds = 1.0 / fps;
  setup.preview = BKE_scene_physics_preview(scene, depsgraph);
  substeps = BKE_scene_physics_substeps(scene, substeps, setup.preview);
  setup.steps = std::max(1, int(std::lround(60.0 * substeps / fps)));
  if (scene.physics_settings.flag & PHYS_GLOBAL_GRAVITY) {
    const double unit = scene.unit.scale_length > 0.0f ? scene.unit.scale_length : 1.0;
    setup.gravity = double3(float3(scene.physics_settings.gravity)) / unit;
  }
  setup.start_frame = scene.r.sfra;
  return setup;
}

static Inputs make_inputs(Depsgraph *depsgraph,
                          Object &object,
                          const Span<bPoseChannel *> moved,
                          const Span<bPoseChannel *> obstacles,
                          const bool use_collision,
                          const Inputs *previous)
{
  Inputs inputs;
  const float4x4 &object_to_world = object.object_to_world();
  inputs.moved.reinitialize(moved.size());
  for (const int i : moved.index_range()) {
    inputs.moved[i] = decompose(object_to_world * float4x4(moved[i]->pose_mat));
  }
  inputs.obstacles.reinitialize(obstacles.size());
  for (const int i : obstacles.index_range()) {
    inputs.obstacles[i] = decompose(object_to_world * float4x4(obstacles[i]->pose_mat));
  }
  if (!use_collision) {
    return inputs;
  }
  unsigned int count = 0;
  Object **colliders = BKE_collision_objects_create(
      depsgraph, &object, nullptr, &count, eModifierType_Collision);
  for (Object *collider : Span(colliders, count)) {
    if (BKE_pose_jiggle_collider_depends_on(*collider, object)) {
      /* The rig deforms it, so it can't push the rig's bones. */
      continue;
    }
    const auto *md = reinterpret_cast<const CollisionModifierData *>(
        BKE_modifiers_findby_type(collider, eModifierType_Collision));
    if (!md || !md->xnew || md->tri_num == 0 || !collider->pd) {
      continue;
    }
    auto sample = std::make_shared<Collider>();
    sample->positions.reinitialize(md->mvert_num);
    for (const int i : sample->positions.index_range()) {
      sample->positions[i] = double3(float3(md->xnew[i]));
    }
    sample->thickness = collider->pd->pdef_sboft;
    const Span<int3> triangles(reinterpret_cast<const int3 *>(md->vert_tris), md->tri_num);
    /* A collider that didn't move shares the previous frame's sample. */
    const int index = inputs.colliders.size();
    if (previous && index < previous->colliders.size()) {
      const Collider &known = *previous->colliders[index];
      if (known.thickness == sample->thickness &&
          known.positions.as_span() == sample->positions.as_span() &&
          known.triangles->as_span() == triangles)
      {
        inputs.colliders.append(previous->colliders[index]);
        continue;
      }
    }
    sample->triangles = std::make_shared<const Array<int3>>(triangles);
    inputs.colliders.append(std::move(sample));
  }
  BKE_collision_objects_free(colliders);
  return inputs;
}

/** The recorded inputs at or before \a frame, else the earliest after it. */
static const Inputs &inputs_at(const History &history, const int frame)
{
  auto found = history.inputs.upper_bound(frame);
  if (found == history.inputs.begin()) {
    return found->second;
  }
  return std::prev(found)->second;
}

/** The state at \a frame, simulated forward from the latest earlier state or from rest. */
static const State &solve(History &history, const int frame)
{
  const Setup &setup = history.setup;
  if (frame <= setup.start_frame) {
    return history.states[frame] = rest_state(setup, inputs_at(history, frame));
  }
  if (const auto found = history.states.find(frame); found != history.states.end()) {
    return found->second;
  }
  int first;
  State state;
  auto later = history.states.lower_bound(frame);
  if (later == history.states.begin()) {
    first = setup.start_frame;
    state = rest_state(setup, inputs_at(history, first));
    history.states[first] = state;
  }
  else {
    --later;
    first = later->first;
    state = later->second;
  }
  for (int f = first + 1; f <= frame; f++) {
    step(setup, inputs_at(history, f - 1), inputs_at(history, f), state, history.device.get());
    history.states[f] = state;
  }
  return history.states[frame];
}

/**
 * Write the simulated bones, blended by their constraints' influence, and move the bones below
 * them along.
 */
static void write_pose(Object &object,
                       const Span<bPoseChannel *> moved,
                       const Setup &setup,
                       const Inputs &inputs,
                       const State &state)
{
  const float4x4 world_to_object = math::invert(object.object_to_world());
  Map<const bPoseChannel *, int> moved_index;
  for (const int i : moved.index_range()) {
    moved_index.add(moved[i], i);
  }
  Array<int> bone_of(moved.size(), -1);
  for (const int b : setup.bones.index_range()) {
    bone_of[setup.bones[b].moved_index] = b;
  }
  Array<Transform> final(moved.size());
  for (const int i : moved.index_range()) {
    bPoseChannel &pchan = *moved[i];
    const Transform &animated = inputs.moved[i];
    Transform base = animated;
    if (const int *parent = pchan.parent ? moved_index.lookup_ptr(pchan.parent) : nullptr) {
      base = apply(final[*parent], relative(inputs.moved[*parent], animated));
    }
    if (bone_of[i] >= 0) {
      const Bone &bone = setup.bones[bone_of[i]];
      const rigid::Body &body = state.bodies[bone_of[i]];
      Transform simulated;
      simulated.rotation = body.rotation;
      simulated.location = body.position - rigid::rotate(body.rotation, center(bone.length));
      simulated.scale = base.scale;
      final[i] = interpolate(base, simulated, jiggle_influence(pchan));
    }
    else {
      final[i] = base;
    }
    const float4x4 pose = world_to_object * compose(final[i]);
    copy_m4_m4(pchan.pose_mat, pose.ptr());
    copy_v3_v3(pchan.pose_head, pose.location());
    const blender::Bone *rest = pchan.bone_get(object);
    const float3 tail = math::transform_point(pose,
                                              float3(0.0f, rest ? rest->length : 0.0f, 0.0f));
    copy_v3_v3(pchan.pose_tail, tail);
  }
}

}  // namespace jiggle

void BKE_pose_jiggle_evaluate(Depsgraph *depsgraph, Scene *scene, Object *object)
{
  using namespace jiggle;
  const Vector<bPoseChannel *> moved = BKE_pose_jiggle_moved_bones(*object);
  if (moved.is_empty()) {
    return;
  }
  Vector<bPoseChannel *> obstacles;
  Setup setup = make_setup(*scene, depsgraph, *object, moved, obstacles);
  if (setup.bones.is_empty()) {
    /* Every jiggle constraint is muted: the bones keep their animation. */
    return;
  }
  if (world_fn && BKE_pose_jiggle_uses_world(*object)) {
    /* A world of deformable bodies simulates the bones. Without its result for each of them,
     * they keep their animation. */
    State state;
    state.bodies.reinitialize(setup.bones.size());
    for (const int b : setup.bones.index_range()) {
      const jiggle::Bone &bone = setup.bones[b];
      float4x4 matrix;
      if (world_fn(depsgraph, object, moved[bone.moved_index]->name, matrix.ptr()) != 1) {
        return;
      }
      const Transform pose = decompose(matrix);
      state.bodies[b].rotation = pose.rotation;
      state.bodies[b].position = pose.location + rigid::rotate(pose.rotation, center(bone.length));
    }
    const Inputs inputs = make_inputs(depsgraph, *object, moved, obstacles, false, nullptr);
    write_pose(*object, moved, setup, inputs, state);
    return;
  }
  /* The pose operation is evaluated once per object in this graph. */
  auto &history = DEG_jiggle_history(*depsgraph, *object);
  if (!history) {
    history = std::make_shared<History>();
  }
  const double time = DEG_get_ctime(depsgraph);
  const int frame = int(std::floor(time));
  const Inputs *previous = history->inputs.empty() ? nullptr : &inputs_at(*history, frame - 1);
  Inputs inputs = make_inputs(depsgraph, *object, moved, obstacles, setup.use_collision, previous);
  if (time != frame) {
    /* Subframe samples (including motion blur) must never replace a whole-frame input.
     * With no compatible recorded pose, the current animated pose is the only known input. */
    State state;
    if (history->inputs.empty() || !(history->setup == setup) || frame < setup.start_frame) {
      state = rest_state(setup, inputs);
    }
    else {
      state = solve(*history, frame);
      const double fraction = time - frame;
      setup.frame_seconds *= fraction;
      setup.steps = std::max(1, int(std::ceil(setup.steps * fraction)));
      step(setup, inputs_at(*history, frame), inputs, state, history->device.get());
    }
    write_pose(*object, moved, setup, inputs, state);
    return;
  }
  if (history->setup.cuda != setup.cuda) {
    history->device = setup.cuda ? rigid::create_cuda_device() : nullptr;
  }
  if (!(history->setup == setup)) {
    /* New settings re-solve the recorded frames. A new layout starts the record over. */
    if (!history->setup.same_layout(setup)) {
      history->inputs.clear();
    }
    history->setup = std::move(setup);
    history->states.clear();
  }
  const auto known = history->inputs.find(frame);
  if (known == history->inputs.end() || !(known->second == inputs)) {
    /* A new or changed frame of animation replaces the history after it. */
    history->inputs.erase(history->inputs.lower_bound(frame), history->inputs.end());
    history->states.erase(history->states.lower_bound(frame), history->states.end());
    history->inputs[frame] = std::move(inputs);
  }
  const State &state = solve(*history, frame);
  write_pose(*object, moved, history->setup, history->inputs[frame], state);
}

}  // namespace blender
