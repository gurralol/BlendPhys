/* SPDX-FileCopyrightText: 2018 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup depsgraph
 *
 * Physics utilities for effectors and collision.
 */

#pragma once

#include "BLI_span.hh"
#include "BLI_vector.hh"

#include "DNA_listBase.h"

#include "DEG_depsgraph.hh"

namespace blender {

struct Collection;
struct CollisionRelation;
struct DepsNodeHandle;
struct Depsgraph;
struct EffectorRelation;
struct EffectorWeights;
struct ModifierData;
struct Object;
struct bPose;

/** Use an animated pose only for an Armature before a body in the rig's own world. */
bool DEG_add_animated_pose_relation(DepsNodeHandle *handle,
                                    Object &body,
                                    ModifierData &modifier,
                                    Object &rig);
bPose *DEG_animated_pose(Depsgraph &graph,
                         const Object &body,
                         const ModifierData &modifier,
                         const Object &rig);


enum ePhysicsCollisionType {
  DEG_PHYSICS_COLLISION = 0,
  DEG_PHYSICS_SMOKE_COLLISION = 1,
  DEG_PHYSICS_DYNAMIC_BRUSH = 2,
  /* Physics bodies (Tetrahedral Soft Body, Cloth and Strand modifiers) that can share a world.
   * Listed by #eModifierType_TetrahedralSoftbody. */
  DEG_PHYSICS_SOFTBODY_WORLD = 3,
  DEG_PHYSICS_COLLISION_NUM = 4,
};

/* Get collision/effector relations from collection or entire scene. These
 * created during depsgraph relations building and should only be accessed
 * during evaluation. */
ListBaseT<EffectorRelation> *DEG_get_effector_relations(const Depsgraph *depsgraph,
                                                        Collection *collection);
ListBaseT<CollisionRelation> *DEG_get_collision_relations(const Depsgraph *depsgraph,
                                                          Collection *collection,
                                                          unsigned int modifier_type);

/* Build collision/effector relations for depsgraph. */
using DEG_CollobjFilterFunction = bool (*)(Object *obj, ModifierData *md);

void DEG_add_collision_relations(DepsNodeHandle *handle,
                                 Object *object,
                                 Collection *collection,
                                 unsigned int modifier_type,
                                 DEG_CollobjFilterFunction filter_function,
                                 const char *name,
                                 bool use_point_cache = true,
                                 Span<Object *> excluded_objects = {});
/**
 * The objects with a physics body modifier (Tetrahedral Soft Body, Cloth or Strand) in the view
 * layer, for finding which of them share a world.
 */
Vector<Object *> DEG_physics_bodies(DepsNodeHandle *handle);

/**
 * Let the host of a world read its  members as inputs of its own evaluation: their transforms
 * and their object data (before their modifiers), but not their evaluated geometry, so the members
 * may in turn read the result of the host. Also re-evaluates when objects are added or removed.
 */
void DEG_add_world_member_relations(DepsNodeHandle *handle,
                                    Span<Object *> members,
                                    const char *name);
/**
 * Rigid bodies in a world hosted by  host's geometry: the host reads each member's transform
 * before its rigid body simulation, its settings and its mesh, and the member's simulated
 * transform waits for the host.
 */
void DEG_add_rigid_world_member_relations(DepsNodeHandle *handle,
                                          Span<Object *> members,
                                          const char *name);
/**
 * A rig whose jiggle bones simulate in a world hosted by \a host's geometry: the host reads the
 * bones' animated pose, before the rig's jiggle solver, which then reads the host's result.
 */
void DEG_add_jiggle_world_member_relations(DepsNodeHandle *handle,
                                           Object *armature,
                                           const char *name);
void DEG_add_forcefield_relations(DepsNodeHandle *handle,
                                  Object *object,
                                  EffectorWeights *eff,
                                  bool add_absorption,
                                  int skip_forcefield,
                                  const char *name);

}  // namespace blender
