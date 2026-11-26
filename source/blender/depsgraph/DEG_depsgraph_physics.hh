/* SPDX-FileCopyrightText: 2018 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup depsgraph
 *
 * Physics utilities for effectors and collision.
 */

#pragma once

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

enum ePhysicsCollisionType {
  DEG_PHYSICS_COLLISION = 0,
  DEG_PHYSICS_SMOKE_COLLISION = 1,
  DEG_PHYSICS_DYNAMIC_BRUSH = 2,
  /* Tetrahedral soft bodies that can join another body's world. */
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
                                 bool use_point_cache = true);
/** Adds the relations of one member found by #DEG_add_world_member_relations. */
using DEG_MemberRelationsFunction = void (*)(DepsNodeHandle *handle, Object *obj, ModifierData *md);

/**
 * Let an object read other objects with a \a modifier_type modifier as inputs of its own
 * evaluation: their transforms and their object data (the base mesh), but not their evaluated
 * geometry, so those objects may in turn read the result of this one. Also re-evaluates when
 * objects are added or removed. #BKE_collision_objects_create lists the objects.
 * \param member_relations: Optional, for further inputs the object reads through a member.
 */
void DEG_add_world_member_relations(DepsNodeHandle *handle,
                                    Object *object,
                                    unsigned int modifier_type,
                                    DEG_CollobjFilterFunction filter_function,
                                    DEG_MemberRelationsFunction member_relations,
                                    const char *name);
void DEG_add_forcefield_relations(DepsNodeHandle *handle,
                                  Object *object,
                                  EffectorWeights *eff,
                                  bool add_absorption,
                                  int skip_forcefield,
                                  const char *name);

}  // namespace blender
