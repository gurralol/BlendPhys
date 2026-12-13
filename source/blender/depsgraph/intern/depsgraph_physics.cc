/* SPDX-FileCopyrightText: 2018 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup depsgraph
 *
 * Physics utilities for effectors and collision.
 */

#include "intern/depsgraph_physics.hh"

#include "BLI_enum_flags.hh"
#include "BLI_listbase.hh"

#include "BKE_armature_jiggle.hh"
#include "BKE_collision.h"
#include "BKE_dynamicpaint.h"
#include "BKE_effect.h"
#include "BKE_modifier.hh"
#include "BKE_object.hh"
#include "BKE_physics_input.hh"
#include "BKE_scene.hh"

#include "DNA_action_types.h"
#include "DNA_collection_types.h"
#include "DNA_object_force_types.h"
#include "DNA_object_types.h"
#include "DNA_rigidbody_types.h"
#include "DNA_scene_types.h"

#include "DEG_depsgraph_build.hh"
#include "DEG_depsgraph_physics.hh"
#include "DEG_depsgraph_query.hh"

#include "depsgraph.hh"
#include "builder/deg_builder_relations.h"
#include "intern/node/deg_node_component.hh"
#include "intern/node/deg_node_id.hh"
#include "intern/node/deg_node_operation.hh"

namespace blender {

/*************************** Evaluation Query API *****************************/

static ePhysicsCollisionType modifier_to_collision_type(uint modifier_type)
{
  switch (modifier_type) {
    case eModifierType_Collision:
      return DEG_PHYSICS_COLLISION;
    case eModifierType_Fluid:
      return DEG_PHYSICS_SMOKE_COLLISION;
    case eModifierType_TetrahedralSoftbody:
      return DEG_PHYSICS_SOFTBODY_WORLD;
    case eModifierType_DynamicPaint:
      return DEG_PHYSICS_DYNAMIC_BRUSH;
  }

  BLI_assert_msg(0, "Unknown collision modifier type");
  return DEG_PHYSICS_COLLISION_NUM;
}
/* Get ID from an ID type object, in a safe manner. This means that object can be nullptr,
 * in which case the function returns nullptr.
 */
template<class T> static ID *object_id_safe(T *object)
{
  if (object == nullptr) {
    return nullptr;
  }
  return &object->id;
}

ListBaseT<EffectorRelation> *DEG_get_effector_relations(const Depsgraph *graph,
                                                        Collection *collection)
{
  const deg::Depsgraph *deg_graph = reinterpret_cast<const deg::Depsgraph *>(graph);
  Map<const ID *, ListBaseT<EffectorRelation> *> *hash = deg_graph->physics_relations_effector;
  if (hash == nullptr) {
    return nullptr;
  }
  /* NOTE: nullptr is a valid lookup key here as it means that the relation is not bound to a
   * specific collection. */
  ID *collection_orig = DEG_get_original(object_id_safe(collection));
  return hash->lookup_default(collection_orig, nullptr);
}

ListBaseT<CollisionRelation> *DEG_get_collision_relations(const Depsgraph *graph,
                                                          Collection *collection,
                                                          uint modifier_type)
{
  const deg::Depsgraph *deg_graph = reinterpret_cast<const deg::Depsgraph *>(graph);
  const ePhysicsCollisionType type = modifier_to_collision_type(modifier_type);
  Map<const ID *, ListBaseT<CollisionRelation> *> *hash =
      deg_graph->physics_relations_collision[type];
  if (hash == nullptr) {
    return nullptr;
  }
  /* NOTE: nullptr is a valid lookup key here as it means that the relation is not bound to a
   * specific collection. */
  ID *collection_orig = DEG_get_original(object_id_safe(collection));
  return hash->lookup_default(collection_orig, nullptr);
}

/********************** Depsgraph Building API ************************/

/**
 * Flags to store point-cache relations which have been calculated.
 * This avoid adding relations multiple times.
 *
 * \note This could be replaced by bit-shifting #eDepsObjectComponentType values,
 * although this would limit them to integer size.
 */
enum class CollisionComponentFlag : uint8_t {
  None = 0,
  /** #DEG_OB_COMP_TRANSFORM is set. */
  Transform = 1 << 0,
  /** #DEG_OB_COMP_GEOMETRY is set. */
  Geometry = 1 << 1,
  /** #DEG_OB_COMP_EVAL_POSE is set. */
  EvalPose = 1 << 2,
};
ENUM_OPERATORS(CollisionComponentFlag);

void DEG_add_collision_relations(DepsNodeHandle *handle,
                                 Object *object,
                                 Collection *collection,
                                 uint modifier_type,
                                 DEG_CollobjFilterFunction filter_function,
                                 const char *name,
                                 const bool use_point_cache,
                                 const Span<Object *> excluded_objects)
{
  const auto add_relation = use_point_cache ? DEG_add_object_pointcache_relation :
                                              DEG_add_object_relation;
  Depsgraph *depsgraph = DEG_get_graph_from_handle(handle);
  deg::Depsgraph *deg_graph = reinterpret_cast<deg::Depsgraph *>(depsgraph);
  ListBaseT<CollisionRelation> *relations = build_collision_relations(
      deg_graph, collection, modifier_type);

  /* A solver with a private cache also needs to evaluate when the set of colliders changes
   * while paused. A newly added or removed collider has no previous geometry link to flush. */
  if (!use_point_cache) {
    auto *node = reinterpret_cast<deg::DepsNodeHandle *>(handle);
    const deg::ComponentKey hierarchy(&deg_graph->scene->id, deg::NodeType::HIERARCHY);
    node->builder->add_node_handle_relation(hierarchy, node, "Collision Membership");
  }

  /* Expand tag objects, matching: #BKE_object_modifier_update_subframe behavior. */

  /* NOTE: #eModifierType_Fluid should be included,
   * leave out for the purpose of validating the fix for dynamic paint only. */
  const bool use_recursive_parents = (modifier_type == eModifierType_DynamicPaint);

  Map<Object *, CollisionComponentFlag> *object_component_map = nullptr;
  if (use_recursive_parents) {
    object_component_map = MEM_new<Map<Object *, CollisionComponentFlag>>(__func__);
  }

  for (CollisionRelation &relation : *relations) {
    Object *ob1 = relation.ob;
    if (ob1 == object || excluded_objects.contains(ob1)) {
      continue;
    }
    if (filter_function &&
        !filter_function(ob1, BKE_modifiers_findby_type(ob1, ModifierType(modifier_type))))
    {
      continue;
    }

    if (use_recursive_parents) {
      /* Add relations for `ob1` and other objects it references,
       * using `object_component_map` to avoid redundant calls.
       *
       * When #BKE_object_modifier_update_subframe is used by a modifier,
       * it's important the depsgraph tags objects this modifier uses.
       *
       * Without this, access to objects is not thread-safe, see: #142137.
       *
       * NOTE(@ideasman42): #BKE_object_modifier_update_subframe calls
       * #BKE_animsys_evaluate_animdata, depending on the object type.
       * Equivalent relations could be added here.
       * This was not done and there are no bug reports relating to this,
       * so leave as-is unless the current code is failing in a real world scenario. */

      BKE_object_modifier_update_subframe_only_callback(
          ob1,
          true,
          OBJECT_MODIFIER_UPDATE_SUBFRAME_RECURSION_DEFAULT,
          modifier_type,
          [&](Object *ob, const bool update_mesh) {
            CollisionComponentFlag &update_flag = object_component_map->lookup_or_add_default(ob);
            {
              constexpr CollisionComponentFlag test_flag = CollisionComponentFlag::Transform;
              if (!flag_is_set(update_flag, test_flag)) {
                update_flag |= test_flag;
                add_relation(handle, ob, DEG_OB_COMP_TRANSFORM, name);
              }
            }
            if (update_mesh) {
              constexpr CollisionComponentFlag test_flag = CollisionComponentFlag::Geometry;
              if (!flag_is_set(update_flag, test_flag)) {
                update_flag |= test_flag;
                add_relation(handle, ob, DEG_OB_COMP_GEOMETRY, name);
              }
            }
            if (ob->type == OB_ARMATURE) {
              constexpr CollisionComponentFlag test_flag = CollisionComponentFlag::EvalPose;
              if (!flag_is_set(update_flag, test_flag)) {
                update_flag |= test_flag;
                add_relation(handle, ob, DEG_OB_COMP_EVAL_POSE, name);
              }
            }
          });

      continue;
    }

    add_relation(handle, ob1, DEG_OB_COMP_TRANSFORM, name);
    add_relation(handle, ob1, DEG_OB_COMP_GEOMETRY, name);
  }

  if (use_recursive_parents) {
    MEM_delete(object_component_map);
  }
}

Vector<Object *> DEG_physics_bodies(DepsNodeHandle *handle)
{
  Depsgraph *depsgraph = DEG_get_graph_from_handle(handle);
  deg::Depsgraph *deg_graph = reinterpret_cast<deg::Depsgraph *>(depsgraph);
  ListBaseT<CollisionRelation> *relations = build_collision_relations(
      deg_graph, nullptr, eModifierType_TetrahedralSoftbody);
  Vector<Object *> result;
  for (CollisionRelation &relation : *relations) {
    if (relation.ob->data != nullptr) {
      result.append(relation.ob);
    }
  }
  return result;
}

void DEG_add_rigid_world_member_relations(DepsNodeHandle *handle,
                                          const Span<Object *> members,
                                          const char *name)
{
  auto *node = reinterpret_cast<deg::DepsNodeHandle *>(handle);
  deg::DepsgraphRelationBuilder &builder = *node->builder;
  const deg::OperationKey group_key(DEG_get_id_from_handle(handle), deg::NodeType::POINT_CACHE, deg::OperationCode::PHYSICS_GROUP_SIM, "Physics Group", node->node->name_tag);
  for (Object *member : members) {
    const deg::OperationKey input_key(
        &member->id, deg::NodeType::TRANSFORM, deg::OperationCode::TRANSFORM_SIMULATION_INIT);
    if (builder.find_operation_node(input_key)) {
      builder.add_node_handle_relation(input_key, node, name);
    }
    builder.add_node_handle_relation(
        deg::ComponentKey(&member->id, deg::NodeType::PARAMETERS), node, name);
    /* The shape is made from the mesh and the object's bounds. */
    builder.add_node_handle_relation(
        deg::ComponentKey(&member->id, deg::NodeType::GEOMETRY), node, name);
    /* Only active bodies take their transform from a simulation. */
    if (member->rigidbody_object && member->rigidbody_object->type == RBO_TYPE_ACTIVE) {
      const deg::OperationKey output_key(&member->id,
                                         deg::NodeType::TRANSFORM,
                                         deg::OperationCode::RIGIDBODY_TRANSFORM_COPY);
      builder.add_relation(group_key, output_key, name);
    }
  }
}

bool DEG_add_animated_pose_relation(DepsNodeHandle *handle,
                                    Object &body,
                                    ModifierData &modifier,
                                    Object &rig)
{
  if (body.type != OB_MESH || rig.type != OB_ARMATURE || !rig.pose || !BKE_pose_jiggle_uses_world(rig)) {
    return false;
  }
  auto &graph = *reinterpret_cast<deg::Depsgraph *>(DEG_get_graph_from_handle(handle));
  const Scene &scene = *graph.scene;
  const PhysicsGroup *group = BKE_scene_physics_group_for_object(scene, body);
  if (!group || BKE_scene_physics_group_for_object(scene, rig) != group) {
    return false;
  }
  const int mode = graph.mode == DAG_EVAL_RENDER ? eModifierMode_Render : eModifierMode_Realtime;
  const ModifierData *cut = BKE_modifier_physics_cut(scene, body, mode);
  if (!cut || cut->type == eModifierType_Collision) {
    return false;
  }
  const ModifierData *md = modifier.next;
  while (md && md != cut) {
    md = md->next;
  }
  if (!md) {
    return false;
  }

  auto *node = reinterpret_cast<deg::DepsNodeHandle *>(handle);
  auto &builder = *node->builder;
  const deg::OperationKey input(
      &rig.id, deg::NodeType::EVAL_POSE, deg::OperationCode::POSE_PHYSICS_INPUT);
  deg::IDNode *rig_node = graph.find_id_node(&rig.id);
  const auto *pose = rig_node ? rig_node->find_component(deg::NodeType::EVAL_POSE) : nullptr;
  if (!pose || !pose->has_operation(deg::OperationCode::POSE_PHYSICS_INPUT)) {
    return false;
  }
  graph.find_id_node(&body.id)->animated_pose_modifiers.append(modifier.persistent_uid);
  builder.add_node_handle_relation(input, node, "Animated Armature");
  if (rig_node->needs_animated_pose) {
    return true;
  }
  rig_node->needs_animated_pose = true;
  const auto moved = BKE_pose_jiggle_moved_bones(rig);
  for (bPoseChannel &channel : rig.pose->chanbase) {
    const auto opcode = moved.contains(&channel) ? deg::OperationCode::BONE_READY :
                                                  deg::OperationCode::BONE_DONE;
    builder.add_relation(deg::OperationKey(&rig.id, deg::NodeType::BONE, channel.name, opcode),
                         input,
                         "Constrained Bone -> Animated Pose");
    /* An IK chain can also contain a World bone. Its READY transform precedes IK. */
    const auto *chain = rig_node->find_component(deg::NodeType::EVAL_POSE, channel.name);
    for (const auto solver : {deg::OperationCode::POSE_IK_SOLVER,
                              deg::OperationCode::POSE_SPLINE_IK_SOLVER})
    {
      const deg::OperationKey key(&rig.id, deg::NodeType::EVAL_POSE, channel.name, solver);
      if (chain && chain->has_operation(solver)) {
        builder.add_relation(key, input, "IK -> Animated Pose");
      }
    }
    const deg::OperationKey segments(
        &rig.id, deg::NodeType::BONE, channel.name, deg::OperationCode::BONE_SEGMENTS);
    if (builder.check_pchan_has_bbone(&rig, &channel)) {
      builder.add_relation(input, segments, "Animated Pose -> Final B-Bone");
    }
  }
  builder.add_relation(input,
                       deg::OperationKey(
                           &rig.id, deg::NodeType::EVAL_POSE, deg::OperationCode::POSE_JIGGLE_SOLVER),
                       "Animated Pose -> Jiggle");
  return true;
}

bPose *DEG_animated_pose(Depsgraph &graph,
                         const Object &body,
                         const ModifierData &modifier,
                         const Object &rig)
{
  auto &depsgraph = reinterpret_cast<deg::Depsgraph &>(graph);
  const deg::IDNode *body_node = depsgraph.find_id_node(DEG_get_original(&body.id));
  if (!body_node || body_node->id_cow != &body.id ||
      !body_node->animated_pose_modifiers.contains(modifier.persistent_uid))
  {
    return nullptr;
  }
  const deg::IDNode *rig_node = depsgraph.find_id_node(DEG_get_original(&rig.id));
  return rig_node ? rig_node->animated_pose.get() : nullptr;
}

void DEG_add_jiggle_world_member_relations(DepsNodeHandle *handle,
                                           Object *armature,
                                           const char *name)
{
  auto *node = reinterpret_cast<deg::DepsNodeHandle *>(handle);
  deg::DepsgraphRelationBuilder &builder = *node->builder;
  builder.add_node_handle_relation(
      deg::ComponentKey(&armature->id, deg::NodeType::TRANSFORM), node, name);
  for (const JiggleBone &bone : BKE_pose_jiggle_bones(*armature)) {
    const deg::OperationKey ready_key(
        &armature->id, deg::NodeType::BONE, bone.pchan->name, deg::OperationCode::BONE_READY);
    builder.add_node_handle_relation(ready_key, node, name);
  }
  const deg::OperationKey group_key(DEG_get_id_from_handle(handle), deg::NodeType::POINT_CACHE, deg::OperationCode::PHYSICS_GROUP_SIM, "Physics Group", node->node->name_tag);
  const deg::OperationKey solver_key(
      &armature->id, deg::NodeType::EVAL_POSE, deg::OperationCode::POSE_JIGGLE_SOLVER);
  builder.add_relation(group_key, solver_key, name);
}

void DEG_add_world_member_relations(DepsNodeHandle *handle,
                                    const Span<Object *> members,
                                    const char *name)
{
  Depsgraph *depsgraph = DEG_get_graph_from_handle(handle);
  deg::Depsgraph *deg_graph = reinterpret_cast<deg::Depsgraph *>(depsgraph);
  auto *node = reinterpret_cast<deg::DepsNodeHandle *>(handle);
  /* Membership can change while paused. A new member has no earlier link to flush. */
  const deg::ComponentKey hierarchy(&deg_graph->scene->id, deg::NodeType::HIERARCHY);
  node->builder->add_node_handle_relation(hierarchy, node, "World Membership");
  for (Object *member : members) {
    DEG_add_object_relation(handle, member, DEG_OB_COMP_TRANSFORM, name);
    /* The member's object data, before its own modifiers. */
    const deg::OperationKey data_key(static_cast<ID *>(member->data),
                                     deg::NodeType::GEOMETRY,
                                     deg::OperationCode::GEOMETRY_EVAL_DONE);
    node->builder->add_node_handle_relation(data_key, node, name);
  }
}

void DEG_add_forcefield_relations(DepsNodeHandle *handle,
                                  Object *object,
                                  EffectorWeights *effector_weights,
                                  bool add_absorption,
                                  int skip_forcefield,
                                  const char *name)
{
  Depsgraph *depsgraph = DEG_get_graph_from_handle(handle);
  deg::Depsgraph *deg_graph = reinterpret_cast<deg::Depsgraph *>(depsgraph);
  ListBaseT<EffectorRelation> *relations = build_effector_relations(deg_graph,
                                                                    effector_weights->group);
  for (EffectorRelation &relation : *relations) {
    if (relation.ob == object) {
      continue;
    }
    if (relation.pd->forcefield == skip_forcefield) {
      continue;
    }

    /* Relation to forcefield object, optionally including geometry.
     * Use special point cache relations for automatic cache clearing. */
    DEG_add_object_pointcache_relation(handle, relation.ob, DEG_OB_COMP_TRANSFORM, name);

    if (relation.psys || ELEM(relation.pd->shape, PFIELD_SHAPE_SURFACE, PFIELD_SHAPE_POINTS) ||
        relation.pd->forcefield == PFIELD_GUIDE)
    {
      /* TODO(sergey): Consider going more granular with more dedicated
       * particle system operation. */
      DEG_add_object_pointcache_relation(handle, relation.ob, DEG_OB_COMP_GEOMETRY, name);
    }

    /* Smoke flow relations. */
    if (relation.pd->forcefield == PFIELD_FLUIDFLOW && relation.pd->f_source != nullptr) {
      DEG_add_object_pointcache_relation(
          handle, relation.pd->f_source, DEG_OB_COMP_TRANSFORM, "Fluid Force Domain");
      DEG_add_object_pointcache_relation(
          handle, relation.pd->f_source, DEG_OB_COMP_GEOMETRY, "Fluid Force Domain");
    }

    /* Absorption forces need collision relation. */
    if (add_absorption && (relation.pd->flag & PFIELD_VISIBILITY)) {
      DEG_add_collision_relations(
          handle, object, nullptr, eModifierType_Collision, nullptr, "Force Absorption");
    }
  }
}

/******************************** Internal API ********************************/

namespace deg {

ListBaseT<EffectorRelation> *build_effector_relations(Depsgraph *graph, Collection *collection)
{
  Map<const ID *, ListBaseT<EffectorRelation> *> *hash = graph->physics_relations_effector;
  if (hash == nullptr) {
    graph->physics_relations_effector = new Map<const ID *, ListBaseT<EffectorRelation> *>();
    hash = graph->physics_relations_effector;
  }
  /* If collection is nullptr still use it as a key.
   * In this case the BKE_effector_relations_create() will create relates for all bases in the
   * view layer.
   */
  ID *collection_id = object_id_safe(collection);
  return hash->lookup_or_add_cb(collection_id, [&]() {
    ::blender::Depsgraph *depsgraph = reinterpret_cast<::blender::Depsgraph *>(graph);
    return BKE_effector_relations_create(depsgraph, graph->scene, graph->view_layer, collection);
  });
}

ListBaseT<CollisionRelation> *build_collision_relations(Depsgraph *graph,
                                                        Collection *collection,
                                                        uint modifier_type)
{
  const ePhysicsCollisionType type = modifier_to_collision_type(modifier_type);
  Map<const ID *, ListBaseT<CollisionRelation> *> *hash = graph->physics_relations_collision[type];
  if (hash == nullptr) {
    graph->physics_relations_collision[type] =
        new Map<const ID *, ListBaseT<CollisionRelation> *>();
    hash = graph->physics_relations_collision[type];
  }
  /* If collection is nullptr still use it as a key.
   * In this case the BKE_collision_relations_create() will create relates for all bases in the
   * view layer.
   */
  ID *collection_id = object_id_safe(collection);
  return hash->lookup_or_add_cb(collection_id, [&]() {
    ::blender::Depsgraph *depsgraph = reinterpret_cast<::blender::Depsgraph *>(graph);
    return BKE_collision_relations_create(depsgraph, collection, modifier_type);
  });
}

void clear_physics_relations(Depsgraph *graph)
{
  if (graph->physics_relations_effector) {
    for (ListBaseT<EffectorRelation> *list : graph->physics_relations_effector->values()) {
      BKE_effector_relations_free(list);
    }
    delete graph->physics_relations_effector;
    graph->physics_relations_effector = nullptr;
  }

  for (int i = 0; i < DEG_PHYSICS_COLLISION_NUM; i++) {
    Map<const ID *, ListBaseT<CollisionRelation> *> *hash = graph->physics_relations_collision[i];
    if (hash) {
      for (ListBaseT<CollisionRelation> *list : hash->values()) {
        BKE_collision_relations_free(list);
      }
      delete hash;
      graph->physics_relations_collision[i] = nullptr;
    }
  }
}

}  // namespace deg
}  // namespace blender
