/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup modifiers
 */

#include "MOD_tetrahedral_collision.hh"

#include "BKE_collision.h"
#include "BKE_deform.hh"
#include "BKE_mesh.hh"
#include "BKE_modifier.hh"
#include "BLI_math_vector.hh"
#include "DEG_depsgraph_query.hh"
#include "DNA_meshdata_types.h"
#include "DNA_object_force_types.h"
#include "DNA_object_types.h"

namespace blender::tetrahedral_collision {

using namespace xpbd::contact;

Surface surface_from_mesh(const Mesh *mesh_or_null,
                          const CollisionSettings &data,
                          const Span<int2> strands)
{
  Surface result;
  if (!data.use_collision && !data.use_self_collision) {
    return result;
  }
  if (!mesh_or_null) {
    for (const int2 &edge : strands) {
      const int3 face(edge.x, edge.y, edge.y);
      if (data.use_collision) {
        result.object_faces.append(face);
      }
      if (data.use_self_collision) {
        result.self_faces.append(face);
      }
    }
    return result;
  }
  const Mesh &mesh = *mesh_or_null;
  const Span<MDeformVert> weights = mesh.deform_verts();
  const int object_group = BKE_id_defgroup_name_index(&mesh.id,
                                                      data.object_collision_group.c_str());
  const int self_group = BKE_id_defgroup_name_index(&mesh.id, data.self_collision_group.c_str());
  const auto excluded = [&](const int3 &face, int group) {
    if (group < 0 || weights.is_empty()) {
      return false;
    }
    for (const int i : IndexRange(3)) {
      if (BKE_defvert_find_weight(&weights[face[i]], group) <= 0.0f) {
        return false;
      }
    }
    return true;
  };
  /* Tetrahedralize exposes the boundary as mesh faces and interior cell edges as loose edges. */
  const Span<int> corners = mesh.corner_verts();
  for (const int3 tri : mesh.corner_tris()) {
    const int3 face(corners[tri.x], corners[tri.y], corners[tri.z]);
    if (data.use_collision && !excluded(face, object_group)) {
      result.object_faces.append(face);
    }
    if (data.use_self_collision && !excluded(face, self_group)) {
      result.self_faces.append(face);
    }
  }
  /* Strand edges collide as triangles with two equal corners, so the edge tests find them. */
  for (const int2 &edge : strands) {
    const int3 face(edge.x, edge.y, edge.y);
    if (data.use_collision && !excluded(face, object_group)) {
      result.object_faces.append(face);
    }
    if (data.use_self_collision && !excluded(face, self_group)) {
      result.self_faces.append(face);
    }
  }
  return result;
}

Colliders sample_colliders(const ModifierEvalContext &ctx,
                           const CollisionSettings &data,
                           const double meters_per_unit,
                           const Colliders &known,
                           const Span<Object *> world_members)
{
  Colliders result;
  if (!data.use_collision) {
    return result;
  }
  unsigned int count;
  Object **objects = BKE_collision_objects_create(
      ctx.depsgraph, ctx.object, data.collection, &count, eModifierType_Collision);
  for (Object *object : Span(objects, count)) {
    /* The group already has these surfaces at their simulated positions. */
    if (world_members.contains(object)) {
      continue;
    }
    auto *md = reinterpret_cast<CollisionModifierData *>(
        BKE_modifiers_findby_type(object, eModifierType_Collision));
    const int mode = (ctx.flag & MOD_APPLY_RENDER) ? eModifierMode_Render : eModifierMode_Realtime;
    if (!md || !md->xnew || !md->tri_num ||
        !BKE_modifier_is_enabled(DEG_get_evaluated_scene(ctx.depsgraph), &md->modifier, mode))
    {
      continue;
    }
    const unsigned int id = DEG_get_original(object)->id.session_uid;
    const auto found = known.find(id);
    const Collider *prior = found == known.end() ? nullptr : found->second.get();
    const Span<int3> faces(reinterpret_cast<const int3 *>(md->vert_tris), md->tri_num);
    const bool same_topology = prior && prior->positions.size() == md->mvert_num &&
                               prior->faces->as_span() == faces;
    const double thickness = object->pd->pdef_sboft * meters_per_unit;
    const double friction = object->pd->pdef_cfrict * 0.01;
    const auto point = [&](int i) { return double3(float3(md->xnew[i])) * meters_per_unit; };
    if (same_topology && prior->thickness == thickness && prior->friction == friction) {
      bool unchanged = true;
      for (const int i : prior->positions.index_range()) {
        if (prior->positions[i] != point(i)) {
          unchanged = false;
          break;
        }
      }
      if (unchanged) {
        result.emplace(id, found->second);
        continue;
      }
    }
    auto sample = std::make_shared<Collider>();
    sample->faces = same_topology ? prior->faces : std::make_shared<Array<int3>>(faces);
    sample->positions.reinitialize(md->mvert_num);
    for (const int i : sample->positions.index_range()) {
      sample->positions[i] = point(i);
    }
    /* Reflections and deformations can reverse the winding with identical indices. */
    sample->closed = same_topology ? prior->closed : is_closed_surface(faces);
    if (sample->closed) {
      sample->outward = orient_sample(
          same_topology && prior->outward ? prior->outward : sample->faces, sample->positions);
    }
    sample->friction = friction;
    sample->thickness = thickness;
    sample->tree = surface_tree(faces, sample->positions, {}, thickness);
    result.emplace(id, std::move(sample));
  }
  BKE_collision_objects_free(objects);
  return result;
}

}  // namespace blender::tetrahedral_collision
