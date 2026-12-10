/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "BLI_listbase.hh"
#include "BLI_noise.hh"
#include "BLI_task.hh"

#include "BKE_deform.hh"
#include "BKE_lib_id.hh"
#include "BKE_lib_query.hh"
#include "BKE_mesh.hh"
#include "BKE_modifier.hh"
#include "MEM_guardedalloc.h"

#include "BLT_translation.hh"
#include "DEG_depsgraph_build.hh"
#include "DNA_mesh_types.h"
#include "DNA_meshdata_types.h"
#include "DNA_object_types.h"
#include "DNA_screen_types.h"
#include "MOD_ui_common.hh"
#include "RNA_access.hh"
#include "RNA_prototypes.hh"
#include "UI_interface_layout.hh"
#include "UI_resources.hh"

namespace blender {

static void init_data(ModifierData *md)
{
  auto *data = reinterpret_cast<VertexGroupsModifierData *>(md);
  INIT_DEFAULT_STRUCT_AFTER(data, modifier);
}

static void apply_binding(ModifierData *md, const ModifierEvalContext *ctx, Mesh *mesh)
{
  const auto &data = *reinterpret_cast<const VertexGroupsModifierData *>(md);
  const Mesh *binding = data.binding && data.binding->type == OB_MESH ?
                            id_cast<const Mesh *>(data.binding->data) :
                            nullptr;
  if (!binding) {
    return;
  }
  /* A deformation can move the input points. Only their indexed connectivity must match. */
  if (binding->verts_num != mesh->verts_num || binding->edges() != mesh->edges() ||
      binding->face_offsets() != mesh->face_offsets() ||
      binding->corner_verts() != mesh->corner_verts())
  {
    BKE_modifier_set_error(
        ctx->object, md, "Input topology changed. Edit Groups to reassign weights");
    return;
  }

  const Span<MDeformVert> source = binding->deform_verts();
  MutableSpan<MDeformVert> destination = mesh->deform_verts_for_write();
  int src_group = 0;
  for (const bDeformGroup &group : binding->vertex_group_names) {
    int dst_group = BKE_id_defgroup_name_index(&mesh->id, group.name);
    if (dst_group == -1) {
      dst_group = mesh->vertex_group_names.count();
      BLI_addtail(&mesh->vertex_group_names, MEM_new<bDeformGroup>(__func__, group));
    }
    for (const int i : destination.index_range()) {
      const MDeformWeight *weight = source.is_empty() ?
                                        nullptr :
                                        BKE_defvert_find_index(&source[i], src_group);
      if (weight) {
        BKE_defvert_ensure_index(&destination[i], dst_group)->weight = weight->weight;
      }
      else if (MDeformWeight *previous = BKE_defvert_find_index(&destination[i], dst_group)) {
        BKE_defvert_remove_group(&destination[i], previous);
      }
    }
    src_group++;
  }
}

static Mesh *modify_mesh(ModifierData *md, const ModifierEvalContext *ctx, Mesh *mesh)
{
  apply_binding(md, ctx, mesh);
  const auto &data = *reinterpret_cast<const VertexGroupsModifierData *>(md);
  if (data.noise_pattern == MOD_VERTEX_GROUPS_NOISE_NONE || !data.noise_group[0]) {
    return mesh;
  }
  int group = BKE_id_defgroup_name_index(&mesh->id, data.noise_group);
  if (group == -1) {
    auto *new_group = MEM_new<bDeformGroup>(__func__);
    StringRef(data.noise_group).copy_utf8_truncated(new_group->name);
    group = mesh->vertex_group_names.count();
    BLI_addtail(&mesh->vertex_group_names, new_group);
    if (group == 0) {
      mesh->vertex_group_active_index = 1;
    }
  }

  const uint32_t seed = uint32_t(data.noise_seed);
  const float3 offset = 256.0f * float3(noise::hash_to_float(seed, 0),
                                        noise::hash_to_float(seed, 1),
                                        noise::hash_to_float(seed, 2));
  const Span<float3> positions = mesh->vert_positions();
  MutableSpan<MDeformVert> weights = mesh->deform_verts_for_write();
  threading::parallel_for(positions.index_range(), 1024, [&](const IndexRange range) {
    for (const int i : range) {
      const float weight = data.noise_pattern == MOD_VERTEX_GROUPS_NOISE_SMOOTH ?
                               noise::perlin(positions[i] * data.noise_scale + offset) :
                               noise::hash_to_float(i, seed);
      BKE_defvert_ensure_index(&weights[i], group)->weight = std::clamp(weight, 0.0f, 1.0f);
    }
  });
  return mesh;
}

static void required_data_mask(ModifierData * /*md*/, CustomData_MeshMasks *mask)
{
  mask->vmask |= CD_MASK_MDEFORMVERT;
}

static void foreach_ID_link(ModifierData *md, Object *ob, IDWalkFunc walk, void *user_data)
{
  auto &data = *reinterpret_cast<VertexGroupsModifierData *>(md);
  walk(user_data, ob, reinterpret_cast<ID **>(&data.binding), IDWALK_CB_USER);
}

static void update_depsgraph(ModifierData *md, const ModifierUpdateDepsgraphContext *ctx)
{
  const auto &data = *reinterpret_cast<const VertexGroupsModifierData *>(md);
  if (data.binding) {
    DEG_add_object_relation(ctx->node, data.binding, DEG_OB_COMP_GEOMETRY, "Vertex group binding");
  }
}

static void panel_draw(const bContext * /*C*/, Panel *panel)
{
  ui::Layout &layout = *panel->layout;
  PointerRNA *ptr = modifier_panel_get_property_pointers(panel, nullptr);
  const auto &data = *static_cast<const VertexGroupsModifierData *>(ptr->data);
  if (data.binding) {
    if (data.binding->type == OB_MESH) {
      const Mesh *mesh = id_cast<const Mesh *>(data.binding->data);
      for (const bDeformGroup &group : mesh->vertex_group_names) {
        layout.label(group.name, ICON_GROUP_VERTEX);
      }
    }
  }
  PointerRNA op = layout.op(
      "OBJECT_OT_evaluated_groups_edit", IFACE_("Edit Groups"), ICON_EDITMODE_HLT);
  RNA_string_set(&op, "modifier", data.modifier.name);
  layout.prop(ptr, "noise_pattern", UI_ITEM_NONE, std::nullopt, ICON_NONE);
  if (data.noise_pattern != MOD_VERTEX_GROUPS_NOISE_NONE) {
    layout.prop(ptr, "noise_group", UI_ITEM_NONE, std::nullopt, ICON_NONE);
    layout.prop(ptr, "noise_seed", UI_ITEM_NONE, std::nullopt, ICON_NONE);
    if (data.noise_pattern == MOD_VERTEX_GROUPS_NOISE_SMOOTH) {
      layout.prop(ptr, "noise_scale", UI_ITEM_NONE, std::nullopt, ICON_NONE);
    }
  }
  modifier_error_message_draw(layout, ptr);
}

static void panel_register(ARegionType *region_type)
{
  modifier_panel_register(region_type, eModifierType_VertexGroups, panel_draw);
}

ModifierTypeInfo modifierType_VertexGroups = {
    /*idname*/ "VertexGroups",
    /*name*/ N_("Vertex Groups"),
    /*struct_name*/ "VertexGroupsModifierData",
    /*struct_size*/ sizeof(VertexGroupsModifierData),
    /*srna*/ &RNA_VertexGroupsModifier,
    /*type*/ ModifierTypeType::NonGeometrical,
    /*flags*/ eModifierTypeFlag_AcceptsMesh | eModifierTypeFlag_SupportsMapping,
    /*icon*/ ICON_GROUP_VERTEX,
    /*copy_data*/ BKE_modifier_copydata_generic,
    /*deform_verts*/ nullptr,
    /*deform_matrices*/ nullptr,
    /*deform_verts_EM*/ nullptr,
    /*deform_matrices_EM*/ nullptr,
    /*modify_mesh*/ modify_mesh,
    /*modify_geometry_set*/ nullptr,
    /*init_data*/ init_data,
    /*required_data_mask*/ required_data_mask,
    /*free_data*/ nullptr,
    /*is_disabled*/ nullptr,
    /*update_depsgraph*/ update_depsgraph,
    /*depends_on_time*/ nullptr,
    /*depends_on_normals*/ nullptr,
    /*foreach_ID_link*/ foreach_ID_link,
    /*foreach_tex_link*/ nullptr,
    /*free_runtime_data*/ nullptr,
    /*panel_register*/ panel_register,
    /*blend_write*/ nullptr,
    /*blend_read*/ nullptr,
    /*foreach_cache*/ nullptr,
    /*foreach_working_space_color*/ nullptr,
};

}  // namespace blender
