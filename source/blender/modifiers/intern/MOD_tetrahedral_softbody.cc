/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup modifiers
 *
 * The Tetrahedral Soft Body modifier: flesh made of the cells of a tetrahedral mesh. The shared
 * physics world in `MOD_physics_world.cc` reads and simulates it.
 */

#include <algorithm>

#include "BLI_listbase.h"

#include "BKE_lib_id.hh"
#include "BKE_lib_query.hh"
#include "BKE_mesh.hh"
#include "BKE_modifier.hh"
#include "BKE_pointcache.h"
#include "BLO_read_write.hh"
#include "BLT_translation.hh"
#include "DNA_mesh_types.h"
#include "DNA_object_force_types.h"
#include "DNA_object_types.h"
#include "DNA_screen_types.h"
#include "MEM_guardedalloc.h"
#include "MOD_physics_world.hh"
#include "MOD_ui_common.hh"
#include "RNA_prototypes.hh"
#include "UI_interface_layout.hh"
#include "UI_resources.hh"

namespace blender {

static void free_runtime_data(void *runtime)
{
  physics_world::free_runtime(runtime);
}

static void free_data(ModifierData *md)
{
  auto *data = reinterpret_cast<TetrahedralSoftbodyModifierData *>(md);
  physics_world::free_runtime(md->runtime);
  md->runtime = nullptr;
  data->pin_groups.free_no_destruct();
  data->attachments.free_no_destruct();
  if (!(md->flag & eModifierFlag_SharedCaches)) {
    BKE_ptcache_free_list(&data->ptcaches);
  }
  data->ptcaches.clear_no_delete();
  data->point_cache = nullptr;
}

static void init_data(ModifierData *md)
{
  auto *data = reinterpret_cast<TetrahedralSoftbodyModifierData *>(md);
  INIT_DEFAULT_STRUCT_AFTER(data, modifier);
  BLI_addtail(&data->pin_groups, MEM_new<PhysicsPinGroup>(__func__));
  data->point_cache = BKE_ptcache_add(&data->ptcaches);
}

static void copy_data(const ModifierData *md, ModifierData *target, const int flag)
{
  const auto *source = reinterpret_cast<const TetrahedralSoftbodyModifierData *>(md);
  auto *copy = reinterpret_cast<TetrahedralSoftbodyModifierData *>(target);
  BKE_modifier_copydata_generic(md, target, flag);
  BLI_duplicatelist(&copy->pin_groups, &source->pin_groups);
  BLI_duplicatelist(&copy->attachments, &source->attachments);
  if (flag & LIB_ID_COPY_SET_COPIED_ON_WRITE) {
    target->flag |= eModifierFlag_SharedCaches;
  }
  else {
    target->flag &= ~eModifierFlag_SharedCaches;
    const int active = BLI_findindex(&source->ptcaches, source->point_cache);
    BKE_ptcache_copy_list(&copy->ptcaches, &source->ptcaches, flag);
    copy->point_cache = static_cast<PointCache *>(BLI_findlink(&copy->ptcaches, active));
  }
}

static void blend_write(BlendWriter *writer, const ID * /*owner*/, const ModifierData *md)
{
  const auto *data = reinterpret_cast<const TetrahedralSoftbodyModifierData *>(md);
  writer->write_struct(data);
  writer->write_struct_list(&data->pin_groups);
  writer->write_struct_list(&data->attachments);
  BKE_ptcache_blend_write(writer, &const_cast<TetrahedralSoftbodyModifierData *>(data)->ptcaches);
}

static void blend_read(BlendDataReader *reader, ModifierData *md)
{
  auto *data = reinterpret_cast<TetrahedralSoftbodyModifierData *>(md);
  BLO_read_struct_list(reader, PhysicsPinGroup, &data->pin_groups);
  BLO_read_struct_list(reader, PhysicsAttachment, &data->attachments);
  if (data->ptcaches.first) {
    BKE_ptcache_blend_read_data(reader, &data->ptcaches, &data->point_cache, false);
  }
  else {
    /* Files from before the modifier used Blender's point cache. */
    data->point_cache = BKE_ptcache_add(&data->ptcaches);
  }
  /* Older BlendPhys files have zeroes for all three new fields. Density is always positive
   * in files that store these settings, even when friction is zero or the floor is off. */
  if (data->density == 0.0f) {
    const TetrahedralSoftbodyModifierData defaults{};
    data->density = defaults.density;
    data->floor_friction = defaults.floor_friction;
    data->use_floor = defaults.use_floor;
  }
  /* Quality is positive in every file with scene collision settings. Retain floor-only
   * playback in older scenes, including those that already contain Cloth colliders. */
  if (data->collision_quality == 0) {
    const TetrahedralSoftbodyModifierData defaults{};
    data->collision_quality = defaults.collision_quality;
    data->distance_min = defaults.distance_min;
    data->self_distance_min = defaults.self_distance_min;
    data->self_friction = defaults.self_friction;
    data->use_collision = false;
  }
  /* Strand density is positive in every file with strand settings. */
  if (data->strand_density == 0.0f) {
    const TetrahedralSoftbodyModifierData defaults{};
    data->strand_density = defaults.strand_density;
    data->strand_stretch_compliance = defaults.strand_stretch_compliance;
    data->strand_bending_compliance = defaults.strand_bending_compliance;
    data->strand_radius = defaults.strand_radius;
  }
  /* Cloth density is positive in every file with cloth settings. */
  if (data->cloth_density == 0.0f) {
    const TetrahedralSoftbodyModifierData defaults{};
    data->cloth_density = defaults.cloth_density;
    data->cloth_stretch_compliance = defaults.cloth_stretch_compliance;
    data->cloth_bending_compliance = defaults.cloth_bending_compliance;
  }
  /* Density at full weight is positive in every file with property weights. */
  if (data->density_max == 0.0f) {
    data->density_max = data->density;
    data->shear_compliance_max = data->edge_compliance;
    data->volume_compliance_max = data->volume_compliance;
    data->damping_max = data->damping;
  }
}

static void required_data_mask(ModifierData *md, CustomData_MeshMasks *mask)
{
  const auto *data = reinterpret_cast<const TetrahedralSoftbodyModifierData *>(md);
  const bool has_pin_group = std::any_of(
      data->pin_groups.begin(),
      data->pin_groups.end(),
      [](const PhysicsPinGroup &pin) { return pin.vertex_group[0] != '\0'; });
  const bool has_attachment = !BLI_listbase_is_empty(&data->attachments);
  if (has_pin_group || has_attachment || data->vertex_group_object_collisions[0] ||
      data->vertex_group_self_collisions[0] || data->vertex_group_density[0] ||
      data->vertex_group_shear[0] || data->vertex_group_volume[0] || data->vertex_group_damping[0])
  {
    mask->vmask |= CD_MASK_MDEFORMVERT;
  }
}

static void deform_verts(ModifierData *md,
                         const ModifierEvalContext *ctx,
                         Mesh *mesh,
                         MutableSpan<float3> positions)
{
  physics_world::deform(md, ctx, mesh, positions);
}

static bool depends_on_time(Scene * /*scene*/, ModifierData * /*md*/)
{
  return true;
}

static void update_depsgraph(ModifierData *md, const ModifierUpdateDepsgraphContext *ctx)
{
  physics_world::update_depsgraph(md, ctx);
}

static void foreach_ID_link(ModifierData *md, Object *object, IDWalkFunc walk, void *user_data)
{
  auto *data = reinterpret_cast<TetrahedralSoftbodyModifierData *>(md);
  walk(user_data, object, reinterpret_cast<ID **>(&data->collision_collection), IDWALK_CB_NOP);
  walk(user_data, object, reinterpret_cast<ID **>(&data->world_object), IDWALK_CB_NOP);
  walk(user_data, object, reinterpret_cast<ID **>(&data->driver_object), IDWALK_CB_NOP);
  for (PhysicsPinGroup &pin : data->pin_groups) {
    walk(user_data, object, reinterpret_cast<ID **>(&pin.object), IDWALK_CB_NOP);
  }
  for (PhysicsAttachment &attachment : data->attachments) {
    walk(user_data, object, reinterpret_cast<ID **>(&attachment.target), IDWALK_CB_NOP);
  }
}

static void panel_draw(const bContext * /*C*/, Panel *panel)
{
  ui::Layout &layout = *panel->layout;
  PointerRNA *ptr = modifier_panel_get_property_pointers(panel, nullptr);
  layout.label(RPT_("Settings are inside the Physics tab"), ICON_NONE);
  modifier_error_message_draw(layout, ptr);
}

static void panel_register(ARegionType *region_type)
{
  modifier_panel_register(region_type, eModifierType_TetrahedralSoftbody, panel_draw);
}

ModifierTypeInfo modifierType_TetrahedralSoftbody = {
    /*idname*/ "TetrahedralSoftbody",
    /*name*/ N_("Tetrahedral Soft Body"),
    /*struct_name*/ "TetrahedralSoftbodyModifierData",
    /*struct_size*/ sizeof(TetrahedralSoftbodyModifierData),
    /*srna*/ &RNA_TetrahedralSoftbodyModifier,
    /*type*/ ModifierTypeType::OnlyDeform,
    /*flags*/ eModifierTypeFlag_AcceptsMesh | eModifierTypeFlag_Single |
        eModifierTypeFlag_UsesPointCache,
    /*icon*/ ICON_MOD_SOFT,

    /*copy_data*/ copy_data,
    /*deform_verts*/ deform_verts,
    /*deform_matrices*/ nullptr,
    /*deform_verts_EM*/ nullptr,
    /*deform_matrices_EM*/ nullptr,
    /*modify_mesh*/ nullptr,
    /*modify_geometry_set*/ nullptr,
    /*init_data*/ init_data,
    /*required_data_mask*/ required_data_mask,
    /*free_data*/ free_data,
    /*is_disabled*/ nullptr,
    /*update_depsgraph*/ update_depsgraph,
    /*depends_on_time*/ depends_on_time,
    /*depends_on_normals*/ nullptr,
    /*foreach_ID_link*/ foreach_ID_link,
    /*foreach_tex_link*/ nullptr,
    /*free_runtime_data*/ free_runtime_data,
    /*panel_register*/ panel_register,
    /*blend_write*/ blend_write,
    /*blend_read*/ blend_read,
    /*foreach_cache*/ nullptr,
    /*foreach_working_space_color*/ nullptr,
};

}  // namespace blender
