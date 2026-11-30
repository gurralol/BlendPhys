/* SPDX-FileCopyrightText: 2005 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup modifiers
 */

#include <algorithm>
#include <optional>

#include "BLI_array.hh"
#include "BLI_map.hh"
#include "BLI_math_vector_types.hh"
#include "BLI_set.hh"
#include "BLI_span.hh"

#include "BLT_translation.hh"

#include "DNA_mesh_types.h"
#include "DNA_screen_types.h"

#include "BKE_attribute.hh"
#include "BKE_lib_id.hh"
#include "BKE_lib_query.hh"
#include "BKE_mesh.hh"
#include "BKE_mesh_mirror.hh"
#include "BKE_modifier.hh"

#include "UI_interface_layout.hh"
#include "UI_resources.hh"

#include "RNA_access.hh"
#include "RNA_prototypes.hh"

#include "MEM_guardedalloc.h"

#include "DEG_depsgraph_build.hh"

#include "MOD_ui_common.hh"

#include "GEO_mesh_copy_selection.hh"
#include "GEO_mesh_merge_verts.hh"
#include "GEO_mesh_tetrahedra.hh"

#include "MOD_tetrahedralize.hh"

namespace blender {

static void init_data(ModifierData *md)
{
  MirrorModifierData *mmd = reinterpret_cast<MirrorModifierData *>(md);
  INIT_DEFAULT_STRUCT_AFTER(mmd, modifier);
}

static void foreach_ID_link(ModifierData *md, Object *ob, IDWalkFunc walk, void *user_data)
{
  MirrorModifierData *mmd = reinterpret_cast<MirrorModifierData *>(md);

  walk(user_data, ob, reinterpret_cast<ID **>(&mmd->mirror_ob), IDWALK_CB_NOP);
}

static void update_depsgraph(ModifierData *md, const ModifierUpdateDepsgraphContext *ctx)
{
  MirrorModifierData *mmd = reinterpret_cast<MirrorModifierData *>(md);
  if (mmd->mirror_ob != nullptr) {
    DEG_add_object_relation(ctx->node, mmd->mirror_ob, DEG_OB_COMP_TRANSFORM, "Mirror Modifier");
    DEG_add_depends_on_transform_relation(ctx->node, "Mirror Modifier");
  }
}

static bool has_tetrahedra(const Mesh &mesh)
{
  const bke::AttributeAccessor attributes = mesh.attributes();
  for (const StringRef name : {tetrahedralize::cell_ab_attribute,
                               tetrahedralize::cell_cd_attribute,
                               tetrahedralize::center_attribute,
                               tetrahedralize::inner_attribute})
  {
    if (attributes.contains(name)) {
      return true;
    }
  }
  return false;
}

static void remove_tetrahedra(Mesh &mesh)
{
  bke::MutableAttributeAccessor attributes = mesh.attributes_for_write();
  for (const StringRef name : {tetrahedralize::cell_ab_attribute,
                               tetrahedralize::cell_cd_attribute,
                               tetrahedralize::center_attribute,
                               tetrahedralize::inner_attribute})
  {
    attributes.remove(name);
  }
}

/** The cell's vertices in increasing order, the same for every winding. */
static int4 cell_key(tetrahedralize::Cell cell)
{
  std::sort(cell.begin(), cell.end());
  return int4(cell[0], cell[1], cell[2], cell[3]);
}

static int3 triangle_key(std::array<int, 3> triangle)
{
  std::sort(triangle.begin(), triangle.end());
  return int3(triangle[0], triangle[1], triangle[2]);
}

/**
 * Remove the faces that lie between two cells. They are where the original and its mirror image
 * were merged, and are inside the volume now, where the surface of a tetrahedral mesh never is.
 */
static Mesh *remove_inner_faces(Mesh *mesh, const Span<tetrahedralize::Cell> cells)
{
  Map<int3, int> cells_per_face;
  for (const tetrahedralize::Cell &cell : cells) {
    for (const int skip : IndexRange(4)) {
      std::array<int, 3> triangle;
      int count = 0;
      for (const int i : IndexRange(4)) {
        if (i != skip) {
          triangle[count++] = cell[i];
        }
      }
      cells_per_face.add_or_modify(
          triangle_key(triangle), [](int *value) { *value = 1; }, [](int *value) { ++*value; });
    }
  }
  const OffsetIndices faces = mesh->faces();
  const Span<int> corner_verts = mesh->corner_verts();
  Array<bool> keep(faces.size(), true);
  bool any_inner = false;
  for (const int face : faces.index_range()) {
    const Span<int> verts = corner_verts.slice(faces[face]);
    if (verts.size() == 3 &&
        cells_per_face.lookup_default(triangle_key({verts[0], verts[1], verts[2]}), 0) >= 2)
    {
      keep[face] = false;
      any_inner = true;
    }
  }
  if (!any_inner) {
    return mesh;
  }
  /* Keep every vertex and edge, so that the cell table stays as it is. */
  const std::optional<Mesh *> result = geometry::mesh_copy_selection_keep_edges(
      *mesh, VArray<bool>::from_span(keep), bke::AttrDomain::Face);
  if (!result || !*result) {
    return mesh;
  }
  BKE_id_free(nullptr, mesh);
  return *result;
}

/**
 * Tetrahedralize stores its cells as vertex indices in attributes, which the mirror copies
 * without renumbering. Write the cells again in the numbering of the result: the original cells,
 * then their mirror images, whose winding is reversed like the mirror's faces. When vertices on
 * the mirror plane were merged, \a vert_final_map gives each vertex of the mirrored mesh its index
 * after the merge.
 */
static Mesh *mirror_tetrahedra(Mesh *result,
                               const Span<tetrahedralize::Cell> src_cells,
                               const int src_verts_num,
                               const Span<int> vert_final_map)
{
  remove_tetrahedra(*result);
  const bool merged = !vert_final_map.is_empty();
  Vector<tetrahedralize::Cell> cells;
  cells.reserve(src_cells.size() * 2);
  Set<int4> added;
  auto add = [&](tetrahedralize::Cell cell) {
    if (merged) {
      for (int &vertex : cell) {
        vertex = vert_final_map[vertex];
      }
      /* A cell that lies flat on the mirror plane is its own mirror image. */
      if (!added.add(cell_key(cell))) {
        return;
      }
    }
    cells.append(cell);
  };
  for (const tetrahedralize::Cell &cell : src_cells) {
    add(cell);
  }
  for (const tetrahedralize::Cell &cell : src_cells) {
    add({cell[1] + src_verts_num, cell[0] + src_verts_num, cell[2] + src_verts_num,
         cell[3] + src_verts_num});
  }
  if (cells.size() > result->edges_num) {
    /* The table has one row per edge. Merging removes few edges, so this doesn't happen. */
    return result;
  }
  tetrahedralize::write_cells(*result, cells);
  return merged ? remove_inner_faces(result, cells) : result;
}

static Mesh *mirror_apply_on_axis(MirrorModifierData *mmd,
                                  Object *ob,
                                  ModifierData *md,
                                  Mesh *mesh,
                                  const int axis,
                                  const bool use_correct_order_on_merge)
{
  const bool do_bisect = ((axis == 0 && mmd->flag & MOD_MIR_BISECT_AXIS_X) ||
                          (axis == 1 && mmd->flag & MOD_MIR_BISECT_AXIS_Y) ||
                          (axis == 2 && mmd->flag & MOD_MIR_BISECT_AXIS_Z));
  /* Read the cells before mirroring, while their vertex indices are those of the input. */
  const bool tetrahedra = has_tetrahedra(*mesh);
  std::optional<Vector<tetrahedralize::Cell>> src_cells;
  if (tetrahedra) {
    if (do_bisect) {
      BKE_modifier_set_warning(
          ob, md, "Bisect cuts the tetrahedra: place Tetrahedralize below this modifier");
    }
    else {
      src_cells = tetrahedralize::read_cells(*mesh);
      if (!src_cells || src_cells->size() > mesh->edges_num) {
        src_cells.reset();
        BKE_modifier_set_warning(ob, md, "Invalid tetrahedral connectivity");
      }
    }
  }
  const int src_verts_num = mesh->verts_num;

  int *vert_merge_map = nullptr;
  int vert_merge_map_len;
  Array<int> vert_final_map;
  Mesh *result = mesh;
  result = BKE_mesh_mirror_apply_mirror_on_axis_for_modifier(
      mmd, ob, result, axis, use_correct_order_on_merge, &vert_merge_map, &vert_merge_map_len);

  if (vert_merge_map) {
    /* Slow - so only call if one or more merge verts are found,
     * users may leave this on and not realize there is nothing to merge - campbell */

    /* TODO(mano-wii): Polygons with all vertices merged are the ones that form duplicates.
     * Therefore the duplicate face test can be skipped. */
    if (vert_merge_map_len) {
      if (src_cells) {
        /* The merge keeps the order of the other vertices. It changes the map, so read it
         * first. */
        const Span<int> map(vert_merge_map, result->verts_num);
        vert_final_map.reinitialize(map.size());
        int kept = 0;
        for (const int i : map.index_range()) {
          if (map[i] == -1) {
            vert_final_map[i] = kept++;
          }
        }
        for (const int i : map.index_range()) {
          if (map[i] != -1) {
            vert_final_map[i] = vert_final_map[map[i]];
          }
        }
      }
      Mesh *tmp = result;
      result = geometry::mesh_merge_verts(
          *tmp, MutableSpan<int>{vert_merge_map, result->verts_num}, vert_merge_map_len, false);
      BKE_id_free(nullptr, tmp);
    }
    MEM_delete(vert_merge_map);
  }

  if (src_cells) {
    result = mirror_tetrahedra(result, *src_cells, src_verts_num, vert_final_map);
  }
  else if (tetrahedra) {
    /* Cells that refer to other vertices would be read as a different, broken volume. */
    remove_tetrahedra(*result);
  }

  return result;
}

Mesh *tetrahedralize::mirror_volume(Mesh *mesh, Object *ob, ModifierData *md, const int axis)
{
  MirrorModifierData mmd;
  /* Swap .L and .R vertex groups on the mirror image, but leave UVs as they are. */
  mmd.flag = MOD_MIR_VGROUP;
  mmd.mirror_ob = nullptr;
  /* Merge only the vertices exactly on the plane. The square of this tolerance is still a
   * normal float, so flushing denormals to zero can't turn the merge off. */
  mmd.tolerance = 1e-18f;
  return mirror_apply_on_axis(&mmd, ob, md, mesh, axis, true);
}

static Mesh *mirrorModifier__doMirror(MirrorModifierData *mmd,
                                      ModifierData *md,
                                      Object *ob,
                                      Mesh *mesh)
{
  Mesh *result = mesh;
  const bool use_correct_order_on_merge = mmd->use_correct_order_on_merge;

  /* check which axes have been toggled and mirror accordingly */
  if (mmd->flag & MOD_MIR_AXIS_X) {
    result = mirror_apply_on_axis(mmd, ob, md, result, 0, use_correct_order_on_merge);
  }
  if (mmd->flag & MOD_MIR_AXIS_Y) {
    Mesh *tmp = result;
    result = mirror_apply_on_axis(mmd, ob, md, result, 1, use_correct_order_on_merge);
    if (tmp != mesh) {
      /* free intermediate results */
      BKE_id_free(nullptr, tmp);
    }
  }
  if (mmd->flag & MOD_MIR_AXIS_Z) {
    Mesh *tmp = result;
    result = mirror_apply_on_axis(mmd, ob, md, result, 2, use_correct_order_on_merge);
    if (tmp != mesh) {
      /* free intermediate results */
      BKE_id_free(nullptr, tmp);
    }
  }

  return result;
}

static Mesh *modify_mesh(ModifierData *md, const ModifierEvalContext *ctx, Mesh *mesh)
{
  Mesh *result;
  MirrorModifierData *mmd = reinterpret_cast<MirrorModifierData *>(md);

  result = mirrorModifier__doMirror(mmd, md, ctx->object, mesh);

  return result;
}

static void panel_draw(const bContext * /*C*/, Panel *panel)
{
  ui::Layout *row, *sub;
  ui::Layout &layout = *panel->layout;
  const ui::eUI_Item_Flag toggles_flag = ui::ITEM_R_TOGGLE | ui::ITEM_R_FORCE_BLANK_DECORATE;

  PropertyRNA *prop;
  PointerRNA ob_ptr;
  PointerRNA *ptr = modifier_panel_get_property_pointers(panel, &ob_ptr);
  MirrorModifierData *mmd = static_cast<MirrorModifierData *>(ptr->data);
  bool has_bisect = (mmd->flag &
                     (MOD_MIR_BISECT_AXIS_X | MOD_MIR_BISECT_AXIS_Y | MOD_MIR_BISECT_AXIS_Z));

  ui::Layout &col = layout.column(false);
  col.use_property_split_set(true);

  prop = RNA_struct_find_property(ptr, "use_axis");
  row = &col.row(true, IFACE_("Axis"));
  row->prop(ptr, prop, 0, 0, toggles_flag, IFACE_("X"), ICON_NONE);
  row->prop(ptr, prop, 1, 0, toggles_flag, IFACE_("Y"), ICON_NONE);
  row->prop(ptr, prop, 2, 0, toggles_flag, IFACE_("Z"), ICON_NONE);

  prop = RNA_struct_find_property(ptr, "use_bisect_axis");
  row = &col.row(true, IFACE_("Bisect"));
  row->prop(ptr, prop, 0, 0, toggles_flag, IFACE_("X"), ICON_NONE);
  row->prop(ptr, prop, 1, 0, toggles_flag, IFACE_("Y"), ICON_NONE);
  row->prop(ptr, prop, 2, 0, toggles_flag, IFACE_("Z"), ICON_NONE);

  prop = RNA_struct_find_property(ptr, "use_bisect_flip_axis");
  row = &col.row(true, IFACE_("Flip"));
  row->active_set(has_bisect);
  row->prop(ptr, prop, 0, 0, toggles_flag, IFACE_("X"), ICON_NONE);
  row->prop(ptr, prop, 1, 0, toggles_flag, IFACE_("Y"), ICON_NONE);
  row->prop(ptr, prop, 2, 0, toggles_flag, IFACE_("Z"), ICON_NONE);

  col.separator();

  col.prop(ptr, "mirror_object", UI_ITEM_NONE, std::nullopt, ICON_NONE);

  col.prop(
      ptr, "use_clip", UI_ITEM_NONE, CTX_IFACE_(BLT_I18NCONTEXT_ID_MESH, "Clipping"), ICON_NONE);

  row = &col.row(true, IFACE_("Merge"));
  row->prop(ptr, "use_mirror_merge", UI_ITEM_NONE, "", ICON_NONE);
  sub = &row->row(true);
  sub->active_set(RNA_boolean_get(ptr, "use_mirror_merge"));
  sub->prop(ptr, "merge_threshold", UI_ITEM_NONE, "", ICON_NONE);

  sub = &col.row(true);
  sub->active_set(has_bisect);
  sub->prop(ptr, "bisect_threshold", UI_ITEM_NONE, IFACE_("Bisect Distance"), ICON_NONE);

  modifier_error_message_draw(layout, ptr);
}

static void data_panel_draw(const bContext * /*C*/, Panel *panel)
{
  ui::Layout *col, *row, *sub;
  ui::Layout &layout = *panel->layout;

  PointerRNA *ptr = modifier_panel_get_property_pointers(panel, nullptr);

  layout.use_property_split_set(true);

  col = &layout.column(true);
  row = &col->row(true, IFACE_("Mirror U"));
  row->use_property_decorate_set(false);
  sub = &row->row(true);
  sub->prop(ptr, "use_mirror_u", UI_ITEM_NONE, "", ICON_NONE);
  sub = &sub->row(true);
  sub->active_set(RNA_boolean_get(ptr, "use_mirror_u"));
  sub->prop(ptr, "mirror_offset_u", ui::ITEM_R_SLIDER, "", ICON_NONE);
  row->decorator(ptr, "mirror_offset_u", 0);

  row = &col->row(true, IFACE_("V"));
  row->use_property_decorate_set(false);
  sub = &row->row(true);
  sub->prop(ptr, "use_mirror_v", UI_ITEM_NONE, "", ICON_NONE);
  sub = &sub->row(true);
  sub->active_set(RNA_boolean_get(ptr, "use_mirror_v"));
  sub->prop(ptr, "mirror_offset_v", ui::ITEM_R_SLIDER, "", ICON_NONE);
  row->decorator(ptr, "mirror_offset_v", 0);

  col = &layout.column(true);
  col->prop(ptr, "offset_u", ui::ITEM_R_SLIDER, IFACE_("Offset U"), ICON_NONE);
  col->prop(ptr, "offset_v", ui::ITEM_R_SLIDER, IFACE_("V"), ICON_NONE);

  layout.prop(ptr, "use_mirror_vertex_groups", UI_ITEM_NONE, IFACE_("Vertex Groups"), ICON_NONE);
  layout.prop(ptr, "use_mirror_udim", UI_ITEM_NONE, IFACE_("Flip UDIM"), ICON_NONE);
}

static void panel_register(ARegionType *region_type)
{
  PanelType *panel_type = modifier_panel_register(region_type, eModifierType_Mirror, panel_draw);
  modifier_subpanel_register(region_type, "data", "Data", nullptr, data_panel_draw, panel_type);
}

ModifierTypeInfo modifierType_Mirror = {
    /*idname*/ "Mirror",
    /*name*/ N_("Mirror"),
    /*struct_name*/ "MirrorModifierData",
    /*struct_size*/ sizeof(MirrorModifierData),
    /*srna*/ &RNA_MirrorModifier,
    /*type*/ ModifierTypeType::Constructive,
    /*flags*/ eModifierTypeFlag_AcceptsMesh | eModifierTypeFlag_SupportsMapping |
        eModifierTypeFlag_SupportsEditmode | eModifierTypeFlag_EnableInEditmode |
        eModifierTypeFlag_AcceptsCVs,
    /*icon*/ ICON_MOD_MIRROR,

    /*copy_data*/ BKE_modifier_copydata_generic,

    /*deform_verts*/ nullptr,
    /*deform_matrices*/ nullptr,
    /*deform_verts_EM*/ nullptr,
    /*deform_matrices_EM*/ nullptr,
    /*modify_mesh*/ modify_mesh,
    /*modify_geometry_set*/ nullptr,

    /*init_data*/ init_data,
    /*required_data_mask*/ nullptr,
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
