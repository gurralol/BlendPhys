/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edsculpt
 */

#include "BLI_math_vector.hh"
#include "BLI_task.hh"

#include "BKE_attribute.hh"
#include "BKE_bvhutils.hh"
#include "BKE_context.hh"
#include "BKE_mesh.hh"
#include "BKE_multires.hh"
#include "BKE_object_types.hh"
#include "BKE_paint.hh"
#include "BKE_report.hh"
#include "DEG_depsgraph.hh"
#include "DNA_object_types.h"
#include "RNA_access.hh"
#include "RNA_define.hh"
#include "UI_interface.hh"
#include "UI_interface_layout.hh"
#include "UI_resources.hh"
#include "WM_api.hh"
#include "WM_types.hh"

#include "sculpt_intern.hh"
#include "sculpt_layer_undo.hh"

namespace blender::ed::sculpt_paint {
namespace surface_mask {

enum Source { Store, Restore, Delete, Cavity, Ridge, Up, Thin, Material, FaceSet, Attribute };
enum Combine { Replace, Union, Subtract, Intersect };

/* Saved masks and generated masks must undo in sequence with PBVH
 * strokes, including creation and removal of the actual attribute. */
struct MaskChange final : undo::LayerChange {
  std::string name;
  Array<float> saved;
  int count;
  bool existed;

  MaskChange(const Mesh &mesh, const std::string &name) : name(name), count(mesh.verts_num)
  {
    const auto attr = mesh.attributes().lookup<float>(name, bke::AttrDomain::Point);
    existed = bool(attr);
    if (attr) {
      saved.reinitialize(count);
      attr.varray.materialize(saved);
    }
    bytes = sizeof(float) * count;
  }

  void swap_state(bContext *, Object &object) override
  {
    Mesh &mesh = *id_cast<Mesh *>(object.data);
    if (count != mesh.verts_num) {
      return;
    }
    MaskChange other(mesh, name);
    auto attrs = mesh.attributes_for_write();
    if (existed) {
      auto dest = attrs.lookup_or_add_for_write_span<float>(name, bke::AttrDomain::Point);
      if (!dest) {
        return;
      }
      dest.span.copy_from(saved);
      dest.finish();
    }
    else {
      attrs.remove(name);
    }
    existed = other.existed;
    saved = std::move(other.saved);
    BKE_sculptsession_free_pbvh(object);
    DEG_id_tag_update(&mesh.id, ID_RECALC_GEOMETRY);
    WM_main_add_notifier(NC_GEOM | ND_DATA, &mesh.id);
  }
};

static bool poll(bContext *C)
{
  if (!sculpt_mode_poll(C)) {
    return false;
  }
  Object *ob = CTX_data_active_object(C);
  return !ob->runtime->sculpt_session->bm && !BKE_sculpt_multires_active(CTX_data_scene(C), ob);
}

static wmOperatorStatus execute(bContext *C, wmOperator *op)
{
  Object &ob = *CTX_data_active_object(C);
  Mesh &mesh = *id_cast<Mesh *>(ob.data);
  const int source = RNA_enum_get(op->ptr, "source");
  const int combine = RNA_enum_get(op->ptr, "combine");
  const float strength = RNA_float_get(op->ptr, "strength");
  const float distance = RNA_float_get(op->ptr, "distance");
  const int face_set = RNA_int_get(op->ptr, "face_set");
  const std::string label = RNA_string_get(op->ptr, "name");
  const std::string name = source == Attribute ? label : "Sculpt Mask " + label;
  auto attrs = mesh.attributes_for_write();
  if (ELEM(source, Restore, Store, Delete, Attribute) && label.empty()) {
    return OPERATOR_CANCELLED;
  }
  const std::string destination = ELEM(source, Store, Delete) ? name : ".sculpt_mask";
  const auto meta = attrs.lookup_meta_data(destination);
  if (meta && (meta->domain != bke::AttrDomain::Point || meta->data_type != bke::AttrType::Float))
  {
    BKE_report(op->reports, RPT_ERROR, "An incompatible attribute already uses this mask name");
    return OPERATOR_CANCELLED;
  }
  auto change = std::make_unique<MaskChange>(mesh, destination);
  if (source == Delete) {
    if (!attrs.remove(name)) {
      return OPERATOR_CANCELLED;
    }
  }
  else {
    const VArraySpan<float> mask = *attrs.lookup_or_default<float>(
        ".sculpt_mask", bke::AttrDomain::Point, 0.0f);
    Array<float> field(mesh.verts_num, 0.0f);
    if (source == Store) {
      field.as_mutable_span().copy_from(mask);
    }
    else if (ELEM(source, Restore, Attribute)) {
      const auto attr = attrs.lookup<float>(name, bke::AttrDomain::Point);
      if (!attr) {
        BKE_report(op->reports, RPT_ERROR, "No matching mask or scalar attribute");
        return OPERATOR_CANCELLED;
      }
      attr.varray.materialize(field);
    }
    else if (ELEM(source, Material, FaceSet)) {
      const VArraySpan<int> values = *attrs.lookup_or_default<int>(
          source == Material ? "material_index" : ".sculpt_face_set", bke::AttrDomain::Face, 0);
      const GroupedSpan<int> faces = mesh.vert_to_face_map();
      const int match = source == Material ? std::max(int(ob.actcol) - 1, 0) : face_set;
      for (const int i : field.index_range()) {
        for (const int f : faces[i]) {
          if (values[f] == match) {
            field[i] = 1;
            break;
          }
        }
      }
    }
    else {
      const Span<float3> positions = mesh.vert_positions();
      const Span<float3> normals = mesh.vert_normals();
      if (source == Thin) {
        bke::BVHTreeFromMesh bvh = mesh.bvh_corner_tris();
        if (!bvh.tree) {
          return OPERATOR_CANCELLED;
        }
        threading::parallel_for(field.index_range(), 512, [&](const IndexRange range) {
          for (const int i : range) {
            BVHTreeRayHit hit{};
            hit.index = -1;
            hit.dist = distance;
            const float3 dir = -normals[i];
            const float3 origin = positions[i] + distance * 1e-4f * dir;
            if (!math::is_zero(dir) &&
                BLI_bvhtree_ray_cast(bvh.tree, origin, dir, 0, &hit, bvh.raycast_callback, &bvh) !=
                    -1)
            {
              field[i] = 1.0f - hit.dist / distance;
            }
          }
        });
      }
      else if (source == Up) {
        for (const int i : field.index_range()) {
          field[i] = normals[i].z;
        }
      }
      else {
        /* Mean normal component of incident unit edges. A flat patch has zero
         * response even if its edges differ in length or valence. */
        Array<int> valence(mesh.verts_num, 0);
        for (const int2 edge : mesh.edges()) {
          const float3 dir = math::normalize(positions[edge.y] - positions[edge.x]);
          field[edge.x] += math::dot(dir, normals[edge.x]);
          field[edge.y] -= math::dot(dir, normals[edge.y]);
          valence[edge.x]++;
          valence[edge.y]++;
        }
        for (const int i : field.index_range()) {
          field[i] *= (source == Cavity ? 12.0f : -12.0f) / std::max(1, valence[i]);
        }
      }
    }
    if (source != Store) {
      const VArraySpan<bool> hidden = *attrs.lookup_or_default<bool>(
          ".hide_vert", bke::AttrDomain::Point, false);
      for (const int i : field.index_range()) {
        const float value = std::isfinite(field[i]) ? std::clamp(field[i] * strength, 0.0f, 1.0f) :
                                                      0;
        field[i] = hidden[i]            ? mask[i] :
                   combine == Union     ? std::max(mask[i], value) :
                   combine == Subtract  ? std::max(0.0f, mask[i] - value) :
                   combine == Intersect ? std::min(mask[i], value) :
                                          value;
      }
    }
    auto dest = attrs.lookup_or_add_for_write_span<float>(source == Store ? name : ".sculpt_mask",
                                                          bke::AttrDomain::Point);
    if (!dest) {
      return OPERATOR_CANCELLED;
    }
    dest.span.copy_from(field);
    dest.finish();
  }
  BKE_sculptsession_free_pbvh(ob);
  DEG_id_tag_update(&mesh.id, ID_RECALC_GEOMETRY);
  WM_main_add_notifier(NC_GEOM | ND_DATA, &mesh.id);
  undo::push_layer_change(*CTX_data_scene(C), ob, op, std::move(change));
  return OPERATOR_FINISHED;
}

static void draw(bContext *, wmOperator *op)
{
  ui::Layout &layout = *op->layout;
  layout.use_property_split_set(true);
  layout.use_property_decorate_set(false);
  const int source = RNA_enum_get(op->ptr, "source");
  const auto prop = [&](const char *name) {
    layout.prop(op->ptr, name, UI_ITEM_NONE, std::nullopt, ICON_NONE);
  };
  prop("source");
  if (ELEM(source, Store, Restore, Delete, Attribute)) {
    prop("name");
  }
  if (source == FaceSet) {
    prop("face_set");
  }
  if (source == Thin) {
    prop("distance");
  }
  if (!ELEM(source, Store, Delete)) {
    prop("combine");
    prop("strength");
  }
}

static wmOperatorStatus invoke(bContext *C, wmOperator *op, const wmEvent *event)
{
  if (RNA_enum_get(op->ptr, "source") == Delete) {
    return WM_operator_confirm(C, op, event);
  }
  return WM_operator_props_dialog_popup(C, op, 320, "Surface Mask", "Apply");
}
}  // namespace surface_mask

void SCULPT_OT_surface_mask(wmOperatorType *ot)
{
  using namespace surface_mask;
  static const EnumPropertyItem sources[] = {
      {Store, "STORE", 0, "Save Mask", "Save or replace a named point attribute"},
      {Restore, "RESTORE", 0, "Load Mask", "Use a saved sculpt mask"},
      {Delete, "DELETE", 0, "Remove Mask", "Remove a saved sculpt mask"},
      {Cavity, "CAVITY", 0, "Cavities", "Mask concave relief"},
      {Ridge, "RIDGE", 0, "Ridges", "Mask convex relief"},
      {Up, "UP", 0, "Upward Facing", "Mask by alignment with local Z"},
      {Thin, "THIN", 0, "Thin Areas", "Trace inward along the surface normal"},
      {Material, "MATERIAL", 0, "Active Material", "Mask faces using the active material slot"},
      {FaceSet, "FACE_SET", 0, "Face Set", "Match face set number"},
      {Attribute, "ATTRIBUTE", 0, "Attribute", "Read a scalar attribute or vertex group"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  static const EnumPropertyItem modes[] = {
      {Replace, "REPLACE", 0, "Replace", ""},
      {Union, "UNION", 0, "Add", "Maximum coverage"},
      {Subtract, "SUBTRACT", 0, "Subtract", ""},
      {Intersect, "INTERSECT", 0, "Intersect", "Minimum coverage"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  ot->name = "Surface Mask";
  ot->idname = "SCULPT_OT_surface_mask";
  ot->description = "Generate and combine mesh masks or save them for reuse";
  ot->poll = surface_mask::poll;
  ot->exec = surface_mask::execute;
  ot->ui = surface_mask::draw;
  ot->invoke = surface_mask::invoke;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_enum(ot->srna, "source", sources, Cavity, "Source", "");
  RNA_def_enum(ot->srna, "combine", modes, Replace, "Combine", "");
  RNA_def_string(ot->srna, "name", "Detail", 48, "Name", "");
  RNA_def_float(ot->srna, "strength", 1, 0, 100, "Strength", "", 0, 5);
  RNA_def_float(ot->srna, "distance", .1f, 1e-6f, FLT_MAX, "Thickness", "Local space", .001f, 1);
  RNA_def_int(ot->srna, "face_set", 1, 1, INT_MAX, "Face Set", "", 1, 100);
}

}  // namespace blender::ed::sculpt_paint
