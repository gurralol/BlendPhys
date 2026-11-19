/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup modifiers
 */

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>

#include "BLI_array.hh"
#include "BLI_kdopbvh.hh"
#include "BLI_math_matrix.h"
#include "BLI_math_matrix.hh"
#include "BLI_math_vector.hh"
#include "BLI_task.hh"

#include "BLT_translation.hh"
#include "BKE_attribute.hh"
#include "BKE_lib_query.hh"
#include "BKE_mesh.hh"
#include "BKE_mesh_wrapper.hh"
#include "BKE_modifier.hh"
#include "BLO_read_write.hh"
#include "DEG_depsgraph.hh"
#include "DEG_depsgraph_build.hh"
#include "DNA_object_types.h"
#include "DNA_screen_types.h"
#include "MEM_guardedalloc.h"
#include "MOD_tetrahedralize.hh"
#include "MOD_ui_common.hh"
#include "RNA_access.hh"
#include "RNA_prototypes.hh"
#include "UI_interface_layout.hh"
#include "UI_resources.hh"

namespace blender {

static uint64_t hash_index(const uint64_t hash, const int index)
{
  return (hash ^ uint32_t(index)) * 1099511628211ULL;
}

static void store_hash(uint32_t (&storage)[2], const uint64_t hash)
{
  storage[0] = uint32_t(hash);
  storage[1] = uint32_t(hash >> 32);
}

static uint64_t load_hash(const uint32_t (&storage)[2])
{
  return uint64_t(storage[0]) | (uint64_t(storage[1]) << 32);
}

static uint64_t topology_hash(const Mesh &mesh)
{
  uint64_t hash = hash_index(14695981039346656037ULL, mesh.verts_num);
  hash = hash_index(hash, mesh.faces_num);
  if (mesh.faces_num == 0) {
    /* A point-only source can have no allocation for the terminal face offset. */
    return hash_index(hash, 0);
  }
  for (const int offset : mesh.faces().data()) {
    hash = hash_index(hash, offset);
  }
  for (const int corner : mesh.corner_verts()) {
    hash = hash_index(hash, corner);
  }
  return hash;
}

struct BindTet {
  std::array<int, 4> indices;
  double3 origin;
  std::array<double3, 3> inverse_rows;
};

static bool finite(const float3 &v)
{
  return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

static const char *bind_points(DeformPointsModifierData &original,
                               const Span<float3> positions,
                               const Mesh &source,
                               const Mesh &target,
                               const Span<tetrahedralize::Cell> cells,
                               const uint64_t target_topology,
                               const float4x4 &source_to_target)
{
  const Span<float3> target_positions = target.vert_positions();
  Array<BindTet> tetrahedra(cells.size());
  std::unique_ptr<BVHTree, decltype(&BLI_bvhtree_free)> tree(
      BLI_bvhtree_new(cells.size(), 0.0f, 4, 6), BLI_bvhtree_free);

  for (const int cell : cells.index_range()) {
    BindTet &tet = tetrahedra[cell];
    tet.indices = cells[cell];
    const std::array<float3, 4> points = {target_positions[tet.indices[0]],
                                         target_positions[tet.indices[1]],
                                         target_positions[tet.indices[2]],
                                         target_positions[tet.indices[3]]};
    if (!std::all_of(points.begin(), points.end(), finite)) {
      return "Target tetrahedral coordinates must be finite";
    }
    tet.origin = double3(points[0]);
    const double3 a = double3(points[1]) - tet.origin;
    const double3 b = double3(points[2]) - tet.origin;
    const double3 c = double3(points[3]) - tet.origin;
    const double3 bc = math::cross(b, c);
    const double determinant = math::dot(a, bc);
    if (!std::isfinite(determinant) || determinant == 0.0) {
      return "Target has a degenerate tetrahedron";
    }
    tet.inverse_rows = {bc / determinant,
                        math::cross(c, a) / determinant,
                        math::cross(a, b) / determinant};
    BLI_bvhtree_insert(tree.get(), cell, points[0], 4);
  }
  BLI_bvhtree_balance(tree.get());

  Array<DeformPointsBinding> bindings(positions.size());
  threading::parallel_for(positions.index_range(), 512, [&](const IndexRange range) {
    for (const int i : range) {
      DeformPointsBinding &binding = bindings[i];
      binding.vertices[0] = -1;
      const float3 point = math::transform_point(source_to_target, positions[i]);
      if (!finite(point)) {
        continue;
      }
      double best_score = -1e-5;
      int best_face = -1;
      BLI_bvhtree_range_query_cpp(*tree, point, 1e-5f, [&](int face, const float3 &, float) {
        const BindTet &tet = tetrahedra[face];
        const double3 offset = double3(point) - tet.origin;
        const double a = math::dot(tet.inverse_rows[0], offset);
        const double b = math::dot(tet.inverse_rows[1], offset);
        const double c = math::dot(tet.inverse_rows[2], offset);
        const std::array<double, 4> weights = {1.0 - a - b - c, a, b, c};
        const double score = *std::min_element(weights.begin(), weights.end());
        if (score > best_score || (best_face >= 0 && score == best_score && face < best_face)) {
          best_score = score;
          best_face = face;
          std::copy(tet.indices.begin(), tet.indices.end(), binding.vertices);
          std::copy(weights.begin(), weights.end(), binding.weights);
        }
      });
    }
  });

  if (std::any_of(bindings.begin(), bindings.end(), [](const DeformPointsBinding &binding) {
        return binding.vertices[0] < 0;
      }))
  {
    return "All source vertices must be inside the tetrahedral target at bind time";
  }

  original.bindings = MEM_new_array_uninitialized<DeformPointsBinding>(bindings.size(), __func__);
  std::copy(bindings.begin(), bindings.end(), original.bindings);
  original.bind_verts_num = bindings.size();
  store_hash(original.source_topology, topology_hash(source));
  store_hash(original.target_topology, target_topology);
  return nullptr;
}

static void deform_verts(ModifierData *md,
                         const ModifierEvalContext *ctx,
                         Mesh *mesh,
                         MutableSpan<float3> positions)
{
  auto &data = *reinterpret_cast<DeformPointsModifierData *>(md);
  if (!data.bindings && !data.bind_requested) {
    return;
  }
  Mesh *target = data.target && data.target != ctx->object ?
                     BKE_modifier_get_evaluated_mesh_from_evaluated_object(data.target) :
                     nullptr;
  if (!target || !mesh || positions.is_empty()) {
    BKE_modifier_set_error(ctx->object, md, "Expected a source mesh and a tetrahedral target");
    return;
  }
  BKE_mesh_wrapper_ensure_mdata(target);
  const VArray<int> centers = *target->attributes().lookup<int>(tetrahedralize::center_attribute,
                                                               bke::AttrDomain::Face);
  const bool explicit_cells = target->attributes().contains(tetrahedralize::cell_ab_attribute);
  std::optional<Vector<tetrahedralize::Cell>> cells;
  if (explicit_cells || data.bind_requested) {
    cells = tetrahedralize::read_cells(*target);
  }
  if ((explicit_cells || data.bind_requested) ? !cells : !centers) {
    BKE_modifier_set_error(ctx->object, md, "The target mesh needs valid tetrahedral connectivity");
    return;
  }
  uint64_t target_topology = topology_hash(*target);
  if (explicit_cells) {
    for (const tetrahedralize::Cell &cell : *cells) {
      for (const int vert : cell) {
        target_topology = hash_index(target_topology, vert);
      }
    }
  }
  else {
    /* Preserve the fingerprint of previously saved radial bindings. */
    for (const int face : IndexRange(target->faces_num)) {
      target_topology = hash_index(target_topology, centers[face]);
    }
  }
  if (const VArray<int> inner = *target->attributes().lookup<int>(
          tetrahedralize::inner_attribute, bke::AttrDomain::Point))
  {
    for (const int vertex : IndexRange(target->verts_num)) {
      target_topology = hash_index(target_topology, inner[vertex]);
    }
  }

  if (data.bind_requested) {
    if (!DEG_is_active(ctx->depsgraph)) {
      return;
    }
    auto *original = reinterpret_cast<DeformPointsModifierData *>(
        BKE_modifier_get_original(ctx->object, md));
    if (!original || original->bindings) {
      return;
    }

    float4x4 world_to_target;
    if (!invert_m4_m4(world_to_target.ptr(), data.target->object_to_world().ptr())) {
      BKE_modifier_set_error(ctx->object, md, "The target transform must be invertible");
      return;
    }
    const char *error = bind_points(*original,
                                    positions,
                                    *mesh,
                                    *target,
                                    *cells,
                                    target_topology,
                                    world_to_target * ctx->object->object_to_world());
    if (error) {
      BKE_modifier_set_error(ctx->object, md, "%s", error);
    }
    return;
  }

  if (data.bind_verts_num != positions.size() || load_hash(data.source_topology) != topology_hash(*mesh) ||
      load_hash(data.target_topology) != target_topology)
  {
    BKE_modifier_set_error(ctx->object, md, "Mesh topology changed, unbind and bind again");
    return;
  }

  float4x4 world_to_source;
  if (!invert_m4_m4(world_to_source.ptr(), ctx->object->object_to_world().ptr())) {
    BKE_modifier_set_error(ctx->object, md, "The source transform must be invertible");
    return;
  }
  const float4x4 target_to_source = world_to_source * data.target->object_to_world();
  const Span<float3> target_positions = target->vert_positions();
  threading::parallel_for(positions.index_range(), 1024, [&](const IndexRange range) {
    for (const int i : range) {
      const DeformPointsBinding &binding = data.bindings[i];
      float3 point(0);
      if (!std::all_of(std::begin(binding.vertices), std::end(binding.vertices), [&](int index) {
            return target_positions.index_range().contains(index);
          }))
      {
        continue;
      }
      for (const int j : IndexRange(4)) {
        point += target_positions[binding.vertices[j]] * binding.weights[j];
      }
      positions[i] = math::transform_point(target_to_source, point);
    }
  });
}

static void free_data(ModifierData *md)
{
  auto &data = *reinterpret_cast<DeformPointsModifierData *>(md);
  MEM_delete(data.bindings);
  data.bindings = nullptr;
  data.bind_verts_num = 0;
}

static void copy_data(const ModifierData *md, ModifierData *target, const int flag)
{
  BKE_modifier_copydata_generic(md, target, flag);
  auto &data = *reinterpret_cast<DeformPointsModifierData *>(target);
  if (data.bindings) {
    data.bindings = MEM_dupalloc(data.bindings);
  }
  data.bind_requested = 0;
}

static void foreach_ID_link(ModifierData *md, Object *object, IDWalkFunc walk, void *user_data)
{
  auto &data = *reinterpret_cast<DeformPointsModifierData *>(md);
  walk(user_data, object, reinterpret_cast<ID **>(&data.target), IDWALK_CB_NOP);
}

static void update_depsgraph(ModifierData *md, const ModifierUpdateDepsgraphContext *ctx)
{
  const auto &data = *reinterpret_cast<const DeformPointsModifierData *>(md);
  if (data.target && data.target != ctx->object) {
    DEG_add_object_relation(ctx->node, data.target, DEG_OB_COMP_GEOMETRY, "Deform Points Target");
    DEG_add_object_relation(ctx->node, data.target, DEG_OB_COMP_TRANSFORM, "Deform Points Target");
    DEG_add_depends_on_transform_relation(ctx->node, "Deform Points Source");
  }
}

static void blend_write(BlendWriter *writer, const ID * /*owner*/, const ModifierData *md)
{
  const auto &data = *reinterpret_cast<const DeformPointsModifierData *>(md);
  writer->write_struct(&data);
  writer->write_struct_array(data.bind_verts_num, data.bindings);
}

static void blend_read(BlendDataReader *reader, ModifierData *md)
{
  auto &data = *reinterpret_cast<DeformPointsModifierData *>(md);
  BLO_read_array_and_validate_size(reader, &data.bindings, &data.bind_verts_num);
  data.bind_requested = 0;
}

static void panel_draw(const bContext * /*C*/, Panel *panel)
{
  ui::Layout &layout = *panel->layout;
  PointerRNA *ptr = modifier_panel_get_property_pointers(panel, nullptr);
  const bool bound = RNA_boolean_get(ptr, "is_bound");
  const PointerRNA target = RNA_pointer_get(ptr, "target");
  layout.use_property_split_set(true);
  ui::Layout &target_row = layout.row(false);
  target_row.enabled_set(!bound);
  target_row.prop(ptr, "target", UI_ITEM_NONE, std::nullopt, ICON_NONE);
  ui::Layout &bind_row = layout.row(false);
  bind_row.enabled_set(bound || !RNA_pointer_is_null(&target));
  bind_row.op("OBJECT_OT_deform_points_bind", bound ? IFACE_("Unbind") : IFACE_("Bind"), ICON_NONE);
  modifier_error_message_draw(layout, ptr);
}

static void panel_register(ARegionType *region_type)
{
  modifier_panel_register(region_type, eModifierType_DeformPoints, panel_draw);
}

ModifierTypeInfo modifierType_DeformPoints = {
    /*idname*/ "DeformPoints",
    /*name*/ N_("Deform Points"),
    /*struct_name*/ "DeformPointsModifierData",
    /*struct_size*/ sizeof(DeformPointsModifierData),
    /*srna*/ &RNA_DeformPointsModifier,
    /*type*/ ModifierTypeType::OnlyDeform,
    /*flags*/ eModifierTypeFlag_AcceptsMesh,
    /*icon*/ ICON_MOD_MESHDEFORM,

    /*copy_data*/ copy_data,
    /*deform_verts*/ deform_verts,
    /*deform_matrices*/ nullptr,
    /*deform_verts_EM*/ nullptr,
    /*deform_matrices_EM*/ nullptr,
    /*modify_mesh*/ nullptr,
    /*modify_geometry_set*/ nullptr,

    /*init_data*/ nullptr,
    /*required_data_mask*/ nullptr,
    /*free_data*/ free_data,
    /*is_disabled*/ nullptr,
    /*update_depsgraph*/ update_depsgraph,
    /*depends_on_time*/ nullptr,
    /*depends_on_normals*/ nullptr,
    /*foreach_ID_link*/ foreach_ID_link,
    /*foreach_tex_link*/ nullptr,
    /*free_runtime_data*/ nullptr,
    /*panel_register*/ panel_register,
    /*blend_write*/ blend_write,
    /*blend_read*/ blend_read,
    /*foreach_cache*/ nullptr,
    /*foreach_working_space_color*/ nullptr,
};

}  // namespace blender
