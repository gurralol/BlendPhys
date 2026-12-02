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
#include "BLI_index_mask.hh"
#include "BLI_kdopbvh.hh"
#include "BLI_math_geom.h"
#include "BLI_math_matrix.h"
#include "BLI_math_matrix.hh"
#include "BLI_math_vector.hh"
#include "BLI_task.hh"

#include "BLT_translation.hh"
#include "BKE_attribute.hh"
#include "BKE_deform.hh"
#include "BKE_lib_query.hh"
#include "BKE_mesh.hh"
#include "BKE_mesh_wrapper.hh"
#include "BKE_modifier.hh"
#include "BLO_read_write.hh"
#include "DEG_depsgraph.hh"
#include "DEG_depsgraph_build.hh"
#include "DNA_meshdata_types.h"
#include "DNA_object_types.h"
#include "DNA_screen_types.h"
#include "GEO_mesh_tetrahedra.hh"
#include "MEM_guardedalloc.h"
#include "MOD_ui_common.hh"
#include "MOD_util.hh"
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
  double3 origin;
  std::array<double3, 3> inverse_rows;

  std::array<double, 4> weights(const float3 &point) const
  {
    const double3 offset = double3(point) - origin;
    const double a = math::dot(inverse_rows[0], offset);
    const double b = math::dot(inverse_rows[1], offset);
    const double c = math::dot(inverse_rows[2], offset);
    return {1.0 - a - b - c, a, b, c};
  }
};

struct TetSearchGeometry {
  Span<tetrahedralize::Cell> cells;
  Span<float3> positions;
};

static void nearest_tet(void *userdata, int index, const float co[3], BVHTreeNearest *nearest)
{
  const auto &geometry = *static_cast<const TetSearchGeometry *>(userdata);
  const auto &cell = geometry.cells[index];
  /* This query is only used for exterior points, so the closest point lies on a face. */
  for (const int i : IndexRange(4)) {
    float3 closest;
    closest_on_tri_to_point_v3(closest,
                               co,
                               geometry.positions[cell[i]],
                               geometry.positions[cell[(i + 1) % 4]],
                               geometry.positions[cell[(i + 2) % 4]]);
    const float dist_sq = math::distance_squared(float3(co), closest);
    if (dist_sq < nearest->dist_sq || (dist_sq == nearest->dist_sq && index < nearest->index)) {
      nearest->index = index;
      nearest->dist_sq = dist_sq;
    }
  }
}

static bool finite(const float3 &v)
{
  return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

static const char *bind_tetrahedra(const Span<float3> points_to_bind,
                                   const Span<float3> target_positions,
                                   const Span<float3> search_positions,
                                   const Span<tetrahedralize::Cell> cells,
                                   const float3x3 &target_to_world,
                                   MutableSpan<DeformPointsBinding> bindings)
{
  TetSearchGeometry search_geometry{cells, search_positions};
  Array<BindTet> tetrahedra(cells.size());
  std::unique_ptr<BVHTree, decltype(&BLI_bvhtree_free)> tree(
      BLI_bvhtree_new(cells.size(), 0.0f, 4, 6), BLI_bvhtree_free);

  for (const int cell : cells.index_range()) {
    BindTet &tet = tetrahedra[cell];
    const auto &indices = cells[cell];
    const std::array<float3, 4> points = {search_positions[indices[0]],
                                          search_positions[indices[1]],
                                          search_positions[indices[2]],
                                          search_positions[indices[3]]};
    tet.origin = double3(target_positions[indices[0]]);
    const double3 a = double3(target_positions[indices[1]]) - tet.origin;
    const double3 b = double3(target_positions[indices[2]]) - tet.origin;
    const double3 c = double3(target_positions[indices[3]]) - tet.origin;
    const double3 bc = math::cross(b, c);
    const double determinant = math::dot(a, bc);
    if (!std::isfinite(determinant) || determinant == 0.0) {
      return "Target has a degenerate tetrahedron";
    }
    tet.inverse_rows = {
        bc / determinant, math::cross(c, a) / determinant, math::cross(a, b) / determinant};
    BLI_bvhtree_insert(tree.get(), cell, points[0], 4);
  }
  BLI_bvhtree_balance(tree.get());

  threading::parallel_for(bindings.index_range(), 512, [&](const IndexRange range) {
    for (const int i : range) {
      DeformPointsBinding &binding = bindings[i];
      binding.vertices[0] = -1;
      const float3 point = points_to_bind[i];
      const float3 search_point = target_to_world * point;
      if (!finite(search_point)) {
        continue;
      }
      double best_score = -1e-5;
      int best_cell = -1;
      BLI_bvhtree_range_query_cpp(
          *tree, search_point, 1e-5f, [&](int cell, const float3 &, float) {
            const std::array<double, 4> weights = tetrahedra[cell].weights(point);
            const double score = *std::min_element(weights.begin(), weights.end());
            if (score > best_score || (score == best_score && cell < best_cell)) {
              best_score = score;
              best_cell = cell;
            }
          });
      if (best_cell < 0) {
        best_cell = BLI_bvhtree_find_nearest(
            tree.get(), search_point, nullptr, nearest_tet, &search_geometry);
      }
      if (best_cell >= 0) {
        /* Extrapolate from the original point so exterior vertices retain their bind offset. */
        const auto weights = tetrahedra[best_cell].weights(point);
        if (std::all_of(
                weights.begin(), weights.end(), [](double w) { return std::isfinite(float(w)); }))
        {
          std::copy(cells[best_cell].begin(), cells[best_cell].end(), binding.vertices);
          std::copy(weights.begin(), weights.end(), binding.weights);
        }
      }
    }
  });

  return nullptr;
}

/* Store the three vertex indices of a bind-time triangle. Trailing -1 indices distinguish
 * loose edges and vertices; a non-negative fourth index always denotes a tetrahedron. */
struct MeshSearchGeometry {
  Span<int3> elements;
  Span<float3> positions;
};

static void nearest_mesh_element(void *userdata,
                                 int index,
                                 const float co[3],
                                 BVHTreeNearest *nearest)
{
  const auto &geometry = *static_cast<const MeshSearchGeometry *>(userdata);
  const int3 element = geometry.elements[index];
  const float3 &a = geometry.positions[element.x];
  float3 closest = a;
  if (element.z >= 0) {
    closest_on_tri_to_point_v3(
        closest, co, a, geometry.positions[element.y], geometry.positions[element.z]);
  }
  else if (element.y >= 0) {
    closest_to_line_segment_v3(closest, co, a, geometry.positions[element.y]);
  }
  const float dist_sq = math::distance_squared(float3(co), closest);
  if (dist_sq < nearest->dist_sq || (dist_sq == nearest->dist_sq && index < nearest->index)) {
    nearest->dist_sq = dist_sq;
    nearest->index = index;
  }
}

static const char *bind_mesh(const Span<float3> points_to_bind,
                             const Mesh &target,
                             const Span<float3> search_positions,
                             const float3x3 &target_to_world,
                             MutableSpan<DeformPointsBinding> bindings)
{
  const Span<int> corners = target.corner_verts();
  const Span<int2> edges = target.edges();
  Vector<int3> elements;
  for (const int3 tri : target.corner_tris()) {
    const int3 verts(corners[tri.x], corners[tri.y], corners[tri.z]);
    if (math::length_squared(math::cross_tri(double3(search_positions[verts.x]),
                                             double3(search_positions[verts.y]),
                                             double3(search_positions[verts.z]))) > 0.0)
    {
      elements.append(verts);
    }
  }
  target.loose_edges().foreach_index([&](const int i) {
    const int2 edge = edges[i];
    elements.append(int3(edge.x, edge.y, -1));
  });
  target.loose_verts().foreach_index([&](const int i) { elements.append(int3(i, -1, -1)); });
  if (elements.is_empty()) {
    return "Target mesh has no usable faces, loose edges, or vertices";
  }

  std::unique_ptr<BVHTree, BVHTreeDeleter> tree(BLI_bvhtree_new(elements.size(), 0.0f, 4, 6));
  for (const int i : elements.index_range()) {
    const int3 verts = elements[i];
    float3 bounds[3] = {search_positions[verts.x]};
    int count = 1;
    if (verts.y >= 0) {
      bounds[count++] = search_positions[verts.y];
    }
    if (verts.z >= 0) {
      bounds[count++] = search_positions[verts.z];
    }
    BLI_bvhtree_insert(tree.get(), i, bounds[0], count);
  }
  BLI_bvhtree_balance(tree.get());
  MeshSearchGeometry geometry{elements, search_positions};
  const Span<float3> positions = target.vert_positions();
  threading::parallel_for(bindings.index_range(), 512, [&](const IndexRange range) {
    for (const int i : range) {
      const float3 search_point = target_to_world * points_to_bind[i];
      DeformPointsBinding &binding = bindings[i];
      binding.vertices[0] = -1;
      if (!finite(search_point)) {
        continue;
      }
      const int nearest = BLI_bvhtree_find_nearest(
          tree.get(), search_point, nullptr, nearest_mesh_element, &geometry);
      if (nearest < 0) {
        continue;
      }
      const int3 verts = elements[nearest];
      const double3 offset = double3(points_to_bind[i]) - double3(positions[verts.x]);
      if (verts.z >= 0) {
        /* In-plane coordinates can extrapolate beyond the face. Keep the signed normal offset
         * separately so points on either side rotate with the face, including at its boundary. */
        const double3 ab = double3(positions[verts.y]) - double3(positions[verts.x]);
        const double3 ac = double3(positions[verts.z]) - double3(positions[verts.x]);
        const double3 cross = math::cross(ab, ac);
        const double area_sq = math::length_squared(cross);
        if (area_sq == 0.0) {
          continue;
        }
        binding.weights[0] = 0.0f;
        binding.weights[1] = float(math::dot(math::cross(offset, ac), cross) / area_sq);
        binding.weights[2] = float(math::dot(math::cross(ab, offset), cross) / area_sq);
        binding.weights[3] = float(math::dot(offset, cross) / std::sqrt(area_sq));
      }
      else {
        /* A wire or isolated vertex has no surface normal. Blend endpoint displacements and
         * preserve the remaining offset in target space. */
        double3 residual = offset;
        float factor = 0.0f;
        if (verts.y >= 0) {
          float3 closest;
          factor = closest_to_line_segment_v3(
              closest, search_point, search_positions[verts.x], search_positions[verts.y]);
          residual -= (double3(positions[verts.y]) - double3(positions[verts.x])) * double(factor);
        }
        binding.weights[0] = factor;
        binding.weights[1] = float(residual.x);
        binding.weights[2] = float(residual.y);
        binding.weights[3] = float(residual.z);
      }
      if (std::all_of(std::begin(binding.weights),
                      std::end(binding.weights),
                      [](float w) { return std::isfinite(w); }))
      {
        binding.vertices[0] = verts.x;
        binding.vertices[1] = verts.y;
        binding.vertices[2] = verts.z;
        binding.vertices[3] = -1;
      }
    }
  });
  return nullptr;
}

static const char *bind_points(DeformPointsModifierData &original,
                               const Span<float3> positions,
                               const Mesh &source,
                               const Mesh &target,
                               const Span<tetrahedralize::Cell> cells,
                               const uint64_t target_topology,
                               const float4x4 &source_to_target,
                               const float3x3 &target_to_world)
{
  Array<float3> points_to_bind(positions.size());
  for (const int i : positions.index_range()) {
    points_to_bind[i] = math::transform_point(source_to_target, positions[i]);
  }
  /* Measure distance in world units, relative to the target origin to avoid translation error. */
  const Span<float3> target_positions = target.vert_positions();
  Array<float3> search_positions(target_positions.size());
  for (const int i : target_positions.index_range()) {
    search_positions[i] = target_to_world * target_positions[i];
    if (!finite(search_positions[i])) {
      return "Target mesh coordinates must be finite";
    }
  }
  Array<DeformPointsBinding> bindings(positions.size());
  const char *error =
      cells.is_empty() ?
          bind_mesh(points_to_bind, target, search_positions, target_to_world, bindings) :
          bind_tetrahedra(points_to_bind,
                          target_positions,
                          search_positions,
                          cells,
                          target_to_world,
                          bindings);
  if (error) {
    return error;
  }
  for (const DeformPointsBinding &binding : bindings) {
    if (binding.vertices[0] < 0) {
      return "Could not compute finite bind coordinates for every source vertex";
    }
  }

  original.bindings = MEM_new_array_uninitialized<DeformPointsBinding>(bindings.size(), __func__);
  std::copy(bindings.begin(), bindings.end(), original.bindings);
  original.bind_verts_num = bindings.size();
  store_hash(original.source_topology, topology_hash(source));
  store_hash(original.target_topology, target_topology);
  return nullptr;
}

static std::optional<double3> bound_position(const DeformPointsBinding &binding,
                                             const Span<float3> positions)
{
  const int *verts = binding.vertices;
  const int count = verts[3] >= 0 ? 4 : verts[2] >= 0 ? 3 : verts[1] >= 0 ? 2 : 1;
  if (!std::all_of(
          verts, verts + count, [&](int i) { return positions.index_range().contains(i); }))
  {
    return std::nullopt;
  }
  const double3 origin(positions[verts[0]]);
  if (count <= 2) {
    double3 point = origin + double3(binding.weights + 1);
    if (count == 2) {
      point += (double3(positions[verts[1]]) - origin) * double(binding.weights[0]);
    }
    return point;
  }
  /* Edge vectors avoid cancellation of large opposing exterior weights. */
  const double3 ab = double3(positions[verts[1]]) - origin;
  const double3 ac = double3(positions[verts[2]]) - origin;
  const double3 third_axis = count == 4 ? double3(positions[verts[3]]) - origin :
                                          math::normalize(math::cross(ab, ac));
  return origin + ab * double(binding.weights[1]) + ac * double(binding.weights[2]) +
         third_axis * double(binding.weights[3]);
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
    BKE_modifier_set_error(ctx->object, md, "Expected a source mesh and a target mesh");
    return;
  }
  BKE_mesh_wrapper_ensure_mdata(target);
  const bke::AttributeAccessor attributes = target->attributes();
  const VArray<int> centers = *attributes.lookup<int>(tetrahedralize::center_attribute,
                                                      bke::AttrDomain::Face);
  const bool explicit_cells = attributes.contains(tetrahedralize::cell_ab_attribute) ||
                              attributes.contains(tetrahedralize::cell_cd_attribute);
  const bool radial = attributes.contains(tetrahedralize::center_attribute) ||
                      attributes.contains(tetrahedralize::inner_attribute);
  std::optional<Vector<tetrahedralize::Cell>> cells;
  if (explicit_cells || (radial && data.bind_requested)) {
    cells = tetrahedralize::read_cells(*target);
    if (!cells) {
      BKE_modifier_set_error(
          ctx->object, md, "The target mesh has invalid tetrahedral connectivity");
      return;
    }
  }
  uint64_t target_topology = topology_hash(*target);
  if (explicit_cells) {
    for (const tetrahedralize::Cell &cell : *cells) {
      for (const int vert : cell) {
        target_topology = hash_index(target_topology, vert);
      }
    }
  }
  else if (radial) {
    /* Preserve the fingerprint of previously saved radial bindings. */
    if (!centers) {
      BKE_modifier_set_error(
          ctx->object, md, "The target mesh has invalid tetrahedral connectivity");
      return;
    }
    for (const int face : IndexRange(target->faces_num)) {
      target_topology = hash_index(target_topology, centers[face]);
    }
  }
  else {
    target_topology = hash_index(target_topology, -1);
    const Span<int2> edges = target->edges();
    target->loose_edges().foreach_index([&](const int i) {
      target_topology = hash_index(target_topology, edges[i].x);
      target_topology = hash_index(target_topology, edges[i].y);
    });
  }
  if (const VArray<int> inner = *target->attributes().lookup<int>(tetrahedralize::inner_attribute,
                                                                  bke::AttrDomain::Point))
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
                                    cells ? cells->as_span() : Span<tetrahedralize::Cell>(),
                                    target_topology,
                                    world_to_target * ctx->object->object_to_world(),
                                    float3x3(data.target->object_to_world()));
    if (error) {
      BKE_modifier_set_error(ctx->object, md, "%s", error);
    }
    return;
  }

  if (data.bind_verts_num != positions.size() ||
      load_hash(data.source_topology) != topology_hash(*mesh) ||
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
  const float strength = data.strength;
  if (strength <= 0.0f) {
    return;
  }
  const float4x4 target_to_source = world_to_source * data.target->object_to_world();
  const Span<float3> target_positions = target->vert_positions();
  const MDeformVert *dvert = nullptr;
  int group_index = -1;
  if (data.defgrp_name[0] != '\0') {
    MOD_get_vgroup(ctx->object, mesh, data.defgrp_name, &dvert, &group_index);
    if (!dvert) {
      return;
    }
  }
  threading::parallel_for(positions.index_range(), 1024, [&](const IndexRange range) {
    for (const int i : range) {
      const float influence = strength *
                              (dvert ? BKE_defvert_find_weight(&dvert[i], group_index) : 1.0f);
      if (influence == 0.0f) {
        continue;
      }
      const std::optional<double3> point = bound_position(data.bindings[i], target_positions);
      if (!point) {
        continue;
      }
      const float3 deformed = math::transform_point(target_to_source, float3(*point));
      positions[i] = math::interpolate(positions[i], deformed, influence);
    }
  });
}

static void init_data(ModifierData *md)
{
  auto *data = reinterpret_cast<DeformPointsModifierData *>(md);
  INIT_DEFAULT_STRUCT_AFTER(data, modifier);
}

static void required_data_mask(ModifierData *md, CustomData_MeshMasks *r_cddata_masks)
{
  const auto &data = *reinterpret_cast<const DeformPointsModifierData *>(md);
  if (data.defgrp_name[0] != '\0') {
    r_cddata_masks->vmask |= CD_MASK_MDEFORMVERT;
  }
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
  PointerRNA ob_ptr;
  PointerRNA *ptr = modifier_panel_get_property_pointers(panel, &ob_ptr);
  const bool bound = RNA_boolean_get(ptr, "is_bound");
  const PointerRNA target = RNA_pointer_get(ptr, "target");
  layout.use_property_split_set(true);
  ui::Layout &target_row = layout.row(false);
  target_row.enabled_set(!bound);
  target_row.prop(ptr, "target", UI_ITEM_NONE, std::nullopt, ICON_NONE);
  modifier_vgroup_ui(layout, ptr, &ob_ptr, "vertex_group", std::nullopt, std::nullopt);
  layout.prop(ptr, "strength", ui::ITEM_R_SLIDER, std::nullopt, ICON_NONE);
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

    /*init_data*/ init_data,
    /*required_data_mask*/ required_data_mask,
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
