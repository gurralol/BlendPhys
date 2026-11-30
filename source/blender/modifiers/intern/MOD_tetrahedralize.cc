/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup modifiers
 */

#include <algorithm>
#include <cmath>

#include "BLI_array.hh"
#include "BLI_index_mask.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_vector.hh"
#include "BLI_ordered_edge.hh"
#include "BLI_set.hh"
#include "BLI_vector.hh"

#include "BKE_attribute_filters.hh"
#include "BKE_attribute_storage.hh"
#include "BKE_customdata.hh"
#include "BKE_lib_id.hh"
#include "BKE_mesh.h"
#include "BKE_mesh.hh"
#include "BKE_modifier.hh"
#include "BLT_translation.hh"
#include "DEG_depsgraph_build.hh"
#include "DNA_object_types.h"
#include "DNA_screen_types.h"
#include "GEO_join_geometries.hh"
#include "GEO_mesh_copy_selection.hh"
#include "GEO_mesh_triangulate.hh"
#include "MOD_tetrahedralize.hh"
#include "MOD_ui_common.hh"
#include "RNA_access.hh"
#include "RNA_prototypes.hh"
#include "RNA_types.hh"
#include "UI_interface_layout.hh"
#include "UI_resources.hh"
#include "bmesh.hh"

namespace blender {

using tetrahedralize::max_cells;

static bool find_closed_surfaces(const Mesh &mesh, Array<int> &face_islands, int &islands_num)
{
  if (mesh.verts_num < 4 || mesh.faces_num < 4) {
    return false;
  }

  Array<int2> edge_faces(mesh.edges_num);
  Array<int> edge_use(mesh.edges_num, 0);
  Array<int> edge_winding(mesh.edges_num, 0);
  const Span<int> corner_verts = mesh.corner_verts();
  const Span<int> corner_edges = mesh.corner_edges();

  const OffsetIndices faces = mesh.faces();
  for (const int face_index : faces.index_range()) {
    const IndexRange face = faces[face_index];
    for (const int i : face.index_range()) {
      const int corner = face[i];
      const int first = corner_verts[corner];
      const int second = corner_verts[face[(i + 1) % face.size()]];
      const int edge = corner_edges[corner];
      if (edge_use[edge] == 2 || first == second) {
        return false;
      }
      edge_faces[edge][edge_use[edge]++] = face_index;
      edge_winding[edge] += first < second ? 1 : -1;
    }
  }

  for (const int edge : edge_use.index_range()) {
    if (edge_use[edge] != 2 || edge_winding[edge] != 0) {
      return false;
    }
  }
  face_islands.reinitialize(mesh.faces_num);
  face_islands.fill(-1);
  Array<int> vertex_islands(mesh.verts_num, -1);
  Vector<int> pending;
  islands_num = 0;
  for (const int seed : faces.index_range()) {
    if (face_islands[seed] != -1) {
      continue;
    }
    face_islands[seed] = islands_num;
    pending.append(seed);
    while (!pending.is_empty()) {
      const int face = pending.pop_last();
      for (const int corner : faces[face]) {
        int &vertex_island = vertex_islands[corner_verts[corner]];
        if (vertex_island != -1 && vertex_island != islands_num) {
          return false;
        }
        vertex_island = islands_num;
        const int2 neighbors = edge_faces[corner_edges[corner]];
        const int neighbor = neighbors.x == face ? neighbors.y : neighbors.x;
        if (face_islands[neighbor] == -1) {
          face_islands[neighbor] = islands_num;
          pending.append(neighbor);
        }
      }
    }
    islands_num++;
  }
  return !vertex_islands.as_span().contains(-1);
}

static bool is_closed_surface(const Mesh &mesh)
{
  Array<int> face_islands;
  int islands_num;
  return find_closed_surfaces(mesh, face_islands, islands_num) && islands_num == 1;
}

static bool supports_center_fan(const Mesh &mesh, const double3 &center)
{
  const Span<float3> positions = mesh.vert_positions();
  const Span<int> corners = mesh.corner_verts();
  const OffsetIndices faces = mesh.faces();
  for (const int face_index : faces.index_range()) {
    const IndexRange face = faces[face_index];
    if (face.size() != 3) {
      return false;
    }
    const double3 a(positions[corners[face[0]]]);
    const double3 b(positions[corners[face[1]]]);
    const double3 c(positions[corners[face[2]]]);
    const double3 normal = math::cross(b - a, c - a);
    const double normal_length = math::length(normal);
    if (!(math::dot(normal, a - center) > 0.0)) {
      return false;
    }
    for (const float3 &position : positions) {
      const double3 delta = double3(position) - a;
      if (math::dot(normal, delta) > 1e-6 * normal_length * math::length(delta)) {
        return false;
      }
    }
  }
  return true;
}

/* Subdivide only the boundary in BMesh so UV seams, face materials and vertex groups
 * are interpolated by the same operation as Blender's mesh Subdivide tool. */
static Mesh *subdivide_boundary(const Mesh &boundary, const int divisions)
{
  BMeshCreateParams create{};
  create.use_toolflags = true;
  BMeshFromMeshParams convert{};
  convert.calc_face_normal = true;
  convert.cd_mask_extra.vmask = CD_MASK_ORIGINDEX;
  convert.cd_mask_extra.emask = CD_MASK_ORIGINDEX;
  convert.cd_mask_extra.pmask = CD_MASK_ORIGINDEX;
  BMesh *bm = BKE_mesh_to_bmesh_ex(&boundary, &create, &convert);
  BMO_op_callf(bm,
               BMO_FLAG_DEFAULTS,
               "subdivide_edges edges=%ae cuts=%i use_grid_fill=%b",
               divisions - 1,
               true);
  Mesh *result = BKE_mesh_from_bmesh_for_eval_nomain(bm, &convert.cd_mask_extra, &boundary);
  BM_mesh_free(bm);
  return result;
}

/* The same subdivision count on adjacent cells keeps their shared faces conforming.
 * Measure every edge of the seed tetrahedra, including triangulation diagonals and
 * spokes to the center. Cell diagonals introduced by refinement can be longer. */
static int divisions_from_size(const Mesh &boundary,
                               const float3 &center,
                               const float4x4 &object_to_world,
                               const float target_size)
{
  const double3x3 linear(object_to_world);
  const Span<float3> positions = boundary.vert_positions();
  double longest_squared = 0.0;
  auto measure = [&](const double3 &delta) {
    longest_squared = std::max(longest_squared, math::length_squared(linear * delta));
  };
  for (const int2 edge : boundary.edges()) {
    measure(double3(positions[edge[0]]) - double3(positions[edge[1]]));
  }
  for (const float3 &position : positions) {
    measure(double3(position) - double3(center));
  }
  /* Bounds-check in floating point before conversion, including for tiny target sizes. */
  const double divisions = std::max(1.0, std::ceil(std::sqrt(longest_squared) / target_size));
  const double cells = boundary.faces_num * divisions * divisions * (3.0 * divisions - 2.0);
  return cells <= max_cells ? int(divisions) : 0;
}

/* AttributeStorage::resize leaves trivial elements uninitialized. Interior geometry
 * has no corresponding surface value for attributes such as colors or creases. */
static void grow_attributes(Mesh &mesh, const bke::AttrDomain domain, int old_size, int new_size)
{
  bke::AttributeStorage &storage = mesh.attribute_storage.wrap();
  storage.resize(domain, new_size);
  for (bke::Attribute &attribute : storage) {
    if (attribute.domain() != domain || attribute.storage_type() != bke::AttrStorageType::Array) {
      continue;
    }
    auto &array = std::get<bke::Attribute::ArrayData>(attribute.data_for_write());
    const CPPType &type = bke::attribute_type_to_cpp_type(attribute.data_type());
    GMutableSpan added = GMutableSpan(type, array.data, new_size).drop_front(old_size);
    type.fill_assign_n(type.default_value(), added.data(), added.size());
  }
}

/* Keep only boundary faces for shading, but expose all cell edges in wireframe. */
static bool add_interior_edges(Mesh &mesh)
{
  const auto cells = tetrahedralize::read_cells(mesh);
  if (!cells) {
    return false;
  }
  const Span<float3> positions = mesh.vert_positions();
  Set<OrderedEdge> existing;
  for (const int2 edge : mesh.edges()) {
    existing.add(OrderedEdge(edge));
  }
  Vector<int2> interior;
  for (const tetrahedralize::Cell &cell : *cells) {
    const double3 origin(positions[cell[0]]);
    const double3 a = double3(positions[cell[1]]) - origin;
    const double3 b = double3(positions[cell[2]]) - origin;
    const double3 c = double3(positions[cell[3]]) - origin;
    if (!(math::dot(a, math::cross(b, c)) > 0.0)) {
      return false;
    }
    for (int i = 0; i < 4; i++) {
      for (int j = i + 1; j < 4; j++) {
        const int2 edge(cell[i], cell[j]);
        if (existing.add(OrderedEdge(edge))) {
          interior.append(edge);
        }
      }
    }
  }
  const int boundary_edges = mesh.edges_num;
  mesh.edges_num += interior.size();
  CustomData_realloc(&mesh.edge_data, boundary_edges, mesh.edges_num, CD_SET_DEFAULT);
  grow_attributes(mesh, bke::AttrDomain::Edge, boundary_edges, mesh.edges_num);
  mesh.edges_for_write().drop_front(boundary_edges).copy_from(interior);
  if (int *indices = static_cast<int *>(
          CustomData_get_layer_for_write(&mesh.edge_data, CD_ORIGINDEX, mesh.edges_num)))
  {
    std::fill(indices + boundary_edges, indices + mesh.edges_num, ORIGINDEX_NONE);
  }
  return true;
}

/* Returns an owned mesh on success. */
static Mesh *tetrahedralize_island(ModifierData *md,
                                   const ModifierEvalContext *ctx,
                                   const Mesh *mesh)
{
  const auto *data = reinterpret_cast<const TetrahedralizeModifierData *>(md);
  const int64_t triangles = int64_t(mesh->corners_num) - 2LL * mesh->faces_num;
  double3 center(0.0);
  for (const float3 &position : mesh->vert_positions()) {
    if (!std::isfinite(position.x) || !std::isfinite(position.y) || !std::isfinite(position.z)) {
      BKE_modifier_set_error(ctx->object, md, "Vertex coordinates must be finite");
      return nullptr;
    }
    center += double3(position);
  }
  /* Validate the position that will actually be stored in the mesh. */
  const float3 center_position(center / double(mesh->verts_num));

  const std::optional<Mesh *> triangulated = geometry::mesh_triangulate(
      *mesh,
      IndexMask(IndexRange(mesh->faces_num)),
      geometry::TriangulateNGonMode::EarClip,
      geometry::TriangulateQuadMode::Fixed,
      bke::AttributeFilter::default_filter());
  const Mesh &boundary = triangulated ? **triangulated : *mesh;
  if (data->method == MOD_TETRAHEDRALIZE_CONFORM) {
    const char *error = nullptr;
    Mesh *conform = tetrahedralize::conform_mesh(boundary, *ctx->object, data->target_size, error);
    if (triangulated) {
      BKE_id_free(nullptr, *triangulated);
    }
    if (!conform) {
      BKE_modifier_set_error(ctx->object, md, "%s", error);
      return nullptr;
    }
    return conform;
  }
  const int divisions = data->target_size > 0.0f ?
                            divisions_from_size(boundary,
                                                center_position,
                                                ctx->object->object_to_world(),
                                                data->target_size) :
                            1 << std::clamp(data->resolution, 0, 3);
  if (divisions == 0 || triangles * divisions * divisions * (3 * divisions - 2) > max_cells) {
    if (triangulated) {
      BKE_id_free(nullptr, *triangulated);
    }
    BKE_modifier_set_error(ctx->object,
                           md,
                           "More than one million tetrahedra requested. Increase Target Size or "
                           "simplify the mesh");
    return nullptr;
  }
  if ((triangulated && !is_closed_surface(boundary)) ||
      !supports_center_fan(boundary, double3(center_position)))
  {
    if (triangulated) {
      BKE_id_free(nullptr, *triangulated);
    }
    BKE_modifier_set_error(ctx->object, md, "Expected a convex mesh with outward-facing normals");
    return nullptr;
  }

  Mesh *result;
  if (divisions == 1) {
    result = triangulated ? *triangulated : BKE_mesh_copy_for_eval(*mesh);
  }
  else {
    result = subdivide_boundary(boundary, divisions);
    if (triangulated) {
      BKE_id_free(nullptr, *triangulated);
    }
    if (result->faces_num != triangles * divisions * divisions || !is_closed_surface(*result)) {
      BKE_id_free(nullptr, result);
      BKE_modifier_set_error(ctx->object, md, "Could not subdivide the tetrahedral boundary");
      return nullptr;
    }
  }
  const int surface_verts = result->verts_num;
  const int center_index = surface_verts * divisions;
  CustomData_free_layers(&result->vert_data, CD_SHAPEKEY);
  CustomData_free_layers(&result->vert_data, CD_CLOTH_ORCO);
  CustomData_free_layers(&result->vert_data, CD_MVERT_SKIN);
  CustomData_realloc(&result->vert_data, surface_verts, center_index + 1, CD_SET_DEFAULT);
  result->verts_num = center_index + 1;
  grow_attributes(*result, bke::AttrDomain::Point, surface_verts, result->verts_num);
  MutableSpan<float3> positions = result->vert_positions_for_write();
  positions[center_index] = center_position;
  if (divisions > 1) {
    auto inner = result->attributes_for_write().lookup_or_add_for_write_span<int>(
        tetrahedralize::inner_attribute, bke::AttrDomain::Point);
    for (const int shell : IndexRange(divisions)) {
      for (const int i : IndexRange(surface_verts)) {
        const int index = shell * surface_verts + i;
        inner.span[index] = shell + 1 == divisions ? center_index : index + surface_verts;
        if (shell > 0) {
          positions[index] = float3(math::interpolate(
              double3(positions[i]), double3(center_position), double(shell) / divisions));
        }
      }
    }
    inner.span[center_index] = center_index;
    inner.finish();
  }
  if (int *orig_indices = static_cast<int *>(
          CustomData_get_layer_for_write(&result->vert_data, CD_ORIGINDEX, result->verts_num)))
  {
    std::fill(orig_indices + surface_verts, orig_indices + result->verts_num, ORIGINDEX_NONE);
  }

  bke::SpanAttributeWriter<int> centers =
      result->attributes_for_write().lookup_or_add_for_write_span<int>(
          tetrahedralize::center_attribute, bke::AttrDomain::Face);
  if (!centers) {
    BKE_id_free(nullptr, result);
    BKE_modifier_set_error(ctx->object, md, "Could not store tetrahedral connectivity");
    return nullptr;
  }
  centers.span.fill(center_index);
  centers.finish();
  if (divisions > 1 && !add_interior_edges(*result)) {
    BKE_id_free(nullptr, result);
    BKE_modifier_set_error(ctx->object, md, "Refinement produced a degenerate tetrahedron");
    return nullptr;
  }
  result->tag_topology_changed();
  return result;
}

static bool is_tetrahedral_input(const Mesh &mesh,
                                 Array<int> &face_islands,
                                 int &islands_num)
{
  const auto attributes = mesh.attributes();
  return !attributes.contains(tetrahedralize::center_attribute) &&
         !attributes.contains(tetrahedralize::inner_attribute) &&
         !attributes.contains(tetrahedralize::cell_ab_attribute) &&
         !attributes.contains(tetrahedralize::cell_cd_attribute) &&
         find_closed_surfaces(mesh, face_islands, islands_num);
}

static constexpr char input_error[] =
    "Expected closed, consistently wound surfaces without existing tetrahedra";

/* Fill every closed surface of the mesh. Returns an owned mesh, or null after setting an
 * error. */
static Mesh *tetrahedralize_surfaces(ModifierData *md,
                                     const ModifierEvalContext *ctx,
                                     const Mesh &mesh)
{
  Array<int> face_islands;
  int islands_num;
  if (!is_tetrahedral_input(mesh, face_islands, islands_num)) {
    BKE_modifier_set_error(ctx->object, md, input_error);
    return nullptr;
  }
  if (islands_num == 1) {
    return tetrahedralize_island(md, ctx, &mesh);
  }

  IndexMaskMemory memory;
  Array<IndexMask> face_masks(islands_num);
  IndexMask::from_groups<int>(
      IndexMask(mesh.faces_num),
      memory,
      [&](const int face) { return face_islands[face]; },
      face_masks);
  Array<bool> selected(mesh.faces_num, false);
  Vector<bke::GeometrySet> pieces;
  Vector<tetrahedralize::Cell> cells;
  int vertex_offset = 0;
  const auto &filter = bke::AttributeFilter::default_filter();
  for (const IndexMask &faces : face_masks) {
    index_mask::masked_fill(selected.as_mutable_span(), true, faces);
    Mesh *island = *geometry::mesh_copy_selection(
        mesh, VArray<bool>::from_span(selected), bke::AttrDomain::Face, filter);
    index_mask::masked_fill(selected.as_mutable_span(), false, faces);
    Mesh *volume = tetrahedralize_island(md, ctx, island);
    BKE_id_free(nullptr, island);
    if (!volume) {
      return nullptr;
    }
    pieces.append(bke::GeometrySet::from_mesh(volume));
    if (!tetrahedralize::append_cells(*volume, vertex_offset, false, cells) ||
        cells.size() > max_cells)
    {
      BKE_modifier_set_error(ctx->object,
                             md,
                             "More than one million tetrahedra requested across surface islands. "
                             "Increase Target Size or simplify the mesh");
      return nullptr;
    }
    vertex_offset += volume->verts_num;
  }
  /* Geometry join concatenates the mesh domains. Write the cell references in that numbering. */
  bke::GeometrySet joined = geometry::join_geometries(
      pieces,
      bke::attribute_filter_with_skip_ref(filter,
                                          {tetrahedralize::cell_ab_attribute,
                                           tetrahedralize::cell_cd_attribute,
                                           tetrahedralize::center_attribute,
                                           tetrahedralize::inner_attribute}));
  Mesh *result = joined.get_component_for_write<bke::MeshComponent>().release();
  tetrahedralize::write_cells(*result, cells);
  return result;
}

/**
 * Fill only the positive side of each symmetry plane, then mirror it. The mirror image is an
 * exact float copy, so every point, cell and face has an exact twin. Returns an owned mesh, or
 * null after setting an error.
 */
static Mesh *symmetric_volume(ModifierData *md, const ModifierEvalContext *ctx, const Mesh &mesh)
{
  const auto *data = reinterpret_cast<const TetrahedralizeModifierData *>(md);
  const std::optional<Bounds<float3>> bounds = mesh.bounds_min_max();
  const float extent = math::reduce_max(bounds->max - bounds->min);
  /* Shape differences smaller than this are taken as symmetric, and points this close to a
   * plane are put on it. */
  const float tolerance = 1e-4f * extent;
  Vector<int> axes;
  std::string asymmetric;
  for (const int axis : IndexRange(3)) {
    if (data->symmetry_axes & (1 << axis)) {
      axes.append(axis);
      if (!tetrahedralize::is_symmetric(mesh, axis, tolerance)) {
        asymmetric += asymmetric.empty() ? "" : " and ";
        asymmetric += "XYZ"[axis];
      }
    }
  }

  Mesh *half = nullptr;
  for (const int axis : axes) {
    std::string error;
    Mesh *cut = tetrahedralize::cut_half(half ? *half : mesh, axis, tolerance, error);
    if (half) {
      BKE_id_free(nullptr, half);
    }
    if (!cut) {
      BKE_modifier_set_error(ctx->object, md, "%s", error.c_str());
      return nullptr;
    }
    half = cut;
  }
  Mesh *volume = tetrahedralize_surfaces(md, ctx, *half);
  BKE_id_free(nullptr, half);
  if (!volume) {
    return nullptr;
  }
  /* TetGen's points on a cap are rounded to float coordinates. Put them back on the plane,
   * so that they merge with their own mirror image. */
  if (!tetrahedralize::snap_to_planes(*volume, axes, 1e-5f * extent)) {
    BKE_id_free(nullptr, volume);
    BKE_modifier_set_error(
        ctx->object, md, "Could not keep the tetrahedra along a symmetry plane valid");
    return nullptr;
  }
  for (int i = axes.size() - 1; i >= 0; i--) {
    Mesh *mirrored = tetrahedralize::mirror_volume(volume, ctx->object, md, axes[i]);
    BKE_id_free(nullptr, volume);
    volume = mirrored;
  }
  if (const char *error = tetrahedralize::check_volume(*volume)) {
    BKE_id_free(nullptr, volume);
    BKE_modifier_set_error(ctx->object, md, "%s", error);
    return nullptr;
  }
  if (!asymmetric.empty()) {
    BKE_modifier_set_warning(ctx->object,
                             md,
                             axes.size() == 1 ?
                                 "The mesh isn't symmetric across %s: the -%s side is built "
                                 "from the +%s side" :
                                 "The mesh isn't symmetric across %s: the negative sides are "
                                 "built from the positive sides",
                             asymmetric.c_str(),
                             asymmetric.c_str(),
                             asymmetric.c_str());
  }
  return volume;
}

static Mesh *modify_mesh(ModifierData *md, const ModifierEvalContext *ctx, Mesh *mesh)
{
  const auto *data = reinterpret_cast<const TetrahedralizeModifierData *>(md);
  Array<int> face_islands;
  int islands_num;
  if (!is_tetrahedral_input(*mesh, face_islands, islands_num)) {
    BKE_modifier_set_error(ctx->object, md, input_error);
    return mesh;
  }
  const bool symmetric = data->symmetry_axes & (MOD_TETRAHEDRALIZE_SYMMETRY_X |
                                                MOD_TETRAHEDRALIZE_SYMMETRY_Y |
                                                MOD_TETRAHEDRALIZE_SYMMETRY_Z);
  Mesh *result = symmetric ? symmetric_volume(md, ctx, *mesh) :
                             tetrahedralize_surfaces(md, ctx, *mesh);
  return result ? result : mesh;
}

static void panel_draw(const bContext * /*C*/, Panel *panel)
{
  PointerRNA ob_ptr;
  PointerRNA *ptr = modifier_panel_get_property_pointers(panel, &ob_ptr);
  panel->layout->use_property_split_set(true);
  panel->layout->prop(ptr, "method", UI_ITEM_NONE, std::nullopt, ICON_NONE);
  panel->layout->prop(ptr, "target_size", UI_ITEM_NONE, std::nullopt, ICON_NONE);
  const auto *data = static_cast<const TetrahedralizeModifierData *>(ptr->data);
  if (data->method == MOD_TETRAHEDRALIZE_RADIAL && data->target_size == 0.0f) {
    panel->layout->label(RPT_("Using saved subdivision level"), ICON_INFO);
  }
  const ui::eUI_Item_Flag toggles = ui::ITEM_R_TOGGLE | ui::ITEM_R_FORCE_BLANK_DECORATE;
  PropertyRNA *symmetry = RNA_struct_find_property(ptr, "use_symmetry_axis");
  ui::Layout *row = &panel->layout->row(true, IFACE_("Symmetry"));
  row->prop(ptr, symmetry, 0, 0, toggles, IFACE_("X"), ICON_NONE);
  row->prop(ptr, symmetry, 1, 0, toggles, IFACE_("Y"), ICON_NONE);
  row->prop(ptr, symmetry, 2, 0, toggles, IFACE_("Z"), ICON_NONE);
  modifier_error_message_draw(*panel->layout, ptr);
}

static void init_data(ModifierData *md)
{
  auto *data = reinterpret_cast<TetrahedralizeModifierData *>(md);
  INIT_DEFAULT_STRUCT_AFTER(data, modifier);
}

static void update_depsgraph(ModifierData * /*md*/, const ModifierUpdateDepsgraphContext *ctx)
{
  DEG_add_depends_on_transform_relation(ctx->node, "Tetrahedralize Target Size");
}

static void panel_register(ARegionType *region_type)
{
  modifier_panel_register(region_type, eModifierType_Tetrahedralize, panel_draw);
}

ModifierTypeInfo modifierType_Tetrahedralize = {
    /*idname*/ "Tetrahedralize",
    /*name*/ N_("Tetrahedralize"),
    /*struct_name*/ "TetrahedralizeModifierData",
    /*struct_size*/ sizeof(TetrahedralizeModifierData),
    /*srna*/ &RNA_TetrahedralizeModifier,
    /*type*/ ModifierTypeType::Constructive,
    /*flags*/ eModifierTypeFlag_AcceptsMesh,
    /*icon*/ ICON_MOD_TRIANGULATE,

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
    /*foreach_ID_link*/ nullptr,
    /*foreach_tex_link*/ nullptr,
    /*free_runtime_data*/ nullptr,
    /*panel_register*/ panel_register,
    /*blend_write*/ nullptr,
    /*blend_read*/ nullptr,
    /*foreach_cache*/ nullptr,
    /*foreach_working_space_color*/ nullptr,
};

}  // namespace blender
