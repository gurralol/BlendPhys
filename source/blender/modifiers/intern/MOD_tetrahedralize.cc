/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup modifiers
 */

#include <algorithm>
#include <cmath>
#include <fmt/format.h>

#include "BLI_array.hh"
#include "BLI_index_mask.hh"
#include "BLI_math_geom_c.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_vector.hh"
#include "BLI_memory_utils.hh"
#include "BLI_ordered_edge.hh"
#include "BLI_set.hh"
#include "BLI_task.hh"
#include "BLI_vector.hh"
#include "BLI_vector_set.hh"

#include "BKE_attribute_filters.hh"
#include "BKE_attribute_storage.hh"
#include "BKE_bvhutils.hh"
#include "BKE_context.hh"
#include "BKE_customdata.hh"
#include "BKE_deform.hh"
#include "BKE_lib_id.hh"
#include "BKE_mesh.h"
#include "BKE_mesh.hh"
#include "BKE_mesh_sample.hh"
#include "BKE_modifier.hh"
#include "BLT_translation.hh"
#include "DEG_depsgraph_build.hh"
#include "DNA_object_types.h"
#include "DNA_screen_types.h"
#include "GEO_join_geometries.hh"
#include "GEO_mesh_copy_selection.hh"
#include "GEO_mesh_triangulate.hh"
#include "MOD_mesh_intersections.hh"
#include "MOD_remesh_uniform.hh"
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
using tetrahedralize::MeshIssues;

static MeshIssues *mesh_issues(const ModifierData *md)
{
  return static_cast<MeshIssues *>(md->runtime);
}

static void free_runtime_data(void *runtime)
{
  MEM_delete(static_cast<MeshIssues *>(runtime));
}

static void free_data(ModifierData *md)
{
  free_runtime_data(md->runtime);
  md->runtime = nullptr;
}

static bool find_closed_surfaces(const Mesh &mesh,
                                 Array<int> &face_islands,
                                 int &islands_num,
                                 MeshIssues *issues)
{
  bool invalid = mesh.verts_num < 4 || mesh.faces_num < 4;
  if (!issues && invalid) {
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
      if (edge_use[edge] < 2) {
        edge_faces[edge][edge_use[edge]] = face_index;
      }
      if (first == second) {
        if (!issues) {
          return false;
        }
        invalid = true;
        issues->points.append(mesh.vert_positions()[first]);
      }
      edge_use[edge]++;
      edge_winding[edge] += first < second ? 1 : -1;
    }
  }

  for (const int edge : edge_use.index_range()) {
    const int2 verts = mesh.edges()[edge];
    if (edge_use[edge] != 2 || edge_winding[edge] != 0 || verts.x == verts.y) {
      if (!issues) {
        return false;
      }
      invalid = true;
      issues->lines.append({mesh.vert_positions()[verts.x], mesh.vert_positions()[verts.y]});
    }
  }
  if (invalid) {
    return false;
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
          if (issues) {
            issues->points.append(mesh.vert_positions()[corner_verts[corner]]);
          }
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
  if (issues) {
    for (const int i : vertex_islands.index_range()) {
      if (vertex_islands[i] == -1) {
        issues->points.append(mesh.vert_positions()[i]);
      }
    }
  }
  return !vertex_islands.as_span().contains(-1);
}

bool tetrahedralize::find_closed_surfaces(const Mesh &mesh,
                                          Array<int> &face_islands,
                                          int &islands_num)
{
  return blender::find_closed_surfaces(mesh, face_islands, islands_num, nullptr);
}

static bool is_closed_surface(const Mesh &mesh, MeshIssues *issues)
{
  Array<int> face_islands;
  int islands_num;
  return find_closed_surfaces(mesh, face_islands, islands_num, issues) && islands_num == 1;
}

static bool supports_center_fan(const Mesh &mesh, const double3 &center, MeshIssues *issues)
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
      if (issues) {
        issues->add_face(positions, corners.slice(face));
      }
      return false;
    }
    for (const float3 &position : positions) {
      const double3 delta = double3(position) - a;
      if (math::dot(normal, delta) > 1e-6 * normal_length * math::length(delta)) {
        if (issues) {
          issues->add_face(positions, corners.slice(face));
          issues->points.append(position);
        }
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
static bool add_interior_edges(Mesh &mesh, MeshIssues *issues)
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
      if (issues) {
        issues->add_cell(positions, cell);
      }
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

static std::optional<Mesh *> triangulate_boundary(const Mesh &mesh)
{
  return geometry::mesh_triangulate(mesh,
                                    IndexMask(IndexRange(mesh.faces_num)),
                                    geometry::TriangulateNGonMode::EarClip,
                                    geometry::TriangulateQuadMode::Fixed,
                                    bke::AttributeFilter::default_filter());
}

/* Returns an owned mesh on success. */
static Mesh *tetrahedralize_domain(ModifierData *md,
                                   const ModifierEvalContext *ctx,
                                   const Mesh *mesh,
                                   const Span<double3> holes = {})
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

  const std::optional<Mesh *> triangulated = triangulate_boundary(*mesh);
  const Mesh &boundary = triangulated ? **triangulated : *mesh;
  if (data->method == MOD_TETRAHEDRALIZE_CONFORM) {
    const char *error = nullptr;
    bool fallback;
    Mesh *conform = tetrahedralize::conform_mesh(boundary,
                                                 *ctx->object,
                                                 *data,
                                                 data->flag & MOD_TETRAHEDRALIZE_FIXED_SURFACE,
                                                 holes,
                                                 error,
                                                 mesh_issues(md),
                                                 fallback);
    if (conform && fallback) {
      BKE_modifier_set_warning(
          ctx->object, md, "Could not recover adaptive samples. Using uniform sizing");
    }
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
  if ((triangulated && !is_closed_surface(boundary, mesh_issues(md))) ||
      !supports_center_fan(boundary, double3(center_position), mesh_issues(md)))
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
    if (result->faces_num != triangles * divisions * divisions ||
        !is_closed_surface(*result, mesh_issues(md)))
    {
      BKE_id_free(nullptr, result);
      BKE_modifier_set_error(ctx->object, md, "Could not subdivide the tetrahedral boundary");
      return nullptr;
    }
  }
  const int surface_verts = result->verts_num;
  const int center_index = surface_verts * divisions;
  CustomData_free_layers(&result->vert_data, CD_SHAPEKEY);
  CustomData_free_layers(&result->vert_data, CD_CLOTH_ORCO);
  for (const char *name : {"skin_modifier_radius", "skin_modifier_loose", "skin_modifier_root"}) {
    result->attributes_for_write().remove(name);
  }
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
  if (divisions > 1 && !add_interior_edges(*result, mesh_issues(md))) {
    BKE_id_free(nullptr, result);
    BKE_modifier_set_error(ctx->object, md, "Refinement produced a degenerate tetrahedron");
    return nullptr;
  }
  result->tag_topology_changed();
  return result;
}

static bool has_tetrahedra(const Mesh &mesh)
{
  const auto attributes = mesh.attributes();
  return attributes.contains(tetrahedralize::center_attribute) ||
         attributes.contains(tetrahedralize::inner_attribute) ||
         attributes.contains(tetrahedralize::cell_ab_attribute) ||
         attributes.contains(tetrahedralize::cell_cd_attribute);
}

static bool is_tetrahedral_input(const Mesh &mesh,
                                 Array<int> &face_islands,
                                 int &islands_num,
                                 MeshIssues *issues = nullptr)
{
  return !has_tetrahedra(mesh) && find_closed_surfaces(mesh, face_islands, islands_num, issues);
}

static constexpr char input_error[] =
    "Expected closed, consistently wound surfaces without existing tetrahedra";

static void transform_points(Mesh &mesh, const double3x3 &transform);

/**
 * Give a remeshed surface the attributes of the surface it was built from, sampled at the
 * nearest point. A face takes its corner values (such as UVs) from the source triangle nearest
 * its center, so that they stay consistent within the face. Edge attributes aren't carried
 * over: the remeshed edges don't follow the old ones, and the remesher marks its own sharp
 * edges along creases.
 */
static void transfer_surface_attributes(const Mesh &src, Mesh &dst)
{
  namespace sample = bke::mesh_surface_sample;
  using bke::AttrDomain;
  bke::BVHTreeFromMesh tree = src.bvh_corner_tris();
  if (!tree.tree) {
    return;
  }
  const Span<float3> src_positions = src.vert_positions();
  const Span<int> src_corner_verts = src.corner_verts();
  const Span<int3> src_tris = src.corner_tris();
  auto nearest_triangle = [&](const float3 &position) {
    BVHTreeNearest nearest;
    nearest.index = -1;
    nearest.dist_sq = FLT_MAX;
    BLI_bvhtree_find_nearest(tree.tree, position, &nearest, tree.nearest_callback, &tree);
    return std::max(nearest.index, 0);
  };
  auto weights_in = [&](const int tri, const float3 &position) {
    const int3 &t = src_tris[tri];
    float3 closest;
    closest_on_tri_to_point_v3(closest,
                               position,
                               src_positions[src_corner_verts[t.x]],
                               src_positions[src_corner_verts[t.y]],
                               src_positions[src_corner_verts[t.z]]);
    return sample::compute_bary_coord_in_triangle(src_positions, src_corner_verts, t, closest);
  };

  const Span<float3> positions = dst.vert_positions();
  const OffsetIndices faces = dst.faces();
  const Span<int> corner_verts = dst.corner_verts();
  Array<int> point_tris(dst.verts_num);
  Array<float3> point_weights(dst.verts_num);
  threading::parallel_for(positions.index_range(), 512, [&](const IndexRange range) {
    for (const int i : range) {
      point_tris[i] = nearest_triangle(positions[i]);
      point_weights[i] = weights_in(point_tris[i], positions[i]);
    }
  });
  Array<int> face_tris(dst.faces_num);
  Array<int> corner_tris(dst.corners_num);
  Array<float3> corner_weights(dst.corners_num);
  threading::parallel_for(faces.index_range(), 512, [&](const IndexRange range) {
    for (const int face : range) {
      float3 center(0.0f);
      for (const int vert : corner_verts.slice(faces[face])) {
        center += positions[vert];
      }
      const int tri = nearest_triangle(center / float(faces[face].size()));
      face_tris[face] = tri;
      for (const int corner : faces[face]) {
        corner_tris[corner] = tri;
        corner_weights[corner] = weights_in(tri, positions[corner_verts[corner]]);
      }
    }
  });

  /* The voxel envelope has no groups. Transfer them before the sizing field
   * is built, so painted resolution remains available on fitted cages. */
  if (dst.vertex_group_names.is_empty() && !src.vertex_group_names.is_empty()) {
    BKE_defgroup_copy_list(&dst.vertex_group_names, &src.vertex_group_names);
    const Span<MDeformVert> source_weights = src.deform_verts();
    if (!source_weights.is_empty()) {
      MutableSpan<MDeformVert> weights = dst.deform_verts_for_write();
      for (const int i : positions.index_range()) {
        const int3 t = src_tris[point_tris[i]];
        for (int j = 0; j < 3; j++) {
          const MDeformVert &dv = source_weights[src_corner_verts[t[j]]];
          for (const MDeformWeight &weight : Span(dv.dw, dv.totweight)) {
            const float value = point_weights[i][j] * weight.weight;
            if (value > 0) {
              BKE_defvert_ensure_index(&weights[i], weight.def_nr)->weight += value;
            }
          }
        }
      }
    }
  }
  bke::MutableAttributeAccessor attributes = dst.attributes_for_write();
  src.attributes().foreach_attribute([&](const bke::AttributeIter &iter) {
    if (iter.name == "position" || iter.name.startswith(".") ||
        !ELEM(iter.domain, AttrDomain::Point, AttrDomain::Face, AttrDomain::Corner))
    {
      return;
    }
    const auto attr = iter.get();
    auto writer = attributes.lookup_or_add_for_write_span(iter.name, iter.domain, iter.data_type);
    if (!attr || !writer) {
      return;
    }
    switch (iter.domain) {
      case AttrDomain::Point:
        sample::sample_point_attribute(src_corner_verts,
                                       src_tris,
                                       point_tris,
                                       point_weights,
                                       *attr,
                                       IndexMask(dst.verts_num),
                                       writer.span);
        break;
      case AttrDomain::Face:
        sample::sample_face_attribute(
            src.corner_tri_faces(), face_tris, *attr, IndexMask(dst.faces_num), writer.span);
        break;
      case AttrDomain::Corner:
        sample::sample_corner_attribute(
            src_tris, corner_tris, corner_weights, *attr, IndexMask(dst.corners_num), writer.span);
        break;
      default:
        break;
    }
    writer.finish();
  });
}

/**
 * Rebuild the surface from even triangles of about Target Size. With symmetry \a axes, the
 * surface is a closed positive side whose caps lie on the planes; they stay there. Returns an
 * owned mesh, or null after setting an error.
 */
static Mesh *remesh_surface(ModifierData *md,
                            const ModifierEvalContext *ctx,
                            const Mesh &mesh,
                            const Span<int> axes)
{
  const auto *data = reinterpret_cast<const TetrahedralizeModifierData *>(md);
  if (!(data->target_size > 0.0f)) {
    BKE_modifier_set_error(ctx->object, md, "Remesh needs a Target Size above zero");
    return nullptr;
  }
  double3x3 frame = tetrahedralize::meshing_frame(*ctx->object);
  if (math::determinant(frame) < 0) {
    frame[2] *= -1;
  }
  bool invertible;
  const double3x3 inverse = math::invert(frame, invertible);
  if (!invertible || !std::isfinite(math::determinant(frame))) {
    BKE_modifier_set_error(ctx->object, md, "Remesh needs an invertible transform");
    return nullptr;
  }
  const float base_size = data->target_size;
  Mesh *input = BKE_mesh_copy_for_eval(mesh);
  /* Keep the rim of each cap a crease, so that it stays on its plane. */
  tetrahedralize::mark_cap_rims_sharp(*input, axes);
  transform_points(*input, frame);
  Mesh *remeshed = remesh_uniform_triangles(*input,
                                            base_size,
                                            data->min_size,
                                            data->feature_angle,
                                            ctx->object,
                                            *md,
                                            "Target Size",
                                            {.fill_holes = true, .preserve_features = bool(data->preserve_features)});
  BKE_id_free(nullptr, input);
  if (!remeshed) {
    return nullptr;
  }
  transform_points(*remeshed, inverse);
  if (!axes.is_empty()) {
    /* Relaxation projects the cap points onto the caps, up to rounding. */
    for (const int axis : axes) {
      const float tolerance = 1e-3f * base_size * math::length(math::transpose(inverse)[axis]);
      tetrahedralize::snap_faces_to_planes(*remeshed, Span<int>(&axis, 1), tolerance);
    }
    if (!tetrahedralize::is_on_positive_side(*remeshed, axes)) {
      BKE_id_free(nullptr, remeshed);
      BKE_modifier_set_error(ctx->object,
                             md,
                             "Remesh moved the surface across a symmetry plane. Try a different "
                             "Target Size");
      return nullptr;
    }
    tetrahedralize::set_mirror_seam_sharpness(*remeshed, axes, data->feature_angle);
  }
  transfer_surface_attributes(mesh, *remeshed);
  return remeshed;
}

/* On rounded planar quads (e.g. the bands of a UV sphere) a fixed diagonal may trap a nearly
 * flat tetrahedron just inside the wall. Choose the material-side diagonal on such quads.
 * The ordinary triangulation handles concave and intentionally non-planar faces. */
static std::optional<Mesh *> triangulate_shell_boundary(const Mesh &mesh)
{
  const OffsetIndices faces = mesh.faces();
  const Span<int> corners = mesh.corner_verts();
  const Span<float3> positions = mesh.vert_positions();
  IndexMaskMemory memory;
  const IndexMask alternate = IndexMask::from_predicate(
      faces.index_range(), memory, [&](const int i) {
        const IndexRange face = faces[i];
        if (face.size() != 4) {
          return false;
        }
        const double3 a(positions[corners[face[0]]]), b(positions[corners[face[1]]]);
        const double3 c(positions[corners[face[2]]]), d(positions[corners[face[3]]]);
        const double3 n = math::cross(b - a, c - a);
        const double det = math::dot(n, d - a);
        const double span = std::max(math::length(c - a), math::length(d - b));
        return det < 0 && -det <= 1e-6 * span * math::length(n) &&
               math::dot(n, math::cross(c - a, d - a)) > 0 &&
               math::dot(n, math::cross(c - b, d - b)) > 0 &&
               math::dot(n, math::cross(d - b, a - b)) > 0;
      });
  if (alternate.is_empty()) {
    return triangulate_boundary(mesh);
  }
  Mesh *split = *geometry::mesh_triangulate(mesh,
                                            alternate,
                                            geometry::TriangulateNGonMode::EarClip,
                                            geometry::TriangulateQuadMode::Alternate,
                                            bke::AttributeFilter::default_filter());
  if (const std::optional<Mesh *> triangles = triangulate_boundary(*split)) {
    BKE_id_free(nullptr, split);
    return triangles;
  }
  return split;
}

static Mesh *prepare_shells(ModifierData *md,
                            const ModifierEvalContext *ctx,
                            const Mesh &mesh,
                            Array<int> &face_groups,
                            int islands_num,
                            Vector<Vector<double3>> &holes)
{
  Mesh *surface = BKE_mesh_copy_for_eval(mesh);
  auto group = [&]() {
    if (const char *error = tetrahedralize::group_shells(
            *surface, face_groups, islands_num, holes, mesh_issues(md)))
    {
      BKE_modifier_set_error(ctx->object, md, "%s", error);
      return false;
    }
    return true;
  };
  if (!group()) {
    BKE_id_free(nullptr, surface);
    return nullptr;
  }
  if (mesh.corners_num != 3LL * mesh.faces_num) {
    /* Winding determines the face split. Certify containment, contact and hole seeds on
     * the final constraints, whose faces now have different indices. */
    const std::optional<Mesh *> triangles = triangulate_shell_boundary(*surface);
    if (triangles) {
      BKE_id_free(nullptr, surface);
      surface = *triangles;
      holes.clear();
      if (!find_closed_surfaces(*surface, face_groups, islands_num, mesh_issues(md))) {
        BKE_modifier_set_error(ctx->object, md, input_error);
        BKE_id_free(nullptr, surface);
        return nullptr;
      }
      if (!group()) {
        BKE_id_free(nullptr, surface);
        return nullptr;
      }
    }
  }
  return surface;
}

/* Fill each material domain, preserving enclosed cavities in Conform mode. */
static Mesh *tetrahedralize_surfaces(ModifierData *md,
                                     const ModifierEvalContext *ctx,
                                     const Mesh &input)
{
  Array<int> face_groups;
  int groups_num;
  if (!is_tetrahedral_input(input, face_groups, groups_num, mesh_issues(md))) {
    BKE_modifier_set_error(ctx->object, md, input_error);
    return nullptr;
  }
  if (groups_num == 1) {
    return tetrahedralize_domain(md, ctx, &input);
  }
  const auto *data = reinterpret_cast<const TetrahedralizeModifierData *>(md);
  Vector<Vector<double3>> holes;
  bke::GeometrySet prepared;
  if (data->method == MOD_TETRAHEDRALIZE_CONFORM) {
    Mesh *surface = prepare_shells(md, ctx, input, face_groups, groups_num, holes);
    if (!surface) {
      return nullptr;
    }
    prepared.replace_mesh(surface);
    groups_num = int(holes.size());
    if (groups_num == 1) {
      return tetrahedralize_domain(md, ctx, surface, holes.first());
    }
  }
  else {
    holes.resize(groups_num);
  }
  const Mesh &mesh = prepared.has_mesh() ? *prepared.get_mesh() : input;

  IndexMaskMemory memory;
  Array<IndexMask> face_masks(groups_num);
  IndexMask::from_groups<int>(
      IndexMask(mesh.faces_num),
      memory,
      [&](const int face) { return face_groups[face]; },
      face_masks);
  Array<bool> selected(mesh.faces_num, false);
  Vector<bke::GeometrySet> pieces;
  Vector<tetrahedralize::Cell> cells;
  int vertex_offset = 0;
  const auto &filter = bke::AttributeFilter::default_filter();
  for (const int group : face_masks.index_range()) {
    const IndexMask &faces = face_masks[group];
    index_mask::masked_fill(selected.as_mutable_span(), true, faces);
    Mesh *island = *geometry::mesh_copy_selection(
        mesh, VArray<bool>::from_span(selected), bke::AttrDomain::Face, filter);
    index_mask::masked_fill(selected.as_mutable_span(), false, faces);
    Mesh *volume = tetrahedralize_domain(md, ctx, island, holes[group]);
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
static Mesh *symmetric_volume(ModifierData *md,
                              const ModifierEvalContext *ctx,
                              const Mesh &input,
                              const Mesh &mesh)
{
  const auto *data = reinterpret_cast<const TetrahedralizeModifierData *>(md);
  const bool remesh = data->flag & MOD_TETRAHEDRALIZE_REMESH;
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
      /* Check the mesh as it was given. The remesher's repair isn't symmetric itself. */
      if (!tetrahedralize::is_symmetric(input, axis, tolerance)) {
        asymmetric += asymmetric.empty() ? "" : " and ";
        asymmetric += "XYZ"[axis];
      }
    }
  }

  Mesh *half = nullptr;
  for (const int axis : axes) {
    std::string error;
    Mesh *cut = tetrahedralize::cut_half(half ? *half : mesh,
                                         axis,
                                         tolerance,
                                         data->method == MOD_TETRAHEDRALIZE_CONFORM && !remesh,
                                         error,
                                         mesh_issues(md));
    if (half) {
      BKE_id_free(nullptr, half);
    }
    if (!cut) {
      BKE_modifier_set_error(ctx->object, md, "%s", error.c_str());
      return nullptr;
    }
    half = cut;
  }
  if (remesh) {
    Mesh *remeshed = remesh_surface(md, ctx, *half, axes);
    BKE_id_free(nullptr, half);
    if (!remeshed) {
      return nullptr;
    }
    half = remeshed;
  }
  Mesh *volume = tetrahedralize_surfaces(md, ctx, *half);
  BKE_id_free(nullptr, half);
  if (!volume) {
    return nullptr;
  }
  /* TetGen's points on a cap are rounded to float coordinates. Put them back on the plane,
   * so that they merge with their own mirror image. */
  if (!tetrahedralize::snap_to_planes(*volume, axes, 1e-5f * extent, mesh_issues(md))) {
    BKE_id_free(nullptr, volume);
    BKE_modifier_set_error(
        ctx->object, md, "Could not keep the tetrahedra along a symmetry plane valid");
    return nullptr;
  }
  tetrahedralize::clear_cap_points(*volume, axes);
  for (int i = axes.size() - 1; i >= 0; i--) {
    Mesh *mirrored = tetrahedralize::mirror_volume(volume, ctx->object, md, axes[i]);
    BKE_id_free(nullptr, volume);
    volume = mirrored;
  }
  if (const char *error = tetrahedralize::check_volume(*volume, mesh_issues(md))) {
    BKE_id_free(nullptr, volume);
    BKE_modifier_set_error(ctx->object, md, "%s", error);
    return nullptr;
  }
  if (!asymmetric.empty()) {
    /* The negative side is rebuilt from the positive side. Short enough for the panel. */
    if (asymmetric.size() == 1) {
      BKE_modifier_set_warning(
          ctx->object, md, "Not symmetric across %s: using the +%s side", asymmetric.c_str(),
          asymmetric.c_str());
    }
    else {
      BKE_modifier_set_warning(
          ctx->object, md, "Not symmetric across %s: using the + sides", asymmetric.c_str());
    }
  }
  return volume;
}

/* Cover every voxel intersecting a source triangle: its center must be within half a
 * voxel diagonal of the surface. Flooding the complement fills enclosed voxels too.
 * The six monotone paths across a cube give identical diagonals on shared faces. */
static Mesh *embed_mesh(const Mesh &src,
                        const Object &object,
                        const float spacing,
                        const bool voxel_cage,
                        const char *&error,
                        MeshIssues *issues)
{
  /* Keep the legacy grid placement for saved voxel cages. Anchor fitted cages to
   * the bounds so vertex order and rigid object motion do not perturb the fit. */
  const double3x3 linear = voxel_cage ? double3x3(object.object_to_world()) :
                                       tetrahedralize::meshing_frame(object);
  bool invertible;
  const double3x3 inverse = math::invert(linear, invertible);
  if (!invertible || !(spacing > 0) || !std::isfinite(spacing)) {
    error = "Embed requires a positive Target Size and an invertible transform";
    return nullptr;
  }
  const double3 origin(voxel_cage ? src.vert_positions()[0] : src.bounds_min_max()->min);
  Array<float3> grid_points(src.verts_num);
  float3 lo(FLT_MAX), hi(-FLT_MAX);
  for (const int i : grid_points.index_range()) {
    grid_points[i] = float3(linear * (double3(src.vert_positions()[i]) - origin) /
                            double(spacing));
    if (!std::isfinite(grid_points[i].x) || !std::isfinite(grid_points[i].y) ||
        !std::isfinite(grid_points[i].z))
    {
      error = "Embed requires finite voxel coordinates";
      return nullptr;
    }
    lo = math::min(lo, grid_points[i]);
    hi = math::max(hi, grid_points[i]);
  }
  const double3 extent = double3(hi) - double3(lo);
  const double3 counts = math::ceil(extent) + double3(4);
  if (counts.x * counts.y * counts.z > 8 * max_cells) {
    error = "Embed voxel grid exceeds its budget. Increase Target Size";
    return nullptr;
  }
  const int3 dims(counts);
  const double3 base = double3(lo) - double3(1.75);
  bke::BVHTreeFromMesh tree = bke::bvhtree_from_mesh_corner_tris_ex(
      grid_points,
      src.faces(),
      src.corner_verts(),
      src.corner_tris(),
      IndexMask(IndexRange(src.faces_num)));
  Array<char> state(dims.x * dims.y * dims.z, 0);
  const int3 strides(1, dims.x, dims.x * dims.y);
  /* Account for rounding triangle and query coordinates to BVH precision. */
  const float cover_radius = std::sqrt(0.75f) + 3.0f * FLT_EPSILON * math::reduce_max(dims);
  auto coords = [&](const int i) { return int3(i % dims.x, i / dims.x % dims.y, i / strides.z); };
  threading::parallel_for(state.index_range(), 512, [&](const IndexRange range) {
    for (const int i : range) {
      const float3 center(base + double3(coords(i)) + double3(0.5));
      BVHTreeNearest hit{};
      hit.index = -1;
      hit.dist_sq = cover_radius * cover_radius;
      BLI_bvhtree_find_nearest(tree.tree, center, &hit, tree.nearest_callback, &tree);
      state[i] = hit.index >= 0;
    }
  });
  Vector<int> pending = {0};
  state[0] = 2;
  while (!pending.is_empty()) {
    const int i = pending.pop_last();
    const int3 p = coords(i);
    for (int axis = 0; axis < 3; axis++) {
      for (const int sign : {-1, 1}) {
        const int n = i + sign * strides[axis];
        if (p[axis] + sign >= 0 && p[axis] + sign < dims[axis] && state[n] == 0) {
          state[n] = 2;
          pending.append(n);
        }
      }
    }
  }
  if (state.size() - std::count(state.begin(), state.end(), 2) > max_cells / 6) {
    error = "Embed exceeds one million tetrahedra. Increase Target Size";
    return nullptr;
  }
  VectorSet<int3> vertices;
  VectorSet<OrderedEdge> edges;
  Vector<int3> faces;
  Vector<tetrahedralize::Cell> cells;
  const bool reflected = math::determinant(linear) < 0;
  for (const int i : state.index_range()) {
    if (state[i] == 2) {
      continue;
    }
    const int3 p = coords(i);
    std::array<int, 3> perm = {0, 1, 2};
    do {
      int3 q = p;
      tetrahedralize::Cell cell;
      cell[0] = vertices.index_of_or_add(q);
      for (int j = 0; j < 3; j++) {
        q[perm[j]]++;
        cell[j + 1] = vertices.index_of_or_add(q);
      }
      const bool flip = ((perm[1] != (perm[0] + 1) % 3) != reflected);
      auto boundary_face = [&](int a, int b, int c) {
        faces.append(flip ? int3(a, c, b) : int3(a, b, c));
      };
      if (state[i + strides[perm[0]]] == 2) {
        boundary_face(cell[1], cell[2], cell[3]);
      }
      if (state[i - strides[perm[2]]] == 2) {
        boundary_face(cell[0], cell[2], cell[1]);
      }
      for (int j = 1; j < 4; j++) {
        for (int k = 0; k < j; k++) {
          edges.add(OrderedEdge(cell[k], cell[j]));
        }
      }
      if (flip) {
        std::swap(cell[1], cell[2]);
      }
      cells.append(cell);
    } while (std::next_permutation(perm.begin(), perm.end()));
  }
  Mesh *mesh = BKE_mesh_new_nomain(vertices.size(), edges.size(), faces.size(), 3 * faces.size());
  MutableSpan<float3> positions = mesh->vert_positions_for_write();
  for (const int i : positions.index_range()) {
    positions[i] = float3(origin + inverse * ((base + double3(vertices[i])) * double(spacing)));
  }
  MutableSpan<int2> mesh_edges = mesh->edges_for_write();
  for (const int i : mesh_edges.index_range()) {
    mesh_edges[i] = int2(edges[i].v_low, edges[i].v_high);
  }
  MutableSpan<int> offsets = mesh->face_offsets_for_write();
  MutableSpan<int> corners = mesh->corner_verts_for_write();
  MutableSpan<int> corner_edges = mesh->corner_edges_for_write();
  for (const int i : faces.index_range()) {
    offsets[i] = 3 * i;
    for (int j = 0; j < 3; j++) {
      corners[3 * i + j] = faces[i][j];
      corner_edges[3 * i + j] = edges.index_of(OrderedEdge(faces[i][j], faces[i][(j + 1) % 3]));
    }
  }
  offsets.last() = mesh->corners_num;
  tetrahedralize::write_cells(*mesh, cells);
  mesh->tag_topology_changed();
  if (tetrahedralize::check_volume(*mesh, issues)) {
    error = "Embed could not represent a valid voxel cage at mesh coordinate precision";
    BKE_id_free(nullptr, mesh);
    return nullptr;
  }
  return mesh;
}

struct SurfacePair {
  const bke::BVHTreeFromMesh &a;
  const bke::BVHTreeFromMesh &b;
};

static bool face_overlap(void *userdata, int a, int b, int /*thread*/)
{
  const auto &pair = *static_cast<const SurfacePair *>(userdata);
  if (&pair.a == &pair.b && a >= b) {
    return false;
  }
  auto triangle = [](const bke::BVHTreeFromMesh &tree, const int i) {
    modifier::Triangle t;
    for (int j = 0; j < 3; j++) {
      t[j] = tree.vert_positions[tree.corner_verts[tree.corner_tris[i][j]]];
    }
    return t;
  };
  return modifier::triangles_intersect(triangle(pair.a, a), triangle(pair.b, b));
}

static bool overlaps(const bke::BVHTreeFromMesh &a,
                     const bke::BVHTreeFromMesh &b,
                     MeshIssues *issues = nullptr)
{
  SurfacePair pair{a, b};
  unsigned int count = 0;
  BVHTreeOverlap *hits = BLI_bvhtree_overlap_ex(
      a.tree, b.tree, &count, face_overlap, &pair, 1, BVH_OVERLAP_RETURN_PAIRS);
  if (issues && count) {
    for (const int face : {hits[0].indexA, hits[0].indexB}) {
      const int3 t = a.corner_tris[face];
      const int3 v(a.corner_verts[t.x], a.corner_verts[t.y], a.corner_verts[t.z]);
      issues->add_face(a.vert_positions, Span<int>(&v.x, 3));
    }
  }
  MEM_delete(hits);
  return count != 0;
}

/* Once intersections have been ruled out, a single connected source cannot
 * cross the cage boundary. The first ray hit from inside must be an exit. */
static bool encloses(const Mesh &cage, const Mesh &source)
{
  bke::BVHTreeFromMesh outer = cage.bvh_corner_tris();
  bke::BVHTreeFromMesh inner = source.bvh_corner_tris();
  if (!outer.tree || !inner.tree || overlaps(outer, outer) || overlaps(outer, inner)) {
    return false;
  }
  BVHTreeRayHit hit{};
  hit.index = -1;
  hit.dist = FLT_MAX;
  const float3 direction = math::normalize(float3(0.376f, 0.587f, 0.717f));
  BLI_bvhtree_ray_cast(outer.tree,
                       source.vert_positions().first(),
                       direction,
                       0,
                       &hit,
                       outer.raycast_callback,
                       &outer);
  return hit.index >= 0 && math::dot(direction, float3(hit.no)) > 0;
}

static void transform_points(Mesh &mesh, const double3x3 &transform)
{
  for (float3 &p : mesh.vert_positions_for_write()) {
    p = float3(transform * double3(p));
  }
  mesh.tag_positions_changed();
}

/* Fit in the world metric. A failed trial backs off globally, so a narrow
 * finger cannot be clipped by an otherwise successful smoothing sweep. */
static bool fit_cage(Mesh &cage,
                     const Mesh &source,
                     const TetrahedralizeModifierData &data)
{
  bke::BVHTreeFromMesh tree = source.bvh_corner_tris();
  const float padding = data.cage_padding * data.target_size;
  bool valid = encloses(cage, source);
  Vector<Vector<int>> neighbors(cage.verts_num);
  for (const int2 edge : cage.edges()) {
    neighbors[edge.x].append(edge.y);
    neighbors[edge.y].append(edge.x);
  }
  Array<float3> proposed(cage.verts_num);
  for (int pass = 0; pass < data.fitting_iterations; pass++) {
    const Array<float3> previous(cage.vert_positions());
    for (const int i : previous.index_range()) {
      float3 sum(0);
      for (const int v : neighbors[i]) {
        sum += previous[v];
      }
      const float3 smooth = math::interpolate(
          previous[i], sum / float(neighbors[i].size()), 0.4f);
      BVHTreeNearest hit{};
      hit.index = -1;
      hit.dist_sq = FLT_MAX;
      BLI_bvhtree_find_nearest(tree.tree, smooth, &hit, tree.nearest_callback, &tree);
      if (hit.index < 0) {
        return false;
      }
      const float3 offset = smooth - float3(hit.co);
      const float3 normal = math::dot(offset, float3(hit.no)) > 0 ? math::normalize(offset) :
                                                                   float3(hit.no);
      proposed[i] = float3(hit.co) + normal * padding;
    }
    bool accepted = false;
    for (float step : {0.8f, 0.4f, 0.2f, 0.1f, 0.05f}) {
      MutableSpan<float3> positions = cage.vert_positions_for_write();
      for (const int i : positions.index_range()) {
        positions[i] = math::interpolate(previous[i], proposed[i], step);
      }
      cage.tag_positions_changed();
      if (encloses(cage, source)) {
        accepted = true;
        valid = true;
        break;
      }
    }
    if (!accepted) {
      cage.vert_positions_for_write().copy_from(previous);
      cage.tag_positions_changed();
      break;
    }
  }
  return valid;
}

static Mesh *fitted_volume(ModifierData *md,
                           const ModifierEvalContext *ctx,
                           const Mesh &source,
                           const Mesh &voxel,
                           const float spacing,
                           bool &r_fallback)
{
  const auto &data = *reinterpret_cast<const TetrahedralizeModifierData *>(md);
  bke::GeometrySet surface = bke::GeometrySet::from_mesh(BKE_mesh_copy_for_eval(source));
  bke::GeometrySet grid = bke::GeometrySet::from_mesh(BKE_mesh_copy_for_eval(voxel));
  double3x3 linear = tetrahedralize::meshing_frame(*ctx->object);
  if (math::determinant(linear) < 0) {
    linear[2] *= -1;
  }
  transform_points(*surface.get_mesh_for_write(), linear);
  transform_points(*grid.get_mesh_for_write(), linear);
  Mesh *boundary = remesh_uniform_triangles(*grid.get_mesh(),
                                            spacing,
                                            0,
                                            float(M_PI),
                                            ctx->object,
                                            *md,
                                            "Target Size",
                                            {.fill_holes = true, .preserve_features = false});
  if (!boundary) {
    return nullptr;
  }
  bke::GeometrySet owner = bke::GeometrySet::from_mesh(boundary);
  if (!fit_cage(*boundary, *surface.get_mesh(), data)) {
    return nullptr;
  }
  transform_points(*boundary, math::invert(linear));
  transfer_surface_attributes(source, *boundary);
  const char *error = nullptr;
  Mesh *result = tetrahedralize::conform_mesh(
      *boundary, *ctx->object, data, false, {}, error, nullptr, r_fallback);
  if (result && !encloses(*result, source)) {
    BKE_id_free(nullptr, result);
    return nullptr;
  }
  return result;
}

static Mesh *evaluate_mesh(ModifierData *md, const ModifierEvalContext *ctx, Mesh *mesh)
{
  const auto *data = reinterpret_cast<const TetrahedralizeModifierData *>(md);
  const bool remesh = data->flag & MOD_TETRAHEDRALIZE_REMESH;
  if (has_tetrahedra(*mesh)) {
    BKE_modifier_set_error(ctx->object, md, "%s", input_error);
    return mesh;
  }
  if ((data->method == MOD_TETRAHEDRALIZE_CONFORM ||
       (data->method == MOD_TETRAHEDRALIZE_EMBED && !data->use_voxel_cage)) &&
      data->sizing == MOD_TETRAHEDRALIZE_ADAPTIVE && data->size_vertex_group[0] &&
      BKE_defgroup_name_index(&mesh->vertex_group_names, data->size_vertex_group) < 0)
  {
    BKE_modifier_set_error(ctx->object, md, "Size vertex group not found");
    return mesh;
  }
  Array<int> face_islands;
  int islands_num;
  bke::GeometrySet repair;
  Mesh *original = mesh;
  bool closed = is_tetrahedral_input(*mesh, face_islands, islands_num, mesh_issues(md));
  bool crossing = false;
  if (closed && data->method != MOD_TETRAHEDRALIZE_RADIAL) {
    bke::BVHTreeFromMesh tree = mesh->bvh_corner_tris();
    crossing = tree.tree && overlaps(tree, tree, mesh_issues(md));
  }
  if ((!closed || crossing) && data->use_repair && data->method != MOD_TETRAHEDRALIZE_RADIAL) {
    Mesh *fixed = remesh_surface(md, ctx, *mesh, {});
    if (!fixed) {
      return original;
    }
    repair.replace_mesh(fixed);
    mesh = fixed;
    closed = is_tetrahedral_input(*mesh, face_islands, islands_num, mesh_issues(md));
    bke::BVHTreeFromMesh tree = mesh->bvh_corner_tris();
    if (!closed || !tree.tree || overlaps(tree, tree, mesh_issues(md))) {
      BKE_modifier_set_error(ctx->object, md, "Could not repair the surface");
      return original;
    }
    BKE_modifier_set_warning(ctx->object, md, "Surface repair may have changed the shape");
  }
  else if (crossing && (!remesh || data->method == MOD_TETRAHEDRALIZE_EMBED)) {
    BKE_modifier_set_error(ctx->object, md, "Intersecting surface triangles. Try Repair Surface");
    return original;
  }
  if (data->method == MOD_TETRAHEDRALIZE_EMBED) {
    if (!closed || islands_num != 1) {
      BKE_modifier_set_error(ctx->object, md, "Embed requires one connected closed surface");
      return original;
    }
    const char *error = nullptr;
    Mesh *result = embed_mesh(
        *mesh, *ctx->object, data->target_size, data->use_voxel_cage, error, mesh_issues(md));
    if (!result) {
      BKE_modifier_set_error(ctx->object, md, "%s", error);
      return original;
    }
    if (!data->use_voxel_cage) {
      bool fallback = false;
      if (Mesh *fitted = fitted_volume(md, ctx, *mesh, *result, data->target_size, fallback)) {
        if (fallback) {
          /* A different cage triangulation can resolve conflicts with the adaptive lattice. */
          bool retry_fallback = false;
          Mesh *retry = fitted_volume(
              md, ctx, *mesh, *result, 0.85f * data->target_size, retry_fallback);
          if (retry && !retry_fallback) {
            BKE_id_free(nullptr, fitted);
            fitted = retry;
          }
          else {
            if (retry) {
              BKE_id_free(nullptr, retry);
            }
            BKE_modifier_set_warning(
                ctx->object, md, "Could not recover adaptive samples. Using uniform sizing");
          }
        }
        BKE_id_free(nullptr, result);
        result = fitted;
      }
      else {
        BKE_modifier_set_warning(ctx->object, md, "Could not fit a safe cage. Using voxel cage");
      }
    }
    if (ctx->flag & MOD_APPLY_TO_ORIGINAL) {
      tetrahedralize::add_shell_vertex_groups(*result, false);
    }
    return result;
  }
  if (!closed && !remesh) {
    BKE_modifier_set_error(ctx->object, md, input_error);
    return original;
  }
  const bool symmetric = data->symmetry_axes &
                         (MOD_TETRAHEDRALIZE_SYMMETRY_X | MOD_TETRAHEDRALIZE_SYMMETRY_Y |
                          MOD_TETRAHEDRALIZE_SYMMETRY_Z);
  bke::GeometrySet prepared;
  if (symmetric && !closed) {
    /* Close open inputs before cutting them along a symmetry plane. */
    Mesh *repaired = remesh_surface(md, ctx, *mesh, {});
    if (!repaired) {
      return original;
    }
    prepared.replace_mesh(repaired);
    if (!is_tetrahedral_input(*repaired, face_islands, islands_num, mesh_issues(md))) {
      BKE_modifier_set_error(ctx->object, md, input_error);
      return original;
    }
  }
  if ((symmetric || remesh) && (closed || prepared.has_mesh()) && islands_num > 1 &&
      data->method == MOD_TETRAHEDRALIZE_CONFORM)
  {
    /* Check for touching walls before remesh can fuse them, and wind cavity walls toward the
     * void before the symmetry cap connects them to the outside surface. */
    Vector<Vector<double3>> holes;
    Mesh *oriented = prepare_shells(md,
                                    ctx,
                                    prepared.has_mesh() ? *prepared.get_mesh() : *mesh,
                                    face_islands,
                                    islands_num,
                                    holes);
    if (!oriented) {
      return original;
    }
    prepared.replace_mesh(oriented);
  }
  const Mesh &surface = prepared.has_mesh() ? *prepared.get_mesh() : *mesh;
  Mesh *result = nullptr;
  if (symmetric) {
    result = symmetric_volume(md, ctx, *mesh, surface);
  }
  else if (remesh && !repair.has_mesh()) {
    if (Mesh *remeshed = remesh_surface(md, ctx, surface, {})) {
      result = tetrahedralize_surfaces(md, ctx, *remeshed);
      BKE_id_free(nullptr, remeshed);
    }
  }
  else {
    result = tetrahedralize_surfaces(md, ctx, *mesh);
  }
  if (result && (ctx->flag & MOD_APPLY_TO_ORIGINAL)) {
    tetrahedralize::add_shell_vertex_groups(*result, data->method == MOD_TETRAHEDRALIZE_CONFORM);
  }
  return result ? result : original;
}

static void measure_quality(const Mesh &mesh,
                            const Object &object,
                            const bool highlight,
                            MeshIssues &stats)
{
  const auto cells = tetrahedralize::read_cells(mesh);
  if (!cells || cells->is_empty()) {
    return;
  }
  stats = {};
  stats.cell_count = cells->size();
  const double3x3 linear(object.object_to_world());
  const Span<float3> positions = mesh.vert_positions();
  Vector<double> quality;
  quality.reserve(cells->size());
  double max_cosine = -1;
  for (const tetrahedralize::Cell &cell : *cells) {
    std::array<double3, 4> p, normals;
    for (int j = 0; j < 4; j++) {
      p[j] = linear * (double3(positions[cell[j]]) - double3(positions[cell[0]]));
    }
    const double q = tetrahedralize::mean_ratio(p);
    quality.append(q);
    if (q < 0.3) {
      stats.poor_count++;
      if (highlight && stats.poor_count <= 10000) {
        stats.add_cell(positions, cell);
      }
    }
    for (int j = 0; j < 4; j++) {
      const double3 a = p[(j + 1) % 4];
      double3 n = math::normalize(math::cross(p[(j + 2) % 4] - a, p[(j + 3) % 4] - a));
      normals[j] = math::dot(n, p[j] - a) > 0 ? -n : n;
      for (int k = 0; k < j; k++) {
        max_cosine = std::max(max_cosine, -math::dot(normals[j], normals[k]));
      }
    }
  }
  stats.min_dihedral = RAD2DEG(std::acos(std::clamp(max_cosine, -1.0, 1.0)));
  stats.min_quality = *std::min_element(quality.begin(), quality.end());
  double *middle = quality.begin() + quality.size() / 2;
  std::nth_element(quality.begin(), middle, quality.end());
  stats.median_quality = quality.size() % 2 ? *middle :
                                              (*middle + *std::max_element(quality.begin(), middle)) / 2;
}

static void statistics_panel_draw(const bContext *C, Panel *panel)
{
  PointerRNA ob_ptr;
  PointerRNA *ptr = modifier_panel_get_property_pointers(panel, &ob_ptr);
  auto *data = static_cast<TetrahedralizeModifierData *>(ptr->data);
  ModifierData *eval = BKE_modifier_get_evaluated(
      CTX_data_depsgraph_pointer(C), static_cast<Object *>(ob_ptr.data), &data->modifier);
  const MeshIssues *stats = eval ? mesh_issues(eval) : nullptr;
  ui::Layout &layout = *panel->layout;
  if (!stats || !stats->cell_count) {
    layout.label(RPT_("No evaluated cells"), ICON_NONE);
    return;
  }
  layout.label(fmt::format(fmt::runtime(RPT_("Tetrahedra: {}")), stats->cell_count), ICON_NONE);
  layout.label(fmt::format(fmt::runtime(RPT_("Minimum quality: {:.3f}")), stats->min_quality), ICON_NONE);
  layout.label(fmt::format(fmt::runtime(RPT_("Median quality: {:.3f}")), stats->median_quality), ICON_NONE);
  layout.label(fmt::format(fmt::runtime(RPT_("Minimum dihedral: {:.2f}°")), stats->min_dihedral), ICON_NONE);
  layout.label(fmt::format(fmt::runtime(RPT_("Quality below 0.30: {}")), stats->poor_count), ICON_NONE);
  layout.prop(ptr, "show_poor_cells", UI_ITEM_NONE, std::nullopt, ICON_NONE);
  if (stats->poor_count > 10000 && data->show_poor_cells) {
    layout.label(RPT_("Showing the first 10,000 poor cells"), ICON_INFO);
  }
}

static Mesh *modify_mesh(ModifierData *md, const ModifierEvalContext *ctx, Mesh *mesh)
{
  const auto *data = reinterpret_cast<const TetrahedralizeModifierData *>(md);
  if (ctx->flag & MOD_APPLY_ORCO) {
    /* A second evaluation on original texture coordinates can follow the visible mesh.
     * Its vertices are in a different space. Keep the primary markers on success. */
    MeshIssues *previous = mesh_issues(md);
    const std::string primary_error = previous && md->error ? md->error : "";
    md->runtime = nullptr;
    Mesh *result = evaluate_mesh(md, ctx, mesh);
    md->runtime = previous;
    if (result == mesh && previous && md->error && primary_error != md->error) {
      *previous = {};
    }
    return result;
  }
  free_data(md);
  if ((data->flag & MOD_TETRAHEDRALIZE_SHOW_ISSUES) && !(ctx->flag & MOD_APPLY_RENDER)) {
    md->runtime = MEM_new<MeshIssues>(__func__);
  }
  Mesh *result = evaluate_mesh(md, ctx, mesh);
  if (result != mesh && !(ctx->flag & MOD_APPLY_RENDER)) {
    if (!md->runtime) {
      md->runtime = MEM_new<MeshIssues>(__func__);
    }
    measure_quality(*result, *ctx->object, data->show_poor_cells, *mesh_issues(md));
  }
  return result;
}

static void panel_draw(const bContext *C, Panel *panel)
{
  PointerRNA ob_ptr;
  PointerRNA *ptr = modifier_panel_get_property_pointers(panel, &ob_ptr);
  panel->layout->use_property_split_set(true);
  panel->layout->prop(ptr, "method", UI_ITEM_NONE, std::nullopt, ICON_NONE);
  panel->layout->prop(ptr, "target_size", UI_ITEM_NONE, std::nullopt, ICON_NONE);
  auto *data = static_cast<TetrahedralizeModifierData *>(ptr->data);
  auto property = [&](const char *name) {
    panel->layout->prop(ptr, name, UI_ITEM_NONE, std::nullopt, ICON_NONE);
  };
  if (data->method == MOD_TETRAHEDRALIZE_EMBED) {
    property("use_voxel_cage");
    if (!data->use_voxel_cage) {
      property("cage_padding");
      property("fitting_iterations");
    }
  }
  if (data->method == MOD_TETRAHEDRALIZE_CONFORM ||
      (data->method == MOD_TETRAHEDRALIZE_EMBED && !data->use_voxel_cage))
  {
    property("sizing");
    if (data->sizing == MOD_TETRAHEDRALIZE_ADAPTIVE) {
      property("min_tet_size");
      property("adaptivity");
      property("growth_rate");
      panel->layout->prop_search(
          ptr, "size_vertex_group", &ob_ptr, "vertex_groups", std::nullopt, ICON_NONE);
    }
    property("use_high_quality");
    if (data->use_high_quality) {
      property("quality_iterations");
    }
  }
  if (data->method != MOD_TETRAHEDRALIZE_RADIAL) {
    property("use_repair");
  }
  if (data->method == MOD_TETRAHEDRALIZE_CONFORM) {
    panel->layout->prop(ptr, "allow_surface_modifications", UI_ITEM_NONE, std::nullopt, ICON_NONE);
  }
  auto draw_issues = [&]() {
    panel->layout->prop(ptr, "show_mesh_issues", UI_ITEM_NONE, std::nullopt, ICON_NONE);
    modifier_error_message_draw(*panel->layout, ptr);
    if (data->modifier.error && (data->flag & MOD_TETRAHEDRALIZE_SHOW_ISSUES)) {
      ModifierData *eval = BKE_modifier_get_evaluated(
          CTX_data_depsgraph_pointer(C), static_cast<Object *>(ob_ptr.data), &data->modifier);
      const MeshIssues *issues = eval ? mesh_issues(eval) : nullptr;
      if (issues && issues->points.is_empty() && issues->lines.is_empty()) {
        panel->layout->label(RPT_("No mesh location available for this message"), ICON_INFO);
      }
    }
  };
  if (data->method == MOD_TETRAHEDRALIZE_EMBED) {
    draw_issues();
    return;
  }
  if (data->method == MOD_TETRAHEDRALIZE_RADIAL && data->target_size == 0.0f) {
    panel->layout->label(RPT_("Using saved subdivision level"), ICON_INFO);
  }
  panel->layout->prop(ptr, "use_remesh", UI_ITEM_NONE, std::nullopt, ICON_NONE);
  ui::Layout &remesh = panel->layout->column(false);
  remesh.active_set(data->flag & MOD_TETRAHEDRALIZE_REMESH);
  remesh.prop(ptr, "min_size", UI_ITEM_NONE, std::nullopt, ICON_NONE);
  if (data->method == MOD_TETRAHEDRALIZE_CONFORM && (data->flag & MOD_TETRAHEDRALIZE_REMESH)) {
    property("feature_angle");
    property("preserve_features");
  }
  const ui::eUI_Item_Flag toggles = ui::ITEM_R_TOGGLE | ui::ITEM_R_FORCE_BLANK_DECORATE;
  PropertyRNA *symmetry = RNA_struct_find_property(ptr, "use_symmetry_axis");
  ui::Layout *row = &panel->layout->row(true, IFACE_("Symmetry"));
  row->prop(ptr, symmetry, 0, 0, toggles, IFACE_("X"), ICON_NONE);
  row->prop(ptr, symmetry, 1, 0, toggles, IFACE_("Y"), ICON_NONE);
  row->prop(ptr, symmetry, 2, 0, toggles, IFACE_("Z"), ICON_NONE);
  draw_issues();
}

static void init_data(ModifierData *md)
{
  auto *data = reinterpret_cast<TetrahedralizeModifierData *>(md);
  INIT_DEFAULT_STRUCT_AFTER(data, modifier);
}

static void required_data_mask(ModifierData * /*md*/, CustomData_MeshMasks *mask)
{
  mask->vmask |= CD_MASK_MDEFORMVERT;
}

static void update_depsgraph(ModifierData * /*md*/, const ModifierUpdateDepsgraphContext *ctx)
{
  DEG_add_depends_on_transform_relation(ctx->node, "Tetrahedralize Target Size");
}

static void panel_register(ARegionType *region_type)
{
  PanelType *main = modifier_panel_register(region_type, eModifierType_Tetrahedralize, panel_draw);
  modifier_subpanel_register(
      region_type, "statistics", "Mesh Statistics", nullptr, statistics_panel_draw, main);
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
    /*required_data_mask*/ required_data_mask,
    /*free_data*/ free_data,
    /*is_disabled*/ nullptr,
    /*update_depsgraph*/ update_depsgraph,
    /*depends_on_time*/ nullptr,
    /*depends_on_normals*/ nullptr,
    /*foreach_ID_link*/ nullptr,
    /*foreach_tex_link*/ nullptr,
    /*free_runtime_data*/ free_runtime_data,
    /*panel_register*/ panel_register,
    /*blend_write*/ nullptr,
    /*blend_read*/ nullptr,
    /*foreach_cache*/ nullptr,
    /*foreach_working_space_color*/ nullptr,
};

}  // namespace blender
