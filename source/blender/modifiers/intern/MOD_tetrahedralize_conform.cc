/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <mutex>
#include <numbers>
#include <queue>

#include "BLI_array.hh"
#include "BLI_index_mask.hh"
#include "BLI_map.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_geom_c.hh"
#include "BLI_math_vector.hh"
#include "BLI_ordered_edge.hh"
#include "BLI_rand.hh"
#include "BLI_set.hh"
#include "BLI_vector_set.hh"

#include "BKE_attribute.hh"
#include "BKE_deform.hh"
#include "DNA_modifier_types.h"
#include "BKE_bvhutils.hh"
#include "BKE_mesh.h"
#include "BKE_mesh.hh"
#include "BKE_mesh_sample.hh"
#include "BKE_object.hh"
#include "DNA_object_types.h"
#include "MOD_tetrahedralize.hh"

#define TETLIBRARY
#include <tetgen.h>

namespace blender::tetrahedralize {

/* TetGen's exact predicate initialization writes process-global filter constants. */
static std::mutex mesher_mutex;
static constexpr char constraint_failure[] =
    "Could not recover the surface constraints. Check for intersecting or degenerate faces";
static constexpr char fixed_boundary_failure[] =
    "Could not fill the fixed boundary. Remesh or enable Allow Surface Modifications";
static constexpr char sliver_failure[] =
    "Could not remove nearly flat tetrahedra while preserving the surface. "
    "Check for very thin features or remesh the surface";

/* Minimum altitude / longest edge, measured after rounding to mesh coordinates. */
static constexpr double min_relative_height = 1e-4;

static void set_facets(tetgenio &input, const Span<int3> triangles, const Span<int> markers)
{
  input.numberoffacets = int(triangles.size());
  input.facetlist = new tetgenio::facet[triangles.size()]{};
  input.facetmarkerlist = new int[triangles.size()];
  for (const int i : triangles.index_range()) {
    tetgenio::facet &facet = input.facetlist[i];
    facet.polygonlist = new tetgenio::polygon[1]{};
    facet.numberofpolygons = 1;
    facet.polygonlist[0].vertexlist = new int[3]{triangles[i].x, triangles[i].y, triangles[i].z};
    facet.polygonlist[0].numberofvertices = 3;
    input.facetmarkerlist[i] = markers.is_empty() ? i + 1 : markers[i];
  }
}

static const char *generate(tetgenio &input,
                            tetgenio &output,
                            const double max_volume,
                            const bool fixed_surface,
                            MeshIssues *issues,
                            const double3x3 &inverse,
                            const double3 &origin,
                            const double point_scale)
{
  const auto local_position = [&](const double *point) {
    return float3(inverse * (point_scale * double3(point)) + origin);
  };
  tetgenbehavior options;
  options.plc = 1;
  options.cdt = !fixed_surface;
  options.nobisect = fixed_surface ? 1 : 0;
  options.quality = max_volume > 0.0;
  options.fixedvolume = max_volume > 0.0;
  options.maxvolume = max_volume;
  options.maxvolume_length = std::cbrt(max_volume) / 3.0;
  options.nomergefacet = 1;
  options.nomergevertex = 1;
  options.nojettison = 1;
  options.neighout = 2;
  options.zeroindex = 1;
  options.quiet = 1;
  options.smooth_maxiter = 0;
  options.opt_scheme = 0;
  options.opt_iterations = 0;
  options.opt_max_flip_level = 0;
  options.steinerleft = max_cells;
  try {
    ::tetrahedralize(&options, &input, &output);
  }
  catch (int code) {
    return code == 1 ? "Insufficient memory for constrained Delaunay meshing" : constraint_failure;
  }
  if (output.numberoftetrahedra <= 0 || output.numberofcorners != 4 || !output.tetrahedronlist ||
      !output.neighborlist || !output.trifacemarkerlist || output.numberoftrifaces <= 0 ||
      !output.pointlist || !output.trifacelist)
  {
    return "Constrained Delaunay meshing returned an incomplete volume";
  }
  if (output.numberoftetrahedra > max_cells) {
    return "More than one million tetrahedra requested. Increase Target Size or simplify the mesh";
  }
  if (fixed_surface && output.numberoftrifaces != input.numberoffacets) {
    return fixed_boundary_failure;
  }
  if (!output.face2tetlist ||
      std::count(output.neighborlist, output.neighborlist + 4 * output.numberoftetrahedra, -1) !=
          output.numberoftrifaces)
  {
    return "The recovered facets do not cover the full tetrahedral boundary";
  }
  for (int i = 0; i < output.numberoftrifaces; i++) {
    if ((output.face2tetlist[2 * i] == -1) == (output.face2tetlist[2 * i + 1] == -1)) {
      if (issues) {
        const int *verts = output.trifacelist + 3 * i;
        for (const int j : IndexRange(3)) {
          issues->lines.append({local_position(output.pointlist + 3 * verts[j]),
                                local_position(output.pointlist + 3 * verts[(j + 1) % 3])});
        }
      }
      return "A constrained facet does not bound the inside of the solid";
    }
  }
  if (output.numberofpoints < input.numberofpoints ||
      !std::equal(input.pointlist, input.pointlist + 3 * input.numberofpoints, output.pointlist))
  {
    if (issues) {
      for (const int i : IndexRange(input.numberofpoints)) {
        const double *point = input.pointlist + 3 * i;
        if (i >= output.numberofpoints || !std::equal(point, point + 3, output.pointlist + 3 * i)) {
          issues->points.append(local_position(point));
        }
      }
    }
    return "Delaunay meshing changed a constrained input vertex";
  }
  return nullptr;
}

/* TetGen preserves the input order, including optional recovery samples that coincide or
 * end up outside the domain. Keep only vertices belonging to the volume, while preserving
 * the original surface vertex IDs and every marked boundary triangle. */
static const char *compact_points(tetgenio &out,
                                  Array<float3> &local,
                                  const int surface_verts,
                                  MeshIssues *issues)
{
  MutableSpan<int> cells(out.tetrahedronlist, 4 * out.numberoftetrahedra);
  MutableSpan<int> faces(out.trifacelist, 3 * out.numberoftrifaces);
  Array<bool> used(out.numberofpoints, false);
  for (const int index : cells) {
    used[index] = true;
  }
  if (!used.as_span().contains(false)) {
    return nullptr;
  }
  if (used.as_span().take_front(surface_verts).contains(false)) {
    if (issues) {
      for (const int vert : IndexRange(surface_verts)) {
        if (!used[vert]) {
          issues->points.append(local[vert]);
        }
      }
    }
    return "Could not recover a constrained surface vertex";
  }
  for (const int vert : faces) {
    if (!used[vert]) {
      if (issues) {
        issues->points.append(local[vert]);
      }
      return "A constrained boundary vertex lies outside the recovered volume";
    }
  }
  Array<int> remap(out.numberofpoints, -1);
  int count = 0;
  for (const int i : local.index_range()) {
    if (used[i]) {
      remap[i] = count;
      if (i != count) {
        local[count] = local[i];
        std::copy_n(out.pointlist + 3 * i, 3, out.pointlist + 3 * count);
      }
      count++;
    }
  }
  for (int &index : faces) {
    index = remap[index];
  }
  for (int &index : cells) {
    index = remap[index];
  }
  local = Array<float3>(local.as_span().take_front(count));
  out.numberofpoints = count;
  return nullptr;
}

static bool find_sliver_neighbor(const Span<double3> points,
                                 const Span<int> cell,
                                 const Span<int> neighbors,
                                 const double six_volume,
                                 int &r_neighbor)
{
  double longest_sq = 0.0;
  for (int j = 1; j < 4; j++) {
    for (int k = 0; k < j; k++) {
      longest_sq = std::max(longest_sq, math::distance_squared(points[cell[j]], points[cell[k]]));
    }
  }
  /* Twice any face area is at most longest_sq. Most cells pass this cheap bound. */
  if (six_volume > min_relative_height * longest_sq * std::sqrt(longest_sq)) {
    return false;
  }
  double largest_area_sq = 0.0, largest_shared_sq = 0.0;
  r_neighbor = -1;
  for (int j = 0; j < 4; j++) {
    const double3 &v = points[cell[(j + 1) % 4]];
    const double area_sq = math::length_squared(
        math::cross(points[cell[(j + 2) % 4]] - v, points[cell[(j + 3) % 4]] - v));
    largest_area_sq = std::max(largest_area_sq, area_sq);
    if (neighbors[j] >= 0 && area_sq > largest_shared_sq) {
      largest_shared_sq = area_sq;
      r_neighbor = neighbors[j];
    }
  }
  return six_volume <= min_relative_height * std::sqrt(longest_sq * largest_area_sq);
}

/* An interior point to insert for the next rebuild, and the cell it is meant to split. */
struct RecoverySample {
  int cell;
  int sliver;
  float3 position;
};

/* Gather the tetrahedra incident to one vertex of the sliver. Try coning their boundary
 * triangles to a different boundary vertex. Strict visibility from the apex partitions the
 * same cavity without crossings. Only try small stars, to bound the candidate search. */
static bool reconnect_vertex_star(const tetgenio &out,
                                  const MutableSpan<double3> points,
                                  const int sliver,
                                  const int pivot,
                                  MutableSpan<bool> replaced,
                                  Vector<Cell> &replacements)
{
  VectorSet<int> star;
  star.add(sliver);
  Vector<Cell> boundary; /* Three face vertices and the original opposite vertex. */
  VectorSet<int> vertices;
  for (int i = 0; i < star.size(); i++) {
    const int id = star[i];
    if (replaced[id] || star.size() > 64) {
      return false;
    }
    const int *cell = out.tetrahedronlist + 4 * id;
    for (int k = 0; k < 4; k++) {
      const int neighbor = out.neighborlist[4 * id + k];
      if (cell[k] != pivot && neighbor >= 0) {
        star.add(neighbor);
        continue;
      }
      Cell face = {cell[(k + 1) % 4], cell[(k + 2) % 4], cell[(k + 3) % 4], cell[k]};
      boundary.append(face);
      for (const int j : IndexRange(3)) {
        vertices.add(face[j]);
      }
    }
  }
  /* Preserve every input vertex, including interior seeds. An interior pivot would vanish. */
  if (!vertices.contains(pivot)) {
    return false;
  }
  Vector<Cell> fill;
  for (const int apex : vertices) {
    if (apex == pivot) {
      continue;
    }
    fill.clear();
    bool visible = true;
    for (const Cell &face : boundary) {
      if (ELEM(apex, face[0], face[1], face[2])) {
        continue;
      }
      double *a = points[face[0]], *b = points[face[1]], *c = points[face[2]];
      const double side = orient3d(a, b, c, points[apex]);
      const double inside = orient3d(a, b, c, points[face[3]]);
      const Cell cell = {face[0], face[1], face[2], apex};
      int unused;
      if (side == 0.0 || (side > 0) != (inside > 0) ||
          find_sliver_neighbor(
              points, cell, std::array<int, 4>{-1, -1, -1, -1}, std::abs(side), unused))
      {
        visible = false;
        break;
      }
      fill.append(cell);
    }
    if (visible && !fill.is_empty() && fill.size() <= star.size()) {
      for (const int id : star) {
        replaced[id] = true;
      }
      replacements.extend(fill);
      return true;
    }
  }
  return false;
}

/* Commit only a complete repair. Otherwise recovery still has the original cells and
 * neighbor indices for sample insertion. The successful result only needs volume cells
 * and the unchanged exterior facets from this point on. */
static bool reconnect_slivers(tetgenio &out,
                              MutableSpan<double3> points,
                              Span<RecoverySample> samples)
{
  Array<bool> replaced(out.numberoftetrahedra, false);
  Vector<Cell> replacements;
  for (const RecoverySample &sample : samples) {
    if (replaced[sample.sliver]) {
      continue;
    }
    for (const int pivot : Span<int>(out.tetrahedronlist + 4 * sample.sliver, 4)) {
      if (reconnect_vertex_star(out, points, sample.sliver, pivot, replaced, replacements)) {
        break;
      }
    }
    if (!replaced[sample.sliver]) {
      return false;
    }
  }
  int count = 0;
  for (const int i : replaced.index_range()) {
    if (!replaced[i]) {
      if (count != i) {
        std::copy_n(out.tetrahedronlist + 4 * i, 4, out.tetrahedronlist + 4 * count);
      }
      count++;
    }
  }
  for (const Cell &cell : replacements) {
    std::copy_n(cell.begin(), 4, out.tetrahedronlist + 4 * count++);
  }
  out.numberoftetrahedra = count;
  return true;
}

/* Certify the local empty-sphere condition across every unconstrained interior face, on
 * the coordinates that Blender will actually store, measured in the world-space metric.
 * A zero result is a legal cospherical tie. Exact predicates distinguish it from a violation. */
static const char *find_cells_to_recover(const tetgenio &out,
                                         MutableSpan<double3> points,
                                         const Span<float3> local,
                                         const double max_volume,
                                         const bool fixed_surface,
                                         Vector<int> &bad_cells,
                                         Vector<RecoverySample> &sliver_samples,
                                         MeshIssues *issues)
{
  /* The stored world coordinates and TetGen's construction coordinates can use different
   * scales. Use adaptive predicates here without TetGen's construction-space filter bound. */
  exactinit(0, 0, 1, 0.0, 0.0, 0.0);
  const Span<int> indices(out.tetrahedronlist, 4 * out.numberoftetrahedra);
  for (const int i : IndexRange(out.numberoftetrahedra)) {
    const Span<int> cell = indices.slice(4 * i, 4);
    double *a = points[cell[0]], *b = points[cell[1]], *c = points[cell[2]], *d = points[cell[3]];
    const double orientation = orient3d(a, b, c, d);
    const double3 origin(local[cell[0]]);
    const double local_det = math::dot(
        double3(local[cell[1]]) - origin,
        math::cross(double3(local[cell[2]]) - origin, double3(local[cell[3]]) - origin));
    const double original = orient3d(out.pointlist + 3 * cell[0],
                                     out.pointlist + 3 * cell[1],
                                     out.pointlist + 3 * cell[2],
                                     out.pointlist + 3 * cell[3]);
    if (local_det == 0.0 || !std::isfinite(orientation) || orientation == 0.0 ||
        (orientation > 0.0) != (original > 0.0))
    {
      bad_cells.append(i);
      continue;
    }
    const double3 p = points[cell[0]];
    const double six_volume = std::abs(
        math::dot(points[cell[1]] - p, math::cross(points[cell[2]] - p, points[cell[3]] - p)));
    int neighbor;
    if (find_sliver_neighbor(
            points, cell, Span<int>(out.neighborlist + 4 * i, 4), six_volume, neighbor))
    {
      if (neighbor < 0) {
        /* All four faces are constrained. There is no neighboring volume to retriangulate. */
        if (issues) {
          issues->add_cell(local, cell);
        }
        return sliver_failure;
      }
      /* A sample inside the sliver would produce even thinner cells. Insert just across
       * its broadest shared face, inside the adjacent cell. */
      double3 sample(0.0);
      for (const int vert : indices.slice(4 * neighbor, 4)) {
        sample += double3(local[vert]) * (cell.contains(vert) ? 2.0 : 1.0);
      }
      sliver_samples.append({neighbor, i, float3(sample / 7.0)});
      continue;
    }
    if (!fixed_surface && max_volume > 0.0 && six_volume > 6.0 * max_volume * (1.0 + 1e-5)) {
      bad_cells.append(i);
      continue;
    }
    /* With immutable facets, boundary recovery may require non-Delaunay cells. */
    if (fixed_surface) {
      continue;
    }
    for (const int neighbor : Span<int>(out.neighborlist + 4 * i, 4)) {
      if (neighbor <= i) {
        continue;
      }
      const Span<int> adjacent = indices.slice(4 * neighbor, 4);
      const auto opposite = std::find_if(
          adjacent.begin(), adjacent.end(), [&](int vertex) { return !cell.contains(vertex); });
      if (opposite == adjacent.end()) {
        bad_cells.append(i);
        break;
      }
      const double side = insphere(a, b, c, d, points[*opposite]);
      if (!std::isfinite(side) || (side != 0.0 && (side > 0.0) == (orientation > 0.0))) {
        bad_cells.append(i);
        break;
      }
    }
  }
  return nullptr;
}

static void copy_surface_attributes(const Mesh &src,
                                    const Span<int> source_faces,
                                    const Span<int> source_edges,
                                    Mesh &dst)
{
  namespace sample = bke::mesh_surface_sample;
  using bke::AttrDomain;
  const Span<int3> triangles = src.corner_tris();
  const Span<int> vertices = dst.corner_verts();
  Array<int> corner_faces(dst.corners_num), point_faces(dst.verts_num, -1);
  Array<float3> corner_weights(dst.corners_num), point_weights(dst.verts_num);
  for (const int face : source_faces.index_range()) {
    const int source = source_faces[face];
    for (const int corner : dst.faces()[face]) {
      const int vert = vertices[corner];
      const float3 weights = sample::compute_bary_coord_in_triangle(
          src.vert_positions(), src.corner_verts(), triangles[source], dst.vert_positions()[vert]);
      corner_faces[corner] = point_faces[vert] = source;
      corner_weights[corner] = point_weights[vert] = weights;
    }
  }
  IndexMaskMemory memory;
  const IndexMask boundary = IndexMask::from_predicate(
      point_faces.index_range(), memory, [&](int i) { return point_faces[i] >= 0; });
  const IndexMask split_edges = IndexMask::from_predicate(
      source_edges.index_range(), memory, [&](int i) { return source_edges[i] >= 0; });
  auto attrs = dst.attributes_for_write();
  src.attributes().foreach_attribute([&](const bke::AttributeIter &attribute) {
    if (ELEM(attribute.name, "position", ".edge_verts", ".corner_vert", ".corner_edge")) {
      return;
    }
    const auto attr = attribute.get();
    auto writer = attrs.lookup_or_add_for_write_span(
        attribute.name, attribute.domain, attribute.data_type);
    if (!attr || !writer) {
      return;
    }
    switch (attribute.domain) {
      case AttrDomain::Point:
        sample::sample_point_attribute(src.corner_verts(),
                                       triangles,
                                       point_faces,
                                       point_weights,
                                       *attr,
                                       boundary,
                                       writer.span);
        break;
      case AttrDomain::Corner:
        sample::sample_corner_attribute(triangles,
                                        corner_faces,
                                        corner_weights,
                                        *attr,
                                        IndexMask(dst.corners_num),
                                        writer.span);
        break;
      case AttrDomain::Face:
        sample::sample_face_attribute(
            src.corner_tri_faces(), source_faces, *attr, IndexMask(dst.faces_num), writer.span);
        break;
      case AttrDomain::Edge:
        split_edges.foreach_index(
            [&](int i) { attr.varray.get(source_edges[i], writer.span[i]); });
        break;
      default:
        break;
    }
    writer.finish();
  });
}

static Mesh *build_mesh(const Mesh &src,
                        const tetgenio &out,
                        const Span<float3> positions,
                        const char *&error,
                        MeshIssues *issues)
{
  VectorSet<OrderedEdge> edges;
  Array<Cell> cells(out.numberoftetrahedra);
  for (const int i : cells.index_range()) {
    Cell &cell = cells[i];
    std::copy_n(out.tetrahedronlist + i * 4, 4, cell.begin());
    const double3 p(positions[cell[0]]);
    const double det = math::dot(
        double3(positions[cell[1]]) - p,
        math::cross(double3(positions[cell[2]]) - p, double3(positions[cell[3]]) - p));
    if (!std::isfinite(det) || det == 0.0) {
      if (issues) {
        issues->add_cell(positions, cell);
      }
      error = "A Delaunay cell collapsed in mesh coordinates";
      return nullptr;
    }
    if (det < 0.0) {
      std::swap(cell[0], cell[1]);
    }
    for (int j = 1; j < 4; j++) {
      for (int k = 0; k < j; k++) {
        edges.add(OrderedEdge(cell[j], cell[k]));
      }
    }
  }
  if (edges.size() < cells.size()) {
    error = "Invalid tetrahedral cell connectivity";
    return nullptr;
  }

  const Span<int3> src_tris = src.corner_tris();
  const Span<int> src_verts = src.corner_verts();
  const Span<float3> src_pos = src.vert_positions();
  Array<double> covered(src_tris.size(), 0.0);
  Array<int3> faces(out.numberoftrifaces);
  Array<int> source_faces(faces.size());
  Array<int> source_edges(edges.size(), -1);
  for (const int i : faces.index_range()) {
    const int source = out.trifacemarkerlist[i] - 1;
    if (!src_tris.index_range().contains(source)) {
      if (issues) {
        issues->add_face(positions, Span<int>(out.trifacelist + 3 * i, 3));
      }
      error = "Delaunay output contains an unconstrained boundary face";
      return nullptr;
    }
    source_faces[i] = source;
    const int3 src_tri = src_tris[source];
    const double3 a(src_pos[src_verts[src_tri.x]]);
    const double3 u = double3(src_pos[src_verts[src_tri.y]]) - a;
    const double3 v = double3(src_pos[src_verts[src_tri.z]]) - a;
    const double3 normal = math::cross(u, v);
    const double nn = math::length_squared(normal);
    int3 &tri = faces[i];
    std::copy_n(out.trifacelist + 3 * i, 3, &tri.x);
    const double3 p(positions[tri[0]]);
    const double3 n = math::cross(double3(positions[tri[1]]) - p, double3(positions[tri[2]]) - p);
    const double fraction = math::dot(n, normal) / nn;
    if (fraction < 0.0) {
      std::swap(tri[1], tri[2]);
    }
    const double3 grad_y = math::cross(v, normal) / nn;
    const double3 grad_z = math::cross(normal, u) / nn;
    const double3 grad_x = -grad_y - grad_z;
    double3 bary[3];
    for (int k = 0; k < 3; k++) {
      const double3 delta = double3(positions[tri[k]]) - a;
      const double y = math::dot(math::cross(delta, v), normal) / nn;
      const double z = math::dot(math::cross(u, delta), normal) / nn;
      bary[k] = double3(1.0 - y - z, y, z);
      /* TetGen constructs boundary samples in double. A single rounding to Blender's float
       * coordinates can put an edge sample outside a skinny facet's barycentric tolerance.
       * Propagate that coordinate error through the actual
       * barycentric gradients. The input vertices themselves were kept exactly. */
      const double3 roundoff = tri[k] < src.verts_num ?
                                   double3(0.0) :
                                   math::abs(double3(positions[tri[k]])) * double(FLT_EPSILON);
      const double3 bary_error(math::dot(math::abs(grad_x), roundoff),
                               math::dot(math::abs(grad_y), roundoff),
                               math::dot(math::abs(grad_z), roundoff));
      if (math::reduce_min(bary[k] + bary_error) < -1e-5 ||
          std::abs(math::dot(delta, normal)) >
              math::dot(math::abs(normal), roundoff) +
                  1e-5 * std::sqrt(nn) * std::max(math::length(u), math::length(v)))
      {
        if (issues) {
          issues->add_face(positions, Span<int>(&tri.x, 3));
        }
        error = "A boundary triangle could not be represented on its input facet";
        return nullptr;
      }
      /* Represent an edge sample on that edge for the coverage and attribute checks. Use
       * these coordinates only for the certificate, keeping the certified volume untouched. */
      for (int axis = 0; axis < 3; axis++) {
        if (std::abs(bary[k][axis]) <= bary_error[axis]) {
          bary[k][axis] = 0.0;
        }
      }
      const double sum = math::reduce_add(bary[k]);
      if (!(sum > 0.0)) {
        if (issues) {
          issues->add_face(positions, Span<int>(&tri.x, 3));
        }
        error = "A boundary triangle is too thin to resolve at Blender coordinate precision";
        return nullptr;
      }
      bary[k] /= sum;
    }
    covered[source] += std::abs((bary[1].y - bary[0].y) * (bary[2].z - bary[0].z) -
                                (bary[1].z - bary[0].z) * (bary[2].y - bary[0].y));
    for (int k = 0; k < 3; k++) {
      const int next = (k + 1) % 3;
      const int edge = edges.index_of_try(OrderedEdge(tri[k], tri[next]));
      if (edge < 0) {
        if (issues) {
          issues->add_face(positions, Span<int>(&tri.x, 3));
        }
        error = "Delaunay boundary is disconnected from the volume";
        return nullptr;
      }
      for (int l = 0; l < 3; l++) {
        if (std::abs(bary[k][l]) < 1e-7 && std::abs(bary[next][l]) < 1e-7) {
          source_edges[edge] = src.corner_edges()[src_tri[(l + 1) % 3]];
        }
      }
    }
  }
  bool missing_facets = false;
  for (const int i : covered.index_range()) {
    if (!(std::abs(covered[i] - 1.0) < 1e-5)) {
      if (issues) {
        const int3 tri = src_tris[i];
        const std::array<int, 3> verts = {src_verts[tri.x], src_verts[tri.y], src_verts[tri.z]};
        issues->add_face(src_pos, verts);
      }
      missing_facets = true;
      if (!issues) {
        break;
      }
    }
  }

  if (missing_facets) {
    error = "Could not recover all surface facets";
    return nullptr;
  }

  Mesh *mesh = BKE_mesh_new_nomain(positions.size(), edges.size(), faces.size(), faces.size() * 3);
  BKE_mesh_copy_parameters_for_eval(mesh, &src);
  mesh->vert_positions_for_write().copy_from(positions);
  MutableSpan<int2> mesh_edges = mesh->edges_for_write();
  for (const int i : edges.index_range()) {
    mesh_edges[i] = int2(edges[i].v_low, edges[i].v_high);
  }
  MutableSpan<int> offsets = mesh->face_offsets_for_write();
  MutableSpan<int> corners = mesh->corner_verts_for_write(),
                   corner_edges = mesh->corner_edges_for_write();
  for (const int i : faces.index_range()) {
    offsets[i] = 3 * i;
    const int3 tri = faces[i];
    for (int k = 0; k < 3; k++) {
      corners[3 * i + k] = tri[k];
      corner_edges[3 * i + k] = edges.index_of(OrderedEdge(tri[k], tri[(k + 1) % 3]));
    }
  }
  offsets.last() = mesh->corners_num;
  copy_surface_attributes(src, source_faces, source_edges, *mesh);
  write_cells(*mesh, cells);
  mesh->tag_topology_changed();
  return mesh;
}

/* A strictly visible boundary can be filled directly when TetGen cannot recover its
 * diagonals. Homothetic interior shells partition the star into triangular prisms.
 * Sorting by original vertex ID makes adjacent prisms agree on every diagonal. */
static Mesh *fill_star(const Mesh &surface,
                       const Span<int3> facets,
                       const double3x3 &linear,
                       const double target,
                       const char *&error,
                       MeshIssues *issues)
{
  const Span<float3> original = surface.vert_positions();
  double3 center(0);
  for (const float3 &point : original) {
    center += double3(point);
  }
  center = double3(float3(center / double(original.size())));
  double radius = 0, longest_edge = 0, solid_angle = 0;
  for (const int3 tri : facets) {
    const double3 a = double3(original[tri.x]) - center;
    const double3 b = double3(original[tri.y]) - center;
    const double3 c = double3(original[tri.z]) - center;
    if (!(math::dot(a, math::cross(b - a, c - a)) > 0)) {
      return nullptr;
    }
    const double3 u = math::normalize(a), v = math::normalize(b), w = math::normalize(c);
    solid_angle += 2.0 * std::atan2(math::dot(u, math::cross(v, w)),
                                    1.0 + math::dot(u, v) + math::dot(v, w) + math::dot(w, u));
    radius = std::max(
        {radius, math::length(linear * a), math::length(linear * b), math::length(linear * c)});
    longest_edge = std::max({longest_edge,
                             math::length(linear * (b - a)),
                             math::length(linear * (c - b)),
                             math::length(linear * (a - c))});
  }
  /* Positive radial projections must cover the sphere exactly once. */
  if (std::abs(solid_angle - 4.0 * std::numbers::pi) > 1e-6) {
    return nullptr;
  }
  /* From here on, the fallback supplies its own result or error. */
  if (issues) {
    *issues = {};
  }
  Vector<double> scales = {1.0};
  while (target > 0 && radius * scales.last() > 1.5 * target) {
    const double spacing = std::max(target, 0.5 * longest_edge * scales.last());
    const double next = scales.last() - spacing / radius;
    if (next <= 0.5 * target / radius) {
      break;
    }
    scales.append(next);
    if ((3 * scales.size() - 2) * facets.size() > max_cells) {
      error = "Too many tetrahedra for the fixed surface. Increase Target Size";
      return nullptr;
    }
  }
  const int64_t count = (3 * scales.size() - 2) * facets.size();
  if (count > max_cells) {
    error = "Too many fixed boundary triangles. Simplify the surface";
    return nullptr;
  }
  Array<float3> positions(scales.size() * original.size() + 1);
  positions.as_mutable_span().take_front(original.size()).copy_from(original);
  for (int layer = 1; layer < scales.size(); layer++) {
    for (const int i : original.index_range()) {
      positions[layer * original.size() + i] = float3(
          center + scales[layer] * (double3(original[i]) - center));
    }
  }
  positions.last() = float3(center);
  Array<double3> world(positions.size());
  for (const int i : positions.index_range()) {
    world[i] = linear * (double3(positions[i]) - center);
  }
  tetgenio out;
  out.numberoftetrahedra = int(count);
  out.tetrahedronlist = new int[4 * count];
  out.numberoftrifaces = int(facets.size());
  out.trifacelist = new int[3 * facets.size()];
  out.trifacemarkerlist = new int[facets.size()];
  int cursor = 0;
  const std::array<int, 4> no_neighbors = {-1, -1, -1, -1};
  const bool reflected = math::determinant(linear) < 0;
  auto append = [&](const Cell &cell, const bool positive) {
    const double3 p = world[cell[0]];
    const double det = math::dot(world[cell[1]] - p,
                                 math::cross(world[cell[2]] - p, world[cell[3]] - p));
    int neighbor;
    if (!std::isfinite(det) || det == 0 || (det > 0) != (positive != reflected) ||
        find_sliver_neighbor(world, cell, no_neighbors, std::abs(det), neighbor))
    {
      if (issues) {
        issues->add_cell(positions, cell);
      }
      error = sliver_failure;
      return false;
    }
    std::copy(cell.begin(), cell.end(), out.tetrahedronlist + 4 * cursor++);
    return true;
  };
  const int stride = int(original.size());
  for (const int i : facets.index_range()) {
    const int3 tri = facets[i];
    std::copy_n(&tri.x, 3, out.trifacelist + 3 * i);
    out.trifacemarkerlist[i] = i + 1;
    std::array<int, 3> ids = {tri.x, tri.y, tri.z};
    std::sort(ids.begin(), ids.end());
    /* With outward winding the inward apex has negative orientation. Each swap
     * needed to sort the face reverses it. */
    const bool positive = (tri.x > tri.y) ^ (tri.x > tri.z) ^ (tri.y > tri.z);
    auto [a, b, c] = ids;
    for (int layer = 1; layer < scales.size(); layer++) {
      if (!append({a, b, c, c + stride}, positive) ||
          !append({a, b, b + stride, c + stride}, !positive) ||
          !append({a, a + stride, b + stride, c + stride}, positive))
      {
        return nullptr;
      }
      a += stride;
      b += stride;
      c += stride;
    }
    if (!append({a, b, c, int(positions.size() - 1)}, positive)) {
      return nullptr;
    }
  }
  error = nullptr;
  return build_mesh(surface, out, positions, error, issues);
}

/* Express the world metric in a frame aligned with the object's first axis and XY plane.
 * The upper triangular factor retains shear as well as scale. Rigid rotations/reflections
 * do not affect any length, volume magnitude, or empty-sphere test. */
double3x3 meshing_frame(const Object &object)
{
  float3x3 local_transform;
  BKE_object_to_mat3(&object, local_transform.ptr());
  float3x3 frame(object.object_to_world());
  if (frame == local_transform) {
    /* Applying a rounded rotation matrix to coplanar points can create a zero-volume
     * cell when mapped back to the mesh. Local TRS supplies the scale directly. */
    BKE_object_scale_to_mat3(&object, frame.ptr());
    return double3x3(frame);
  }
  const double3 x(frame[0]), y(frame[1]), z(frame[2]);
  const double3 ex = math::normalize(x);
  const double3 ez = math::normalize(math::cross(ex, y));
  const double3 ey = math::cross(ez, ex);
  double3x3 metric = double3x3::zero();
  metric[0][0] = math::length(x);
  metric[1] = double3(math::dot(y, ex), math::dot(y, ey), 0.0);
  metric[2] = double3(math::dot(z, ex), math::dot(z, ey), math::dot(z, ez));
  return metric;
}

/* Distribute interior samples in the world metric. The nearest fixed triangle sets the
 * transition spacing: large triangles need deeper incident cells, while well inside the
 * material the spacing approaches Target Size. TetGen carves the exact PLC and cavities. */
static bool seed_interior(const Mesh &surface,
                          const Span<int3> facets,
                          const double3x3 &frame,
                          const double3 &origin,
                          const double target,
                          tetgenio &input)
{
  Array<float3> points(surface.verts_num);
  double3 lo(0), hi(0);
  for (const int i : points.index_range()) {
    const double3 p = frame * (double3(surface.vert_positions()[i]) - origin);
    points[i] = float3(p);
    lo = math::min(lo, p);
    hi = math::max(hi, p);
  }
  bke::BVHTreeFromMesh tree = bke::bvhtree_from_mesh_corner_tris_ex(
      points,
      surface.faces(),
      surface.corner_verts(),
      surface.corner_tris(),
      IndexMask(IndexRange(surface.faces_num)));
  struct Box {
    double3 center;
    double width;
  };
  Vector<Box> pending;
  pending.append({(lo + hi) * 0.5, math::reduce_max(hi - lo)});
  Vector<double3> seeds;
  RandomNumberGenerator rng(0);
  const bool reflected = math::determinant(frame) < 0;
  while (!pending.is_empty()) {
    const Box box = pending.pop_last();
    BVHTreeNearest hit{};
    hit.index = -1;
    hit.dist_sq = FLT_MAX;
    BLI_bvhtree_find_nearest(tree.tree, float3(box.center), &hit, tree.nearest_callback, &tree);
    if (hit.index < 0) {
      continue;
    }
    const double distance = std::sqrt(hit.dist_sq);
    const int3 tri = facets[hit.index];
    const double3 a(points[tri.x]), b(points[tri.y]), c(points[tri.z]);
    const bool inside = (math::dot(box.center - double3(hit.co), math::cross(b - a, c - a)) < 0) !=
                        reflected;
    if (!inside && distance > 0.867 * box.width) {
      continue;
    }
    const double edge = std::max(
        {math::distance(a, b), math::distance(b, c), math::distance(c, a)});
    const double size = std::max(target, 0.32 * edge - distance);
    if (box.width > 1.4 * size) {
      for (int child = 0; child < 8; child++) {
        const double3 sign(child & 1 ? 1 : -1, child & 2 ? 1 : -1, child & 4 ? 1 : -1);
        pending.append({box.center + (0.25 * box.width) * sign, 0.5 * box.width});
      }
    }
    else if (inside && distance >= 0.4 * size && box.width >= 0.5 * target) {
      /* Stratify the samples by leaf, keeping a margin on each side so adjacent leaves
       * cannot place nearly coincident points. Bound the displacement by the distance
       * to the surface as well, including concavities and cavity walls. */
      const double half_range = std::min(0.3 * box.width,
                                         (distance - 0.3 * size) / std::sqrt(3.0));
      double3 sample = box.center;
      for (int axis = 0; axis < 3; axis++) {
        sample[axis] += half_range * (2.0 * rng.get_double() - 1.0);
      }
      seeds.append(sample);
      if (seeds.size() > max_cells / 5) {
        return false;
      }
    }
  }
  if (!seeds.is_empty()) {
    double *all = new double[3 * (input.numberofpoints + seeds.size())];
    std::copy_n(input.pointlist, 3 * input.numberofpoints, all);
    for (const double3 &seed : seeds) {
      std::copy_n(&seed.x, 3, all + 3 * input.numberofpoints++);
    }
    delete[] input.pointlist;
    input.pointlist = all;
  }
  return true;
}

/* Sizing samples live in the same world metric as the tetrahedralization. The
 * closest surface supplies a local scale, growing back towards the bulk spacing. */
class SizingField {
  const TetrahedralizeModifierData &settings_;
  Span<int3> facets_;
  Array<float3> points_;
  Array<float> sizes_;
  bke::BVHTreeFromMesh tree_;
  bool reflected_;
  bool fixed_;

 public:
  double3 lo = double3(0);
  double3 hi = double3(0);

  SizingField(const Mesh &mesh,
              const Span<int3> facets,
              const double3x3 &frame,
              const double3 &origin,
              const TetrahedralizeModifierData &settings,
              const bool fixed)
      : settings_(settings),
        facets_(facets),
        points_(mesh.verts_num),
        reflected_(math::determinant(frame) < 0),
        fixed_(fixed)
  {
    for (const int i : points_.index_range()) {
      const double3 p = frame * (double3(mesh.vert_positions()[i]) - origin);
      points_[i] = float3(p);
      lo = math::min(lo, p);
      hi = math::max(hi, p);
    }
    tree_ = bke::bvhtree_from_mesh_corner_tris_ex(points_,
                                                 mesh.faces(),
                                                 mesh.corner_verts(),
                                                 mesh.corner_tris(),
                                                 IndexMask(IndexRange(mesh.faces_num)));
    if (settings.sizing != MOD_TETRAHEDRALIZE_ADAPTIVE) {
      return;
    }
    const float h = settings.target_size;
    const float minimum = h * settings.min_tet_size;
    const int group = BKE_defgroup_name_index(&mesh.vertex_group_names, settings.size_vertex_group);
    const Span<MDeformVert> weights = mesh.deform_verts();
    sizes_.reinitialize(points_.size());
    sizes_.fill(h);
    Array<float3> normals(points_.size(), float3(0));
    for (const int3 &t : facets_) {
      const float3 n = math::normalize(math::cross(points_[t.y] - points_[t.x],
                                                   points_[t.z] - points_[t.x]));
      for (int j = 0; j < 3; j++) {
        normals[t[j]] += n;
      }
    }
    for (const int i : normals.index_range()) {
      normals[i] = math::normalize(normals[i]);
      if (group >= 0 && !weights.is_empty()) {
        const float weight = std::clamp(BKE_defvert_find_weight(&weights[i], group), 0.0f, 1.0f);
        sizes_[i] = h + (minimum - h) * weight;
      }
    }
    for (const int3 &t : facets_) {
      const float3 &a = points_[t.x], &b = points_[t.y], &c = points_[t.z];
      const float3 n = math::normalize(math::cross(b - a, c - a));
      const float3 inward = reflected_ ? n : -n;
      const float epsilon = 1e-4f * h;
      const float3 start = (a + b + c) / 3.0f + epsilon * inward;
      BVHTreeRayHit hit{};
      hit.index = -1;
      hit.dist = 2 * h;
      BLI_bvhtree_ray_cast(tree_.tree, start, inward, 0, &hit, tree_.raycast_callback, &tree_);
      for (int j = 0; j < 3; j++) {
        const int v = t[j];
        const float curvature = math::length(normals[v] - n);
        const float edge = math::distance(points_[v], points_[t[(j + 1) % 3]]);
        /* Broad planar facets should not become dense simply because they meet at a corner. */
        const float detail = edge / std::max(0.01f, 2 * curvature);
        const float desired = std::clamp(std::min(detail, 0.5f * (hit.dist + epsilon)), minimum, h);
        sizes_[v] = std::min(sizes_[v], h + settings.adaptivity * (desired - h));
      }
    }
    /* Propagate the fine spacing over the surface, including across triangle diagonals. */
    Vector<Vector<int>> neighbors(points_.size());
    for (const int2 edge : mesh.edges()) {
      neighbors[edge.x].append(edge.y);
      neighbors[edge.y].append(edge.x);
    }
    using Entry = std::pair<float, int>;
    std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> queue;
    for (const int i : sizes_.index_range()) {
      if (sizes_[i] < h) {
        queue.emplace(sizes_[i], i);
      }
    }
    while (!queue.empty()) {
      const auto [size, i] = queue.top();
      queue.pop();
      if (size > sizes_[i]) {
        continue;
      }
      for (const int j : neighbors[i]) {
        const float next = size + (settings.growth_rate - 1) * math::distance(points_[i], points_[j]);
        if (next < sizes_[j]) {
          sizes_[j] = next;
          queue.emplace(next, j);
        }
      }
    }
  }

  double sample(const double3 &point, double &distance, bool &inside)
  {
    BVHTreeNearest hit{};
    hit.index = -1;
    hit.dist_sq = FLT_MAX;
    BLI_bvhtree_find_nearest(tree_.tree, float3(point), &hit, tree_.nearest_callback, &tree_);
    distance = std::sqrt(hit.dist_sq);
    inside = hit.index >= 0 &&
             ((math::dot(point - double3(hit.co), double3(hit.no)) < 0) != reflected_);
    if (hit.index < 0) {
      return settings_.target_size;
    }
    const int3 t = facets_[hit.index];
    if (fixed_) {
      /* A large immutable facet needs depth for its incident cell. */
      const double edge = std::max({math::distance(points_[t.x], points_[t.y]),
                                    math::distance(points_[t.y], points_[t.z]),
                                    math::distance(points_[t.z], points_[t.x])});
      inside &= distance >= std::min(0.18 * edge, 2.0 * settings_.target_size);
    }
    if (sizes_.is_empty()) {
      return settings_.target_size;
    }
    float bary[3];
    interp_weights_tri_v3(bary, points_[t.x], points_[t.y], points_[t.z], hit.co);
    double size = 0;
    for (int j = 0; j < 3; j++) {
      size += bary[j] * sizes_[t[j]];
    }
    return std::clamp(size + distance * (settings_.growth_rate - 1),
                      double(settings_.target_size * settings_.min_tet_size),
                      double(settings_.target_size));
  }
};

/* Two interleaved cubic grids give disphenoids of volume step^3 / 12. Refine
 * only the boxes approaching a smaller local spacing. Discard samples outside
 * the shell and near its facets; TetGen recovers the constrained transition. */
static bool seed_lattice(SizingField &field, const double target, tetgenio &input)
{
  /* Leave room under the regular-tet volume ceiling for the larger transition
   * cells next to the boundary. */
  const double step = 0.96 * target;
  const double3 dims = math::ceil((field.hi - field.lo) / step);
  if (dims.x * dims.y * dims.z > 8 * max_cells || math::reduce_max(dims) > max_cells) {
    return false;
  }
  const int3 count(dims);
  const double3 base = (field.lo + field.hi - dims * step) * 0.5;
  VectorSet<double3> seeds;
  struct Box {
    double3 center;
    double width;
  };
  Vector<Box> boxes;
  int visits = 0;
  for (int z = 0; z < count.z; z++) {
    for (int y = 0; y < count.y; y++) {
      for (int x = 0; x < count.x; x++) {
        boxes.append({base + (double3(x, y, z) + 0.5) * step, step});
        while (!boxes.is_empty()) {
          if (++visits > 8 * max_cells) {
            return false;
          }
          const Box box = boxes.pop_last();
          double distance;
          bool inside;
          const double size = field.sample(box.center, distance, inside);
          if (!inside && distance > 0.867 * box.width) {
            continue;
          }
          const bool refine = box.width > 1.48 * size;
          if (!refine && inside && distance >= 0.25 * size) {
            seeds.add(box.center);
          }
          for (int i = 0; i < 8; i++) {
            const double3 sign(i & 1 ? 1 : -1, i & 2 ? 1 : -1, i & 4 ? 1 : -1);
            if (refine) {
              boxes.append({box.center + sign * (0.25 * box.width), box.width * 0.5});
              continue;
            }
            const double3 corner = box.center + sign * (0.5 * box.width);
            const double local_size = field.sample(corner, distance, inside);
            if (inside && distance >= 0.25 * local_size) {
              /* Snap to a shared dyadic grid before deduplicating neighboring boxes. */
              const double3 q = (corner - base) * (64.0 / step);
              seeds.add(base + double3(std::round(q.x), std::round(q.y), std::round(q.z)) *
                                   (step / 64.0));
            }
          }
          if (seeds.size() > max_cells / 5) {
            return false;
          }
        }
      }
    }
  }
  if (!seeds.is_empty()) {
    double *all = new double[3 * (input.numberofpoints + seeds.size())];
    std::copy_n(input.pointlist, 3 * input.numberofpoints, all);
    for (const double3 &seed : seeds) {
      std::copy_n(&seed.x, 3, all + 3 * input.numberofpoints++);
    }
    delete[] input.pointlist;
    input.pointlist = all;
  }
  return true;
}

/* Each original triangle is a constraint. Bisect its longest oversized edge,
 * sharing the midpoint ID with the neighboring triangle. Keep source markers for
 * exact coverage checks and attribute interpolation after recovery. */
static bool refine_boundary(const tetgenio &input,
                            const Span<int3> facets,
                            const int surface_count,
                            SizingField &field,
                            tetgenio &refined)
{
  Vector<double3> points;
  for (int i = 0; i < surface_count; i++) {
    points.append(double3(input.pointlist + 3 * i));
  }
  Map<OrderedEdge, int> splits;
  Vector<int3> triangles;
  Vector<int> markers;
  for (const int face : facets.index_range()) {
    Vector<int3> pending = {facets[face]};
    while (!pending.is_empty()) {
      if (triangles.size() + pending.size() > 2 * max_cells || points.size() > max_cells) {
        return false;
      }
      const int3 t = pending.pop_last();
      int longest = -1;
      double ratio = 1.45;
      for (int j = 0; j < 3; j++) {
        const double3 a = points[t[j]], b = points[t[(j + 1) % 3]];
        bool inside;
        double distance;
        const double size = field.sample((a + b) * 0.5, distance, inside);
        const double length = math::distance(a, b) / size;
        if (length > ratio) {
          longest = j;
          ratio = length;
        }
      }
      if (longest < 0) {
        triangles.append(t);
        markers.append(face + 1);
        continue;
      }
      const int a = t[longest], b = t[(longest + 1) % 3], c = t[(longest + 2) % 3];
      const int mid = splits.lookup_or_add_cb(OrderedEdge(a, b), [&]() {
        const double3 p = (points[a] + points[b]) * 0.5;
        points.append(p);
        return int(points.size() - 1);
      });
      if (points[mid] == points[a] || points[mid] == points[b]) {
        return false;
      }
      pending.append(int3(a, mid, c));
      pending.append(int3(mid, b, c));
    }
  }
  for (int i = surface_count; i < input.numberofpoints; i++) {
    points.append(double3(input.pointlist + 3 * i));
  }
  refined.numberofpoints = points.size();
  refined.pointlist = new double[3 * points.size()];
  for (const int i : points.index_range()) {
    std::copy_n(&points[i].x, 3, refined.pointlist + 3 * i);
  }
  set_facets(refined, triangles, markers);
  return true;
}

double mean_ratio(const std::array<double3, 4> &p)
{
  double sum = 0;
  for (int i = 1; i < 4; i++) {
    for (int j = 0; j < i; j++) {
      sum += math::distance_squared(p[i], p[j]);
    }
  }
  const double det = math::dot(p[1] - p[0], math::cross(p[2] - p[0], p[3] - p[0]));
  const double scale = std::cbrt(0.5 * std::abs(det));
  return sum > 0 ? 12 * scale * scale / sum : 0;
}

/* Move only interior points. Every accepted move preserves the orientation of its
 * entire star and the exact local empty-sphere condition on all affected faces.
 * Test rounded object coordinates, including when the object's transform is sheared. */
static void optimize_interior(const tetgenio &out,
                              MutableSpan<float3> local,
                              MutableSpan<double3> world,
                              const double3x3 &linear,
                              const double3 &origin,
                              const double max_volume,
                              const bool fixed,
                              const int iterations)
{
  if (iterations == 0) {
    return;
  }
  const double3x3 inverse = math::invert(linear);
  Array<bool> boundary(local.size(), false);
  for (int v : Span<int>(out.trifacelist, out.numberoftrifaces * 3)) {
    boundary[v] = true;
  }
  Vector<Vector<int>> stars(local.size());
  for (int i = 0; i < out.numberoftetrahedra; i++) {
    for (const int v : Span<int>(out.tetrahedronlist + 4 * i, 4)) {
      if (!boundary[v]) {
        stars[v].append(i);
      }
    }
  }
  for (int pass = 0; pass < iterations; pass++) {
    int improved = 0;
    for (const int v : stars.index_range()) {
      if (stars[v].is_empty()) {
        continue;
      }
      const double3 original = world[v];
      double3 sum(0);
      double worst = 1;
      double total = 0;
      for (const int i : stars[v]) {
        const int *t = out.tetrahedronlist + 4 * i;
        std::array<double3, 4> p = {world[t[0]], world[t[1]], world[t[2]], world[t[3]]};
        const double q = mean_ratio(p);
        worst = std::min(worst, q);
        const double weight = 1.0 / std::max(q, 0.05);
        sum += weight * (p[0] + p[1] + p[2] + p[3] - original);
        total += 3 * weight;
      }
      if (worst > 0.9) {
        continue;
      }
      const double3 move = sum / total - original;
      for (double step : {0.8, 0.4, 0.2, 0.1}) {
        const float3 candidate(inverse * (original + step * move) + origin);
        world[v] = linear * (double3(candidate) - origin);
        bool valid = true;
        for (const int i : stars[v]) {
          const int *t = out.tetrahedronlist + 4 * i;
          std::array<double3, 4> p = {world[t[0]], world[t[1]], world[t[2]], world[t[3]]};
          if (mean_ratio(p) < worst + 1e-5) {
            valid = false;
            break;
          }
          const double det = orient3d(p[0], p[1], p[2], p[3]);
          std::array<double3, 4> old = p;
          for (int j = 0; j < 4; j++) {
            if (t[j] == v) {
              old[j] = original;
            }
          }
          if (det == 0 || (det > 0) != (orient3d(old[0], old[1], old[2], old[3]) > 0) ||
              (!fixed && std::abs(det) > 6 * max_volume * (1 + 1e-5)))
          {
            valid = false;
            break;
          }
          int neighbor;
          const std::array<int, 4> no_neighbors = {-1, -1, -1, -1};
          if (find_sliver_neighbor(world, Span<int>(t, 4), no_neighbors, std::abs(det), neighbor)) {
            valid = false;
            break;
          }
          if (fixed) {
            continue;
          }
          for (int other : Span<int>(out.neighborlist + 4 * i, 4)) {
            if (other < 0) {
              continue;
            }
            for (const int opposite : Span<int>(out.tetrahedronlist + 4 * other, 4)) {
              if (!Span<int>(t, 4).contains(opposite)) {
                const double side = insphere(p[0], p[1], p[2], p[3], world[opposite]);
                if (!std::isfinite(side) || (side != 0 && (side > 0) == (det > 0))) {
                  valid = false;
                }
                break;
              }
            }
          }
          if (!valid) {
            break;
          }
        }
        if (valid) {
          local[v] = candidate;
          improved++;
          break;
        }
        world[v] = original;
      }
    }
    if (!improved) {
      break;
    }
  }
}

Mesh *conform_mesh(const Mesh &surface,
                   const Object &object,
                   const TetrahedralizeModifierData &settings,
                   const bool fixed_surface,
                   const Span<double3> holes,
                   const char *&error,
                   MeshIssues *issues,
                   bool &r_sizing_fallback)
{
  r_sizing_fallback = false;
  const float target_size = settings.target_size;
  const double3x3 linear = meshing_frame(object);
  /* Use a shared binary exponent for the construction coordinates in a sheared frame.
   * For representable grid points this keeps sums of products exact in double, so four
   * coplanar local points cannot form a spurious boundary sliver. Certify independently
   * below with the full world metric. */
  double3x3 construction = linear;
  const bool sheared = linear[1][0] != 0 || linear[2][0] != 0 || linear[2][1] != 0;
  if (sheared) {
    const double magnitude = std::max({math::reduce_max(math::abs(linear[0])),
                                       math::reduce_max(math::abs(linear[1])),
                                       math::reduce_max(math::abs(linear[2]))});
    const double step = std::ldexp(1.0, std::ilogb(magnitude) - 24);
    for (int col = 0; col < 3; col++) {
      for (int row = 0; row < 3; row++) {
        construction[col][row] = std::round(linear[col][row] / step) * step;
      }
    }
    if (math::determinant(construction) == 0.0) {
      construction = linear;
    }
  }
  bool invertible;
  const double3x3 inverse = math::invert(construction, invertible);
  if (!invertible) {
    error = "Conform requires an invertible object transform";
    return nullptr;
  }
  const Span<float3> positions = surface.vert_positions();
  const double3 origin(positions[0]);
  const Span<int3> corner_tris = surface.corner_tris();
  if (corner_tris.size() > 4LL * max_cells || positions.size() > 4LL * max_cells) {
    error = "Too many surface constraints. Simplify the input mesh";
    return nullptr;
  }
  tetgenio input;
  input.numberofpoints = surface.verts_num;
  input.pointlist = new double[3 * positions.size()];
  Set<float3> unique_positions;
  bool duplicate = false;
  double extent = 0.0;
  double construction_extent = 0.0;
  for (const int i : positions.index_range()) {
    if (!unique_positions.add(positions[i])) {
      duplicate = true;
      if (!issues) {
        break;
      }
      issues->points.append(positions[i]);
      continue;
    }
    const double3 delta = double3(positions[i]) - origin;
    extent = std::max(extent, math::reduce_max(math::abs(delta)));
    const double3 p = construction * delta;
    construction_extent = std::max(construction_extent, math::reduce_max(math::abs(p)));
    std::copy_n(&p.x, 3, input.pointlist + 3 * i);
  }
  if (duplicate) {
    error = "Conform requires distinct surface vertices. Merge coincident vertices first";
    return nullptr;
  }
  Array<int3> facets(corner_tris.size());
  double surface_area = 0.0;
  double signed_volume = 0.0;
  for (const int i : facets.index_range()) {
    const int3 t = corner_tris[i];
    const int3 verts(
        surface.corner_verts()[t.x], surface.corner_verts()[t.y], surface.corner_verts()[t.z]);
    facets[i] = verts;
    const double3 a = double3(positions[verts.x]) - origin;
    const double3 b = double3(positions[verts.y]) - origin;
    const double3 c = double3(positions[verts.z]) - origin;
    if (!(math::length_squared(math::cross(b - a, c - a)) > 0.0)) {
      if (issues) {
        issues->add_face(positions, Span<int>(&verts.x, 3));
      }
      error = "The input surface contains a degenerate triangle";
      return nullptr;
    }
    surface_area += 0.5 * math::length(math::cross(linear * (b - a), linear * (c - a)));
    signed_volume += math::dot(a, math::cross(b, c)) / 6.0;
  }
  if (!(signed_volume > 0.0)) {
    error = "Expected a closed solid with outward-facing normals";
    return nullptr;
  }
  const double max_volume = std::pow(double(target_size), 3) / (6.0 * std::sqrt(2.0));
  if (!fixed_surface && max_volume > 0.0 &&
      signed_volume * std::abs(math::determinant(linear)) > max_cells * max_volume)
  {
    error =
        "More than one million tetrahedra requested. Increase Target Size or simplify the mesh";
    return nullptr;
  }
  const bool adaptive = settings.sizing == MOD_TETRAHEDRALIZE_ADAPTIVE;
  const bool lattice = target_size > 0 && (settings.use_high_quality || adaptive);
  std::optional<SizingField> field;
  if (lattice) {
    field.emplace(surface, facets, construction, origin, settings, fixed_surface);
    /* A dense constrained surface can otherwise meet a nearly empty interior.
     * Add one lattice level if the equivalent equilateral edge is below 2/3 of
     * the requested size and the extra samples fit comfortably in the budget. */
    const double mean_area = surface_area / facets.size();
    const bool dense = !adaptive && mean_area < std::sqrt(3.0) / 9 * target_size * target_size &&
                       signed_volume * std::abs(math::determinant(linear)) < max_cells * max_volume / 16;
    if (!seed_lattice(*field, dense ? 0.5 * target_size : target_size, input)) {
      error = "Too many interior samples. Increase Target Size or Minimum Tet Size";
      return nullptr;
    }
  }
  else if (fixed_surface && target_size > 0 &&
           !seed_interior(surface, facets, construction, origin, target_size, input))
  {
    error = "Too many interior samples. Increase Target Size";
    return nullptr;
  }
  tetgenio refined;
  if (lattice && !fixed_surface) {
    if (!refine_boundary(input, facets, surface.verts_num, *field, refined)) {
      error = "Too many boundary samples. Increase the requested spacing";
      return nullptr;
    }
    for (double &coordinate : MutableSpan<double>(refined.pointlist, 3 * refined.numberofpoints)) {
      coordinate /= construction_extent;
    }
  }
  set_facets(input, facets, {});
  const double grid = std::ldexp(1.0, std::ilogb(extent) - 22);
  auto to_construction = [&](const float3 &point) -> double3 {
    return construction * (double3(point) - origin);
  };
  auto recovery_position = [&](const float3 &point) -> float3 {
    if (!sheared) {
      return point;
    }
    const double3 delta = (double3(point) - origin) / grid;
    return float3(origin +
                  grid * double3(std::round(delta.x), std::round(delta.y), std::round(delta.z)));
  };
  std::unique_ptr<tetgenio> result;
  Array<float3> local;
  Array<double3> world;
  /* Refine at unit extent. At centimeter scale, roundoff in Steiner point construction
   * can separate coplanar cube samples and create almost zero-volume tetrahedra. Scale all
   * three axes equally so that lengths and volume bounds retain the same world metric. */
  for (double &coordinate : MutableSpan<double>(input.pointlist, 3 * input.numberofpoints)) {
    coordinate /= construction_extent;
  }
  /* The first PLC is normalized; float-coordinate recovery rebuilds it at its original scale. */
  auto set_holes = [&](tetgenio &plc, const double scale) {
    if (!holes.is_empty()) {
      plc.numberofholes = int(holes.size());
      plc.holelist = new double[3 * holes.size()];
      for (const int i : holes.index_range()) {
        const double3 p = (construction * (holes[i] - origin)) / scale;
        std::copy_n(&p.x, 3, plc.holelist + 3 * i);
      }
    }
  };
  set_holes(input, construction_extent);
  const double relative_volume = max_volume / std::pow(construction_extent, 3);
  set_holes(refined, construction_extent);
  auto recover_volume = [&](tetgenio &plc, const double initial_volume) {
    if (issues) {
      *issues = {};
    }
    result = std::make_unique<tetgenio>();
    error = generate(plc,
                     *result,
                     initial_volume,
                     fixed_surface,
                     issues,
                     inverse,
                     origin,
                     construction_extent);
    if (error) {
      return false;
    }
    /* A float rounding can break a cospherical tie. If needed, rebuild the CDT on the
     * representable vertices using the recovered boundary subfaces as constraints. */
    Vector<float3> recovered_input_positions;
    Span<float3> fixed_positions = positions;
    for (int attempt = 0;; attempt++) {
      /* Recovery uses the unnormalized frame to preserve coplanarity of rounded inputs. */
      const double point_scale = attempt == 0 ? construction_extent : 1.0;
      local.reinitialize(result->numberofpoints);
      for (const int i : local.index_range()) {
        const double3 p(result->pointlist + 3 * i);
        local[i] = i < fixed_positions.size() ? fixed_positions[i] :
                                                float3(inverse * (point_scale * p) + origin);
      }
      error = compact_points(*result, local, surface.verts_num, issues);
      if (error) {
        return false;
      }
      world.reinitialize(local.size());
      for (const int i : local.index_range()) {
        world[i] = linear * (double3(local[i]) - origin);
      }
      Vector<RecoverySample> sliver_samples;
      Vector<int> bad_cells;
      error = find_cells_to_recover(
          *result, world, local, max_volume, fixed_surface, bad_cells, sliver_samples, issues);
      if (error) {
        return false;
      }
      if (bad_cells.is_empty() && sliver_samples.is_empty() && lattice &&
          settings.use_high_quality)
      {
        optimize_interior(*result,
                          local,
                          world,
                          linear,
                          origin,
                          max_volume,
                          fixed_surface,
                          settings.quality_iterations);
      }
      if (bad_cells.is_empty() &&
          (sliver_samples.is_empty() ||
           (fixed_surface && reconnect_slivers(*result, world, sliver_samples))))
      {
        return true;
      }
      if (attempt >= (fixed_surface ? 16 : 6) ||
          result->numberoftetrahedra + 3 * (bad_cells.size() + sliver_samples.size()) > max_cells)
      {
        error =
            sliver_samples.is_empty() ?
                "Could not satisfy the size and constrained Delaunay checks at Blender coordinate "
                "precision" :
                sliver_failure;
        if (issues) {
          for (const RecoverySample &sample : sliver_samples) {
            issues->add_cell(local, Span<int>(result->tetrahedronlist + 4 * sample.sliver, 4));
          }
          if (sliver_samples.is_empty()) {
            for (const int cell : bad_cells) {
              issues->add_cell(local, Span<int>(result->tetrahedronlist + 4 * cell, 4));
            }
          }
        }
        return false;
      }
      recovered_input_positions = Vector<float3>(local.as_span());
      if (sheared) {
        for (int i = positions.size(); i < local.size(); i++) {
          recovered_input_positions[i] = recovery_position(local[i]);
        }
      }
      /* TetGen requires every vertex that is not on a constrained facet to lie off all facets.
       * Rounding can flatten a cell against the boundary, and the center of that cell then lies
       * on a facet, where TetGen can crash or never finish. Insert a sample only if it lies
       * strictly inside the cell it splits, in the coordinates that TetGen receives. */
      auto add_sample = [&](const int cell, const float3 &sample) {
        const float3 position = recovery_position(sample);
        const Span<int> verts(result->tetrahedronlist + 4 * cell, 4);
        std::array<double3, 4> corners;
        for (int k = 0; k < 4; k++) {
          corners[k] = to_construction(recovered_input_positions[verts[k]]);
        }
        const double orientation = orient3d(corners[0], corners[1], corners[2], corners[3]);
        const double3 point = to_construction(position);
        for (int k = 0; k < 4; k++) {
          std::array<double3, 4> split = corners;
          split[k] = point;
          const double side = orient3d(split[0], split[1], split[2], split[3]);
          if (orientation == 0.0 || side == 0.0 || (side > 0.0) != (orientation > 0.0)) {
            return;
          }
        }
        recovered_input_positions.append(position);
      };
      for (const RecoverySample &sample : sliver_samples) {
        add_sample(sample.cell, sample.position);
      }
      /* If the rounded vertices alone don't resolve a near-degenerate configuration, insert
       * representable interior samples in the affected cells before recovering their facets. */
      if (attempt > 0 || (!lattice && initial_volume == 0.0 && max_volume > 0.0)) {
        for (const int cell : bad_cells) {
          double3 center(0);
          for (const int vert : Span<int>(result->tetrahedronlist + 4 * cell, 4)) {
            center += double3(local[vert]);
          }
          add_sample(cell, float3(center / 4.0));
        }
      }
      fixed_positions = recovered_input_positions;
      tetgenio rounded;
      rounded.numberofpoints = int(fixed_positions.size());
      rounded.pointlist = new double[3 * fixed_positions.size()];
      for (const int i : fixed_positions.index_range()) {
        const double3 point = to_construction(fixed_positions[i]);
        std::copy_n(&point.x, 3, rounded.pointlist + 3 * i);
      }
      Array<int3> subfaces(result->numberoftrifaces);
      for (const int i : subfaces.index_range()) {
        subfaces[i] = int3(result->trifacelist + 3 * i);
      }
      set_facets(rounded, subfaces, Span<int>(result->trifacemarkerlist, subfaces.size()));
      set_holes(rounded, 1.0);
      result = std::make_unique<tetgenio>();
      error = generate(rounded, *result, 0.0, fixed_surface, issues, inverse, origin, 1.0);
      if (error) {
        return false;
      }
    }
  };
  {
    std::lock_guard lock(mesher_mutex);
    bool recovered = refined.numberofpoints > 0 && recover_volume(refined, 0.0);
    if (!recovered && adaptive && !fixed_surface && error == sliver_failure) {
      /* Keep the locally refined boundary when the lattice causes nearly flat cells. */
      refined.numberofpoints -= input.numberofpoints - surface.verts_num;
      recovered = recover_volume(refined, relative_volume);
    }
    if (!recovered) {
      recovered = recover_volume(input, fixed_surface ? 0.0 : relative_volume);
    }
    if (!recovered && lattice && input.numberofpoints > surface.verts_num &&
        (error == constraint_failure || error == sliver_failure || error == fixed_boundary_failure))
    {
      /* A lattice can be cospherical with a constrained patch. Retry without the seeds. */
      r_sizing_fallback = adaptive;
      input.numberofpoints = surface.verts_num;
      recovered = recover_volume(input, fixed_surface ? 0.0 : relative_volume);
    }
    if (!recovered) {
      /* Quality refinement can fail on a thin feature even when a valid CDT of the original
       * facets exists. Start from that CDT and refine oversized cells with the same size and
       * empty-sphere checks. Keep the original failure for memory and budget limits. */
      if (fixed_surface) {
        if (holes.is_empty() && (error == fixed_boundary_failure || error == constraint_failure ||
                                 error == sliver_failure))
        {
          r_sizing_fallback = adaptive;
          return fill_star(surface, facets, linear, target_size, error, issues);
        }
        return nullptr;
      }
      else if (relative_volume == 0.0 ||
               (error != constraint_failure && error != sliver_failure) || !recover_volume(input, 0.0))
      {
        return nullptr;
      }
    }
  }
  if (fixed_surface) {
    if (result->numberoftrifaces != facets.size()) {
      error = "Could not preserve all input boundary triangles";
      return nullptr;
    }
    Array<bool> seen(facets.size(), false);
    for (int i = 0; i < result->numberoftrifaces; i++) {
      const int index = result->trifacemarkerlist[i] - 1;
      const Span<int> tri(result->trifacelist + 3 * i, 3);
      if (!facets.index_range().contains(index) || seen[index] || !tri.contains(facets[index].x) ||
          !tri.contains(facets[index].y) || !tri.contains(facets[index].z))
      {
        if (issues) {
          issues->add_face(local, tri);
        }
        error = "Could not preserve an input boundary triangle";
        return nullptr;
      }
      seen[index] = true;
    }
  }
  return build_mesh(surface, *result, local, error, issues);
}

}  // namespace blender::tetrahedralize
