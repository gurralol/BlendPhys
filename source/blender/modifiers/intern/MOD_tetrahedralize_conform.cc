/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <mutex>

#include "BLI_array.hh"
#include "BLI_index_mask.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_vector.hh"
#include "BLI_ordered_edge.hh"
#include "BLI_set.hh"
#include "BLI_vector_set.hh"

#include "BKE_attribute.hh"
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

static const char *generate(tetgenio &input, tetgenio &output, const double max_volume)
{
  tetgenbehavior options;
  options.plc = 1;
  options.cdt = 1; /* -pD explicitly selects TetGen's constraineddelaunay() path. */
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
      !output.pointlist)
  {
    return "Constrained Delaunay meshing returned an incomplete volume";
  }
  if (output.numberoftetrahedra > max_cells) {
    return "More than one million tetrahedra requested. Increase Target Size or simplify the mesh";
  }
  if (!output.face2tetlist ||
      std::count(output.neighborlist, output.neighborlist + 4 * output.numberoftetrahedra, -1) !=
          output.numberoftrifaces)
  {
    return "The recovered facets do not cover the full tetrahedral boundary";
  }
  for (int i = 0; i < output.numberoftrifaces; i++) {
    if ((output.face2tetlist[2 * i] == -1) == (output.face2tetlist[2 * i + 1] == -1)) {
      return "A constrained facet does not bound the inside of the solid";
    }
  }
  if (output.numberofpoints < input.numberofpoints ||
      !std::equal(input.pointlist, input.pointlist + 3 * input.numberofpoints, output.pointlist))
  {
    return "Delaunay meshing changed a constrained input vertex";
  }
  return nullptr;
}

/* TetGen preserves the input order, including optional recovery samples that coincide or
 * end up outside the domain. Keep only vertices belonging to the volume, while preserving
 * the original surface vertex IDs and every marked boundary triangle. */
static const char *compact_points(tetgenio &out, Array<float3> &local, const int surface_verts)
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
    return "Could not recover a constrained surface vertex";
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
    if (remap[index] == -1) {
      return "A constrained boundary vertex lies outside the recovered volume";
    }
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
  float3 position;
};

/* Certify the local empty-sphere condition across every unconstrained interior face, on
 * the coordinates that Blender will actually store, measured in the world-space metric.
 * A zero result is a legal cospherical tie. Exact predicates distinguish it from a violation. */
static const char *find_cells_to_recover(const tetgenio &out,
                                         MutableSpan<double3> points,
                                         const Span<float3> local,
                                         const double max_volume,
                                         Vector<int> &bad_cells,
                                         Vector<RecoverySample> &sliver_samples)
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
        return sliver_failure;
      }
      /* A sample inside the sliver would produce even thinner cells. Insert just across
       * its broadest shared face, inside the adjacent cell. */
      double3 sample(0.0);
      for (const int vert : indices.slice(4 * neighbor, 4)) {
        sample += double3(local[vert]) * (cell.contains(vert) ? 2.0 : 1.0);
      }
      sliver_samples.append({neighbor, float3(sample / 7.0)});
      continue;
    }
    if (max_volume > 0.0 && six_volume > 6.0 * max_volume * (1.0 + 1e-5)) {
      bad_cells.append(i);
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
                        const char *&error)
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
  for (const double fraction : covered) {
    if (!(std::abs(fraction - 1.0) < 1e-5)) {
      error = "Could not recover all surface facets";
      return nullptr;
    }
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

/* Express the world metric in a frame aligned with the object's first axis and XY plane.
 * The upper triangular factor retains shear as well as scale. Rigid rotations/reflections
 * do not affect any length, volume magnitude, or empty-sphere test. */
static double3x3 meshing_frame(const Object &object)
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

Mesh *conform_mesh(const Mesh &surface,
                   const Object &object,
                   const float target_size,
                   const Span<double3> holes,
                   const char *&error)
{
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
  double extent = 0.0;
  double construction_extent = 0.0;
  for (const int i : positions.index_range()) {
    if (!unique_positions.add(positions[i])) {
      error = "Conform requires distinct surface vertices. Merge coincident vertices first";
      return nullptr;
    }
    const double3 delta = double3(positions[i]) - origin;
    extent = std::max(extent, math::reduce_max(math::abs(delta)));
    const double3 p = construction * delta;
    construction_extent = std::max(construction_extent, math::reduce_max(math::abs(p)));
    std::copy_n(&p.x, 3, input.pointlist + 3 * i);
  }
  Array<int3> facets(corner_tris.size());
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
      error = "The input surface contains a degenerate triangle";
      return nullptr;
    }
    signed_volume += math::dot(a, math::cross(b, c)) / 6.0;
  }
  if (!(signed_volume > 0.0)) {
    error = "Expected a closed solid with outward-facing normals";
    return nullptr;
  }
  const double max_volume = std::pow(double(target_size), 3) / (6.0 * std::sqrt(2.0));
  if (max_volume > 0.0 &&
      signed_volume * std::abs(math::determinant(linear)) > max_cells * max_volume)
  {
    error =
        "More than one million tetrahedra requested. Increase Target Size or simplify the mesh";
    return nullptr;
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
  auto recover_volume = [&](const double initial_volume) {
    result = std::make_unique<tetgenio>();
    error = generate(input, *result, initial_volume);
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
      error = compact_points(*result, local, surface.verts_num);
      if (error) {
        return false;
      }
      world.reinitialize(local.size());
      for (const int i : local.index_range()) {
        world[i] = linear * (double3(local[i]) - origin);
      }
      Vector<RecoverySample> sliver_samples;
      Vector<int> bad_cells;
      error = find_cells_to_recover(*result, world, local, max_volume, bad_cells, sliver_samples);
      if (error) {
        return false;
      }
      if (bad_cells.is_empty() && sliver_samples.is_empty()) {
        return true;
      }
      if (attempt >= 6 ||
          result->numberoftetrahedra + 3 * (bad_cells.size() + sliver_samples.size()) > max_cells)
      {
        error =
            sliver_samples.is_empty() ?
                "Could not satisfy the size and constrained Delaunay checks at Blender coordinate "
                "precision" :
                sliver_failure;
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
      if (attempt > 0 || (initial_volume == 0.0 && max_volume > 0.0)) {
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
      error = generate(rounded, *result, 0.0);
      if (error) {
        return false;
      }
    }
  };
  {
    std::lock_guard lock(mesher_mutex);
    if (!recover_volume(relative_volume)) {
      /* Quality refinement can fail on a thin feature even when a valid CDT of the original
       * facets exists. Start from that CDT and refine oversized cells with the same size and
       * empty-sphere checks. Keep the original failure for memory and budget limits. */
      if (relative_volume == 0.0 || (error != constraint_failure && error != sliver_failure) ||
          !recover_volume(0.0)) {
        return nullptr;
      }
    }
  }
  return build_mesh(surface, *result, local, error);
}

}  // namespace blender::tetrahedralize
