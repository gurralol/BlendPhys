/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup modifiers
 *
 * Exact mirror symmetry for Tetrahedralize. The surface is cut at each symmetry plane and the
 * cuts are capped, so that only the positive side is filled with tetrahedra. Its points on the
 * planes are then put exactly on them, and the Mirror modifier's code copies it across.
 */

#include <algorithm>
#include <atomic>
#include <cmath>
#include <string>

#include "BLI_array.hh"
#include "BLI_delaunay_2d.hh"
#include "BLI_map.hh"
#include "BLI_math_vector.hh"
#include "BLI_set.hh"
#include "BLI_task.hh"
#include "BLI_vector.hh"

#include "BKE_attribute.hh"
#include "BKE_bvhutils.hh"
#include "BKE_customdata.hh"
#include "BKE_mesh.h"
#include "BKE_mesh.hh"

#include "bmesh.hh"
#include "bmesh_tools.hh"

#include "MOD_tetrahedralize.hh"

namespace blender::tetrahedralize {

static std::string axis_name(const int axis)
{
  return std::string(1, "XYZ"[axis]);
}

bool is_symmetric(const Mesh &mesh, const int axis, const float tolerance)
{
  bke::BVHTreeFromMesh tree = mesh.bvh_corner_tris();
  if (!tree.tree) {
    return false;
  }
  const Span<float3> positions = mesh.vert_positions();
  std::atomic<bool> symmetric = true;
  threading::parallel_for(positions.index_range(), 1024, [&](const IndexRange range) {
    for (const int i : range) {
      if (!symmetric.load(std::memory_order_relaxed)) {
        return;
      }
      float3 mirrored = positions[i];
      mirrored[axis] = -mirrored[axis];
      BVHTreeNearest nearest;
      nearest.index = -1;
      nearest.dist_sq = tolerance * tolerance;
      BLI_bvhtree_find_nearest(tree.tree, mirrored, &nearest, tree.nearest_callback, &tree);
      if (nearest.index == -1) {
        symmetric.store(false, std::memory_order_relaxed);
        return;
      }
    }
  });
  return symmetric;
}

/**
 * Close each cut with a constrained Delaunay triangulation of its loops in the plane. It
 * handles several loops and loops inside others (the cut through a ring), and it never makes
 * a zero-area triangle from points along a straight part of a loop. The caps face the
 * negative side, away from the kept volume.
 */
static bool cap_cut(BMesh *bm, const Span<BMEdge *> boundary, const int axis, const float extent)
{
  const int u = (axis + 1) % 3;
  const int w = (axis + 2) % 3;
  /* Holes are found from loops given as faces, not from loose edges. Each point of a cut that
   * doesn't touch itself has two boundary edges. */
  Map<BMVert *, Vector<BMEdge *, 2>> vert_edges;
  for (BMEdge *e : boundary) {
    for (BMVert *v : {e->v1, e->v2}) {
      Vector<BMEdge *, 2> &edges = vert_edges.lookup_or_add_default(v);
      if (edges.size() == 2) {
        return false;
      }
      edges.append(e);
    }
  }
  Vector<BMVert *> verts;
  Map<BMVert *, int> input_index;
  Set<BMEdge *> used;
  meshintersect::CDT_input<double> input;
  Vector<Vector<int>> loops;
  for (BMEdge *first : boundary) {
    if (used.contains(first)) {
      continue;
    }
    loops.append({});
    Vector<int> &loop = loops.last();
    BMEdge *e = first;
    BMVert *v = first->v1;
    do {
      used.add(e);
      loop.append(input_index.lookup_or_add_cb(v, [&]() { return verts.append_and_get_index(v); }));
      v = BM_edge_other_vert(e, v);
      const Vector<BMEdge *, 2> &edges = vert_edges.lookup(v);
      if (edges.size() != 2) {
        return false;
      }
      e = edges[0] == e ? edges[1] : edges[0];
    } while (e != first);
  }
  Vector<int> offsets;
  Vector<int> indices;
  for (const Vector<int> &loop : loops) {
    offsets.append(indices.size());
    indices.extend(loop);
  }
  offsets.append(indices.size());
  input.face_offsets = OffsetIndices<int>(offsets.as_span());
  input.face_vert_indices = indices;
  Array<double2> coordinates(verts.size());
  input.vert = coordinates;
  for (const int i : verts.index_range()) {
    coordinates[i] = double2(verts[i]->co[u], verts[i]->co[w]);
  }
  /* Only points that are really the same may merge. */
  input.epsilon = std::max(1e-9 * double(extent), 1e-30);
  input.needed_ids = CDT_ORIG_VERTS;
  const meshintersect::CDT_result<double> cdt = meshintersect::delaunay_2d_calc(
      input, CDT_INSIDE_WITH_HOLES);
  /* Any merged or added point means the loops touch or cross each other. */
  if (cdt.vert.size() != verts.size() || cdt.face.is_empty()) {
    return false;
  }
  Array<BMVert *> output_verts(cdt.vert.size());
  for (const int i : cdt.vert.index_range()) {
    if (cdt.vert_orig[i].size() != 1) {
      return false;
    }
    output_verts[i] = verts[cdt.vert_orig[i][0]];
  }
  Vector<BMVert *> face_verts;
  for (const Vector<int> &face : cdt.face) {
    face_verts.clear();
    /* The triangulation winds counterclockwise around +axis. */
    for (int i = face.size() - 1; i >= 0; i--) {
      face_verts.append(output_verts[face[i]]);
    }
    if (BM_face_exists(face_verts.data(), face_verts.size())) {
      return false;
    }
    if (!BM_face_create_verts(
            bm, face_verts.data(), face_verts.size(), nullptr, BM_CREATE_NOP, true))
    {
      return false;
    }
  }
  return true;
}

Mesh *cut_half(const Mesh &mesh,
               const int axis,
               const float tolerance,
               const bool conform,
               std::string &r_error,
               MeshIssues *issues)
{
  BMeshCreateParams create{};
  BMeshFromMeshParams convert{};
  convert.calc_face_normal = true;
  convert.cd_mask_extra.vmask = CD_MASK_ORIGINDEX;
  convert.cd_mask_extra.emask = CD_MASK_ORIGINDEX;
  convert.cd_mask_extra.pmask = CD_MASK_ORIGINDEX;
  BMesh *bm = BKE_mesh_to_bmesh_ex(&mesh, &create, &convert);
  auto fail = [&](std::string message) -> Mesh * {
    BM_mesh_free(bm);
    r_error = std::move(message);
    return nullptr;
  };

  float plane[4] = {0.0f, 0.0f, 0.0f, 0.0f};
  plane[axis] = 1.0f;
  BM_mesh_bisect_plane(bm, plane, true, false, 0, 0, tolerance);

  BMIter iter;
  BMVert *v, *v_next;
  BM_ITER_MESH (v, &iter, bm, BM_VERTS_OF_MESH) {
    if (std::abs(v->co[axis]) <= tolerance) {
      v->co[axis] = 0.0f;
    }
  }
  BM_ITER_MESH_MUTABLE (v, v_next, &iter, bm, BM_VERTS_OF_MESH) {
    if (v->co[axis] < 0.0f) {
      BM_vert_kill(bm, v);
    }
  }
  /* A face in the plane that faces the positive side closed a solid on the removed side. */
  BMFace *f, *f_next;
  BM_ITER_MESH_MUTABLE (f, f_next, &iter, bm, BM_FACES_OF_MESH) {
    BMLoop *l_first = BM_FACE_FIRST_LOOP(f);
    BMLoop *l = l_first;
    bool in_plane = true;
    do {
      in_plane &= l->v->co[axis] == 0.0f;
    } while ((l = l->next) != l_first);
    float normal[3];
    if (in_plane && BM_face_calc_normal(f, normal) > 0.0f && normal[axis] > 0.0f) {
      BM_face_kill_loose(bm, f);
    }
  }
  /* The input was closed, so loose edges and points are leftovers of the cut. */
  BMEdge *e, *e_next;
  BM_ITER_MESH_MUTABLE (e, e_next, &iter, bm, BM_EDGES_OF_MESH) {
    if (!e->l) {
      BM_edge_kill(bm, e);
    }
  }
  BM_ITER_MESH_MUTABLE (v, v_next, &iter, bm, BM_VERTS_OF_MESH) {
    if (!v->e) {
      BM_vert_kill(bm, v);
    }
  }
  if (bm->totvert == 0) {
    return fail("Nothing on the +" + axis_name(axis) +
                " side of the symmetry plane to build from");
  }

  if (conform && mesh.corners_num == 3LL * mesh.faces_num) {
    /* Clipping a triangle can leave a quad. Rounding its two cut points to float can lift
     * them slightly out of the triangle's plane. Choose the diagonal that places the tiny
     * tetrahedron between the two possible triangulations outside the material. */
    BM_ITER_MESH_MUTABLE (f, f_next, &iter, bm, BM_FACES_OF_MESH) {
      if (f->len == 4) {
        BMLoop *l = BM_FACE_FIRST_LOOP(f);
        const double3 a(l->v->co), b(l->next->v->co), c(l->next->next->v->co), d(l->prev->v->co);
        if (math::dot(math::cross(b - a, c - a), d - a) < 0.0) {
          l = l->next;
        }
        BM_face_split(bm, f, l, l->next->next, nullptr, nullptr, true);
      }
    }
  }

  Vector<BMEdge *> boundary;
  BM_ITER_MESH (e, &iter, bm, BM_EDGES_OF_MESH) {
    if (BM_edge_is_boundary(e)) {
      if (e->v1->co[axis] != 0.0f || e->v2->co[axis] != 0.0f) {
        if (issues) {
          issues->lines.append({float3(e->v1->co), float3(e->v2->co)});
        }
        return fail("The cut at the " + axis_name(axis) +
                    " symmetry plane left an opening off the plane");
      }
      boundary.append(e);
    }
  }
  if (!boundary.is_empty()) {
    const std::optional<Bounds<float3>> bounds = mesh.bounds_min_max();
    const float extent = bounds ? math::reduce_max(bounds->max - bounds->min) : 1.0f;
    if (!cap_cut(bm, boundary, axis, extent)) {
      if (issues) {
        for (const BMEdge *edge : boundary) {
          issues->lines.append({float3(edge->v1->co), float3(edge->v2->co)});
        }
      }
      return fail("Could not close the cut at the " + axis_name(axis) +
                  " symmetry plane. Check for parts that touch or overlap there");
    }
  }
  BM_ITER_MESH (e, &iter, bm, BM_EDGES_OF_MESH) {
    if (!BM_edge_is_manifold(e)) {
      if (issues) {
        issues->lines.append({float3(e->v1->co), float3(e->v2->co)});
      }
      return fail("The cut at the " + axis_name(axis) +
                  " symmetry plane didn't leave a closed surface");
    }
  }
  Mesh *result = BKE_mesh_from_bmesh_for_eval_nomain(bm, &convert.cd_mask_extra, &mesh);
  BM_mesh_free(bm);
  return result;
}

void snap_faces_to_planes(Mesh &mesh, const Span<int> axes, const float tolerance)
{
  MutableSpan<float3> positions = mesh.vert_positions_for_write();
  const OffsetIndices faces = mesh.faces();
  const Span<int> corner_verts = mesh.corner_verts();
  for (const int axis : axes) {
    for (const int face : faces.index_range()) {
      const Span<int> verts = corner_verts.slice(faces[face]);
      if (std::all_of(verts.begin(), verts.end(), [&](const int vert) {
            return std::abs(positions[vert][axis]) <= tolerance;
          }))
      {
        for (const int vert : verts) {
          positions[vert][axis] = 0.0f;
        }
      }
    }
  }
  mesh.tag_positions_changed();
}

bool is_on_positive_side(const Mesh &mesh, const Span<int> axes)
{
  for (const float3 &position : mesh.vert_positions()) {
    for (const int axis : axes) {
      if (position[axis] < 0.0f) {
        return false;
      }
    }
  }
  return true;
}

static bool face_in_plane(const Mesh &mesh, const int face, const int axis)
{
  const Span<float3> positions = mesh.vert_positions();
  const Span<int> verts = mesh.corner_verts().slice(mesh.faces()[face]);
  return std::all_of(
      verts.begin(), verts.end(), [&](const int vert) { return positions[vert][axis] == 0.0f; });
}

/**
 * Call \a fn with each edge along the rim of a cap: an edge between a face lying in a plane
 * and a face that doesn't, and with that other face.
 */
template<typename Fn>
static void foreach_cap_rim_edge(const Mesh &mesh, const Span<int> axes, const Fn &fn)
{
  const OffsetIndices faces = mesh.faces();
  const Span<int> corner_edges = mesh.corner_edges();
  Array<int2> edge_faces(mesh.edges_num, int2(-1));
  for (const int face : faces.index_range()) {
    for (const int edge : corner_edges.slice(faces[face])) {
      int2 &pair = edge_faces[edge];
      (pair[0] == -1 ? pair[0] : pair[1]) = face;
    }
  }
  for (const int axis : axes) {
    Array<bool> in_plane(faces.size());
    for (const int face : faces.index_range()) {
      in_plane[face] = face_in_plane(mesh, face, axis);
    }
    for (const int edge : edge_faces.index_range()) {
      const int2 pair = edge_faces[edge];
      if (pair[0] == -1 || pair[1] == -1 || in_plane[pair[0]] == in_plane[pair[1]]) {
        continue;
      }
      fn(edge, axis, in_plane[pair[0]] ? pair[1] : pair[0]);
    }
  }
}

void mark_cap_rims_sharp(Mesh &mesh, const Span<int> axes)
{
  if (axes.is_empty()) {
    return;
  }
  bke::SpanAttributeWriter<bool> sharp =
      mesh.attributes_for_write().lookup_or_add_for_write_span<bool>("sharp_edge",
                                                                    bke::AttrDomain::Edge);
  if (!sharp) {
    return;
  }
  foreach_cap_rim_edge(mesh, axes, [&](const int edge, int /*axis*/, int /*face*/) {
    sharp.span[edge] = true;
  });
  sharp.finish();
}

void set_mirror_seam_sharpness(Mesh &mesh, const Span<int> axes, const float feature_angle)
{
  bke::SpanAttributeWriter<bool> sharp =
      mesh.attributes_for_write().lookup_or_add_for_write_span<bool>("sharp_edge",
                                                                    bke::AttrDomain::Edge);
  if (!sharp) {
    return;
  }
  /* The mirror image of a face's normal n has the same components but the axis one negated,
   * so the angle between them has cosine 1 - 2 n[axis]^2. */
  const float limit = std::sin(feature_angle / 2.0f);
  const Span<float3> normals = mesh.face_normals();
  foreach_cap_rim_edge(mesh, axes, [&](const int edge, const int axis, const int face) {
    sharp.span[edge] = std::abs(normals[face][axis]) >= limit;
  });
  sharp.finish();
}

void clear_cap_points(Mesh &mesh, const Span<int> axes)
{
  const OffsetIndices faces = mesh.faces();
  const Span<int> corner_verts = mesh.corner_verts();
  /* -1: on no face yet, 1: only on caps so far, 0: on another face too. */
  Array<int8_t> state(mesh.verts_num, -1);
  for (const int face : faces.index_range()) {
    const bool cap = std::any_of(
        axes.begin(), axes.end(), [&](const int axis) { return face_in_plane(mesh, face, axis); });
    for (const int vert : corner_verts.slice(faces[face])) {
      if (!cap) {
        state[vert] = 0;
      }
      else if (state[vert] == -1) {
        state[vert] = 1;
      }
    }
  }
  IndexMaskMemory memory;
  const IndexMask cap_points = IndexMask::from_predicate(
      state.index_range(), memory, [&](const int i) { return state[i] == 1; });
  if (cap_points.is_empty()) {
    return;
  }
  bke::MutableAttributeAccessor attributes = mesh.attributes_for_write();
  Vector<std::string> names;
  attributes.foreach_attribute([&](const bke::AttributeIter &iter) {
    if (iter.domain == bke::AttrDomain::Point && iter.name != "position" &&
        !iter.name.startswith("."))
    {
      names.append(iter.name);
    }
  });
  for (const std::string &name : names) {
    bke::GSpanAttributeWriter writer = attributes.lookup_for_write_span(name);
    if (!writer) {
      continue;
    }
    const CPPType &type = writer.span.type();
    type.fill_assign_indices(type.default_value(), writer.span.data(), cap_points);
    writer.finish();
  }
}

bool snap_to_planes(Mesh &mesh, const Span<int> axes, const float tolerance, MeshIssues *issues)
{
  snap_faces_to_planes(mesh, axes, tolerance);
  const Span<float3> positions = mesh.vert_positions();
  const std::optional<Vector<Cell>> cells = read_cells(mesh);
  if (!cells) {
    return false;
  }
  for (const Cell &cell : *cells) {
    const double3 origin(positions[cell[0]]);
    const double volume = math::dot(
        double3(positions[cell[1]]) - origin,
        math::cross(double3(positions[cell[2]]) - origin, double3(positions[cell[3]]) - origin));
    if (!(volume > 0.0)) {
      if (issues) {
        issues->add_cell(positions, cell);
      }
      return false;
    }
  }
  return true;
}

static int3 sorted_triangle(int a, int b, int c)
{
  if (a > b) {
    std::swap(a, b);
  }
  if (b > c) {
    std::swap(b, c);
  }
  if (a > b) {
    std::swap(a, b);
  }
  return int3(a, b, c);
}

const char *check_volume(const Mesh &mesh, MeshIssues *issues)
{
  const std::optional<Vector<Cell>> cells = read_cells(mesh);
  if (!cells || cells->is_empty()) {
    return "Could not mirror the tetrahedra";
  }
  const Span<float3> positions = mesh.vert_positions();
  Map<int3, int> cells_per_face;
  for (const Cell &cell : *cells) {
    const double3 origin(positions[cell[0]]);
    const double volume = math::dot(
        double3(positions[cell[1]]) - origin,
        math::cross(double3(positions[cell[2]]) - origin, double3(positions[cell[3]]) - origin));
    if (!(volume > 0.0)) {
      if (issues) {
        issues->add_cell(positions, cell);
      }
      return "Mirroring produced an inverted tetrahedron";
    }
    for (const int skip : IndexRange(4)) {
      const int3 face = sorted_triangle(
          cell[skip == 0 ? 1 : 0], cell[skip <= 1 ? 2 : 1], cell[skip <= 2 ? 3 : 2]);
      cells_per_face.add_or_modify(
          face, [](int *count) { *count = 1; }, [](int *count) { ++*count; });
    }
  }
  int64_t boundary = 0;
  for (const auto item : cells_per_face.items()) {
    const int count = item.value;
    if (count > 2) {
      if (issues) {
        issues->add_face(positions, Span<int>(&item.key.x, 3));
      }
      return "Mirroring produced overlapping tetrahedra";
    }
    boundary += count == 1;
  }
  const OffsetIndices faces = mesh.faces();
  const Span<int> corner_verts = mesh.corner_verts();
  Set<int3> surface;
  for (const int face : faces.index_range()) {
    const Span<int> verts = corner_verts.slice(faces[face]);
    if (verts.size() != 3) {
      if (issues) {
        issues->add_face(positions, verts);
      }
      return "The mirrored surface doesn't match its tetrahedra";
    }
    const int3 key = sorted_triangle(verts[0], verts[1], verts[2]);
    if (cells_per_face.lookup_default(key, 0) != 1 || !surface.add(key)) {
      if (issues) {
        issues->add_face(positions, verts);
      }
      return "The mirrored surface doesn't match its tetrahedra";
    }
  }
  if (surface.size() != boundary) {
    if (issues) {
      for (const auto item : cells_per_face.items()) {
        if (item.value == 1 && !surface.contains(item.key)) {
          issues->add_face(positions, Span<int>(&item.key.x, 3));
        }
      }
    }
    return "The mirrored surface doesn't cover its tetrahedra";
  }
  return nullptr;
}

}  // namespace blender::tetrahedralize
