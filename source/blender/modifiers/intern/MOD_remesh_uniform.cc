/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup modifiers
 */

#include <algorithm>
#include <cmath>
#include <memory>

#include "BLI_kdtree.hh"
#include "BLI_math_geom.h"
#include "BLI_math_vector.hh"
#include "BLI_set.hh"

#include "BKE_attribute.hh"
#include "BKE_bvhutils.hh"
#include "BKE_lib_id.hh"
#include "BKE_mesh.hh"
#include "BKE_mesh_remesh_voxel.hh"
#include "BKE_modifier.hh"

#include "DNA_modifier_types.h"

#include "bmesh.hh"
#include "bmesh_tools.hh"

#include "MOD_remesh_uniform.hh"

namespace blender {
namespace {

/* Bound both the estimate and actual growth, including long, thin triangles. */
constexpr int max_triangles = 2000000;

struct FreeMesh {
  void operator()(Mesh *mesh) const
  {
    BKE_id_free(nullptr, mesh);
  }
};
using OwnedMesh = std::unique_ptr<Mesh, FreeMesh>;
using OwnedBMesh = std::unique_ptr<BMesh, decltype(&BM_mesh_free)>;

static double3 area_vector(const BMVert *a, const BMVert *b, const BMVert *c)
{
  return math::cross(double3(b->co) - double3(a->co), double3(c->co) - double3(a->co));
}

static void triangulate(BMesh *bm)
{
  BM_mesh_normals_update(bm);
  BM_mesh_triangulate(bm,
                      MOD_TRIANGULATE_QUAD_BEAUTY,
                      MOD_TRIANGULATE_NGON_BEAUTY,
                      4,
                      false,
                      nullptr,
                      nullptr,
                      nullptr);
}

/* Construct only the surface. Importers commonly leave loose geometry, duplicate polygons
 * and nearly coincident, disconnected vertices along what should be a single seam. */
static OwnedBMesh repaired_surface(const Mesh &mesh, const float weld_distance)
{
  BMeshCreateParams create{};
  create.use_toolflags = true;
  OwnedBMesh bm(BM_mesh_create(&bm_mesh_allocsize_default, &create), BM_mesh_free);
  const Span<float3> positions = mesh.vert_positions();
  Array<int> remap(positions.size(), -1);
  KDTree<float3> *tree = kdtree_new<float3>(positions.size());
  for (const int i : positions.index_range()) {
    kdtree_insert(tree, i, positions[i]);
  }
  kdtree_balance(tree);
  kdtree_calc_duplicates_fast(tree, weld_distance, true, remap.data());
  kdtree_free(tree);

  const Span<int> corners = mesh.corner_verts();
  Array<BMVert *> verts(positions.size(), nullptr);
  Vector<BMVert *, 8> polygon;
  Set<int, 8> unique;
  const OffsetIndices faces = mesh.faces();
  for (const int face : faces.index_range()) {
    polygon.clear();
    unique.clear();
    for (const int i : corners.slice(faces[face])) {
      const int index = remap[i] >= 0 ? remap[i] : i;
      if (!unique.add(index)) {
        continue;
      }
      if (!verts[index]) {
        verts[index] = BM_vert_create(bm.get(), positions[index], nullptr, BM_CREATE_NOP);
      }
      polygon.append(verts[index]);
    }
    if (polygon.size() >= 3) {
      BM_face_create_verts(
          bm.get(), polygon.data(), polygon.size(), nullptr, BM_CREATE_NO_DOUBLE, true);
    }
  }

  const VArray<bool> sharp = *mesh.attributes().lookup<bool>("sharp_edge", bke::AttrDomain::Edge);
  if (sharp) {
    for (const int i : mesh.edges().index_range()) {
      if (!sharp[i]) {
        continue;
      }
      const int2 edge = mesh.edges()[i];
      BMVert *a = verts[remap[edge.x] >= 0 ? remap[edge.x] : edge.x];
      BMVert *b = verts[remap[edge.y] >= 0 ? remap[edge.y] : edge.y];
      if (a && b && a != b) {
        if (BMEdge *e = BM_edge_exists(a, b)) {
          BM_elem_flag_disable(e, BM_ELEM_SMOOTH);
        }
      }
    }
  }
  triangulate(bm.get());
  BMIter iter;
  BMFace *f, *f_next;
  BM_ITER_MESH_MUTABLE (f, f_next, &iter, bm.get(), BM_FACES_OF_MESH) {
    BMLoop *l = BM_FACE_FIRST_LOOP(f);
    if (math::length_squared(area_vector(l->v, l->next->v, l->prev->v)) == 0.0) {
      BM_face_kill_loose(bm.get(), f);
    }
  }
  BMVert *v, *v_next;
  BM_ITER_MESH_MUTABLE (v, v_next, &iter, bm.get(), BM_VERTS_OF_MESH) {
    if (!v->e) {
      BM_vert_kill(bm.get(), v);
    }
  }
  BMEdge *e;
  bool has_boundary = false;
  BM_ITER_MESH (e, &iter, bm.get(), BM_EDGES_OF_MESH) {
    const bool boundary = BM_edge_is_boundary(e);
    BM_elem_flag_set(e, BM_ELEM_TAG, boundary);
    has_boundary |= boundary;
  }
  if (has_boundary) {
    BMO_op_callf(bm.get(), 0, "holes_fill edges=%he sides=%i", BM_ELEM_TAG, 0);
    triangulate(bm.get());
  }
  BMO_op_callf(bm.get(), 0, "recalc_face_normals faces=%af");
  BM_mesh_normals_update(bm.get());
  return bm;
}

static bool closed_surface(BMesh *bm)
{
  if (bm->totface < 4) {
    return false;
  }
  BMIter iter;
  BMEdge *edge;
  BM_ITER_MESH (edge, &iter, bm, BM_EDGES_OF_MESH) {
    if (!BM_edge_is_manifold(edge) || !BM_edge_is_contiguous(edge)) {
      return false;
    }
  }
  BMVert *vert;
  BM_ITER_MESH (vert, &iter, bm, BM_VERTS_OF_MESH) {
    if (!BM_vert_is_manifold(vert)) {
      return false;
    }
  }
  BMFace *face;
  BM_ITER_MESH (face, &iter, bm, BM_FACES_OF_MESH) {
    BMLoop *l = BM_FACE_FIRST_LOOP(face);
    if (face->len != 3 || math::length_squared(area_vector(l->v, l->next->v, l->prev->v)) == 0.0) {
      return false;
    }
  }
  return true;
}

/* The 3D triangle test skips coplanar pairs. On a common plane, separating axes are the
 * in-plane normals to the six edges. Allow shared mesh boundaries, but never overlap. */
static bool coplanar_overlap(const double3 a[3],
                             const double3 b[3],
                             const double3 &normal,
                             const bool shared)
{
  const int drop = math::dominant_axis(normal);
  const int x = (drop + 1) % 3, y = (drop + 2) % 3;
  for (int side = 0; side < 2; side++) {
    const double3 *p = side ? b : a;
    const double3 *q = side ? a : b;
    for (int i = 0; i < 3; i++) {
      const double3 edge = p[(i + 1) % 3] - p[i];
      auto orient = [&](const double3 &point) {
        return edge[x] * (point[y] - p[i][y]) - edge[y] * (point[x] - p[i][x]);
      };
      const double sign = orient(p[(i + 2) % 3]) > 0 ? 1.0 : -1.0;
      double furthest = -DBL_MAX;
      for (int j = 0; j < 3; j++) {
        furthest = std::max(furthest, sign * orient(q[j]));
      }
      if (shared ? furthest <= 0.0 : furthest < 0.0) {
        return false;
      }
    }
  }
  return true;
}

static bool intersects(void *userdata, int ia, int ib, int /*thread*/)
{
  if (ia >= ib) {
    return false;
  }
  const auto &tree = *static_cast<const bke::BVHTreeFromMesh *>(userdata);
  const int3 ca = tree.corner_tris[ia], cb = tree.corner_tris[ib];
  const float *a[3], *b[3];
  double3 pa[3], pb[3];
  for (int i = 0; i < 3; i++) {
    a[i] = tree.vert_positions[tree.corner_verts[ca[i]]];
    b[i] = tree.vert_positions[tree.corner_verts[cb[i]]];
    pa[i] = double3(a[i]);
    pb[i] = double3(b[i]);
  }
  const int shared = int(ELEM(a[0], UNPACK3(b))) + int(ELEM(a[1], UNPACK3(b))) +
                     int(ELEM(a[2], UNPACK3(b)));
  const double3 normal = math::cross(pa[1] - pa[0], pa[2] - pa[0]);
  if (math::dot(normal, pb[0] - pa[0]) == 0.0 && math::dot(normal, pb[1] - pa[0]) == 0.0 &&
      math::dot(normal, pb[2] - pa[0]) == 0.0)
  {
    return coplanar_overlap(pa, pb, normal, shared > 0);
  }
  if (shared >= 2) {
    return false;
  }
  float first[3], last[3];
  if (!isect_tri_tri_v3(UNPACK3(a), UNPACK3(b), first, last)) {
    return false;
  }
  return !shared || math::distance_squared(double3(first), double3(last)) >
                        1e-12 * math::distance_squared(pa[0], pa[1]);
}

static bool has_intersections(bke::BVHTreeFromMesh &bvh, Vector<float3> *locations = nullptr)
{
  unsigned int count = 0;
  /* Stop after the first hit in each BVH branch instead of allocating all pairs. */
  BVHTreeOverlap *pairs = BLI_bvhtree_overlap_ex(bvh.tree,
                                                 bvh.tree,
                                                 &count,
                                                 intersects,
                                                 &bvh,
                                                 1,
                                                 BVH_OVERLAP_RETURN_PAIRS |
                                                     BVH_OVERLAP_USE_THREADING);
  if (locations) {
    for (const BVHTreeOverlap &pair : Span(pairs, count)) {
      for (const int face : {pair.indexA, pair.indexB}) {
        for (int i = 0; i < 3; i++) {
          locations->append(bvh.vert_positions[bvh.corner_verts[bvh.corner_tris[face][i]]]);
        }
      }
    }
  }
  MEM_delete(pairs);
  return count != 0;
}

static bool is_feature(const BMEdge *edge)
{
  return !BM_elem_flag_test(edge, BM_ELEM_SMOOTH);
}

static void mark_features(BMesh *bm, const float angle)
{
  BMIter iter;
  BMEdge *e;
  const float cosine = std::cos(angle);
  BM_ITER_MESH (e, &iter, bm, BM_EDGES_OF_MESH) {
    if (math::dot(float3(e->l->f->no), float3(e->l->radial_next->f->no)) <= cosine) {
      BM_elem_flag_disable(e, BM_ELEM_SMOOTH);
    }
  }
}

/* Longest-edge bisection first avoids making a fan of slivers on a large cap. Splitting an
 * edge preserves all other edge handles, including the rest of this sweep's work list. */
static bool split_long_edges(BMesh *bm, const double max_length)
{
  Vector<std::pair<double, BMEdge *>> work;
  BMIter iter;
  BMEdge *e;
  for (;;) {
    work.clear();
    BM_ITER_MESH (e, &iter, bm, BM_EDGES_OF_MESH) {
      const double length_sq = math::distance_squared(double3(e->v1->co), double3(e->v2->co));
      if (length_sq > max_length * max_length) {
        work.append({length_sq, e});
      }
    }
    if (work.is_empty()) {
      return true;
    }
    if (bm->totface + 2 * work.size() > max_triangles) {
      return false;
    }
    std::stable_sort(work.begin(), work.end(), [](auto a, auto b) { return a.first > b.first; });
    for (auto item : work) {
      e = item.second;
      BMFace *faces[2] = {e->l->f, e->l->radial_next->f};
      const float3 midpoint(math::midpoint(double3(e->v1->co), double3(e->v2->co)));
      if (midpoint == float3(e->v1->co) || midpoint == float3(e->v2->co)) {
        return false;
      }
      const bool locked = BM_elem_flag_test(e->v1, BM_ELEM_TAG) &&
                          BM_elem_flag_test(e->v2, BM_ELEM_TAG);
      BMVert *v = BM_edge_split(bm, e, e->v1, nullptr, 0.5f);
      BM_elem_flag_set(v, BM_ELEM_TAG, locked);
      copy_v3_v3(v->co, midpoint);
      for (BMFace *f : faces) {
        BMLoop *l = BM_face_vert_share_loop(f, v);
        BM_face_split(bm, f, l, l->next->next, nullptr, nullptr, false);
      }
    }
  }
}

/* Test the triangles incident to a vertex before a collapse or relaxation step. */
static bool can_move(BMVert *v, const double3 &dest, BMVert *merge_with = nullptr)
{
  BMIter iter;
  BMLoop *l;
  BM_ITER_ELEM (l, &iter, v, BM_LOOPS_OF_VERT) {
    if (l->next->v == merge_with || l->prev->v == merge_with) {
      continue;
    }
    const double3 a(l->next->v->co), b(l->prev->v->co);
    const double3 old = area_vector(v, l->next->v, l->prev->v);
    if (math::dot(old, math::cross(a - dest, b - dest)) <= 0.01 * math::length_squared(old)) {
      return false;
    }
  }
  return true;
}

/* A collapse may remove a smooth vertex or a redundant sample on a straight crease.
 * Retain corners, crease junctions and the link of the edge (the two opposite vertices). */
static bool try_collapse(BMesh *bm, BMEdge *edge, BMVert *kill, const double max_length)
{
  BMVert *keep = BM_edge_other_vert(edge, kill);
  if (BM_elem_flag_test(kill, BM_ELEM_TAG)) {
    return false;
  }
  if (BM_vert_edge_count_is_equal(kill, 3) && BM_vert_edge_count_is_equal(keep, 3)) {
    return false; /* Last four triangles of a tetrahedron. */
  }
  BMVert *opposite_a = edge->l->prev->v, *opposite_b = edge->l->radial_next->prev->v;
  BMVert *crease_neighbor = nullptr;
  BMIter iter;
  BMEdge *e;
  BM_ITER_ELEM (e, &iter, kill, BM_EDGES_OF_VERT) {
    if (e == edge) {
      continue;
    }
    BMVert *v = BM_edge_other_vert(e, kill);
    if ((v != opposite_a && v != opposite_b && BM_edge_exists(v, keep)) ||
        math::distance_squared(double3(v->co), double3(keep->co)) > max_length * max_length)
    {
      return false;
    }
    if (is_feature(e)) {
      if (!is_feature(edge) || crease_neighbor) {
        return false;
      }
      crease_neighbor = v;
    }
  }
  if (is_feature(edge)) {
    if (!crease_neighbor) {
      return false;
    }
    const double3 a = math::normalize(double3(keep->co) - double3(kill->co));
    const double3 b = math::normalize(double3(crease_neighbor->co) - double3(kill->co));
    if (math::dot(a, b) > -0.999) {
      return false;
    }
  }
  if (!can_move(kill, double3(keep->co), keep)) {
    return false;
  }
  BM_edge_collapse(bm, edge, kill, true, true);
  if (crease_neighbor) {
    BM_elem_flag_disable(BM_edge_exists(keep, crease_neighbor), BM_ELEM_SMOOTH);
  }
  return true;
}

static int collapse_short_edges(BMesh *bm, const double target)
{
  BM_mesh_elem_index_ensure(bm, BM_VERT);
  Array<BMVert *> verts(bm->totvert);
  Vector<std::pair<double, int2>> candidates;
  BMIter iter;
  BMVert *v;
  BM_ITER_MESH (v, &iter, bm, BM_VERTS_OF_MESH) {
    verts[BM_elem_index_get(v)] = v;
  }
  BMEdge *e;
  BM_ITER_MESH (e, &iter, bm, BM_EDGES_OF_MESH) {
    const double length_sq = math::distance_squared(double3(e->v1->co), double3(e->v2->co));
    if (length_sq < math::square(0.8 * target)) {
      candidates.append({length_sq, {BM_elem_index_get(e->v1), BM_elem_index_get(e->v2)}});
    }
  }
  std::stable_sort(
      candidates.begin(), candidates.end(), [](auto a, auto b) { return a.first < b.first; });
  int collapsed = 0;
  /* A collapse deletes incident edge handles. Look them up by their surviving endpoints. */
  for (const auto &item : candidates) {
    BMVert *&a = verts[item.second.x], *&b = verts[item.second.y];
    if (!a || !b) {
      continue;
    }
    BMEdge *edge = BM_edge_exists(a, b);
    if (edge && try_collapse(bm, edge, a, target * 4 / 3)) {
      a = nullptr;
      collapsed++;
    }
    else if (edge && try_collapse(bm, edge, b, target * 4 / 3)) {
      b = nullptr;
      collapsed++;
    }
  }
  return collapsed;
}

static void improve_diagonals(BMesh *bm, const double max_length)
{
  BMIter iter;
  BMEdge *e;
  Vector<BMEdge *> edges;
  BM_ITER_MESH (e, &iter, bm, BM_EDGES_OF_MESH) {
    if (!is_feature(e)) {
      edges.append(e);
    }
  }
  for (BMEdge *edge : edges) {
    BMVert *c = edge->l->prev->v, *d = edge->l->radial_next->prev->v;
    if (BM_elem_flag_test(edge->v1, BM_ELEM_TAG) || BM_elem_flag_test(edge->v2, BM_ELEM_TAG)) {
      continue;
    }
    const double new_sq = math::distance_squared(double3(c->co), double3(d->co));
    const double old_sq = math::distance_squared(double3(edge->v1->co), double3(edge->v2->co));
    if (new_sq > max_length * max_length || new_sq > 1.3 * old_sq) {
      continue;
    }
    const int balance = BM_vert_edge_count(edge->v1) + BM_vert_edge_count(edge->v2) -
                        BM_vert_edge_count(c) - BM_vert_edge_count(d);
    if (balance > 2 || (balance >= 0 && new_sq < 0.9 * old_sq)) {
      BM_edge_rotate(bm, edge, false, BM_EDGEROT_CHECK_EXISTS | BM_EDGEROT_CHECK_DEGENERATE);
    }
  }
}

static void relax_vertices(BMesh *bm, bke::BVHTreeFromMesh &surface)
{
  BMIter iter;
  BMVert *v;
  BM_ITER_MESH (v, &iter, bm, BM_VERTS_OF_MESH) {
    BMIter edges;
    if (BM_elem_flag_test(v, BM_ELEM_TAG)) {
      continue;
    }
    BMEdge *e;
    double3 sum(0);
    int count = 0;
    BM_ITER_ELEM (e, &edges, v, BM_EDGES_OF_VERT) {
      if (is_feature(e)) {
        count = 0;
        break;
      }
      sum += double3(BM_edge_other_vert(e, v)->co) - double3(v->co);
      count++;
    }
    if (!count) {
      continue;
    }
    const float3 candidate(double3(v->co) + (0.55 / count) * sum);
    BVHTreeNearest nearest{};
    nearest.index = -1;
    nearest.dist_sq = FLT_MAX;
    BLI_bvhtree_find_nearest(
        surface.tree, candidate, &nearest, surface.nearest_callback, &surface);
    if (nearest.index >= 0 && can_move(v, double3(nearest.co))) {
      copy_v3_v3(v->co, nearest.co);
    }
  }
}

/* A local change can be legal in its one-ring and still cross another sheet, e.g. an ear
 * or eyelid. Restart from the reference surface and retain samples near those collisions. */
static void protect_thin_regions(BMesh *bm, const Span<float3> locations, const float radius)
{
  if (locations.is_empty()) {
    BM_mesh_elem_hflag_disable_all(bm, BM_VERT, BM_ELEM_TAG, false);
    return;
  }
  KDTree<float3> *tree = kdtree_new<float3>(locations.size());
  for (const int i : locations.index_range()) {
    kdtree_insert(tree, i, locations[i]);
  }
  kdtree_balance(tree);
  BMIter iter;
  BMVert *v;
  BM_ITER_MESH (v, &iter, bm, BM_VERTS_OF_MESH) {
    KDTreeNearest<float3> nearest;
    kdtree_find_nearest(tree, float3(v->co), &nearest);
    BM_elem_flag_set(v, BM_ELEM_TAG, nearest.dist < radius);
  }
  kdtree_free(tree);
}

static OwnedMesh regularize(OwnedBMesh &bm,
                            const Mesh &reference,
                            const RemeshModifierData &settings,
                            bool &too_dense)
{
  if (!closed_surface(bm.get())) {
    return {};
  }
  bke::BVHTreeFromMesh bvh = reference.bvh_corner_tris();
  if (has_intersections(bvh)) {
    return {};
  }
  const float target = settings.target_edge_length;
  Vector<float3> collisions;
  for (int retry = 0; retry < 3; retry++) {
    if (retry) {
      BMeshCreateParams create{};
      BMeshFromMeshParams convert{};
      convert.calc_face_normal = true;
      bm.reset(BKE_mesh_to_bmesh_ex(&reference, &create, &convert));
    }
    protect_thin_regions(bm.get(), collisions, (1 + retry) * target);
    mark_features(bm.get(), settings.feature_angle);
    for (int pass = 0; pass < 12; pass++) {
      if (!split_long_edges(bm.get(), double(target) * 4 / 3)) {
        too_dense = true;
        return {};
      }
      const int collapsed = collapse_short_edges(bm.get(), target);
      improve_diagonals(bm.get(), double(target) * 4 / 3);
      relax_vertices(bm.get(), bvh);
      if (pass >= 4 && collapsed < std::max(1, bm->totvert / 100)) {
        break;
      }
    }
    if (!closed_surface(bm.get())) {
      break;
    }
    OwnedMesh result(BKE_mesh_from_bmesh_for_eval_nomain(bm.get(), nullptr, &reference));
    bke::BVHTreeFromMesh output_bvh = result->bvh_corner_tris();
    if (!has_intersections(output_bvh, &collisions)) {
      return result;
    }
  }
  return {};
}

}  // namespace

Mesh *remesh_uniform_triangles(const Mesh &mesh,
                               RemeshModifierData &settings,
                               const ModifierEvalContext &ctx)
{
  auto fail = [&](const char *message) -> Mesh * {
    BKE_modifier_set_error(ctx.object, &settings.modifier, "%s", message);
    return nullptr;
  };
  const float target = settings.target_edge_length;
  if (!(target > 0.0f) || !std::isfinite(target)) {
    return fail("Target Edge Length must be greater than zero");
  }
  if (mesh.faces_num == 0) {
    return fail("A surface enclosing a volume is required");
  }
  for (const float3 &co : mesh.vert_positions()) {
    if (!std::isfinite(co.x) || !std::isfinite(co.y) || !std::isfinite(co.z)) {
      return fail("The input contains non-finite vertex positions");
    }
  }

  const char *too_dense =
      "Triangle resolution is too high for this mesh. Increase Target Edge Length";
  const char *no_volume =
      "Could not recover a closed volume. Check for flat sheets or try a different Target Edge "
      "Length";
  OwnedBMesh bm = repaired_surface(mesh, target * 0.0001f);
  if (!bm->totface) {
    return fail(no_volume);
  }
  OwnedMesh reference(BKE_mesh_from_bmesh_for_eval_nomain(bm.get(), nullptr, &mesh));
  double area = 0;
  BMIter iter;
  BMFace *face;
  BM_ITER_MESH (face, &iter, bm.get(), BM_FACES_OF_MESH) {
    BMLoop *l = BM_FACE_FIRST_LOOP(face);
    area += 0.5 * math::length(area_vector(l->v, l->next->v, l->prev->v));
  }
  if (area / (0.4330127 * double(target) * target) > max_triangles) {
    return fail(too_dense);
  }
  bool over_budget = false;
  if (OwnedMesh result = regularize(bm, *reference, settings, over_budget)) {
    return result.release();
  }
  if (over_budget) {
    return fail(too_dense);
  }
  /* For non-manifold junctions or intersecting sheets, sample the exterior in units of
   * target length. If the zero isosurface pinches, retry a fifth of a voxel farther out. */
  const float3 origin = reference->vert_positions().first();
  for (float3 &p : reference->vert_positions_for_write()) {
    p = float3((double3(p) - double3(origin)) / double(target));
    if (math::reduce_max(math::abs(p)) > 1e8f) {
      return fail(too_dense);
    }
  }
  reference->tag_positions_changed();
  for (const float offset : {0.0f, 0.08f}) {
    OwnedMesh exterior(
        BKE_mesh_remesh_voxel(reference.get(), 0.4f, 0, offset, ctx.object, &settings.modifier));
    if (!exterior || !exterior->faces_num) {
      continue;
    }
    for (float3 &p : exterior->vert_positions_for_write()) {
      p = float3(double3(origin) + double3(p) * double(target));
    }
    exterior->tag_positions_changed();
    bm = repaired_surface(*exterior, target * 0.0001f);
    OwnedMesh repaired(BKE_mesh_from_bmesh_for_eval_nomain(bm.get(), nullptr, &mesh));
    if (OwnedMesh result = regularize(bm, *repaired, settings, over_budget)) {
      return result.release();
    }
    if (over_budget) {
      return fail(too_dense);
    }
  }
  return fail(no_volume);
}

}  // namespace blender
