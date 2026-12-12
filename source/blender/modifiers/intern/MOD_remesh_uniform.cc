/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup modifiers
 */

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <memory>
#include <numeric>
#include <string>

#include "BLI_disjoint_set.hh"
#include "BLI_hash_c.hh"
#include "BLI_index_mask.hh"
#include "BLI_kdtree.hh"
#include "BLI_map.hh"
#include "BLI_math_geom_c.hh"
#include "BLI_math_vector.hh"
#include "BLI_set.hh"

#include "BKE_attribute.hh"
#include "BKE_bvhutils.hh"
#include "BKE_customdata.hh"
#include "BKE_deform.hh"
#include "BKE_lib_id.hh"
#include "BKE_mesh.hh"
#include "BKE_mesh_remesh_voxel.hh"
#include "BKE_modifier.hh"

#include "DNA_modifier_types.h"

#include "bmesh.hh"
#include "bmesh_tools.hh"

#include "MOD_remesh_uniform.hh"
#include "MOD_mesh_intersections.hh"
#include "MOD_tetrahedralize.hh"

namespace blender {
namespace {

/* Bound both the estimate and actual growth, including long, thin triangles. */
constexpr int max_triangles = 2000000;
constexpr double split_ratio = 1.25;
constexpr double collapse_ratio = 0.8;
/* Treat floating-point noise from consecutive splits as a straight line. */
constexpr double straight_cosine = 0.9999999;
constexpr char cap_id_attribute[] = ".remesh_cap_id";
constexpr char wall_attribute[] = ".remesh_source_wall";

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

static void triangulate(BMesh *bm, int &cap_count)
{
  /* Face data follows descendants through triangulation, edge bisection and repair retries. */
  BMIter iter;
  BMFace *face;
  int offset = CustomData_get_offset_named(&bm->pdata, CD_PROP_INT32, cap_id_attribute);
  BM_ITER_MESH (face, &iter, bm, BM_FACES_OF_MESH) {
    if (face->len > 4) {
      if (offset == -1) {
        BM_data_layer_add_named(bm, &bm->pdata, CD_PROP_INT32, cap_id_attribute);
        offset = CustomData_get_offset_named(&bm->pdata, CD_PROP_INT32, cap_id_attribute);
      }
      BM_ELEM_CD_SET_INT(face, offset, ++cap_count);
    }
  }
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

/* Order points by position. Finite points that compare equal differ at most in the sign of
 * a zero coordinate. */
static bool position_less(const float3 &a, const float3 &b)
{
  for (int axis = 0; axis < 3; axis++) {
    if (a[axis] != b[axis]) {
      return a[axis] < b[axis];
    }
  }
  for (int axis = 0; axis < 3; axis++) {
    if (std::signbit(a[axis]) != std::signbit(b[axis])) {
      return std::signbit(a[axis]);
    }
  }
  return false;
}

/* Sorting by coordinates alone would sweep across the mesh in one direction, and on a
 * regular surface every pass would break its many ties in length the same way. On the
 * 40-sided barrel in the tests, Conform then failed at most sizes near 0.6. Visit the
 * points in an order that is hashed from their positions instead. */
static uint32_t position_key(const float3 &position)
{
  uint32_t bits[3];
  memcpy(bits, &position, sizeof(bits));
  return BLI_hash_int_3d(bits[0], bits[1], bits[2]);
}

/* Only share a domain between open components when repairing split seams for a volume.
 * Separate sheets must never weld or project onto one another. */
struct SourceWalls {
  Array<int> points;
  Array<int> faces;
  int count = 0;

  SourceWalls(const Mesh &mesh, const bool fill_holes)
      : points(mesh.verts_num), faces(mesh.faces_num)
  {
    DisjointSet<int> sets(mesh.verts_num);
    Array<int> uses(mesh.edges_num, 0);
    const Span<int> corners = mesh.corner_verts();
    const Span<int> edges = mesh.corner_edges();
    const OffsetIndices polygons = mesh.faces();
    for (const int index : polygons.index_range()) {
      const IndexRange face = polygons[index];
      for (const int corner : face) {
        sets.join(corners[face.start()], corners[corner]);
        uses[edges[corner]]++;
      }
    }
    Set<int> open;
    for (const int i : uses.index_range()) {
      if (fill_holes && uses[i] != 0 && uses[i] != 2) {
        open.add(sets.find_root(mesh.edges()[i].x));
      }
    }
    Map<int, int> groups;
    if (!open.is_empty()) {
      groups.add(-1, count++);
    }
    points.fill(-1);
    for (const int face : polygons.index_range()) {
      const int root = sets.find_root(corners[polygons[face].start()]);
      const int group = groups.lookup_or_add(open.contains(root) ? -1 : root, count);
      count = groups.size();
      faces[face] = group;
      for (const int v : corners.slice(polygons[face])) {
        points[v] = group;
      }
    }
  }
};

/* Construct only the surface. Importers commonly leave loose geometry, duplicate polygons
 * and nearly coincident, disconnected vertices along what should be a single seam.
 *
 * Every later step visits elements in mesh order, and the result depends on that order.
 * Build in an order given by the surface alone, so that the same surface gives the same
 * triangles however its points and faces are numbered. Some primitives, such as the UV
 * sphere, number their faces differently each time they are added. */
static OwnedBMesh repaired_surface(const Mesh &mesh,
                                   const float weld_distance,
                                   const SourceWalls *walls = nullptr,
                                   const bool fill_holes = true)
{
  BMeshCreateParams create{};
  create.use_toolflags = true;
  OwnedBMesh bm(BM_mesh_create(&bm_mesh_allocsize_default, &create), BM_mesh_free);
  const Span<float3> positions = mesh.vert_positions();
  Array<int> point_order(positions.size());
  std::iota(point_order.begin(), point_order.end(), 0);
  Array<uint32_t> keys(positions.size());
  for (const int i : positions.index_range()) {
    keys[i] = position_key(positions[i]);
  }
  std::sort(point_order.begin(), point_order.end(), [&](const int a, const int b) {
    return keys[a] != keys[b] ? keys[a] < keys[b] : position_less(positions[a], positions[b]);
  });
  /* Welding keeps the first point of each cluster, so number the tree in this order. */
  Array<int> remap(positions.size(), -1);
  if (fill_holes) {
    Array<Vector<int>> groups(walls ? walls->count : 1);
    for (const int i : point_order.index_range()) {
      const int group = walls ? walls->points[point_order[i]] : 0;
      if (group >= 0) {
        groups[group].append(i);
      }
    }
    for (const Vector<int> &group : groups) {
      KDTree<float3> *tree = kdtree_new<float3>(group.size());
      Array<int> duplicates(group.size(), -1);
      for (const int j : group.index_range()) {
        kdtree_insert(tree, j, positions[point_order[group[j]]]);
      }
      kdtree_balance(tree);
      kdtree_calc_duplicates_fast(tree, weld_distance, true, duplicates.data());
      kdtree_free(tree);
      for (const int j : group.index_range()) {
        if (duplicates[j] >= 0) {
          remap[group[j]] = group[duplicates[j]];
        }
      }
    }
  }
  /* The ID, in that order, of the point that each input vertex is welded to. */
  Array<int> point_ids(positions.size());
  for (const int i : point_order.index_range()) {
    point_ids[point_order[i]] = remap[i] >= 0 ? remap[i] : i;
  }

  /* Start each polygon at its lowest ID, keeping its winding, then sort the polygons. */
  const Span<int> corners = mesh.corner_verts();
  const OffsetIndices faces = mesh.faces();
  Vector<int> ids;
  Vector<IndexRange> polygons;
  Set<int, 8> unique;
  for (const int face : faces.index_range()) {
    unique.clear();
    const int start = ids.size();
    for (const int vert : corners.slice(faces[face])) {
      if (unique.add(point_ids[vert])) {
        ids.append(point_ids[vert]);
      }
    }
    if (ids.size() - start < 3) {
      ids.resize(start);
      continue;
    }
    std::rotate(ids.begin() + start, std::min_element(ids.begin() + start, ids.end()), ids.end());
    polygons.append(IndexRange::from_begin_end(start, ids.size()));
  }
  const Span<int> polygon_ids = ids;
  std::sort(polygons.begin(), polygons.end(), [&](const IndexRange a, const IndexRange b) {
    const Span<int> x = polygon_ids.slice(a), y = polygon_ids.slice(b);
    return std::lexicographical_compare(x.begin(), x.end(), y.begin(), y.end());
  });

  Array<BMVert *> verts(positions.size(), nullptr);
  Vector<BMVert *, 8> polygon;
  if (walls && walls->count > 1) {
    BM_data_layer_add_named(bm.get(), &bm->pdata, CD_PROP_INT32, wall_attribute);
  }
  const int wall_offset = CustomData_get_offset_named(&bm->pdata, CD_PROP_INT32, wall_attribute);
  for (const IndexRange range : polygons) {
    polygon.clear();
    for (const int id : polygon_ids.slice(range)) {
      if (!verts[id]) {
        verts[id] = BM_vert_create(bm.get(), positions[point_order[id]], nullptr, BM_CREATE_NOP);
      }
      polygon.append(verts[id]);
    }
    BMFace *f = BM_face_create_verts(
        bm.get(), polygon.data(), polygon.size(), nullptr, BM_CREATE_NO_DOUBLE, true);
    if (f && wall_offset >= 0) {
      BM_ELEM_CD_SET_INT(f, wall_offset, walls->points[point_order[ids[range.start()]]]);
    }
  }

  const VArray<bool> sharp = *mesh.attributes().lookup<bool>("sharp_edge", bke::AttrDomain::Edge);
  if (sharp) {
    for (const int i : mesh.edges().index_range()) {
      if (!sharp[i]) {
        continue;
      }
      const int2 edge = mesh.edges()[i];
      BMVert *a = verts[point_ids[edge.x]];
      BMVert *b = verts[point_ids[edge.y]];
      if (a && b && a != b) {
        if (BMEdge *e = BM_edge_exists(a, b)) {
          BM_elem_flag_disable(e, BM_ELEM_SMOOTH);
        }
      }
    }
  }
  int cap_count = 0;
  triangulate(bm.get(), cap_count);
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
  if (fill_holes && has_boundary) {
    BMO_op_callf(bm.get(), 0, "holes_fill edges=%he sides=%i", BM_ELEM_TAG, 0);
    triangulate(bm.get(), cap_count);
  }
  if (fill_holes || !has_boundary) {
    BMO_op_callf(bm.get(), 0, "recalc_face_normals faces=%af");
  }
  BM_mesh_normals_update(bm.get());
  return bm;
}

static bool valid_surface(BMesh *bm, const bool closed)
{
  if (bm->totface < (closed ? 4 : 1)) {
    return false;
  }
  BMIter iter;
  BMEdge *edge;
  BM_ITER_MESH (edge, &iter, bm, BM_EDGES_OF_MESH) {
    if (!closed && BM_edge_is_boundary(edge)) {
      continue;
    }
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

using modifier::Triangle;
using modifier::triangles_intersect;

static bool intersects(void *userdata, int ia, int ib, int /*thread*/)
{
  if (ia >= ib) {
    return false;
  }
  const auto &tree = *static_cast<const bke::BVHTreeFromMesh *>(userdata);
  Triangle a, b;
  for (int i = 0; i < 3; i++) {
    a[i] = tree.vert_positions[tree.corner_verts[tree.corner_tris[ia][i]]];
    b[i] = tree.vert_positions[tree.corner_verts[tree.corner_tris[ib][i]]];
  }
  return triangles_intersect(a, b);
}

/* Any triangle touching a proposed face has its first vertex within one maximum edge length
 * of that face. Search the initial vertex locations, accounting for movement since indexing. */
class LocalSurface {
  KDTree<double3> *tree_;
  Vector<BMVert *> vertices_;
  Set<BMVert *> removed_;
  Map<BMVert *, double3> moved_from_;
  double max_movement_ = 0.0;
  double max_edge_;

 public:
  LocalSurface(BMesh *bm, double max_edge) : tree_(kdtree_new<double3>(bm->totvert))
  {
    BMIter iter;
    BMEdge *e;
    double max_sq = math::square(max_edge);
    BM_ITER_MESH (e, &iter, bm, BM_EDGES_OF_MESH) {
      max_sq = std::max(max_sq, math::distance_squared(double3(e->v1->co), double3(e->v2->co)));
    }
    max_edge_ = std::sqrt(max_sq);
    BMVert *v;
    BM_ITER_MESH (v, &iter, bm, BM_VERTS_OF_MESH) {
      kdtree_insert(tree_, vertices_.size(), double3(v->co));
      vertices_.append(v);
    }
    kdtree_balance(tree_);
  }

  ~LocalSurface()
  {
    kdtree_free(tree_);
  }

  void remove(BMVert *v)
  {
    removed_.add(v);
  }

  void record_move(BMVert *v, const double3 &old_position)
  {
    const double3 &original = moved_from_.lookup_or_add(v, old_position);
    max_movement_ = std::max(max_movement_, math::distance(double3(v->co), original));
  }

  bool can_replace(Span<BMFace *> old_faces, Span<Triangle> triangles) const
  {
    for (const int i : triangles.index_range()) {
      const Triangle &tri = triangles[i];
      for (const Triangle &other : triangles.take_front(i)) {
        if (triangles_intersect(tri, other)) {
          return false;
        }
      }
      const double3 center = (double3(tri[0]) + double3(tri[1]) + double3(tri[2])) / 3.0;
      double radius_sq = 0.0;
      for (const float *p : tri) {
        radius_sq = std::max(radius_sq, math::distance_squared(center, double3(p)));
      }
      bool collision = false;
      kdtree_range_search_cb(
          tree_,
          center,
          (max_edge_ + max_movement_ + std::sqrt(radius_sq)) * 1.000001,
          [&](int index, const double3 &, double) {
            BMVert *v = vertices_[index];
            if (!removed_.contains(v)) {
              BMIter iter;
              BMFace *face;
              BM_ITER_ELEM (face, &iter, v, BM_FACES_OF_VERT) {
                const BMLoop *l = BM_FACE_FIRST_LOOP(face);
                if (l->v == v && !old_faces.contains(face) &&
                    triangles_intersect(tri, {v->co, l->next->v->co, l->prev->v->co}))
                {
                  collision = true;
                  return false;
                }
              }
            }
            return true;
          });
      if (collision) {
        return false;
      }
    }
    return true;
  }
};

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

static void mark_features(BMesh *bm, const float angle, const bool preserve_features)
{
  BMIter iter;
  BMEdge *e;
  const float cosine = std::cos(angle);
  BM_ITER_MESH (e, &iter, bm, BM_EDGES_OF_MESH) {
    /* Edge tags distinguish immutable outlines and authored creases from geometric detail.
     * BMesh copies them to both children on split. Vertex tags are collision locks. */
    const bool boundary = BM_edge_is_boundary(e);
    const bool authored = is_feature(e);
    if (boundary || math::dot(float3(e->l->f->no), float3(e->l->radial_next->f->no)) <= cosine) {
      BM_elem_flag_disable(e, BM_ELEM_SMOOTH);
    }
    BM_elem_flag_set(e, BM_ELEM_TAG, boundary || authored || (preserve_features && is_feature(e)));
  }
}

struct CapSizing {
  int offset = -1;
  Vector<double> factors;
  bool protect_interior = false;

  double edge_factor(const BMEdge *edge) const
  {
    if (factors.is_empty()) {
      return 1.0;
    }
    const BMLoop *l = edge->l;
    return std::min(factors[BM_ELEM_CD_GET_INT(l->f, offset)],
                    factors[BM_ELEM_CD_GET_INT(l->radial_next->f, offset)]);
  }

  bool can_relax_split(const BMEdge *edge) const
  {
    if (factors.is_empty() || protect_interior || is_feature(edge)) {
      return false;
    }
    const BMLoop *a = edge->l, *b = a->radial_next;
    const int id = BM_ELEM_CD_GET_INT(a->f, offset);
    return factors[id] < 1.0 && id == BM_ELEM_CD_GET_INT(b->f, offset);
  }

  /* Try redistributing the interior while retaining protected rim vertices. The resulting
   * shell is intersection-tested, and the last repair attempt keeps all collision locks. */
  void relax_cap_interiors(BMesh *bm) const
  {
    if (factors.is_empty() || protect_interior) {
      return;
    }
    BMIter iter;
    BMVert *v;
    BM_ITER_MESH (v, &iter, bm, BM_VERTS_OF_MESH) {
      if (!BM_elem_flag_test(v, BM_ELEM_TAG)) {
        continue;
      }
      BMIter edges;
      BMEdge *e;
      BM_ITER_ELEM (e, &edges, v, BM_EDGES_OF_VERT) {
        if (!can_relax_split(e)) {
          break;
        }
      }
      if (!e) {
        BM_elem_flag_disable(v, BM_ELEM_TAG);
      }
    }
  }
};

/* Learn the spacing from triangles that survived the base remesh. A dense input loop may
 * coarsen substantially, or its adjoining detail may keep it much finer than Base Size. */
static CapSizing measure_cap_spacing(BMesh *bm, const double base, const double minimum)
{
  CapSizing sizing;
  sizing.offset = CustomData_get_offset_named(&bm->pdata, CD_PROP_INT32, cap_id_attribute);
  if (sizing.offset == -1) {
    return sizing;
  }
  struct Cap {
    Vector<double> neighbors_sq;
    double area = 0.0;
    double longest_sq = 0.0;
  };
  Vector<Cap> caps;
  BMIter iter;
  BMFace *face;
  BM_ITER_MESH (face, &iter, bm, BM_FACES_OF_MESH) {
    const int id = BM_ELEM_CD_GET_INT(face, sizing.offset);
    if (id == 0) {
      continue;
    }
    if (id >= caps.size()) {
      caps.resize(id + 1);
    }
    Cap &cap = caps[id];
    const BMLoop *l = BM_FACE_FIRST_LOOP(face);
    cap.area += 0.5 * math::length(area_vector(l->v, l->next->v, l->prev->v));
    for (int i = 0; i < 3; i++, l = l->next) {
      cap.longest_sq = std::max(
          cap.longest_sq, math::distance_squared(double3(l->v->co), double3(l->next->v->co)));
      const BMLoop *neighbor = l->radial_next;
      if (BM_ELEM_CD_GET_INT(neighbor->f, sizing.offset) == id) {
        continue;
      }
      for (int j = 0; j < 3; j++, neighbor = neighbor->next) {
        cap.neighbors_sq.append(
            math::distance_squared(double3(neighbor->v->co), double3(neighbor->next->v->co)));
      }
    }
  }
  double estimated_faces = 0.0;
  for (const int id : caps.index_range()) {
    MutableSpan<double> lengths = caps[id].neighbors_sq;
    if (lengths.is_empty()) {
      continue;
    }
    double *median = lengths.begin() + lengths.size() / 2;
    std::nth_element(lengths.begin(), median, lengths.end());
    const double spacing = std::max(std::sqrt(*median), 1.25 * minimum);
    if (spacing < 0.8 * base && caps[id].longest_sq > math::square(spacing * 4 / 3)) {
      if (sizing.factors.is_empty()) {
        sizing.factors.resize(caps.size(), 1.0);
      }
      sizing.factors[id] = spacing / base;
      estimated_faces += caps[id].area / ((std::sqrt(3.0) / 4.0) * math::square(spacing));
    }
  }
  /* A few densely sampled neighbors must not spend the mesh's entire budget on one cap. */
  const int available = std::max(1, max_triangles - bm->totface);
  if (estimated_faces > available) {
    const double scale = std::sqrt(estimated_faces / available);
    for (double &factor : sizing.factors) {
      factor = std::min(1.0, factor * scale);
    }
  }
  return sizing;
}

/* Longest-edge bisection first avoids making a fan of slivers on a large cap. Splitting an
 * edge preserves all other edge handles, including the rest of this sweep's work list. */
static bool split_long_edges(BMesh *bm, const double max_length, CapSizing &sizing)
{
  Vector<std::pair<double, BMEdge *>> work;
  BMIter iter;
  BMEdge *e;
  for (;;) {
    work.clear();
    BM_ITER_MESH (e, &iter, bm, BM_EDGES_OF_MESH) {
      const double length_sq = math::distance_squared(double3(e->v1->co), double3(e->v2->co));
      if (length_sq > math::square(max_length * sizing.edge_factor(e))) {
        work.append({length_sq, e});
      }
    }
    if (work.is_empty()) {
      return true;
    }
    if (bm->totface + 2 * work.size() > max_triangles) {
      if (!sizing.factors.is_empty()) {
        sizing.factors.clear();
        continue;
      }
      return false;
    }
    std::stable_sort(work.begin(), work.end(), [](auto a, auto b) { return a.first > b.first; });
    for (auto item : work) {
      e = item.second;
      BMFace *faces[2] = {e->l->f, e->l->radial_next->f};
      /* Off-center splits break the repeating right-triangle grid on planar quads. */
      double fraction = 0.46;
      if (is_feature(e)) {
        /* Divide the desired number of intervals between the children. Pure bisection
         * restricts an isolated ridge to powers of two, even when it needs five segments. */
        const double target = max_length * sizing.edge_factor(e) / split_ratio;
        const double segments = std::max(2.0, std::round(std::sqrt(item.first) / target));
        fraction = std::floor(segments / 2.0) / segments;
      }
      const float3 split_point(math::interpolate(double3(e->v1->co), double3(e->v2->co), fraction));
      if (split_point == float3(e->v1->co) || split_point == float3(e->v2->co)) {
        return false;
      }
      const bool locked = BM_elem_flag_test(e->v1, BM_ELEM_TAG) &&
                          BM_elem_flag_test(e->v2, BM_ELEM_TAG) && !sizing.can_relax_split(e);
      const int face_count = BM_edge_is_boundary(e) ? 1 : 2;
      BMVert *v = BM_edge_split(bm, e, e->v1, nullptr, float(fraction));
      BM_elem_flag_set(v, BM_ELEM_TAG, locked);
      copy_v3_v3(v->co, split_point);
      for (int i = 0; i < face_count; i++) {
        BMFace *f = faces[i];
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
static bool try_collapse(BMesh *bm,
                         BMEdge *edge,
                         BMVert *kill,
                         const double max_length,
                         LocalSurface *surface,
                         const bool merge_close_features = false)
{
  BMVert *keep = BM_edge_other_vert(edge, kill);
  if (BM_elem_flag_test(kill, BM_ELEM_TAG) ||
      (merge_close_features && BM_elem_flag_test(edge, BM_ELEM_TAG)))
  {
    return false;
  }
  if (BM_vert_edge_count_is_equal(kill, 3) && BM_vert_edge_count_is_equal(keep, 3)) {
    return false; /* Last four triangles of a tetrahedron. */
  }
  BMVert *opposite_a = edge->l->prev->v, *opposite_b = edge->l->radial_next->prev->v;
  Vector<BMVert *, 4> crease_neighbors;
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
      if (BM_elem_flag_test(e, BM_ELEM_TAG) != BM_elem_flag_test(edge, BM_ELEM_TAG) ||
          BM_edge_is_boundary(e) != BM_edge_is_boundary(edge))
      {
        return false;
      }
      if (!merge_close_features && (!is_feature(edge) || !crease_neighbors.is_empty())) {
        return false;
      }
      crease_neighbors.append(v);
    }
  }
  if (is_feature(edge) && !merge_close_features) {
    if (crease_neighbors.is_empty()) {
      return false;
    }
    const double3 a = math::normalize(double3(keep->co) - double3(kill->co));
    const double3 b = math::normalize(double3(crease_neighbors[0]->co) - double3(kill->co));
    if (math::dot(a, b) > -straight_cosine) {
      return false;
    }
  }
  if (!can_move(kill, double3(keep->co), keep)) {
    return false;
  }
  if (surface) {
    Vector<BMFace *, 8> old_faces;
    Vector<Triangle, 8> changed;
    BMLoop *l;
    BM_ITER_ELEM (l, &iter, kill, BM_LOOPS_OF_VERT) {
      old_faces.append(l->f);
      if (l->next->v != keep && l->prev->v != keep) {
        changed.append({keep->co, l->next->v->co, l->prev->v->co});
      }
    }
    if (!surface->can_replace(old_faces, changed)) {
      return false;
    }
    surface->remove(kill);
  }
  const bool protected_edge = BM_elem_flag_test(edge, BM_ELEM_TAG);
  BM_edge_collapse(bm, edge, kill, true, true);
  for (BMVert *neighbor : crease_neighbors) {
    BMEdge *replacement = BM_edge_exists(keep, neighbor);
    BM_elem_flag_disable(replacement, BM_ELEM_SMOOTH);
    if (protected_edge) {
      BM_elem_flag_enable(replacement, BM_ELEM_TAG);
    }
  }
  return true;
}

/* Express both edge length and triangle area in the units of the size control. For an
 * equilateral triangle this is exactly its squared edge length. The area term also catches
 * slivers whose three edges are individually long enough. */
static double triangle_size_squared(const BMVert *a, const BMVert *b, const BMVert *c)
{
  const double3 ab = double3(b->co) - double3(a->co);
  const double3 ac = double3(c->co) - double3(a->co);
  return std::min({math::length_squared(ab),
                   math::length_squared(ac),
                   math::distance_squared(double3(b->co), double3(c->co)),
                   (2.0 / std::sqrt(3.0)) * math::length(math::cross(ab, ac))});
}

struct SizeStats {
  int undersized = 0;
  double smallest_sq = DBL_MAX;
};

static SizeStats measure_faces(BMesh *bm, const double min_size_sq)
{
  SizeStats stats;
  BMFace *face;
  BMIter iter;
  BM_ITER_MESH (face, &iter, bm, BM_FACES_OF_MESH) {
    const BMLoop *l = BM_FACE_FIRST_LOOP(face);
    const double size_sq = triangle_size_squared(l->v, l->next->v, l->prev->v);
    stats.undersized += size_sq < min_size_sq;
    stats.smallest_sq = std::min(stats.smallest_sq, size_sq);
  }
  return stats;
}

static BMEdge *shortest_sliver_edge(BMFace *face, const double min_area_vector_sq)
{
  const BMLoop *l = BM_FACE_FIRST_LOOP(face);
  if (math::length_squared(area_vector(l->v, l->next->v, l->prev->v)) < min_area_vector_sq) {
    return BM_face_find_shortest_loop(face)->e;
  }
  return nullptr;
}

/* Bound the off-surface displacement at a crease junction and the deviation of its feature
 * branches as they are redirected to the surviving endpoint. */
static double feature_collapse_error(BMEdge *edge, BMVert *kill)
{
  const double3 p(kill->co), q(BM_edge_other_vert(edge, kill)->co);
  double error = 0;
  BMIter iter;
  BMLoop *l;
  BM_ITER_ELEM (l, &iter, kill, BM_LOOPS_OF_VERT) {
    const double3 normal = math::normalize(area_vector(kill, l->next->v, l->prev->v));
    error = std::max(error, std::abs(math::dot(q - p, normal)));
    if (l->e != edge && is_feature(l->e)) {
      const double3 segment = double3(l->next->v->co) - q;
      const double t = std::clamp(
          math::dot(p - q, segment) / math::length_squared(segment), 0.0, 1.0);
      error = std::max(error, math::distance(p, q + t * segment));
    }
  }
  return error;
}

static int collapse_short_edges(BMesh *bm,
                                const double short_length,
                                const double max_length,
                                const double feature_tolerance,
                                LocalSurface *surface,
                                const CapSizing &sizing,
                                const bool minimum_pass)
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
  const double short_sq = math::square(short_length);
  const double min_area_vector_sq = 0.75 * math::square(short_sq);
  Set<BMEdge *> sliver_edges;
  if (surface && minimum_pass) {
    BMFace *face;
    BM_ITER_MESH (face, &iter, bm, BM_FACES_OF_MESH) {
      if (BMEdge *edge = shortest_sliver_edge(face, min_area_vector_sq)) {
        sliver_edges.add(edge);
      }
    }
  }
  BM_ITER_MESH (e, &iter, bm, BM_EDGES_OF_MESH) {
    const double length_sq = math::distance_squared(double3(e->v1->co), double3(e->v2->co));
    const double threshold_sq = surface && minimum_pass ?
                                    short_sq :
                                    math::square(short_length * sizing.edge_factor(e));
    if (length_sq < threshold_sq || (surface && sliver_edges.contains(e))) {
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
    if (!edge) {
      continue;
    }
    /* An earlier collapse may already have removed the sliver that nominated this edge. */
    if (item.first >= short_sq && shortest_sliver_edge(edge->l->f, min_area_vector_sq) != edge &&
        shortest_sliver_edge(edge->l->radial_next->f, min_area_vector_sq) != edge)
    {
      continue;
    }
    const double local_max = std::max(max_length * sizing.edge_factor(edge),
                                      surface && minimum_pass ? 1.75 * short_length : 0.0);
    if (try_collapse(bm, edge, a, local_max, surface)) {
      a = nullptr;
      collapsed++;
    }
    else if (try_collapse(bm, edge, b, local_max, surface)) {
      b = nullptr;
      collapsed++;
    }
    /* Only redirect geometric creases if neither endpoint can be removed normally.
     * try_collapse also checks every incident branch for protected edges. */
    else if (item.first < short_sq && !BM_elem_flag_test(edge, BM_ELEM_TAG)) {
      std::array<std::pair<double, BMVert **>, 2> choices = {
          {{feature_collapse_error(edge, a), &a}, {feature_collapse_error(edge, b), &b}}};
      if (choices[1].first < choices[0].first) {
        std::swap(choices[0], choices[1]);
      }
      for (const auto &[error, endpoint] : choices) {
        if (error <= feature_tolerance &&
            try_collapse(bm, edge, *endpoint, local_max, surface, true))
        {
          *endpoint = nullptr;
          collapsed++;
          break;
        }
      }
    }
  }
  return collapsed;
}

/* Sine squared of the smallest angle: the two longest sides enclose it. */
static double minimum_angle_quality(const BMVert *a, const BMVert *b, const BMVert *c)
{
  const double ab = math::distance_squared(double3(a->co), double3(b->co));
  const double bc = math::distance_squared(double3(b->co), double3(c->co));
  const double ca = math::distance_squared(double3(c->co), double3(a->co));
  const double product = std::max({ab * bc, bc * ca, ca * ab});
  return product > 0 ? math::length_squared(area_vector(a, b, c)) / product : 0;
}

static int improve_diagonals(BMesh *bm,
                             const double max_length,
                             const double min_size_sq = 0.0,
                             LocalSurface *surface = nullptr,
                             const CapSizing &sizing = {},
                             const bool improve_angles = false)
{
  /* Repaired caps use their own rim-derived spacing and diagonal objective. */
  const bool uniform_surface = improve_angles && CustomData_get_offset_named(&bm->pdata,
                                                                             CD_PROP_INT32,
                                                                             cap_id_attribute) < 0;
  BMIter iter;
  BMEdge *e;
  Vector<BMEdge *> edges;
  BM_ITER_MESH (e, &iter, bm, BM_EDGES_OF_MESH) {
    if (!is_feature(e)) {
      edges.append(e);
    }
  }
  int flips = 0;
  for (BMEdge *edge : edges) {
    BMVert *c = edge->l->prev->v, *d = edge->l->radial_next->prev->v;
    if (BM_elem_flag_test(edge->v1, BM_ELEM_TAG) || BM_elem_flag_test(edge->v2, BM_ELEM_TAG)) {
      continue;
    }
    const double new_sq = math::distance_squared(double3(c->co), double3(d->co));
    const double old_sq = math::distance_squared(double3(edge->v1->co), double3(edge->v2->co));
    const double limit_sq = std::max(math::square(max_length * sizing.edge_factor(edge)),
                                     math::square(1.75) * min_size_sq);
    if (new_sq > limit_sq) {
      continue;
    }
    if (min_size_sq > 0) {
      const double old_a = triangle_size_squared(edge->v1, edge->v2, c);
      const double old_b = triangle_size_squared(edge->v1, edge->v2, d);
      const double worst = std::min(old_a, old_b);
      if (worst >= min_size_sq) {
        continue;
      }
      const double new_a = triangle_size_squared(c, d, edge->v1);
      const double new_b = triangle_size_squared(c, d, edge->v2);
      /* Improve the worse triangle without turning one undersized triangle into two. */
      if (std::min(new_a, new_b) <= 1.001 * worst ||
          (std::max(old_a, old_b) >= min_size_sq && std::max(new_a, new_b) < min_size_sq))
      {
        continue;
      }
    }
    else {
      if (new_sq > 1.3 * old_sq) {
        continue;
      }
      const int balance = BM_vert_edge_count(edge->v1) + BM_vert_edge_count(edge->v2) -
                          BM_vert_edge_count(c) - BM_vert_edge_count(d);
      bool improve = balance > 2 || (balance >= 0 && new_sq < 0.9 * old_sq);
      if (uniform_surface) {
        const double before = std::min(minimum_angle_quality(edge->v1, edge->v2, c),
                                       minimum_angle_quality(edge->v1, edge->v2, d));
        const double after = std::min(minimum_angle_quality(c, d, edge->v1),
                                      minimum_angle_quality(c, d, edge->v2));
        /* Balance angle quality, length error and valence without worsening acute angles. */
        const double goal = max_length / split_ratio;
        const double length_gain = (std::abs(std::sqrt(old_sq) - goal) -
                                    std::abs(std::sqrt(new_sq) - goal)) / goal;
        improve = after >= std::min(0.25, before) &&
                  (after - before + 0.12 * length_gain + 0.02 * (balance - 2) > 0.001);
      }
      if (!improve) {
        continue;
      }
    }
    if (surface) {
      const Triangle changed[] = {{c->co, d->co, edge->v1->co}, {c->co, d->co, edge->v2->co}};
      if (!surface->can_replace({edge->l->f, edge->l->radial_next->f}, Span(changed, 2))) {
        continue;
      }
    }
    if (BM_edge_rotate(bm, edge, false, BM_EDGEROT_CHECK_EXISTS | BM_EDGEROT_CHECK_DEGENERATE)) {
      flips++;
    }
  }
  return flips;
}

class WallProjection {
  Vector<bke::BVHTreeFromMesh> trees_;

 public:
  WallProjection(const Mesh &mesh, const Span<int> groups)
  {
    const int count = groups.is_empty() ? 1 : 1 + *std::max_element(groups.begin(), groups.end());
    if (count == 1) {
      trees_.append(mesh.bvh_corner_tris());
      return;
    }
    IndexMaskMemory memory;
    Array<IndexMask> masks(count);
    IndexMask::from_groups<int>(
        IndexMask(mesh.faces_num), memory, [&](const int i) { return groups[i]; }, masks);
    for (const IndexMask &mask : masks) {
      trees_.append(bke::bvhtree_from_mesh_corner_tris_ex(
          mesh.vert_positions(), mesh.faces(), mesh.corner_verts(), mesh.corner_tris(), mask));
    }
  }

  BVHTreeNearest nearest(const int wall, const float3 &p)
  {
    BVHTreeNearest hit{};
    hit.index = -1;
    hit.dist_sq = FLT_MAX;
    bke::BVHTreeFromMesh &tree = trees_[wall];
    if (tree.tree) {
      BLI_bvhtree_find_nearest(tree.tree, p, &hit, tree.nearest_callback, &tree);
    }
    return hit;
  }
};

static int vertex_wall(const BMVert *v, const int offset)
{
  return offset < 0 ? 0 : BM_ELEM_CD_GET_INT(v->e->l->f, offset);
}

/* A maximal straight run can be resampled exactly without cutting across a bend in
 * the reference polyline. Endpoints, corners, junctions and collision locks delimit runs.
 * A closed outline consists of runs between its corners. Rebuild after topology edits. */
static Map<BMVert *, float3> feature_samples(BMesh *bm)
{
  Map<BMVert *, std::array<BMEdge *, 2>> links;
  BMIter iter;
  BMVert *v;
  BM_ITER_MESH (v, &iter, bm, BM_VERTS_OF_MESH) {
    if (BM_elem_flag_test(v, BM_ELEM_TAG)) {
      continue;
    }
    BMIter edges;
    BMEdge *e;
    Vector<BMEdge *, 2> incident;
    BM_ITER_ELEM (e, &edges, v, BM_EDGES_OF_VERT) {
      if (is_feature(e)) {
        incident.append(e);
      }
    }
    if (incident.size() != 2 ||
        BM_elem_flag_test(incident[0], BM_ELEM_TAG) != BM_elem_flag_test(incident[1], BM_ELEM_TAG))
    {
      continue;
    }
    const double3 a(BM_edge_other_vert(incident[0], v)->co);
    const double3 b(BM_edge_other_vert(incident[1], v)->co);
    if (math::dot(math::normalize(a - double3(v->co)), math::normalize(b - double3(v->co))) <
        -straight_cosine)
    {
      links.add_new(v, {incident[0], incident[1]});
    }
  }

  Map<BMVert *, float3> samples;
  BMEdge *edge;
  BM_ITER_MESH (edge, &iter, bm, BM_EDGES_OF_MESH) {
    if (!is_feature(edge) || links.contains(edge->v1) == links.contains(edge->v2)) {
      continue;
    }
    BMVert *start = links.contains(edge->v1) ? edge->v2 : edge->v1;
    BMVert *next = BM_edge_other_vert(edge, start);
    if (samples.contains(next)) {
      continue;
    }
    Vector<BMVert *, 16> run;
    BMEdge *previous = edge;
    while (const auto *pair = links.lookup_ptr(next)) {
      run.append(next);
      previous = (*pair)[0] == previous ? (*pair)[1] : (*pair)[0];
      next = BM_edge_other_vert(previous, next);
    }
    const double3 a(start->co), b(next->co);
    for (const int i : run.index_range()) {
      const double t = double(i + 1) / (run.size() + 1);
      samples.add_new(run[i], float3(math::interpolate(a, b, t)));
    }
  }
  return samples;
}

static double relax_vertices(BMesh *bm,
                             WallProjection &surface,
                             LocalSurface *local,
                             const double target,
                             const CapSizing &sizing,
                             const bool polish)
{
  const Map<BMVert *, float3> samples = feature_samples(bm);
  double max_motion_sq = 0;
  BM_mesh_normals_update(bm);
  const int wall_offset = CustomData_get_offset_named(&bm->pdata, CD_PROP_INT32, wall_attribute);
  BMIter iter;
  BMVert *v;
  BM_ITER_MESH (v, &iter, bm, BM_VERTS_OF_MESH) {
    BMIter edges;
    if (BM_elem_flag_test(v, BM_ELEM_TAG)) {
      continue;
    }
    BMEdge *e;
    const double3 pos(v->co);
    double3 force(0);
    double total_weight = 0;
    bool constrained = false;
    BM_ITER_ELEM (e, &edges, v, BM_EDGES_OF_VERT) {
      const double3 offset = double3(BM_edge_other_vert(e, v)->co) - pos;
      if (is_feature(e)) {
        constrained = true;
        break;
      }
      const double length = math::length(offset);
      if (length > 0) {
        const double goal = target * sizing.edge_factor(e);
        if (polish) {
          /* Concentrate the last few sweeps on outliers, with a small margin to
           * compensate for neighboring vertices moving during the same sweep. */
          const double clamped = std::clamp(length, 0.86 * goal, 1.14 * goal);
          force += offset * (1.0 - clamped / length);
          total_weight += clamped == length ? 0.1 : 1.0;
        }
        else {
          /* A spring pulls each edge towards its target. Weight large errors more heavily
           * and include a weak centroid term to keep the one-ring evenly distributed. */
          const double weight = 1.0 + std::min(3.0, 16.0 * math::square(1.0 - length / goal));
          force += offset * (weight * (1.0 - goal / length) + 0.15);
          total_weight += weight + 0.15;
        }
      }
    }
    float3 dest;
    if (constrained) {
      const float3 *sample = samples.lookup_ptr(v);
      if (!sample || *sample == float3(v->co)) {
        continue;
      }
      dest = *sample;
    }
    else {
      if (total_weight == 0 || (polish && math::is_zero(force))) {
        continue;
      }
      const double3 normal(v->no);
      const double3 tangent = force - normal * math::dot(normal, force);
      const float3 candidate(pos + (0.8 / total_weight) * tangent);
      const BVHTreeNearest nearest = surface.nearest(vertex_wall(v, wall_offset), candidate);
      if (nearest.index < 0 || math::dot(normal, double3(nearest.no)) <= 0.0) {
        continue;
      }
      dest = nearest.co;
    }
    if (can_move(v, double3(dest))) {
      const float3 original(v->co);
      copy_v3_v3(v->co, dest);
      if (local) {
        Vector<BMFace *, 8> faces;
        Vector<Triangle, 8> changed;
        BMIter loops;
        BMLoop *l;
        BM_ITER_ELEM (l, &loops, v, BM_LOOPS_OF_VERT) {
          faces.append(l->f);
          changed.append({v->co, l->next->v->co, l->prev->v->co});
        }
        if (local->can_replace(faces, changed)) {
          local->record_move(v, double3(original));
        }
        else {
          copy_v3_v3(v->co, original);
        }
      }
      max_motion_sq = std::max(max_motion_sq, math::distance_squared(pos, double3(v->co)));
    }
  }
  return std::sqrt(max_motion_sq);
}

/* Push endpoints of short edges apart and lift narrow triangles away from their opposite
 * edge. Keep smooth vertices on the reference shell and crease samples on their polyline. */
static int space_small_triangles(BMesh *bm,
                                 WallProjection &reference,
                                 LocalSurface &local,
                                 const double minimum,
                                 const double max_length,
                                 const CapSizing &sizing)
{
  const double goal = 1.025 * minimum;
  const int wall_offset = CustomData_get_offset_named(&bm->pdata, CD_PROP_INT32, wall_attribute);
  const double min_sq = math::square(minimum);
  const double goal_sq = math::square(goal);
  int moves = 0;
  BMIter verts;
  BMVert *v;
  BM_ITER_MESH (v, &verts, bm, BM_VERTS_OF_MESH) {
    const double3 pos(v->co);
    double3 push(0);
    double old_cost = 0;
    bool undersized = false;
    Vector<BMFace *, 8> faces;
    Vector<Triangle, 8> changed;
    BMIter iter;
    BMLoop *l;
    BM_ITER_ELEM (l, &iter, v, BM_LOOPS_OF_VERT) {
      BMVert *a = l->next->v, *b = l->prev->v;
      const double size_sq = triangle_size_squared(v, a, b);
      faces.append(l->f);
      changed.append({v->co, a->co, b->co});
      if (size_sq >= goal_sq) {
        continue;
      }
      undersized |= size_sq < min_sq;
      old_cost += math::square(goal_sq - size_sq);
      const double3 side = double3(b->co) - double3(a->co);
      const double side_sq = math::length_squared(side);
      const double3 av = pos - double3(a->co);
      const double3 height = av - side * (math::dot(av, side) / side_sq);
      const double h = math::length(height);
      const double desired_h = (std::sqrt(3.0) / 2.0) * goal_sq / std::sqrt(side_sq);
      if (h > 0 && h < desired_h) {
        push += height * ((desired_h - h) / h);
      }
    }
    if (!undersized) {
      continue;
    }
    Vector<double3, 2> creases;
    BMEdge *e;
    BM_ITER_ELEM (e, &iter, v, BM_EDGES_OF_VERT) {
      const double3 dir = double3(BM_edge_other_vert(e, v)->co) - pos;
      const double len = math::length(dir);
      if (is_feature(e)) {
        creases.append(dir / len);
      }
      if (len < goal) {
        push -= dir * ((goal - len) / len);
      }
    }
    if (!creases.is_empty()) {
      if (creases.size() != 2 || math::dot(creases[0], creases[1]) > -straight_cosine) {
        continue;
      }
      const double3 &axis = math::dot(push, creases[0]) > math::dot(push, creases[1]) ?
                                creases[0] :
                                creases[1];
      push = axis * std::max(0.0, math::dot(push, axis));
    }
    const double length = math::length(push);
    if (length < 1e-7 * minimum) {
      continue;
    }
    push *= std::min(1.0, 0.25 * minimum / length);
    for (const double step : {1.0, 0.5, 0.25}) {
      float3 dest(pos + push * step);
      if (creases.is_empty()) {
        const BVHTreeNearest nearest = reference.nearest(vertex_wall(v, wall_offset), dest);
        if (nearest.index < 0) {
          continue;
        }
        dest = nearest.co;
      }
      if (!can_move(v, double3(dest))) {
        continue;
      }
      copy_v3_v3(v->co, dest);
      bool too_long = false;
      double cost = 0;
      BM_ITER_ELEM (l, &iter, v, BM_LOOPS_OF_VERT) {
        const double size_sq = triangle_size_squared(v, l->next->v, l->prev->v);
        cost += math::square(std::max(0.0, goal_sq - size_sq));
        const double3 other(l->next->v->co);
        const double limit = std::max(max_length * sizing.edge_factor(l->e), 1.75 * minimum);
        too_long |= math::distance_squared(double3(dest), other) >
                    std::max(math::square(limit), math::distance_squared(pos, other));
      }
      if (!too_long && cost < old_cost * 0.99999 && local.can_replace(faces, changed)) {
        local.record_move(v, pos);
        moves++;
        break;
      }
      copy_v3_v3(v->co, float3(pos));
    }
  }
  return moves;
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

/* Revisit locked regions on the validated base mesh, testing each edit against nearby sheets. */
static OwnedMesh apply_minimum_size(BMesh *bm,
                                    OwnedMesh surface,
                                    const double base,
                                    const double minimum,
                                    const CapSizing &sizing,
                                    int &remaining,
                                    const UniformRemeshOptions options)
{
  const double minimum_sq = math::square(minimum);
  const SizeStats before = measure_faces(bm, minimum_sq);
  remaining = before.undersized;
  if (!remaining) {
    return surface;
  }
  const double max_length = std::max(1.5 * base, 1.75 * minimum);
  LocalSurface local(bm, max_length);
  const VArraySpan<int> walls = *surface->attributes().lookup<int>(wall_attribute);
  WallProjection reference(*surface, walls);
  BM_mesh_elem_hflag_disable_all(bm, BM_VERT, BM_ELEM_TAG, false);
  for (int pass = 0; pass < 12; pass++) {
    const int collapsed = collapse_short_edges(
        bm, minimum, max_length, 0.25 * base, &local, sizing, true);
    const int flipped = improve_diagonals(bm, max_length, minimum_sq, &local, sizing);
    const int moved = space_small_triangles(bm, reference, local, minimum, max_length, sizing);
    if (!flipped && !collapsed && !moved) {
      break;
    }
  }
  const SizeStats after = measure_faces(bm, minimum_sq);
  if ((after.undersized < before.undersized ||
       (after.undersized == before.undersized && after.smallest_sq > before.smallest_sq)) &&
      valid_surface(bm, options.fill_holes))
  {
    OwnedMesh result(BKE_mesh_from_bmesh_for_eval_nomain(bm, nullptr, surface.get()));
    bke::BVHTreeFromMesh output_bvh = result->bvh_corner_tris();
    if (!has_intersections(output_bvh)) {
      remaining = after.undersized;
      return result;
    }
  }
  return surface;
}

static OwnedMesh regularize(OwnedBMesh &bm,
                            const Mesh &reference,
                            const float target,
                            const float minimum,
                            const float feature_angle,
                            CapSizing &sizing,
                            bool &too_dense,
                            const bool preserve_reference,
                            const UniformRemeshOptions options)
{
  if (!valid_surface(bm.get(), options.fill_holes)) {
    return {};
  }
  bke::BVHTreeFromMesh bvh = reference.bvh_corner_tris();
  if (has_intersections(bvh)) {
    return {};
  }
  const VArraySpan<int> walls = *reference.attributes().lookup<int>(wall_attribute);
  WallProjection projection(reference, walls);
  Vector<float3> collisions;
  for (int retry = 0; retry < 4; retry++) {
    if (retry) {
      BMeshCreateParams create{};
      BMeshFromMeshParams convert{};
      convert.calc_face_normal = true;
      bm.reset(BKE_mesh_to_bmesh_ex(&reference, &create, &convert));
    }
    protect_thin_regions(bm.get(), collisions, (1 + retry) * target);
    mark_features(bm.get(), feature_angle, options.preserve_features);
    sizing = {};
    constexpr int topology_passes = 12;
    constexpr int relaxation_passes = 8;
    for (int pass = 0; pass < topology_passes + relaxation_passes; pass++) {
      const bool polish = pass >= topology_passes;
      const int before = bm->totvert;
      if (!polish && !split_long_edges(bm.get(), double(target) * split_ratio, sizing)) {
        too_dense = true;
        return {};
      }
      std::optional<LocalSurface> local;
      if (!walls.is_empty()) {
        local.emplace(bm.get(), double(target) * split_ratio);
      }
      LocalSurface *nearby = local ? &*local : nullptr;
      int collapsed = 0;
      if (!polish) {
        /* Leave room for the neighboring samples to redistribute after a collapse. */
        collapsed = collapse_short_edges(
            bm.get(), collapse_ratio * target, 1.45 * target, 0.25 * target, nearby, sizing, false);
      }
      const int flipped = improve_diagonals(
          bm.get(), double(target) * split_ratio, 0.0, nearby, sizing, preserve_reference && retry == 0);
      const double motion = relax_vertices(bm.get(), projection, nearby, target, sizing, polish);
      if (pass == 4) {
        sizing = measure_cap_spacing(bm.get(), target, minimum);
        sizing.protect_interior = retry == 3;
        sizing.relax_cap_interiors(bm.get());
      }
      const int edits = std::abs(before - bm->totvert) + flipped + collapsed;
      if (pass >= (sizing.factors.is_empty() ? 4 : 9) && motion < 0.005 * target &&
          edits < std::max(1, bm->totvert / 100))
      {
        if (polish) {
          break;
        }
        /* Finish by relaxing the remaining outliers without changing vertex count. */
        pass = topology_passes - 1;
      }
    }
    if (!valid_surface(bm.get(), options.fill_holes)) {
      break;
    }
    OwnedMesh result(BKE_mesh_from_bmesh_for_eval_nomain(bm.get(), nullptr, &reference));
    bke::BVHTreeFromMesh output_bvh = result->bvh_corner_tris();
    if (!has_intersections(output_bvh, &collisions)) {
      return result;
    }
    if (retry == 2 && sizing.factors.is_empty()) {
      break;
    }
  }
  /* The reference itself passed both manifold and intersection checks. Keep its finer
   * triangles if none of the regularization attempts can preserve the gap. */
  if (!preserve_reference) {
    /* A voxel repair has another exterior sample to try when this one pinches. */
    return {};
  }
  BMeshCreateParams create{};
  BMeshFromMeshParams convert{};
  convert.calc_face_normal = true;
  bm.reset(BKE_mesh_to_bmesh_ex(&reference, &create, &convert));
  sizing = {};
  mark_features(bm.get(), feature_angle, options.preserve_features);
  return OwnedMesh(BKE_mesh_from_bmesh_for_eval_nomain(bm.get(), nullptr, &reference));
}

static void transfer_surface_attributes(const Mesh &source,
                                        const Span<int> source_walls,
                                        Mesh &result)
{
  const Span<MDeformVert> weights = source.deform_verts();
  const VArray<int> materials = *source.attributes().lookup<int>("material_index",
                                                                bke::AttrDomain::Face);
  if (weights.is_empty() && !materials) {
    return;
  }
  WallProjection projection(source, source_walls);
  const VArraySpan<int> walls = *result.attributes().lookup<int>(wall_attribute);
  if (materials) {
    auto dst = result.attributes_for_write().lookup_or_add_for_write_span<int>(
        "material_index", bke::AttrDomain::Face);
    const Span<int> tri_faces = source.corner_tri_faces();
    const OffsetIndices faces = result.faces();
    for (const int face : faces.index_range()) {
      /* New caps and repaired faces inherit the nearest source surface's material. */
      const float3 center = bke::mesh::face_center_calc(
          result.vert_positions(), result.corner_verts().slice(faces[face]));
      const int wall = source_walls.is_empty() || walls.is_empty() ? 0 : walls[face];
      const BVHTreeNearest hit = projection.nearest(wall, center);
      dst.span[face] = hit.index < 0 ? 0 : materials[tri_faces[hit.index]];
    }
    dst.finish();
  }
  if (weights.is_empty()) {
    return;
  }
  Array<int> vertex_walls(result.verts_num, 0);
  if (!source_walls.is_empty() && !walls.is_empty()) {
    const OffsetIndices faces = result.faces();
    for (const int i : faces.index_range()) {
      for (const int v : result.corner_verts().slice(faces[i])) {
        vertex_walls[v] = walls[i];
      }
    }
  }
  const Span<float3> positions = source.vert_positions();
  const Span<int> corners = source.corner_verts();
  const Span<int3> tris = source.corner_tris();
  MutableSpan<MDeformVert> dst = result.deform_verts_for_write();
  for (const int i : dst.index_range()) {
    const BVHTreeNearest hit = projection.nearest(vertex_walls[i], result.vert_positions()[i]);
    if (hit.index < 0) {
      continue;
    }
    const int3 t = tris[hit.index];
    const int3 vs(corners[t.x], corners[t.y], corners[t.z]);
    float bary[3];
    interp_weights_tri_v3(bary, positions[vs.x], positions[vs.y], positions[vs.z], hit.co);
    for (int j = 0; j < 3; j++) {
      if (bary[j] <= 0) {
        continue;
      }
      for (const MDeformWeight &weight : Span(weights[vs[j]].dw, weights[vs[j]].totweight)) {
        BKE_defvert_ensure_index(&dst[i], weight.def_nr)->weight += bary[j] * weight.weight;
      }
    }
    for (MDeformWeight &weight : MutableSpan(dst[i].dw, dst[i].totweight)) {
      weight.weight = std::clamp(weight.weight, 0.0f, 1.0f);
    }
  }
}

}  // namespace

Mesh *remesh_uniform_triangles(const Mesh &mesh,
                               RemeshModifierData &settings,
                               const ModifierEvalContext &ctx)
{
  return remesh_uniform_triangles(mesh,
                                  settings.target_edge_length,
                                  settings.min_edge_length,
                                  settings.feature_angle,
                                  ctx.object,
                                  settings.modifier,
                                  "Base Size",
                                  {bool(settings.fill_holes),
                                   settings.feature_priority == MOD_REMESH_PRESERVE_FEATURES});
}

Mesh *remesh_uniform_triangles(const Mesh &mesh,
                               const float base_size,
                               const float min_size,
                               const float feature_angle,
                               Object *ob,
                               ModifierData &report,
                               const char *size_name,
                               const UniformRemeshOptions options)
{
  auto fail = [&](const std::string &message) -> Mesh * {
    BKE_modifier_set_error(ob, &report, "%s", message.c_str());
    return nullptr;
  };
  if (!(base_size > 0.0f) || !std::isfinite(base_size)) {
    return fail(std::string(size_name) + " must be greater than zero");
  }
  const float minimum = min_size;
  if (!(minimum >= 0.0f) || !std::isfinite(minimum)) {
    return fail("Minimum Size must be finite and non-negative");
  }
  const float target = std::max(base_size, minimum);
  /* The isotropic pass accepts a band of edge lengths around its target. Leave room for
   * that band when the requested minimum approaches or exceeds Base Size. */
  const float spacing = float(std::min(double(FLT_MAX), std::max(double(target), 1.25 * minimum)));
  if (mesh.faces_num == 0) {
    return fail("A mesh with faces is required");
  }
  for (const float3 &co : mesh.vert_positions()) {
    if (!std::isfinite(co.x) || !std::isfinite(co.y) || !std::isfinite(co.z)) {
      return fail("The input contains non-finite vertex positions");
    }
  }

  const std::string too_dense =
      std::string("Triangle resolution is too high for this mesh. Increase ") + size_name;
  const std::string no_volume =
      std::string("Could not recover a closed volume. Check for flat sheets or try a different ") +
      size_name;
  const SourceWalls source_walls(mesh, options.fill_holes);
  OwnedBMesh bm = repaired_surface(mesh, target * 0.0001f, &source_walls, options.fill_holes);
  if (!bm->totface) {
    return fail(options.fill_holes ? no_volume : "No usable surface faces");
  }
  /* Closed inputs retain cavity orientation even when the user has disabled filling. */
  const bool closed = options.fill_holes || valid_surface(bm.get(), true);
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
  CapSizing sizing;
  auto finish = [&](OwnedMesh result, const bool original_walls) {
    if (minimum > 0) {
      int remaining;
      result = apply_minimum_size(
          bm.get(), std::move(result), target, minimum, sizing, remaining, options);
      if (remaining) {
        BKE_modifier_set_warning(ob,
                                 &report,
                                 "Could not reach Minimum Size on %d triangles",
                                 remaining);
      }
    }
    transfer_surface_attributes(
        mesh, original_walls ? source_walls.faces.as_span() : Span<int>(), *result);
    if (closed) {
      tetrahedralize::orient_repaired_walls(*result);
    }
    result->attributes_for_write().remove(wall_attribute);
    result->attributes_for_write().remove(cap_id_attribute);
    return result.release();
  };
  if (OwnedMesh result = regularize(
          bm, *reference, spacing, minimum, feature_angle, sizing, over_budget, true, options))
  {
    return finish(std::move(result), true);
  }
  if (over_budget) {
    return fail(too_dense);
  }
  if (!options.fill_holes) {
    return fail("Expected a consistently oriented, non-intersecting surface. "
                "Enable Fill Holes to attempt volume repair");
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
        BKE_mesh_remesh_voxel(reference.get(), 0.4f, 0, offset, ob, &report));
    if (!exterior || !exterior->faces_num) {
      continue;
    }
    for (float3 &p : exterior->vert_positions_for_write()) {
      p = float3(double3(origin) + double3(p) * double(target));
    }
    exterior->tag_positions_changed();
    /* This is a sampled union of intersecting input. Its small disconnected fragments
     * belong to the exterior repair and have no corresponding source wall. */
    bm = repaired_surface(*exterior, target * 0.0001f);
    OwnedMesh repaired(BKE_mesh_from_bmesh_for_eval_nomain(bm.get(), nullptr, &mesh));
    if (OwnedMesh result = regularize(
            bm, *repaired, spacing, minimum, feature_angle, sizing, over_budget, false, options))
    {
      BKE_modifier_set_warning(ob, &report, "Voxel repair may have removed sharp features");
      return finish(std::move(result), false);
    }
    if (over_budget) {
      return fail(too_dense);
    }
  }
  return fail(no_volume);
}

}  // namespace blender
