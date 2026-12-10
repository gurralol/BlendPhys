/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include <algorithm>
#include <array>
#include <cfloat>
#include <cmath>
#include <numeric>

#include "BLI_bounds.hh"
#include "BLI_disjoint_set.hh"
#include "BLI_index_mask.hh"
#include "BLI_listbase.hh"
#include "BLI_math_vector.hh"
#include "BLI_vector_set.hh"

#include "BKE_attribute.h"
#include "BKE_bvhutils.hh"
#include "BKE_deform.hh"
#include "BKE_mesh.hh"
#include "DNA_meshdata_types.h"
#include "DNA_object_types.h"
#include "MEM_guardedalloc.h"
#include "MOD_tetrahedralize.hh"

namespace blender::tetrahedralize {

namespace {

using Triangle = std::array<double3, 3>;

struct Wall {
  Vector<int> faces;
  Bounds<double3> bounds{double3(DBL_MAX), double3(-DBL_MAX)};
  double volume6 = 0;
  double max_area_squared = 0;
  int seed_face = -1;
  int parent = -1;
  int depth = 0;
  int domain = -1;

  void add_triangle(const int index, const Triangle &tri)
  {
    faces.append(index);
    for (const double3 &p : tri) {
      math::min_max(p, bounds.min, bounds.max);
    }
  }
};

struct Surface {
  Span<float3> positions;
  Span<int> corners;
  Span<int3> tris;
  Span<int> tri_faces;
  Span<int> islands;

  Triangle triangle(const int index) const
  {
    const int3 tri = tris[index];
    return {double3(positions[corners[tri.x]]),
            double3(positions[corners[tri.y]]),
            double3(positions[corners[tri.z]])};
  }
};

/* Separating-axis test including contact at a single point. The in-plane edge normals
 * also separate disjoint coplanar triangles. Project relative to a nearby origin. */
static bool walls_touch(void *userdata, const int a, const int b, int /*thread*/)
{
  const Surface &surface = *static_cast<const Surface *>(userdata);
  if (a >= b || surface.islands[surface.tri_faces[a]] == surface.islands[surface.tri_faces[b]]) {
    return false;
  }
  Triangle p = surface.triangle(a), q = surface.triangle(b);
  const double3 origin = p[0];
  for (int i = 0; i < 3; i++) {
    p[i] -= origin;
    q[i] -= origin;
  }
  auto separated = [&](const double3 &axis) {
    const auto [p_min, p_max] = std::minmax(
        {math::dot(axis, p[0]), math::dot(axis, p[1]), math::dot(axis, p[2])});
    const auto [q_min, q_max] = std::minmax(
        {math::dot(axis, q[0]), math::dot(axis, q[1]), math::dot(axis, q[2])});
    return p_max < q_min || q_max < p_min;
  };
  const Triangle pe = {p[1] - p[0], p[2] - p[1], p[0] - p[2]};
  const Triangle qe = {q[1] - q[0], q[2] - q[1], q[0] - q[2]};
  const double3 pn = math::cross(pe[0], pe[1]), qn = math::cross(qe[0], qe[1]);
  if (separated(pn) || separated(qn)) {
    return false;
  }
  for (int i = 0; i < 3; i++) {
    if (separated(math::cross(pn, pe[i])) || separated(math::cross(qn, qe[i]))) {
      return false;
    }
    for (const double3 &edge : qe) {
      if (separated(math::cross(pe[i], edge))) {
        return false;
      }
    }
  }
  return true;
}

/* A closed consistently wound surface subtends +/-4 pi inside, and zero outside.
 * The sample for a containment test is on the other wall, after excluding contacts. */
static bool contains_point(const Surface &surface, const Wall &wall, const double3 &point)
{
  double angle = 0;
  for (const int face : wall.faces) {
    const Triangle tri = surface.triangle(face);
    const double3 a = math::normalize(tri[0] - point);
    const double3 b = math::normalize(tri[1] - point);
    const double3 c = math::normalize(tri[2] - point);
    angle += 2 * std::atan2(math::dot(a, math::cross(b, c)),
                            1 + math::dot(a, b) + math::dot(b, c) + math::dot(c, a));
  }
  return std::abs(angle) > 2 * M_PI;
}

static void find_wall_parents(const Surface &surface, const MutableSpan<Wall> walls)
{
  /* A strictly enclosing boundary starts further left than anything it contains. */
  Array<int> order(walls.size());
  std::iota(order.begin(), order.end(), 0);
  std::stable_sort(order.begin(), order.end(), [&](const int a, const int b) {
    return walls[a].bounds.min.x < walls[b].bounds.min.x;
  });
  Vector<int> active;
  for (const int i : order) {
    Wall &wall = walls[i];
    active.remove_if([&](const int j) { return walls[j].bounds.max.x < wall.bounds.min.x; });
    const double3 sample = surface.triangle(wall.faces.first())[0];
    for (const int j : active) {
      const Wall &outer = walls[j];
      if (outer.depth >= wall.depth && outer.bounds.contains(wall.bounds.min) &&
          outer.bounds.contains(wall.bounds.max) && contains_point(surface, outer, sample))
      {
        wall.parent = j;
        wall.depth = outer.depth + 1;
      }
    }
    active.append(i);
  }
}

/* The centroid of a concave wall can lie outside it. Enter through the interior of a
 * large facet and stop halfway to the first exit along its dominant coordinate axis. */
static std::optional<double3> cavity_seed(const Surface &surface, const Wall &wall)
{
  const Triangle entry = surface.triangle(wall.seed_face);
  const double3 start = (entry[0] + entry[1] + entry[2]) / 3.0;
  const double3 normal = math::cross(entry[1] - entry[0], entry[2] - entry[0]);
  const int axis = math::dominant_axis(normal);
  const int u = (axis + 1) % 3, v = (axis + 2) % 3;
  const double inward = ((normal[axis] > 0) == (wall.volume6 > 0)) ? -1.0 : 1.0;
  double distance = DBL_MAX;
  for (const int face : wall.faces) {
    if (face == wall.seed_face) {
      continue;
    }
    const Triangle tri = surface.triangle(face);
    const double3 a = tri[0] - start, b = tri[1] - start, c = tri[2] - start;
    const double wa = b[u] * c[v] - b[v] * c[u];
    const double wb = c[u] * a[v] - c[v] * a[u];
    const double wc = a[u] * b[v] - a[v] * b[u];
    if (std::min({wa, wb, wc}) < 0 && std::max({wa, wb, wc}) > 0) {
      continue;
    }
    const double sum = wa + wb + wc;
    if (sum != 0) {
      const double hit = inward * (wa * a[axis] + wb * b[axis] + wc * c[axis]) / sum;
      if (hit > 0) {
        distance = std::min(distance, hit);
      }
    }
  }
  if (distance == DBL_MAX) {
    return std::nullopt;
  }
  double3 point = start;
  point[axis] += inward * distance * 0.5;
  return contains_point(surface, wall, point) ? std::optional(point) : std::nullopt;
}

}  // namespace

const char *group_shells(Mesh &mesh,
                         MutableSpan<int> face_groups,
                         const int islands_num,
                         Vector<Vector<double3>> &holes,
                         MeshIssues *issues)
{
  Surface surface{mesh.vert_positions(),
                  mesh.corner_verts(),
                  mesh.corner_tris(),
                  mesh.corner_tri_faces(),
                  face_groups};
  auto mark_triangle = [&](const int i) {
    const int3 tri = surface.tris[i];
    const std::array<int, 3> verts = {surface.corners[tri.x], surface.corners[tri.y], surface.corners[tri.z]};
    issues->add_face(surface.positions, verts);
  };
  Array<Wall> walls(islands_num);
  for (const int face : surface.tris.index_range()) {
    Wall &wall = walls[face_groups[surface.tri_faces[face]]];
    const Triangle tri = surface.triangle(face);
    for (const double3 &p : tri) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
        return "Vertex coordinates must be finite";
      }
    }
    wall.add_triangle(face, tri);
    const double3 origin = surface.triangle(wall.faces.first())[0];
    const double3 normal = math::cross(tri[1] - tri[0], tri[2] - tri[0]);
    wall.volume6 += math::dot(tri[0] - origin, normal);
    const double area_squared = math::length_squared(normal);
    if (area_squared == 0) {
      if (issues) {
        mark_triangle(face);
      }
      return "The input surface contains a degenerate triangle";
    }
    if (area_squared > wall.max_area_squared) {
      wall.max_area_squared = area_squared;
      wall.seed_face = face;
    }
  }
  const bke::BVHTreeFromMesh tree = mesh.bvh_corner_tris();
  unsigned int count = 0;
  BVHTreeOverlap *overlaps = BLI_bvhtree_overlap_ex(tree.tree,
                                                    tree.tree,
                                                    &count,
                                                    walls_touch,
                                                    &surface,
                                                    1,
                                                    BVH_OVERLAP_RETURN_PAIRS |
                                                        BVH_OVERLAP_USE_THREADING);
  if (issues) {
    for (const BVHTreeOverlap &pair : Span(overlaps, count)) {
      mark_triangle(pair.indexA);
      mark_triangle(pair.indexB);
    }
  }
  MEM_delete(overlaps);
  if (count) {
    return "Closed surfaces touch or intersect. Separate the walls before tetrahedralizing";
  }

  for (const Wall &wall : walls) {
    if (wall.volume6 == 0) {
      if (issues) {
        for (const int face : wall.faces) {
          mark_triangle(face);
        }
      }
      return "A closed surface encloses zero volume";
    }
  }
  find_wall_parents(surface, walls);
  for (Wall &wall : walls) {
    if (wall.depth % 2 == 0) {
      wall.domain = holes.append_and_get_index({});
    }
  }
  for (Wall &wall : walls) {
    if (wall.depth % 2 == 1) {
      const std::optional<double3> seed = cavity_seed(surface, wall);
      if (!seed) {
        if (issues) {
          for (const int face : wall.faces) {
            mark_triangle(face);
          }
        }
        return "Could not locate a point strictly inside a cavity";
      }
      wall.domain = walls[wall.parent].domain;
      holes[wall.domain].append(*seed);
    }
  }
  IndexMaskMemory memory;
  const IndexMask flip = IndexMask::from_predicate(
      IndexRange(mesh.faces_num), memory, [&](const int face) {
        const Wall &wall = walls[face_groups[face]];
        return (wall.volume6 < 0) != (wall.depth % 2 == 1);
      });
  bke::mesh_flip_faces(mesh, flip);
  for (int &group : face_groups) {
    group = walls[group].domain;
  }
  return nullptr;
}

static int add_vertex_group(Mesh &mesh, const StringRef name)
{
  const std::string unique_name = BKE_attribute_calc_unique_name(AttributeOwner::from_id(&mesh.id),
                                                                 name);
  bDeformGroup *group = MEM_new<bDeformGroup>(__func__);
  StringRef(unique_name).copy_utf8_truncated(group->name);
  const int index = mesh.vertex_group_names.count();
  BLI_addtail(&mesh.vertex_group_names, group);
  if (index == 0) {
    mesh.vertex_group_active_index = 1;
  }
  return index;
}

static Vector<Wall> classify_boundary_walls(const Mesh &mesh)
{
  /* The volume also has loose cell edges joining the two walls. Only polygons connect
   * vertices on the same boundary. */
  const Surface surface{mesh.vert_positions(), mesh.corner_verts(), mesh.corner_tris(), {}, {}};
  DisjointSet<int> sets(mesh.verts_num);
  for (const int3 tri : surface.tris) {
    sets.join(surface.corners[tri.x], surface.corners[tri.y]);
    sets.join(surface.corners[tri.x], surface.corners[tri.z]);
  }
  VectorSet<int> roots;
  Vector<Wall> walls;
  for (const int i : surface.tris.index_range()) {
    const int root = sets.find_root(surface.corners[surface.tris[i].x]);
    const int island = roots.index_of_or_add(root);
    if (island == walls.size()) {
      walls.append_as();
    }
    walls[island].add_triangle(i, surface.triangle(i));
  }
  find_wall_parents(surface, walls);
  return walls;
}

void orient_repaired_walls(Mesh &mesh)
{
  /* The surface repair has already oriented each closed island outwards. */
  const Vector<Wall> walls = classify_boundary_walls(mesh);
  const Span<int> tri_faces = mesh.corner_tri_faces();
  Array<bool> cavity_faces(mesh.faces_num, false);
  for (const Wall &wall : walls) {
    if (wall.depth % 2 == 1) {
      for (const int tri : wall.faces) {
        cavity_faces[tri_faces[tri]] = true;
      }
    }
  }
  IndexMaskMemory memory;
  bke::mesh_flip_faces(mesh, IndexMask::from_bools(cavity_faces, memory));
}

static void assign_cavity_vertices(Mesh &mesh, const MutableSpan<int> vertex_groups)
{
  const Vector<Wall> walls = classify_boundary_walls(mesh);
  const Span<int3> tris = mesh.corner_tris();
  const Span<int> corners = mesh.corner_verts();
  int inner = -1;
  for (const Wall &wall : walls) {
    if (wall.depth % 2 == 0) {
      continue;
    }
    if (inner == -1) {
      inner = add_vertex_group(mesh, "Inner Shell");
    }
    for (const int i : wall.faces) {
      for (int j = 0; j < 3; j++) {
        vertex_groups[corners[tris[i][j]]] = inner;
      }
    }
  }
}

void add_shell_vertex_groups(Mesh &mesh, const bool detect_cavities)
{
  const int outer = add_vertex_group(mesh, "Outer Shell");
  Array<int> vertex_groups(mesh.verts_num, -1);
  for (const int vert : mesh.corner_verts()) {
    vertex_groups[vert] = outer;
  }
  if (detect_cavities) {
    assign_cavity_vertices(mesh, vertex_groups);
  }
  MutableSpan<MDeformVert> dverts = mesh.deform_verts_for_write();
  for (const int vert : vertex_groups.index_range()) {
    if (vertex_groups[vert] != -1) {
      BKE_defvert_ensure_index(&dverts[vert], vertex_groups[vert])->weight = 1.0f;
    }
  }
}

}  // namespace blender::tetrahedralize
