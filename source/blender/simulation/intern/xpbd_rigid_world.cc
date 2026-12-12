/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup sim
 */

#include <algorithm>
#include <array>
#include <cfloat>
#include <cmath>
#include <utility>

#include "BLI_kdopbvh.hh"
#include "BLI_map.hh"
#include "BLI_math_vector.hh"
#include "BLI_set.hh"
#include "BLI_utildefines.hh"

#include "SIM_xpbd_rigid_world.hh"

namespace blender::xpbd::rigid {

using math::cross;
using math::dot;
using math::length;

/** Contacts start this close, in scene units, so that a resting body keeps touching. */
constexpr double contact_margin = 0.002;
/**
 * Bodies that already overlap at the start of a step, such as pieces placed into each other,
 * separate at most this fast (scene units per second) instead of jumping apart in one step.
 */
constexpr double max_separation_speed = 1.0;

double Shape::skin() const
{
  switch (this->type) {
    case ShapeType::Box:
    case ShapeType::Sphere:
    case ShapeType::Capsule:
    case ShapeType::Cylinder:
    case ShapeType::Compound:
      /* Bullet keeps the margin inside these outlines. */
      return 0.0;
    case ShapeType::Cone:
    case ShapeType::Mesh:
      return std::max(this->margin, 0.0);
    case ShapeType::ConvexHull:
      return std::max(this->margin - this->embedded_margin, 0.0);
  }
  return 0.0;
}

struct ShapeGeometry {
  ShapeType type = ShapeType::Box;
  /* Scaled outline. */
  double3 half_extents = double3(0);
  double radius = 0.0;
  double half_height = 0.0;
  /** Convex hull faces as outward unit normals and offsets. */
  Vector<double4> planes;
  /** Convex hull corners or mesh vertices. */
  Vector<double3> vertices;
  Vector<int3> triangles;
  Vector<double3> triangle_normals;
  std::unique_ptr<BVHTree, BVHTreeDeleter> tree;
  struct Child {
    std::unique_ptr<ShapeGeometry> geometry;
    double3 location;
    Rotation rotation;
  };
  Vector<Child> children;
  double skin = 0.0;
  /** Points of the surface in the body frame, and how far around each the body reaches. */
  Vector<double3> samples;
  Vector<double> sample_radii;
  /** The outward direction of the surface at each sample, or zero. */
  Vector<double3> sample_normals;
  /** Faces this much farther than the nearest one still count as touching, see #pick_face. */
  double face_tolerance = 0.0;
  std::unique_ptr<BVHTree, BVHTreeDeleter> sample_tree;
  double max_sample_radius = 0.0;
  /** Around the collision surface, in the body frame. */
  double3 bounds_min = double3(0);
  double3 bounds_max = double3(0);
  double bounding_radius = 0.0;
  /** Principal moments of inertia per unit mass. */
  double3 unit_inertia = double3(0);
  /**
   * A box or hull without thickness along this axis, such as a plane, has two sides. A point
   * stays on the side it came from. -1 for shapes with a volume.
   */
  int thin_axis = -1;
  double thin_center = 0.0;
  double thin_half = 0.0;
};

/* -------------------------------------------------------------------- */
/** \name Shape Geometry
 * \{ */

static void add_samples_along(ShapeGeometry &g,
                              const double3 &a,
                              const double3 &b,
                              const int segments,
                              const double radius)
{
  for (int i = 1; i < segments; i++) {
    g.samples.append(math::interpolate(a, b, double(i) / segments));
    g.sample_radii.append(radius);
  }
}

/** Edges get points this far apart at most, so that crossing edges and faces meet a point. */
static double sample_spacing(const double3 &size)
{
  const double largest = std::max({size.x, size.y, size.z});
  double smallest = largest;
  for (const int i : IndexRange(3)) {
    if (size[i] > 1e-9 * largest) {
      smallest = std::min(smallest, size[i]);
    }
  }
  return std::max({largest / 8.0, smallest / 2.0, 1e-9});
}

static int segments_for(const double distance, const double spacing, const int max_segments)
{
  return std::clamp(int(std::ceil(distance / spacing)), 1, max_segments);
}

static void box_inertia(ShapeGeometry &g, const double3 &half)
{
  g.unit_inertia = double3(half.y * half.y + half.z * half.z,
                           half.x * half.x + half.z * half.z,
                           half.x * half.x + half.y * half.y) /
                   3.0;
}

static void add_edge_samples(ShapeGeometry &g,
                             const Span<double3> corners,
                             const Span<int2> edges,
                             const double spacing,
                             const int max_segments)
{
  for (const int2 &edge : edges) {
    const double3 &a = corners[edge.x];
    const double3 &b = corners[edge.y];
    add_samples_along(g, a, b, segments_for(length(b - a), spacing, max_segments), 0.0);
  }
}

static std::unique_ptr<ShapeGeometry> build_geometry(const Shape &shape, const double3 &scale);

static void build_primitive(ShapeGeometry &g, const Shape &shape, const double3 &s)
{
  const double radial = std::max(s.x, s.y);
  switch (shape.type) {
    case ShapeType::Box: {
      const double3 h = shape.half_extents * s;
      g.half_extents = h;
      Vector<double3> corners;
      for (const int i : IndexRange(8)) {
        corners.append(double3(i & 1 ? h.x : -h.x, i & 2 ? h.y : -h.y, i & 4 ? h.z : -h.z));
      }
      Vector<int2> edges;
      for (const int i : IndexRange(8)) {
        for (const int bit : {1, 2, 4}) {
          if (!(i & bit)) {
            edges.append({i, i | bit});
          }
        }
      }
      g.samples.extend(corners);
      g.sample_radii.append_n_times(0.0, corners.size());
      add_edge_samples(g, corners, edges, sample_spacing(2.0 * h), 8);
      box_inertia(g, h);
      g.bounds_min = -h;
      g.bounds_max = h;
      break;
    }
    case ShapeType::Sphere: {
      g.radius = shape.radius * std::max({s.x, s.y, s.z});
      g.samples.append(double3(0));
      g.sample_radii.append(g.radius);
      g.unit_inertia = double3(0.4 * g.radius * g.radius);
      g.bounds_min = double3(-g.radius);
      g.bounds_max = double3(g.radius);
      break;
    }
    case ShapeType::Capsule: {
      g.radius = shape.radius * radial;
      g.half_height = 0.5 * shape.height * s.z;
      const double3 a(0.0, 0.0, -g.half_height);
      const double3 b(0.0, 0.0, g.half_height);
      const int segments = segments_for(2.0 * g.half_height, std::max(g.radius, 1e-9), 16);
      g.samples.append(a);
      g.sample_radii.append(g.radius);
      add_samples_along(g, a, b, segments, g.radius);
      if (g.half_height > 0.0) {
        g.samples.append(b);
        g.sample_radii.append(g.radius);
      }
      g.bounds_min = double3(-g.radius, -g.radius, -g.half_height - g.radius);
      g.bounds_max = -g.bounds_min;
      box_inertia(g, g.bounds_max);
      break;
    }
    case ShapeType::Cylinder:
    case ShapeType::Cone: {
      const bool cone = shape.type == ShapeType::Cone;
      g.radius = shape.radius * radial;
      g.half_height = 0.5 * shape.height * s.z;
      constexpr int rim = 24;
      const double hh = g.half_height;
      for (const int i : IndexRange(rim)) {
        const double angle = 2.0 * M_PI * i / rim;
        const double3 bottom(g.radius * std::cos(angle), g.radius * std::sin(angle), -hh);
        g.samples.append(bottom);
        g.sample_radii.append(0.0);
        if (i % 3 != 0) {
          continue;
        }
        if (cone) {
          add_samples_along(g, bottom, double3(0.0, 0.0, hh), 4, 0.0);
        }
        else {
          const double3 top(bottom.x, bottom.y, hh);
          add_samples_along(g, bottom, top, segments_for(2.0 * hh, g.radius, 8), 0.0);
        }
      }
      if (cone) {
        g.samples.append(double3(0.0, 0.0, hh));
        g.sample_radii.append(0.0);
      }
      else {
        for (const int i : IndexRange(rim)) {
          const double angle = 2.0 * M_PI * i / rim;
          g.samples.append(double3(g.radius * std::cos(angle), g.radius * std::sin(angle), hh));
          g.sample_radii.append(0.0);
        }
      }
      g.bounds_min = double3(-g.radius, -g.radius, -hh);
      g.bounds_max = -g.bounds_min;
      if (cone) {
        box_inertia(g, g.bounds_max);
      }
      else {
        const double across = (3.0 * g.radius * g.radius + 4.0 * hh * hh) / 12.0;
        g.unit_inertia = double3(across, across, 0.5 * g.radius * g.radius);
      }
      break;
    }
    default:
      break;
  }
}

/** Outward planes of a hull's faces. Faces of fewer than three distinct corners are skipped. */
static void build_hull_planes(ShapeGeometry &g, const Span<Vector<int>> faces)
{
  double3 centroid(0);
  for (const double3 &v : g.vertices) {
    centroid += v;
  }
  centroid /= std::max<int64_t>(g.vertices.size(), 1);
  for (const Vector<int> &face : faces) {
    if (face.size() < 3) {
      continue;
    }
    /* Newell's method. */
    double3 normal(0);
    double3 center(0);
    for (const int i : face.index_range()) {
      const double3 &a = g.vertices[face[i]];
      const double3 &b = g.vertices[face[(i + 1) % face.size()]];
      normal += double3((a.y - b.y) * (a.z + b.z), (a.z - b.z) * (a.x + b.x), (a.x - b.x) * (a.y + b.y));
      center += a;
    }
    center /= double(face.size());
    const double area = length(normal);
    if (area < 1e-14) {
      continue;
    }
    normal /= area;
    double offset = dot(normal, center);
    if (dot(normal, centroid) - offset > 0.0) {
      normal = -normal;
      offset = -offset;
    }
    g.planes.append(double4(normal.x, normal.y, normal.z, offset));
  }
  if (g.planes.size() != 2 || faces.is_empty()) {
    return;
  }
  /* A flat hull: bound its two faces by planes through the edges of the first. */
  const double3 face_normal(g.planes[0].x, g.planes[0].y, g.planes[0].z);
  const Vector<int> &face = faces.first();
  for (const int i : face.index_range()) {
    const double3 &a = g.vertices[face[i]];
    const double3 &b = g.vertices[face[(i + 1) % face.size()]];
    double3 normal = cross(b - a, face_normal);
    const double l = length(normal);
    if (l < 1e-14) {
      continue;
    }
    normal /= l;
    double offset = dot(normal, a);
    if (dot(normal, centroid) - offset > 0.0) {
      normal = -normal;
      offset = -offset;
    }
    g.planes.append(double4(normal.x, normal.y, normal.z, offset));
  }
}

static void bounds_of_points(ShapeGeometry &g, const Span<double3> points)
{
  if (points.is_empty()) {
    return;
  }
  g.bounds_min = points.first();
  g.bounds_max = points.first();
  for (const double3 &p : points) {
    g.bounds_min = math::min(g.bounds_min, p);
    g.bounds_max = math::max(g.bounds_max, p);
  }
}

/** The outward direction at a sample of a box, cylinder, cone or hull, from the faces it is on. */
static double3 sample_normal(const ShapeGeometry &g, const double3 &p)
{
  const double eps = 1e-9 * std::max(length(g.bounds_max - g.bounds_min), 1e-6);
  double3 normal(0);
  switch (g.type) {
    case ShapeType::Box:
      for (const int i : IndexRange(3)) {
        if (std::abs(p[i]) >= g.half_extents[i] - eps) {
          normal[i] = p[i] < 0.0 ? -1.0 : 1.0;
        }
      }
      break;
    case ShapeType::Cylinder:
    case ShapeType::Cone: {
      const double rho = std::hypot(p.x, p.y);
      const double2 radial = rho > 1e-12 ? double2(p.x, p.y) / rho : double2(0.0);
      if (g.type == ShapeType::Cylinder) {
        if (rho >= g.radius - eps) {
          normal += double3(radial.x, radial.y, 0.0);
        }
        if (std::abs(p.z) >= g.half_height - eps) {
          normal.z += p.z < 0.0 ? -1.0 : 1.0;
        }
      }
      else {
        const double2 slant = math::normalize(double2(2.0 * g.half_height, g.radius));
        if (p.z >= g.half_height - eps) {
          normal.z = 1.0;
        }
        else {
          normal += double3(radial.x * slant.x, radial.y * slant.x, slant.y);
          if (p.z <= -g.half_height + eps) {
            normal.z -= 1.0;
          }
        }
      }
      break;
    }
    case ShapeType::Capsule: {
      const double3 v = p - double3(0.0, 0.0, std::clamp(p.z, -g.half_height, g.half_height));
      normal = v;
      break;
    }
    case ShapeType::ConvexHull:
      for (const double4 &plane : g.planes) {
        const double3 n(plane.x, plane.y, plane.z);
        if (std::abs(dot(n, p) - plane.w) <= eps * 100.0) {
          normal += n;
        }
      }
      break;
    default:
      break;
  }
  const double l = length(normal);
  return l > 1e-12 ? normal / l : double3(0);
}

static std::unique_ptr<ShapeGeometry> build_geometry(const Shape &shape, const double3 &scale)
{
  auto g = std::make_unique<ShapeGeometry>();
  g->type = shape.type;
  g->skin = shape.skin();
  const double3 s = math::abs(scale);
  switch (shape.type) {
    case ShapeType::Box:
    case ShapeType::Sphere:
    case ShapeType::Capsule:
    case ShapeType::Cylinder:
    case ShapeType::Cone:
      build_primitive(*g, shape, s);
      break;
    case ShapeType::ConvexHull: {
      for (const double3 &v : shape.vertices) {
        g->vertices.append(v * scale);
      }
      build_hull_planes(*g, shape.faces);
      bounds_of_points(*g, g->vertices);
      g->samples.extend(g->vertices);
      g->sample_radii.append_n_times(0.0, g->vertices.size());
      Set<std::pair<int, int>> seen;
      Vector<int2> edges;
      for (const Vector<int> &face : shape.faces) {
        for (const int i : face.index_range()) {
          const int a = face[i];
          const int b = face[(i + 1) % face.size()];
          if (seen.add({std::min(a, b), std::max(a, b)})) {
            edges.append({a, b});
          }
        }
      }
      add_edge_samples(*g, g->vertices, edges, sample_spacing(g->bounds_max - g->bounds_min), 8);
      box_inertia(*g, 0.5 * (g->bounds_max - g->bounds_min));
      break;
    }
    case ShapeType::Mesh: {
      for (const double3 &v : shape.vertices) {
        g->vertices.append(v * scale);
      }
      g->triangles = shape.triangles;
      bounds_of_points(*g, g->vertices);
      g->tree.reset(BLI_bvhtree_new(std::max<int>(g->triangles.size(), 1), 0.0f, 4, 6));
      Set<std::pair<int, int>> seen;
      Vector<int2> edges;
      for (const int t : g->triangles.index_range()) {
        const int3 &tri = g->triangles[t];
        const double3 &a = g->vertices[tri.x], &b = g->vertices[tri.y], &c = g->vertices[tri.z];
        const double3 normal = cross(b - a, c - a);
        const double area = length(normal);
        g->triangle_normals.append(area > 0.0 ? normal / area : double3(0.0, 0.0, 1.0));
        const float3 corners[3] = {float3(a), float3(b), float3(c)};
        BLI_bvhtree_insert(g->tree.get(), t, &corners[0].x, 3);
        for (const int2 edge : {int2(tri.x, tri.y), int2(tri.y, tri.z), int2(tri.z, tri.x)}) {
          if (seen.add({std::min(edge.x, edge.y), std::max(edge.x, edge.y)})) {
            edges.append(edge);
          }
        }
      }
      BLI_bvhtree_balance(g->tree.get());
      g->samples.extend(g->vertices);
      g->sample_radii.append_n_times(0.0, g->vertices.size());
      add_edge_samples(*g, g->vertices, edges, sample_spacing(g->bounds_max - g->bounds_min), 4);
      box_inertia(*g, 0.5 * (g->bounds_max - g->bounds_min));
      break;
    }
    case ShapeType::Compound: {
      bool first = true;
      for (const Shape::Child &child : shape.children) {
        ShapeGeometry::Child built{
            build_geometry(*child.shape, scale), child.location * scale, child.rotation};
        const ShapeGeometry &cg = *built.geometry;
        for (const int i : cg.samples.index_range()) {
          g->samples.append(built.location + rotate(built.rotation, cg.samples[i]));
          g->sample_radii.append(cg.sample_radii[i]);
          g->sample_normals.append(rotate(built.rotation, cg.sample_normals[i]));
        }
        const double3 reach(cg.bounding_radius);
        if (first) {
          g->bounds_min = built.location - reach;
          g->bounds_max = built.location + reach;
          first = false;
        }
        else {
          g->bounds_min = math::min(g->bounds_min, built.location - reach);
          g->bounds_max = math::max(g->bounds_max, built.location + reach);
        }
        g->children.append(std::move(built));
      }
      box_inertia(*g, 0.5 * (g->bounds_max - g->bounds_min));
      break;
    }
  }
  if (shape.type != ShapeType::Compound) {
    for (const double3 &p : g->samples) {
      g->sample_normals.append(sample_normal(*g, p));
    }
  }
  {
    const double3 size = g->bounds_max - g->bounds_min;
    double smallest = 1e300;
    for (const int i : IndexRange(3)) {
      if (size[i] > 1e-9) {
        smallest = std::min(smallest, size[i]);
      }
    }
    g->face_tolerance = smallest < 1e300 ? 0.125 * smallest : 0.0;
  }
  if (ELEM(shape.type, ShapeType::Box, ShapeType::ConvexHull)) {
    const double3 size = g->bounds_max - g->bounds_min;
    const double largest = std::max({size.x, size.y, size.z});
    int axis = 0;
    for (const int i : IndexRange(3)) {
      if (size[i] < size[axis]) {
        axis = i;
      }
    }
    if (largest > 0.0 && size[axis] <= 1e-6 * largest) {
      g->thin_axis = axis;
      g->thin_center = 0.5 * (g->bounds_min[axis] + g->bounds_max[axis]);
      g->thin_half = 0.5 * size[axis];
    }
  }
  for (double &radius : g->sample_radii) {
    radius += g->skin;
    g->max_sample_radius = std::max(g->max_sample_radius, radius);
  }
  g->bounds_min -= double3(g->skin);
  g->bounds_max += double3(g->skin);
  for (const int i : IndexRange(8)) {
    const double3 corner(i & 1 ? g->bounds_max.x : g->bounds_min.x,
                         i & 2 ? g->bounds_max.y : g->bounds_min.y,
                         i & 4 ? g->bounds_max.z : g->bounds_min.z);
    g->bounding_radius = std::max(g->bounding_radius, length(corner));
  }
  if (g->samples.size() > 64) {
    g->sample_tree.reset(BLI_bvhtree_new(g->samples.size(), 0.0f, 2, 6));
    for (const int i : g->samples.index_range()) {
      const float3 point(g->samples[i]);
      BLI_bvhtree_insert(g->sample_tree.get(), i, &point.x, 1);
    }
    BLI_bvhtree_balance(g->sample_tree.get());
  }
  return g;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Distance Fields
 * \{ */

/** The closest point of a triangle to \a p, and whether it lies inside the face. */
static double3 closest_on_triangle(
    const double3 &p, const double3 &a, const double3 &b, const double3 &c, bool &r_on_face)
{
  r_on_face = false;
  const double3 ab = b - a, ac = c - a, ap = p - a;
  const double d1 = dot(ab, ap), d2 = dot(ac, ap);
  if (d1 <= 0.0 && d2 <= 0.0) {
    return a;
  }
  const double3 bp = p - b;
  const double d3 = dot(ab, bp), d4 = dot(ac, bp);
  if (d3 >= 0.0 && d4 <= d3) {
    return b;
  }
  const double vc = d1 * d4 - d3 * d2;
  if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) {
    return a + ab * (d1 / (d1 - d3));
  }
  const double3 cp = p - c;
  const double d5 = dot(ab, cp), d6 = dot(ac, cp);
  if (d6 >= 0.0 && d5 <= d6) {
    return c;
  }
  const double vb = d5 * d2 - d1 * d6;
  if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) {
    return a + ac * (d2 / (d2 - d6));
  }
  const double va = d3 * d6 - d5 * d4;
  if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0) {
    return b + (c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6)));
  }
  const double denominator = 1.0 / (va + vb + vc);
  r_on_face = true;
  return a + ab * (vb * denominator) + ac * (vc * denominator);
}

struct NearestTriangle {
  const ShapeGeometry *geometry;
  double3 point;
  double3 closest;
  double distance_squared = 1e300;
  int triangle = -1;
};

static void nearest_triangle_callback(void *userdata,
                                      const int index,
                                      const float /*co*/[3],
                                      BVHTreeNearest *nearest)
{
  NearestTriangle &data = *static_cast<NearestTriangle *>(userdata);
  const ShapeGeometry &g = *data.geometry;
  const int3 &tri = g.triangles[index];
  bool on_face;
  const double3 closest = closest_on_triangle(
      data.point, g.vertices[tri.x], g.vertices[tri.y], g.vertices[tri.z], on_face);
  const double distance_squared = math::length_squared(data.point - closest);
  if (distance_squared < data.distance_squared) {
    data.distance_squared = distance_squared;
    data.closest = closest;
    data.triangle = index;
    nearest->index = index;
    nearest->dist_sq = float(distance_squared);
    nearest->co[0] = float(closest.x);
    nearest->co[1] = float(closest.y);
    nearest->co[2] = float(closest.z);
  }
}

/** Signed distance from a point to a 2D segment's line side, for a revolved outline. */
static double2 closest_on_segment_2d(const double2 &p, const double2 &a, const double2 &b)
{
  const double2 ab = b - a;
  const double t = std::clamp(dot(p - a, ab) / std::max(dot(ab, ab), 1e-300), 0.0, 1.0);
  return a + ab * t;
}

/**
 * The face of a solid that a point inside it leaves through: the nearest one, unless another
 * face nearly as near faces the \a hint better. The hint is the outward normal of the other
 * body's surface at the point, so a corner resting on a face exactly above an edge of it is
 * held up by that face rather than pushed out through the side.
 * \param offsets: Signed distances to each face's plane, negative inside.
 */
static int pick_face(const Span<double> offsets,
                     const Span<double3> normals,
                     const double3 *hint,
                     const double tolerance)
{
  int nearest = 0;
  for (const int i : offsets.index_range()) {
    if (offsets[i] > offsets[nearest]) {
      nearest = i;
    }
  }
  if (!hint || math::is_zero(*hint)) {
    return nearest;
  }
  int chosen = nearest;
  double facing = dot(normals[nearest], *hint);
  for (const int i : offsets.index_range()) {
    if (offsets[i] >= offsets[nearest] - tolerance) {
      const double f = dot(normals[i], *hint);
      if (f < facing - 1e-9) {
        chosen = i;
        facing = f;
      }
    }
  }
  return chosen;
}

static double signed_distance(const ShapeGeometry &g,
                              const double3 &p,
                              double &side,
                              double3 &r_normal,
                              const double3 *hint = nullptr);

static double outline_distance(const ShapeGeometry &g,
                               const double3 &p,
                               double &side,
                               double3 &r_normal,
                               const double3 *hint)
{
  double distance = 0.0;
  switch (g.type) {
    case ShapeType::Box: {
      const double3 &h = g.half_extents;
      const double3 q = math::abs(p) - h;
      const double3 outside = math::max(q, double3(0));
      const double out = length(outside);
      if (out > 0.0) {
        r_normal = double3(p.x < 0.0 ? -outside.x : outside.x,
                           p.y < 0.0 ? -outside.y : outside.y,
                           p.z < 0.0 ? -outside.z : outside.z) /
                   out;
        distance = out;
      }
      else {
        const std::array<double, 3> offsets = {q.x, q.y, q.z};
        const std::array<double3, 3> normals = {double3(p.x < 0.0 ? -1.0 : 1.0, 0.0, 0.0),
                                                double3(0.0, p.y < 0.0 ? -1.0 : 1.0, 0.0),
                                                double3(0.0, 0.0, p.z < 0.0 ? -1.0 : 1.0)};
        const int axis = pick_face(offsets, normals, hint, g.face_tolerance);
        r_normal = normals[axis];
        distance = offsets[axis];
      }
      break;
    }
    case ShapeType::Sphere: {
      const double l = length(p);
      r_normal = l > 1e-12 ? p / l : double3(0.0, 0.0, 1.0);
      distance = l - g.radius;
      break;
    }
    case ShapeType::Capsule: {
      const double3 axis_point(0.0, 0.0, std::clamp(p.z, -g.half_height, g.half_height));
      const double3 v = p - axis_point;
      const double l = length(v);
      r_normal = l > 1e-12 ? v / l : double3(1.0, 0.0, 0.0);
      distance = l - g.radius;
      break;
    }
    case ShapeType::Cylinder:
    case ShapeType::Cone: {
      const double rho = std::hypot(p.x, p.y);
      const double2 radial = rho > 1e-12 ? double2(p.x, p.y) / rho : double2(1.0, 0.0);
      const double hh = g.half_height;
      const double2 q(rho, p.z);
      /* The outline in the (radius, height) half plane, without the axis. */
      const double2 top_axis(0.0, hh), rim_top(g.radius, hh), rim_bottom(g.radius, -hh),
          bottom_axis(0.0, -hh);
      const bool cone = g.type == ShapeType::Cone;
      Vector<std::pair<double2, double2>, 3> segments;
      if (cone) {
        segments.append({top_axis, rim_bottom});
      }
      else {
        segments.append({top_axis, rim_top});
        segments.append({rim_top, rim_bottom});
      }
      segments.append({rim_bottom, bottom_axis});
      double best = 1e300;
      double2 closest(0);
      for (const auto &[a, b] : segments) {
        const double2 c = closest_on_segment_2d(q, a, b);
        const double d = math::length_squared(q - c);
        if (d < best) {
          best = d;
          closest = c;
        }
      }
      const bool inside = cone ? (p.z >= -hh && p.z <= hh &&
                                  rho <= g.radius * (hh - p.z) / std::max(2.0 * hh, 1e-300)) :
                                 (std::abs(p.z) <= hh && rho <= g.radius);
      if (inside) {
        const double3 out(radial.x, radial.y, 0.0);
        if (cone) {
          const double2 slant = math::normalize(double2(2.0 * hh, g.radius));
          const std::array<double, 2> offsets = {-p.z - hh, dot(slant, q - top_axis)};
          const std::array<double3, 2> normals = {
              double3(0.0, 0.0, -1.0), double3(out.x * slant.x, out.y * slant.x, slant.y)};
          const int face = pick_face(offsets, normals, hint, g.face_tolerance);
          r_normal = normals[face];
          distance = offsets[face];
        }
        else {
          const std::array<double, 3> offsets = {p.z - hh, -p.z - hh, rho - g.radius};
          const std::array<double3, 3> normals = {
              double3(0.0, 0.0, 1.0), double3(0.0, 0.0, -1.0), out};
          const int face = pick_face(offsets, normals, hint, g.face_tolerance);
          r_normal = normals[face];
          distance = offsets[face];
        }
        break;
      }
      const double d = std::sqrt(best);
      double2 n2;
      if (d > 1e-12) {
        n2 = (q - closest) / d * (inside ? -1.0 : 1.0);
      }
      else if (std::abs(closest.y) >= hh - 1e-12 && (!cone || closest.y < 0.0)) {
        n2 = double2(0.0, closest.y < 0.0 ? -1.0 : 1.0);
      }
      else if (cone) {
        n2 = math::normalize(double2(2.0 * hh, g.radius));
      }
      else {
        n2 = double2(1.0, 0.0);
      }
      r_normal = double3(radial.x * n2.x, radial.y * n2.x, n2.y);
      distance = inside ? -d : d;
      break;
    }
    case ShapeType::ConvexHull: {
      if (g.planes.is_empty()) {
        r_normal = double3(0.0, 0.0, 1.0);
        return 1e300;
      }
      Vector<double, 32> offsets;
      Vector<double3, 32> normals;
      for (const double4 &plane : g.planes) {
        normals.append(double3(plane.x, plane.y, plane.z));
        offsets.append(dot(normals.last(), p) - plane.w);
      }
      int face = 0;
      for (const int i : offsets.index_range()) {
        if (offsets[i] > offsets[face]) {
          face = i;
        }
      }
      if (offsets[face] <= 0.0) {
        face = pick_face(offsets, normals, hint, g.face_tolerance);
      }
      distance = offsets[face];
      r_normal = normals[face];
      break;
    }
    case ShapeType::Mesh: {
      NearestTriangle data{&g, p};
      BVHTreeNearest nearest;
      nearest.index = -1;
      nearest.dist_sq = FLT_MAX;
      BLI_bvhtree_find_nearest(
          g.tree.get(), float3(p), &nearest, nearest_triangle_callback, &data);
      if (data.triangle < 0) {
        r_normal = double3(0.0, 0.0, 1.0);
        return 1e300;
      }
      const double3 &face_normal = g.triangle_normals[data.triangle];
      const double3 v = p - data.closest;
      if (side == 0.0) {
        side = dot(v, face_normal) >= 0.0 ? 1.0 : -1.0;
      }
      const double l = std::sqrt(data.distance_squared);
      if (l < 1e-12) {
        r_normal = face_normal * side;
        distance = 0.0;
      }
      else if (dot(v, face_normal) * side >= 0.0) {
        r_normal = v / l;
        distance = l;
      }
      else {
        r_normal = -v / l;
        distance = -l;
      }
      break;
    }
    case ShapeType::Compound: {
      distance = 1e300;
      r_normal = double3(0.0, 0.0, 1.0);
      for (const ShapeGeometry::Child &child : g.children) {
        const double3 local = rotate(conjugate(child.rotation), p - child.location);
        double3 normal;
        double3 child_hint;
        if (hint) {
          child_hint = rotate(conjugate(child.rotation), *hint);
        }
        const double d = signed_distance(
            *child.geometry, local, side, normal, hint ? &child_hint : nullptr);
        if (d < distance) {
          distance = d;
          r_normal = rotate(child.rotation, normal);
        }
      }
      return distance;
    }
  }
  return distance - g.skin;
}

/**
 * Signed distance from \a p, in the shape's frame, to its collision surface, and the outward
 * normal there. Meshes and flat shapes have two sides: \a side keeps a point on the side it came
 * from, and 0 picks the side it is on.
 */
static double signed_distance(const ShapeGeometry &g,
                              const double3 &p,
                              double &side,
                              double3 &r_normal,
                              const double3 *hint)
{
  if (g.thin_axis < 0) {
    return outline_distance(g, p, side, r_normal, hint);
  }
  const int axis = g.thin_axis;
  const double offset = p[axis] - g.thin_center;
  if (side == 0.0) {
    side = offset >= 0.0 ? 1.0 : -1.0;
  }
  double3 projected = p;
  projected[axis] = g.thin_center;
  double3 normal;
  double projected_side = side;
  if (outline_distance(g, projected, projected_side, normal, nullptr) + g.skin > 1e-9) {
    /* Beside the shape: the distance to its rim. */
    return outline_distance(g, p, side, r_normal, hint);
  }
  r_normal = double3(0);
  r_normal[axis] = side;
  return side * offset - g.thin_half - g.skin;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Bodies and Joints
 * \{ */

RigidBody::RigidBody() = default;
RigidBody::~RigidBody() = default;

void RigidBody::update_geometry()
{
  if (!this->shape) {
    this->geometry.reset();
    return;
  }
  if (!this->geometry || this->geometry_shape != this->shape ||
      this->geometry_version != this->shape->version || this->geometry_scale != this->scale)
  {
    this->geometry = build_geometry(*this->shape, this->scale);
    this->geometry_shape = this->shape;
    this->geometry_version = this->shape->version;
    this->geometry_scale = this->scale;
  }
}

void RigidBody::set_mass(const double value)
{
  this->mass = std::max(value, 0.0);
}

/** Give the body's state the inverse mass and inertia that the solver uses this step. */
static void update_inverse_mass(RigidBody &body)
{
  Body &state = body.state;
  if (!body.is_moving() || !body.geometry) {
    state.inverse_mass = 0.0;
    state.inverse_inertia = double3(0);
    return;
  }
  state.inverse_mass = 1.0 / body.mass;
  for (const int i : IndexRange(3)) {
    const double moment = body.mass * body.geometry->unit_inertia[i];
    state.inverse_inertia[i] = moment > 1e-300 ? 1.0 / moment : 0.0;
  }
}

static double3 to_local(const Body &body, const double3 &world)
{
  return rotate(conjugate(body.rotation), world - body.position);
}

static double3 previous_to_world(const Body &body, const double3 &local)
{
  return body.previous_position + rotate(body.previous_rotation, local);
}

static double3 previous_to_local(const Body &body, const double3 &world)
{
  return rotate(conjugate(body.previous_rotation), world - body.previous_position);
}

static double3 axis_of(const Rotation &q, const int i)
{
  double3 axis(0);
  axis[i] = 1.0;
  return rotate(q, axis);
}

/** Euler angles of a rotation that is X, then Y, then Z about the rotating axes. */
static double3 to_euler(const Rotation &q)
{
  const double m00 = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  const double m01 = 2.0 * (q.x * q.y - q.w * q.z);
  const double m02 = 2.0 * (q.x * q.z + q.w * q.y);
  const double m12 = 2.0 * (q.y * q.z - q.w * q.x);
  const double m22 = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);
  return double3(std::atan2(-m12, m22), std::asin(std::clamp(m02, -1.0, 1.0)), std::atan2(-m01, m00));
}

static Rotation from_euler(const double3 &angles)
{
  const Rotation x{std::cos(0.5 * angles.x), std::sin(0.5 * angles.x), 0.0, 0.0};
  const Rotation y{std::cos(0.5 * angles.y), 0.0, std::sin(0.5 * angles.y), 0.0};
  const Rotation z{std::cos(0.5 * angles.z), 0.0, 0.0, std::sin(0.5 * angles.z)};
  return x * y * z;
}

struct JointPose {
  double3 point_a, point_b;
  Rotation frame_a, frame_b;
};

static JointPose joint_pose(const RigidJoint &joint)
{
  const Body &a = joint.a->state;
  const Body &b = joint.b->state;
  return {a.to_world(joint.point_a),
          b.to_world(joint.point_b),
          a.rotation * joint.frame_a,
          b.rotation * joint.frame_b};
}

void RigidJoint::set_frames(const double3 &pivot, const Rotation &orientation)
{
  this->point_a = to_local(this->a->state, pivot);
  this->point_b = to_local(this->b->state, pivot);
  this->frame_a = conjugate(this->a->state.rotation) * orientation;
  this->frame_b = conjugate(this->b->state.rotation) * orientation;
}

void RigidJoint::set_equilibrium()
{
  const JointPose pose = joint_pose(*this);
  const double3 offset = pose.point_b - pose.point_a;
  const double3 angles = to_euler(conjugate(pose.frame_a) * pose.frame_b);
  for (const int i : IndexRange(3)) {
    this->axes[i].equilibrium = dot(offset, axis_of(pose.frame_a, i));
    this->axes[3 + i].equilibrium = angles[i];
  }
}

/** Move \a body by the positional \a impulse at the world offset \a arm. */
static void push(RigidBody &body, const double3 &impulse, const double3 &arm)
{
  Body &s = body.state;
  if (!s.is_dynamic()) {
    return;
  }
  s.position += impulse * s.inverse_mass * body.linear_factor;
  s.rotation = turn(s.rotation, s.apply_inverse_inertia(cross(arm, impulse)) * body.angular_factor);
}

/** Turn \a body by the angular positional \a impulse. */
static void twist(RigidBody &body, const double3 &impulse)
{
  Body &s = body.state;
  if (!s.is_dynamic()) {
    return;
  }
  s.rotation = turn(s.rotation, s.apply_inverse_inertia(impulse) * body.angular_factor);
}

/** Change \a body's velocities by the \a impulse at the world offset \a arm. */
static void kick(RigidBody &body, const double3 &impulse, const double3 &arm)
{
  Body &s = body.state;
  if (!s.is_dynamic()) {
    return;
  }
  s.velocity += impulse * s.inverse_mass * body.linear_factor;
  s.angular_velocity += s.apply_inverse_inertia(cross(arm, impulse)) * body.angular_factor;
}

static void spin(RigidBody &body, const double3 &impulse)
{
  Body &s = body.state;
  if (!s.is_dynamic()) {
    return;
  }
  s.angular_velocity += s.apply_inverse_inertia(impulse) * body.angular_factor;
}

static double3 point_velocity(const Body &body, const double3 &arm)
{
  return body.velocity + cross(body.angular_velocity, arm);
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name World
 * \{ */

RigidWorld::RigidWorld() = default;
RigidWorld::~RigidWorld()
{
  for (RigidBody *body : this->bodies) {
    body->world = nullptr;
  }
  for (RigidJoint *joint : this->joints) {
    joint->world = nullptr;
  }
}

void RigidWorld::add_body(RigidBody &body)
{
  if (body.world == this) {
    return;
  }
  body.world = this;
  this->bodies.append(&body);
}

void RigidWorld::remove_body(RigidBody &body)
{
  const int64_t index = this->bodies.first_index_of_try(&body);
  if (index != -1) {
    this->bodies.remove_and_reorder(index);
  }
  body.world = nullptr;
  this->contacts_.clear();
}

void RigidWorld::add_joint(RigidJoint &joint)
{
  if (joint.world == this) {
    return;
  }
  joint.world = this;
  this->joints.append(&joint);
}

void RigidWorld::ignore_pair(const RigidBody &a, const RigidBody &b)
{
  this->ignored_.append({std::min(&a, &b), std::max(&a, &b)});
}

void RigidWorld::remove_joint(RigidJoint &joint)
{
  const int64_t index = this->joints.first_index_of_try(&joint);
  if (index != -1) {
    this->joints.remove_and_reorder(index);
  }
  joint.world = nullptr;
}

static void wake(RigidBody &body)
{
  if (body.sleeping) {
    body.sleeping = false;
    body.still_time = 0.0;
    update_inverse_mass(body);
  }
}

/** Whether \a pusher moves into \a sleeper fast enough to wake it. */
static bool pushes(const RigidBody &pusher, const RigidBody &sleeper)
{
  if (pusher.sleeping || !sleeper.sleeping) {
    return false;
  }
  const double speed = length(pusher.state.velocity);
  const double spin = length(pusher.state.angular_velocity);
  if (pusher.kinematic || pusher.mass <= 0.0) {
    return speed > 1e-6 || spin > 1e-6;
  }
  return speed > sleeper.linear_sleep_threshold || spin > sleeper.angular_sleep_threshold;
}

void RigidWorld::find_contacts(const double dt)
{
  this->contacts_.clear();
  struct Entry {
    RigidBody *body;
    double3 center;
    double reach;
  };
  Vector<Entry> entries;
  for (RigidBody *body : this->bodies) {
    if (!body->geometry) {
      continue;
    }
    const double reach = body->geometry->bounding_radius + length(body->state.velocity) * dt +
                         contact_margin;
    entries.append({body, body->state.position, reach});
  }
  std::sort(entries.begin(), entries.end(), [](const Entry &a, const Entry &b) {
    return a.center.x - a.reach < b.center.x - b.reach;
  });
  Set<std::pair<const RigidBody *, const RigidBody *>> excluded;
  for (const RigidJoint *joint : this->joints) {
    if (joint->disable_collisions && joint->enabled && !joint->broken) {
      excluded.add({std::min(joint->a, joint->b), std::max(joint->a, joint->b)});
    }
  }
  for (const auto &pair : bound_pairs) {
    excluded.add(pair);
  }
  for (const auto &pair : this->ignored_) {
    excluded.add(pair);
  }

  const auto collect = [&](RigidBody &a, RigidBody &b, const double speculative) {
    const ShapeGeometry &ga = *a.geometry;
    const ShapeGeometry &gb = *b.geometry;
    const double friction = a.friction * b.friction;
    const double restitution = a.restitution * b.restitution;
    /* Meshes and flat shapes keep a body on the side its center was on at the start of the
     * step. A point of it may have ended the last step a little past the surface under a
     * load. */
    double pair_side = 0.0;
    if (gb.thin_axis >= 0 || ELEM(gb.type, ShapeType::Mesh, ShapeType::Compound)) {
      double3 normal;
      signed_distance(gb, previous_to_local(b.state, a.state.previous_position), pair_side, normal);
    }
    const auto test = [&](const int i) {
      const double r = ga.sample_radii[i];
      const double3 p = to_local(b.state, a.state.to_world(ga.samples[i]));
      const double reach = r + speculative;
      for (const int axis : IndexRange(3)) {
        if (axis == gb.thin_axis && (p[axis] - gb.thin_center) * pair_side < 0.0) {
          /* Past a flat shape, at any depth. */
          continue;
        }
        if (p[axis] < gb.bounds_min[axis] - reach || p[axis] > gb.bounds_max[axis] + reach) {
          return;
        }
      }
      double side = pair_side;
      double3 normal;
      const double3 hint = rotate(conjugate(b.state.rotation),
                                  rotate(a.state.rotation, ga.sample_normals[i]));
      if (signed_distance(gb, p, side, normal, &hint) - r > speculative) {
        return;
      }
      Contact contact{&a, &b, ga.samples[i], r, side, friction, restitution};
      contact.local_normal = ga.sample_normals[i];
      /* Overlap from before this step only resolves gradually. */
      double previous_side = side;
      const double3 previous_hint = rotate(conjugate(b.state.previous_rotation),
                                           rotate(a.state.previous_rotation, contact.local_normal));
      const double overlap = r - signed_distance(gb,
                                                 previous_to_local(b.state,
                                                                   previous_to_world(
                                                                       a.state, ga.samples[i])),
                                                 previous_side,
                                                 normal,
                                                 &previous_hint);
      contact.allowed_overlap = std::max(overlap - max_separation_speed * dt, 0.0);
      this->contacts_.append(contact);
    };
    if (ga.sample_tree) {
      const double3 center = to_local(a.state, b.state.position);
      BLI_bvhtree_range_query_cpp(
          *ga.sample_tree,
          float3(center),
          float(gb.bounding_radius + speculative + ga.max_sample_radius),
          [&](const int index, const float3 & /*co*/, const float /*dist_sq*/) { test(index); });
    }
    else {
      for (const int i : ga.samples.index_range()) {
        test(i);
      }
    }
  };

  for (const int i : entries.index_range()) {
    const Entry &first = entries[i];
    for (int64_t j = i + 1; j < entries.size(); j++) {
      const Entry &second = entries[j];
      if (second.center.x - second.reach > first.center.x + first.reach) {
        break;
      }
      RigidBody &a = *first.body;
      RigidBody &b = *second.body;
      const bool a_moves = a.is_moving(), b_moves = b.is_moving();
      const bool wakes = pushes(b, a) || pushes(a, b);
      if (!a_moves && !b_moves && !wakes) {
        continue;
      }
      if ((a.collision_groups & b.collision_groups) == 0) {
        continue;
      }
      if (length(first.center - second.center) > first.reach + second.reach) {
        continue;
      }
      if (excluded.contains({std::min(&a, &b), std::max(&a, &b)})) {
        continue;
      }
      const int64_t before = this->contacts_.size();
      const double speculative = length(a.state.velocity - b.state.velocity) * dt +
                                 contact_margin;
      collect(a, b, speculative);
      collect(b, a, speculative);
      if (this->contacts_.size() > before) {
        if (pushes(b, a)) {
          wake(a);
        }
        if (pushes(a, b)) {
          wake(b);
        }
      }
    }
  }
}

static void solve_contact(Contact &c)
{
  RigidBody &a = *c.a;
  RigidBody &b = *c.b;
  if (!a.state.is_dynamic() && !b.state.is_dynamic()) {
    return;
  }
  const double3 point = a.state.to_world(c.local);
  double3 normal_local;
  const double3 hint = rotate(conjugate(b.state.rotation),
                              rotate(a.state.rotation, c.local_normal));
  const double distance = signed_distance(
      *b.geometry, to_local(b.state, point), c.side, normal_local, &hint);
  const double penetration = c.radius - distance - c.allowed_overlap;
  if (penetration <= 0.0) {
    return;
  }
  const double3 normal = rotate(b.state.rotation, normal_local);
  const double3 on_a = point - normal * c.radius;
  const double3 on_b = point - normal * (distance + c.allowed_overlap);
  const double3 arm_a = on_a - a.state.position;
  const double3 arm_b = on_b - b.state.position;
  const double weight = a.state.positional_weight(arm_a, normal) +
                        b.state.positional_weight(arm_b, normal);
  if (!(weight > 0.0)) {
    return;
  }
  const double3 local_a = to_local(a.state, on_a);
  const double3 local_b = to_local(b.state, on_b);
  const double step = penetration / weight;
  push(a, normal * step, arm_a);
  push(b, -normal * step, arm_b);
  c.lambda_normal += step;

  /* Static friction holds the contact points together while the normal force allows it. */
  const double3 now_a = a.state.to_world(local_a);
  const double3 now_b = b.state.to_world(local_b);
  const double3 motion = (now_a - previous_to_world(a.state, local_a)) -
                         (now_b - previous_to_world(b.state, local_b));
  const double3 slip = motion - normal * dot(motion, normal);
  c.normal = normal;
  c.arm_a = now_a - a.state.position;
  c.arm_b = now_b - b.state.position;
  const double slip_length = length(slip);
  if (slip_length < 1e-12 || c.friction <= 0.0) {
    return;
  }
  const double3 tangent = slip / slip_length;
  const double tangent_weight = a.state.positional_weight(c.arm_a, tangent) +
                                b.state.positional_weight(c.arm_b, tangent);
  if (!(tangent_weight > 0.0)) {
    return;
  }
  /* Each point of a resting face holds its share: up to the friction cone of its own load. */
  const double tangent_step = std::min(slip_length / tangent_weight,
                                       c.friction * c.lambda_normal - c.lambda_tangent);
  if (tangent_step > 0.0) {
    push(a, -tangent * tangent_step, c.arm_a);
    push(b, tangent * tangent_step, c.arm_b);
    c.lambda_tangent += tangent_step;
  }
}

static double clamp_error(const JointAxis &axis, const double value)
{
  if (axis.is_locked()) {
    return value - axis.lower;
  }
  if (axis.is_free()) {
    return 0.0;
  }
  if (value < axis.lower) {
    return value - axis.lower;
  }
  if (value > axis.upper) {
    return value - axis.upper;
  }
  return 0.0;
}

static void solve_joint(RigidJoint &joint, const double dt)
{
  if (!joint.enabled || joint.broken) {
    return;
  }
  RigidBody &a = *joint.a;
  RigidBody &b = *joint.b;
  if (!a.state.is_dynamic() && !b.state.is_dynamic()) {
    return;
  }
  const double inverse_dt_squared = 1.0 / (dt * dt);
  /* Linear axes, in the first body's joint frame. */
  {
    const JointPose pose = joint_pose(joint);
    const double3 offset = pose.point_b - pose.point_a;
    double3 correction(0);
    for (const int i : IndexRange(3)) {
      const double3 axis = axis_of(pose.frame_a, i);
      correction += axis * clamp_error(joint.axes[i], dot(offset, axis));
    }
    const double error = length(correction);
    if (error > 1e-12) {
      const double3 direction = correction / error;
      const double3 arm_a = pose.point_a - a.state.position;
      const double3 arm_b = pose.point_b - b.state.position;
      const double weight = a.state.positional_weight(arm_a, direction) +
                            b.state.positional_weight(arm_b, direction);
      if (weight > 0.0) {
        const double step = error / weight;
        push(a, direction * step, arm_a);
        push(b, -direction * step, arm_b);
        joint.linear_lambda += step;
        joint.linear_load += direction * step;
      }
    }
    for (const int i : IndexRange(3)) {
      const JointAxis &axis_settings = joint.axes[i];
      if (!axis_settings.spring || axis_settings.is_locked() || axis_settings.stiffness <= 0.0) {
        continue;
      }
      const JointPose now = joint_pose(joint);
      const double3 axis = axis_of(now.frame_a, i);
      const double value = dot(now.point_b - now.point_a, axis) - axis_settings.equilibrium;
      const double3 arm_a = now.point_a - a.state.position;
      const double3 arm_b = now.point_b - b.state.position;
      const double weight = a.state.positional_weight(arm_a, axis) +
                            b.state.positional_weight(arm_b, axis);
      const double alpha = inverse_dt_squared / axis_settings.stiffness;
      double &lambda = joint.spring_lambdas[i];
      const double step = (value - alpha * lambda) / (weight + alpha);
      joint.linear_load += axis * step;
      lambda += step;
      push(a, axis * step, arm_a);
      push(b, -axis * step, arm_b);
    }
  }
  /* Angular axes: Euler angles of the second frame in the first. */
  {
    const JointPose pose = joint_pose(joint);
    const double3 angles = to_euler(conjugate(pose.frame_a) * pose.frame_b);
    double3 target = angles;
    bool limited = false;
    for (const int i : IndexRange(3)) {
      const double error = clamp_error(joint.axes[3 + i], angles[i]);
      if (error != 0.0) {
        target[i] -= error;
        limited = true;
      }
    }
    if (limited) {
      const double3 error = rotation_vector(pose.frame_b, pose.frame_a * from_euler(target));
      const double angle = length(error);
      if (angle > 1e-12) {
        const double3 direction = error / angle;
        const double weight = a.state.angular_weight(direction) +
                              b.state.angular_weight(direction);
        if (weight > 0.0) {
          const double step = angle / weight;
          twist(b, direction * step);
          twist(a, -direction * step);
          joint.angular_lambda += step;
          joint.angular_load += -direction * step;
        }
      }
    }
    for (const int i : IndexRange(3)) {
      const JointAxis &axis_settings = joint.axes[3 + i];
      if (!axis_settings.spring || axis_settings.is_locked() || axis_settings.stiffness <= 0.0) {
        continue;
      }
      const JointPose now = joint_pose(joint);
      const double value = to_euler(conjugate(now.frame_a) * now.frame_b)[i] -
                           axis_settings.equilibrium;
      const double3 axis = axis_of(now.frame_a, i);
      const double weight = a.state.angular_weight(axis) + b.state.angular_weight(axis);
      const double alpha = inverse_dt_squared / axis_settings.stiffness;
      double &lambda = joint.spring_lambdas[3 + i];
      const double step = (value - alpha * lambda) / (weight + alpha);
      joint.angular_load += axis * step;
      lambda += step;
      twist(b, -axis * step);
      twist(a, axis * step);
    }
  }
}

void RigidWorld::solve_pass(const double dt)
{
  for (RigidJoint *joint : this->joints) {
    solve_joint(*joint, dt);
  }
  for (Contact &contact : this->contacts_) {
    solve_contact(contact);
  }
  /* Propagate the load down the stack and balance the order of face samples. */
  if (contacts_.size() > 1) {
    for (int64_t i = contacts_.size(); i-- > 0;) {
      solve_contact(contacts_[i]);
    }
  }
  /* A reverse sweep transmits reactions back along chains in this pass. */
  if (joints.size() > 1) {
    for (int64_t i = joints.size(); i-- > 0;) {
      solve_joint(*joints[i], dt);
    }
  }
}

/** Remove the velocity along \a axis at a rate, without reversing it. */
static void damp_linear(RigidBody &a,
                        RigidBody &b,
                        const double3 &arm_a,
                        const double3 &arm_b,
                        const double3 &axis,
                        const double rate,
                        const double dt)
{
  const double speed = dot(point_velocity(b.state, arm_b) - point_velocity(a.state, arm_a), axis);
  const double weight = a.state.positional_weight(arm_a, axis) +
                        b.state.positional_weight(arm_b, axis);
  if (!(weight > 0.0) || rate <= 0.0) {
    return;
  }
  const double impulse = std::min(rate * dt, 1.0 / weight) * speed;
  kick(a, axis * impulse, arm_a);
  kick(b, -axis * impulse, arm_b);
}

static void damp_angular(
    RigidBody &a, RigidBody &b, const double3 &axis, const double rate, const double dt)
{
  const double speed = dot(b.state.angular_velocity - a.state.angular_velocity, axis);
  const double weight = a.state.angular_weight(axis) + b.state.angular_weight(axis);
  if (!(weight > 0.0) || rate <= 0.0) {
    return;
  }
  const double impulse = std::min(rate * dt, 1.0 / weight) * speed;
  spin(a, axis * impulse);
  spin(b, -axis * impulse);
}

static void solve_joint_velocities(RigidJoint &joint, const double dt)
{
  if (!joint.enabled || joint.broken) {
    return;
  }
  RigidBody &a = *joint.a;
  RigidBody &b = *joint.b;
  if (!a.state.is_dynamic() && !b.state.is_dynamic()) {
    return;
  }
  const JointPose pose = joint_pose(joint);
  const double3 arm_a = pose.point_a - a.state.position;
  const double3 arm_b = pose.point_b - b.state.position;
  for (const int i : IndexRange(6)) {
    const JointAxis &axis_settings = joint.axes[i];
    if (!axis_settings.spring || axis_settings.is_locked() || axis_settings.damping <= 0.0) {
      continue;
    }
    const double3 axis = axis_of(pose.frame_a, i % 3);
    const double weight = i < 3 ? a.state.positional_weight(arm_a, axis) +
                                      b.state.positional_weight(arm_b, axis) :
                                  a.state.angular_weight(axis) + b.state.angular_weight(axis);
    if (!(weight > 0.0)) {
      continue;
    }
    /* The second spring type damps by a rate, the first by a fraction of critical damping. */
    const double rate = joint.spring_damping_is_fraction ?
                            axis_settings.damping * 2.0 *
                                std::sqrt(axis_settings.stiffness / weight) :
                            axis_settings.damping;
    if (i < 3) {
      damp_linear(a, b, arm_a, arm_b, axis, rate, dt);
    }
    else {
      damp_angular(a, b, axis, rate, dt);
    }
  }
  const double3 motor_axis = axis_of(pose.frame_a, 0);
  if (joint.linear_motor) {
    const double speed = dot(point_velocity(b.state, arm_b) - point_velocity(a.state, arm_a),
                             motor_axis);
    const double weight = a.state.positional_weight(arm_a, motor_axis) +
                          b.state.positional_weight(arm_b, motor_axis);
    if (weight > 0.0) {
      const double limit = joint.linear_motor_max_force * dt;
      const double impulse = std::clamp(
          (joint.linear_motor_velocity - speed) / weight, -limit, limit);
      kick(b, motor_axis * impulse, arm_b);
      kick(a, -motor_axis * impulse, arm_a);
    }
  }
  if (joint.angular_motor) {
    const double speed = dot(b.state.angular_velocity - a.state.angular_velocity, motor_axis);
    const double weight = a.state.angular_weight(motor_axis) + b.state.angular_weight(motor_axis);
    if (weight > 0.0) {
      const double limit = joint.angular_motor_max_force * dt;
      const double impulse = std::clamp(
          (joint.angular_motor_velocity - speed) / weight, -limit, limit);
      spin(b, motor_axis * impulse);
      spin(a, -motor_axis * impulse);
    }
  }
}

void RigidWorld::solve_velocities(const double dt)
{
  const double rest_speed = 2.0 * length(this->gravity) * dt;
  Vector<double> friction_used(this->contacts_.size(), 0.0);
  Vector<double> rolling_used(this->contacts_.size(), 0.0);
  Vector<double> target_speeds(this->contacts_.size(), 0.0);
  for (const int i : this->contacts_.index_range()) {
    const Contact &c = this->contacts_[i];
    if (c.lambda_normal <= 0.0) {
      continue;
    }
    /* Bounce back from the approach speed. Slow contacts rest. */
    const RigidBody &a = *c.a;
    const RigidBody &b = *c.b;
    const double3 before = (a.velocity_before + cross(a.angular_velocity_before, c.arm_a)) -
                           (b.velocity_before + cross(b.angular_velocity_before, c.arm_b));
    const double approach = dot(c.normal, before);
    if (std::abs(approach) > rest_speed) {
      target_speeds[i] = std::max(-c.restitution * approach, 0.0);
    }
  }
  /* Like the positions, the contacts of a body correct each other's velocities in turn, so
   * several passes are needed before an impact on many points stays even. */
  for ([[maybe_unused]] const int pass : IndexRange(std::max(this->iterations, 1))) {
    for (const int i : this->contacts_.index_range()) {
      const Contact &c = this->contacts_[i];
      if (c.lambda_normal <= 0.0) {
        continue;
      }
      RigidBody &a = *c.a;
      RigidBody &b = *c.b;
      const double3 &n = c.normal;
      const double3 relative = point_velocity(a.state, c.arm_a) -
                               point_velocity(b.state, c.arm_b);
      const double3 sliding = relative - n * dot(n, relative);
      const double slide_speed = length(sliding);
      const double friction_limit = c.friction * c.lambda_normal / dt;
      if (slide_speed > 1e-12 && friction_used[i] < friction_limit) {
        /* Dynamic friction, at most the friction coefficient times the normal impulse. */
        const double3 tangent = sliding / slide_speed;
        const double weight = a.state.positional_weight(c.arm_a, tangent) +
                              b.state.positional_weight(c.arm_b, tangent);
        if (weight > 0.0) {
          const double impulse = std::min(friction_limit - friction_used[i],
                                          slide_speed / weight);
          kick(a, -tangent * impulse, c.arm_a);
          kick(b, tangent * impulse, c.arm_b);
          friction_used[i] += impulse;
        }
      }
      /* Resist relative rolling, leaving spin about the normal free. Bound
       * the angular impulse over all sweeps by load times effective radius. */
      const double resistance = std::max(a.rolling_resistance, b.rolling_resistance);
      if (resistance > 0.0) {
        const double3 relative_spin = a.state.angular_velocity - b.state.angular_velocity;
        const double3 roll = relative_spin - n * dot(relative_spin, n);
        const double speed = length(roll);
        const double radius = std::min(length(c.arm_a), length(c.arm_b));
        const double remaining = resistance * radius * c.lambda_normal / dt - rolling_used[i];
        if (speed > 1e-12 && remaining > 0.0) {
          const double3 axis = roll / speed;
          const double weight = a.state.angular_weight(axis) + b.state.angular_weight(axis);
          if (weight > 0.0) {
            const double impulse = std::min(remaining, speed / weight);
            spin(a, -axis * impulse);
            spin(b, axis * impulse);
            rolling_used[i] += impulse;
          }
        }
      }
      /* Also drop the separation that the projection added. */
      const double now = dot(n,
                             point_velocity(a.state, c.arm_a) - point_velocity(b.state, c.arm_b));
      const double change = target_speeds[i] - now;
      const double weight = a.state.positional_weight(c.arm_a, n) +
                            b.state.positional_weight(c.arm_b, n);
      if (weight > 0.0 && change != 0.0) {
        const double impulse = change / weight;
        kick(a, n * impulse, c.arm_a);
        kick(b, -n * impulse, c.arm_b);
      }
    }
  }
  for (RigidJoint *joint : this->joints) {
    solve_joint_velocities(*joint, dt);
  }
}

/** Bullet's default time below the thresholds before a body sleeps. */
constexpr double deactivation_time = 2.0;

void RigidWorld::update_sleep(const double dt)
{
  for (RigidBody *body : this->bodies) {
    if (!body->is_moving() || !body->use_deactivation) {
      body->still_time = 0.0;
      continue;
    }
    if (length(body->state.velocity) < body->linear_sleep_threshold &&
        length(body->state.angular_velocity) < body->angular_sleep_threshold)
    {
      body->still_time += dt;
      if (body->still_time > deactivation_time) {
        body->sleeping = true;
        body->state.velocity = double3(0);
        body->state.angular_velocity = double3(0);
      }
    }
    else {
      body->still_time = 0.0;
    }
  }
}

void RigidWorld::begin_step(const double dt)
{
  /* Wake connected sleepers before integration, including when a motor is
   * enabled on a resting mechanism or an animated anchor starts moving. */
  Vector<RigidBody *> active;
  Map<RigidBody *, Vector<RigidBody *>> neighbors;
  for (RigidJoint *joint : joints) {
    if (!joint->enabled || joint->broken) {
      continue;
    }
    const bool driven = (joint->linear_motor && joint->linear_motor_velocity != 0.0) ||
                        (joint->angular_motor && joint->angular_motor_velocity != 0.0);
    for (RigidBody *body : {joint->a, joint->b}) {
      RigidBody *other = body == joint->a ? joint->b : joint->a;
      if (!body->kinematic && body->mass > 0.0) {
        neighbors.lookup_or_add_default(body).append(other);
        const bool moved = (other->kinematic || other->mass <= 0.0) &&
                           (other->state.position != other->state.previous_position ||
                            length(rotation_vector(other->state.previous_rotation,
                                                   other->state.rotation)) > 1e-10);
        if (driven || moved || length(body->force) > 0.0 || pushes(*other, *body)) {
          wake(*body);
          body->still_time = 0.0;
          active.append(body);
        }
      }
    }
  }
  while (!active.is_empty()) {
    RigidBody *body = active.pop_last();
    for (RigidBody *other : neighbors.lookup(body)) {
      if (other->sleeping && neighbors.contains(other)) {
        wake(*other);
        active.append(other);
      }
    }
  }
  for (RigidBody *body : this->bodies) {
    body->update_geometry();
    if (body->sleeping && length(body->force) > 0.0) {
      wake(*body);
    }
    update_inverse_mass(*body);
    Body &s = body->state;
    if (body->is_moving()) {
      body->velocity_before = s.velocity;
      body->angular_velocity_before = s.angular_velocity;
      s.previous_position = s.position;
      s.previous_rotation = s.rotation;
      s.velocity += (this->gravity * body->gravity_factor + body->force / body->mass) * dt;
      s.velocity *= std::pow(std::clamp(1.0 - body->linear_damping, 0.0, 1.0), dt);
      s.angular_velocity *= std::pow(std::clamp(1.0 - body->angular_damping, 0.0, 1.0), dt);
      s.velocity *= body->linear_factor;
      s.angular_velocity *= body->angular_factor;
      s.position += s.velocity * dt;
      s.angular_velocity += (spin_freely(s, dt) - s.angular_velocity) * body->angular_factor;
      s.rotation = turn_exactly(s.rotation, s.angular_velocity * dt);
    }
    else if (!body->sleeping) {
      /* Moved by its owner since the last step. */
      s.velocity = (s.position - s.previous_position) / dt;
      s.angular_velocity = rotation_vector(s.previous_rotation, s.rotation) / dt;
      body->velocity_before = s.velocity;
      body->angular_velocity_before = s.angular_velocity;
    }
  }
  this->find_contacts(dt);
  /* Resolve supports before their loads, independent of object insertion order.
   * Keep the original order of contacts within a pair. */
  if (length(this->gravity) > 0.0 && this->contacts_.size() > 1) {
    const auto height = [&](const Contact &c) {
      return -dot(c.a->state.position + c.b->state.position, this->gravity);
    };
    std::stable_sort(contacts_.begin(), contacts_.end(), [&](const Contact &a, const Contact &b) {
      return height(a) < height(b);
    });
  }
  for (RigidJoint *joint : this->joints) {
    joint->linear_load = double3(0);
    joint->angular_load = double3(0);
    joint->linear_lambda = 0.0;
    joint->angular_lambda = 0.0;
    joint->spring_lambdas.fill(0.0);
  }
}

void RigidWorld::end_step(const double dt)
{
  this->end_velocities(dt);
  this->finish_step(dt);
}

void RigidWorld::end_velocities(const double dt)
{
  for (RigidJoint *joint : this->joints) {
    /* Sum signed corrections before taking the magnitude. Equal and opposite
     * projections within a pass do not add to the joint's transmitted load. */
    const bool overload = (joint->breaking_force > 0.0 &&
                           length(joint->linear_load) > joint->breaking_force * dt * dt) ||
                          (joint->breaking_torque > 0.0 &&
                           length(joint->angular_load) > joint->breaking_torque * dt * dt);
    if (joint->enabled && !joint->broken &&
        (overload ||
         std::max(joint->linear_lambda, joint->angular_lambda) / dt > joint->breaking_threshold))
    {
      joint->broken = true;
    }
  }
  for (RigidBody *body : this->bodies) {
    if (body->state.is_dynamic()) {
      update_velocities(body->state, dt, 1.0);
      body->state.velocity *= body->linear_factor;
      body->state.angular_velocity *= body->angular_factor;
    }
  }
  this->solve_velocities(dt);
}

void RigidWorld::finish_step(const double dt)
{
  this->update_sleep(dt);
  for (RigidBody *body : this->bodies) {
    body->force = double3(0);
    body->state.previous_position = body->state.position;
    body->state.previous_rotation = body->state.rotation;
    if (!body->is_moving()) {
      body->state.velocity = double3(0);
      body->state.angular_velocity = double3(0);
    }
  }
}

void RigidWorld::step(const double dt)
{
  if (!(dt > 0.0)) {
    return;
  }
  this->begin_step(dt);
  for ([[maybe_unused]] const int iteration : IndexRange(std::max(this->iterations, 1))) {
    this->solve_pass(dt);
  }
  this->end_step(dt);
}

double surface_distance(const RigidBody &body,
                        const double3 &point,
                        double &side,
                        double3 &r_normal)
{
  double3 normal;
  const double distance = signed_distance(
      *body.geometry, to_local(body.state, point), side, normal);
  r_normal = rotate(body.state.rotation, normal);
  return distance;
}

double previous_surface_distance(const RigidBody &body,
                                 const double3 &point,
                                 double &side,
                                 double3 &r_normal)
{
  double3 normal;
  const double distance = signed_distance(
      *body.geometry, previous_to_local(body.state, point), side, normal);
  r_normal = rotate(body.state.previous_rotation, normal);
  return distance;
}

Span<double3> surface_points(const RigidBody &body)
{
  return body.geometry->samples;
}

Span<double> surface_point_radii(const RigidBody &body)
{
  return body.geometry->sample_radii;
}

double reach(const RigidBody &body)
{
  return body.geometry ? body.geometry->bounding_radius : 0.0;
}

void apply_position_impulse(RigidBody &body, const double3 &impulse, const double3 &arm)
{
  push(body, impulse, arm);
}

void apply_velocity_impulse(RigidBody &body, const double3 &impulse, const double3 &arm)
{
  kick(body, impulse, arm);
}

double3 velocity_at(const RigidBody &body, const double3 &arm)
{
  return point_velocity(body.state, arm);
}

bool RigidWorld::sweep(const RigidBody &body,
                       const double3 &start,
                       const double3 &end,
                       double3 &r_location,
                       double3 &r_hit_point,
                       double3 &r_normal) const
{
  if (!body.geometry) {
    return false;
  }
  const ShapeGeometry &g = *body.geometry;
  Vector<const RigidBody *> others;
  Vector<double> sides;
  for (const RigidBody *other : this->bodies) {
    if (other == &body || !other->geometry ||
        (other->collision_groups & body.collision_groups) == 0)
    {
      continue;
    }
    /* Meshes and flat shapes keep the side that the body starts on. */
    double side = 0.0;
    double3 normal;
    signed_distance(*other->geometry, to_local(other->state, start), side, normal);
    others.append(other);
    sides.append(side);
  }
  Body probe = body.state;
  /* The deepest point of the body inside another one at a position along the sweep. */
  const auto overlap = [&](const double3 &position, double3 &r_point, double3 &r_normal_out) {
    probe.position = position;
    double deepest = 0.0;
    for (const int o : others.index_range()) {
      const RigidBody &other = *others[o];
      const ShapeGeometry &go = *other.geometry;
      if (length(other.state.position - position) > g.bounding_radius + go.bounding_radius) {
        continue;
      }
      for (const int s : g.samples.index_range()) {
        const double3 point = probe.to_world(g.samples[s]);
        double side = sides[o];
        double3 normal;
        const double d = signed_distance(go, to_local(other.state, point), side, normal) -
                         g.sample_radii[s];
        if (d < deepest) {
          deepest = d;
          r_normal_out = rotate(other.state.rotation, normal);
          r_point = point - r_normal_out * g.sample_radii[s];
        }
      }
    }
    return deepest < 0.0;
  };
  const double distance = length(end - start);
  const double spacing = std::max(0.25 * g.bounding_radius, 1e-6);
  const int steps = std::clamp(int(std::ceil(distance / spacing)), 1, 1024);
  double free = 0.0;
  for (const int i : IndexRange(steps + 1)) {
    const double t = double(i) / steps;
    double3 point, normal;
    if (!overlap(math::interpolate(start, end, t), point, normal)) {
      free = t;
      continue;
    }
    if (i == 0) {
      r_location = start;
      r_hit_point = point;
      r_normal = normal;
      return true;
    }
    /* Narrow down where the body first touches. */
    double blocked = t;
    for ([[maybe_unused]] const int refine : IndexRange(30)) {
      const double middle = 0.5 * (free + blocked);
      double3 p, n;
      if (overlap(math::interpolate(start, end, middle), p, n)) {
        blocked = middle;
      }
      else {
        free = middle;
      }
    }
    overlap(math::interpolate(start, end, blocked), point, normal);
    r_location = math::interpolate(start, end, free);
    r_hit_point = point;
    r_normal = normal;
    return true;
  }
  return false;
}

/** \} */

}  // namespace blender::xpbd::rigid
