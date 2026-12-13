/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup sim
 *
 * Tetrahedral bodies: the volume's shear and volume constraints, and the optional skin
 * membrane on its boundary.
 */

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>

#include "BLI_map.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_vector.hh"
#include "BLI_ordered_edge.hh"
#include "BLI_set.hh"

#include "SIM_xpbd_world.hh"
#include "xpbd_material_response.hh"

namespace blender::xpbd {

static double3x3 edge_matrix(const Span<double3> positions, const std::array<int, 4> &vertices)
{
  const auto [a, b, c, d] = vertices;
  return {positions[b] - positions[a], positions[c] - positions[a], positions[d] - positions[a]};
}

/* A material constraint sees an embedded point through its supporting triangle.
 * Scatter its gradient before computing effective mass. In particular, two points
 * on the same triangle can move together and have almost no relative mobility. */
struct MembraneBindings {
  Span<int> indices;
  Span<Embedding> embeddings;

  template<size_t N> void refresh(Particles &sim, const std::array<int, N> &vertices) const
  {
    for (const int v : vertices) {
      if (indices[v] >= 0) {
        sim.positions[v] = embedded_position(sim.positions, embeddings[indices[v]]);
      }
    }
  }
};

template<size_t Size>
static void project_constraint(Particles &sim,
                               const std::array<int, Size> &vertices,
                               const std::array<double3, Size> &gradients,
                               const double value,
                               const double alpha,
                               double &lambda,
                               const MembraneBindings *bindings = nullptr)
{
  if (bindings) {
    std::array<int, 3 * Size> points;
    std::array<double3, 3 * Size> sums;
    int count = 0;
    auto accumulate = [&](const int point, const double3 &gradient) {
      for (int j = 0; j < count; j++) {
        if (points[j] == point) {
          sums[j] += gradient;
          return;
        }
      }
      points[count] = point;
      sums[count++] = gradient;
    };
    for (const int i : IndexRange(Size)) {
      const int binding = bindings->indices[vertices[i]];
      if (binding < 0) {
        accumulate(vertices[i], gradients[i]);
        continue;
      }
      const Embedding &e = bindings->embeddings[binding];
      for (int j = 0; j < 3; j++) {
        accumulate(e.triangle[j], gradients[i] * e.weights[j]);
      }
    }
    double denominator = alpha;
    for (int i = 0; i < count; i++) {
      denominator += sim.inverse_masses[points[i]] * math::length_squared(sums[i]);
    }
    if (denominator > 0) {
      const double step = -(value + alpha * lambda) / denominator;
      lambda += step;
      for (int i = 0; i < count; i++) {
        sim.positions[points[i]] += sums[i] * (step * sim.inverse_masses[points[i]]);
      }
    }
    return;
  }
  double denominator = alpha;
  for (const int i : IndexRange(Size)) {
    denominator += sim.inverse_masses[vertices[i]] * math::length_squared(gradients[i]);
  }
  if (denominator == 0.0) {
    return;
  }
  const double step = -(value + alpha * lambda) / denominator;
  lambda += step;
  for (const int i : IndexRange(Size)) {
    sim.positions[vertices[i]] += gradients[i] * (step * sim.inverse_masses[vertices[i]]);
  }
}

static std::array<double3, 4> tet_gradients(const double3x3 &gradient)
{
  return {-gradient[0] - gradient[1] - gradient[2], gradient[0], gradient[1], gradient[2]};
}

static void solve_material(Particles &sim,
                           Tetrahedron &tet,
                           const double inverse_dt_squared,
                           const double contraction,
                           const PlasticStrain *plastic)
{
  /* Green strain E = (F^T F - I)/2. The small-strain shear energy is G V0 ||dev(E)||^2.
   * With C = ||dev(F^T F)|| this gives an XPBD compliance of 2 / (G V0). */
  const double3x3 deformation = edge_matrix(sim.positions, tet.vertices) * tet.rest_inverse;
  double3x3 deviator = math::transpose(deformation) * deformation;
  const double mean = (deviator[0][0] + deviator[1][1] + deviator[2][2]) / 3.0;
  for (const int i : IndexRange(3)) {
    deviator[i][i] -= mean;
  }
  if (plastic) {
    deviator -= plastic->deviator;
  }
  const double shear = std::sqrt(math::length_squared(deviator[0]) +
                                 math::length_squared(deviator[1]) +
                                 math::length_squared(deviator[2]));
  /* Dimensionless roundoff at rest or during a rigid motion. */
  if (shear > 1e-12) {
    const material::Response response = material::shear(shear);
    const double3x3 gradient = deformation * deviator * math::transpose(tet.rest_inverse) *
                               (2.0 * response.slope / shear);
    project_constraint(sim,
                       tet.vertices,
                       tet_gradients(gradient),
                       response.value,
                       tet.shear_compliance * inverse_dt_squared,
                       tet.shear_lambda);
  }

  if (tet.fiber_compliance > 0.0) {
    /* The fiber stretch is |F a| for the unit rest direction a. */
    const double3 axis = edge_matrix(sim.positions, tet.vertices) * tet.fiber;
    const double length = math::length(axis);
    if (length > 1e-12) {
      const double3 n = axis / length;
      const double3x3 gradient(n * tet.fiber.x, n * tet.fiber.y, n * tet.fiber.z);
      project_constraint(sim,
                         tet.vertices,
                         tet_gradients(gradient),
                         length - (1.0 - contraction),
                         tet.fiber_compliance * inverse_dt_squared,
                         tet.fiber_lambda);
    }
  }

  /* Re-evaluate after the shear projection. det(F) is the signed volume ratio, including
   * for a mirrored object. The dissipative part depends only on the volume
   * change, never on a translation or rigid rotation. */
  const double3x3 edges = edge_matrix(sim.positions, tet.vertices);
  const double3x3 gradient = double3x3(math::cross(edges[1], edges[2]),
                                       math::cross(edges[2], edges[0]),
                                       math::cross(edges[0], edges[1])) *
                             tet.inverse_rest_determinant;
  const double volume_ratio = math::dot(edges[0], gradient[0]);
  const double3x3 old = edge_matrix(sim.previous, tet.vertices);
  const double before = math::dot(old[0], math::cross(old[1], old[2])) * tet.inverse_rest_determinant;
  const material::Response bulk = material::volume(volume_ratio);
  const double gamma = material::damping(
      tet.volume_compliance, tet.inverse_rest_determinant, inverse_dt_squared);
  const double delta = bulk.value - material::volume(before).value;
  project_constraint(sim,
                     tet.vertices,
                     tet_gradients(gradient * bulk.slope),
                     (bulk.value - (plastic ? plastic->dilation : 0.0) + gamma * delta) /
                         (1.0 + gamma),
                     tet.volume_compliance * inverse_dt_squared / (1.0 + gamma),
                     tet.volume_lambda);
}

static double hinge_angle(const double3 &edge_direction, const double3 &n1, const double3 &n2)
{
  return std::atan2(math::dot(edge_direction, math::cross(n1, n2)), math::dot(n1, n2));
}

static void solve_skin_stretch(Particles &sim,
                               SkinTriangle &tri,
                               const double inv_dt2,
                               const MembraneBindings *bindings = nullptr)
{
  if (bindings) {
    bindings->refresh(sim, tri.vertices);
  }
  const auto [a, b, c] = tri.vertices;
  if (tri.fabric.warp > 0) {
    const double3 old_e = sim.previous[b] - sim.previous[a];
    const double3 old_f = sim.previous[c] - sim.previous[a];
    for (const int i : IndexRange(3)) {
      if (bindings && i != 0) {
        bindings->refresh(sim, tri.vertices);
      }
      const double3 e = sim.positions[b] - sim.positions[a];
      const double3 f = sim.positions[c] - sim.positions[a];
      const FabricRow row = fabric_row(tri.fabric, i);
      const double strain = row.strain(math::dot(e, e), math::dot(f, f), math::dot(e, f));
      const double before = row.strain(
          math::dot(old_e, old_e), math::dot(old_f, old_f), math::dot(old_e, old_f));
      const FabricProjection p = fabric_projection(tri.fabric, i, strain, before, std::sqrt(inv_dt2));
      const double3 gb = (2.0 * row.a) * e + row.c * f;
      const double3 gc = (2.0 * row.b) * f + row.c * e;
      project_constraint(sim,
                         tri.vertices,
                         {-gb - gc, gb, gc},
                         p.value,
                         p.alpha,
                         tri.direction_lambda[i],
                         bindings);
    }
    return;
  }
  const double3 ab = sim.positions[b] - sim.positions[a];
  const double3 ac = sim.positions[c] - sim.positions[a];
  const double3 u = ab * tri.inv_x;
  const double3 v = ab * tri.inv_xy + ac * tri.inv_y;
  /* Weight the trace-free part independently of the orientation of the tangent frame. */
  const double xx = 0.5 * (math::dot(u, u) - 1.0);
  const double yy = 0.5 * (math::dot(v, v) - 1.0);
  const double xy = 0.5 * math::dot(u, v);
  const double mean = 0.5 * (xx + yy);
  const double sx = xx + (tri.shear - 1.0) * (xx - mean);
  const double sy = yy + (tri.shear - 1.0) * (yy - mean);
  const double sxy = xy * tri.shear;
  const double strain = std::sqrt(std::max(0.0, xx * sx + yy * sy + 2.0 * xy * sxy));
  if (strain <= 1e-12) {
    return;
  }
  const double3 du = (sx * u + sxy * v) / strain;
  const double3 dv = (sxy * u + sy * v) / strain;
  const double3 gb = du * tri.inv_x + dv * tri.inv_xy;
  const double3 gc = dv * tri.inv_y;
  project_constraint(sim,
                     tri.vertices,
                     {-gb - gc, gb, gc},
                     strain,
                     tri.compliance * inv_dt2,
                     tri.lambda,
                     bindings);
}

static void solve_skin_bending(Particles &sim,
                               SkinHinge &hinge,
                               const double inv_dt2,
                               const MembraneBindings *bindings = nullptr)
{
  if (bindings) {
    bindings->refresh(sim, hinge.vertices);
  }
  const auto [a, b, c, d] = hinge.vertices;
  const double3 e = sim.positions[b] - sim.positions[a];
  const double3 ac = sim.positions[c] - sim.positions[a];
  const double3 ad = sim.positions[d] - sim.positions[a];
  const double3 n1 = math::cross(e, ac);
  const double3 n2 = math::cross(ad, e);
  const double l2 = math::length_squared(e);
  const double n1_sq = math::length_squared(n1), n2_sq = math::length_squared(n2);
  if (l2 == 0.0 || n1_sq == 0.0 || n2_sq == 0.0) {
    return;
  }
  const double length = std::sqrt(l2);
  const double angle = hinge_angle(e / length, n1, n2);
  double delta = std::remainder(angle - hinge.rest_angle, 2.0 * std::numbers::pi);
  double compliance = hinge.compliance;
  /* Discretize the angular dashpot implicitly. Use the change of dihedral
   * angle so rigid motion dissipates no energy, even for large rotations. */
  if (hinge.relaxation_time > 0.0) {
    const double3 old_e = sim.previous[b] - sim.previous[a];
    const double3 old_n1 = math::cross(old_e, sim.previous[c] - sim.previous[a]);
    const double3 old_n2 = math::cross(sim.previous[d] - sim.previous[a], old_e);
    if (math::length_squared(old_n1) > 0 && math::length_squared(old_n2) > 0) {
      const double old_angle = hinge_angle(math::normalize(old_e), old_n1, old_n2);
      const double gamma = hinge.relaxation_time * std::sqrt(inv_dt2);
      delta = (delta + gamma * std::remainder(angle - old_angle, 2.0 * std::numbers::pi)) /
              (1.0 + gamma);
      compliance /= 1.0 + gamma;
    }
  }
  const double3 gc = n1 * (-length / n1_sq);
  const double3 gd = n2 * (-length / n2_sq);
  const double3 gb = -(math::dot(ac, e) * gc + math::dot(ad, e) * gd) / l2;
  project_constraint(sim,
                     hinge.vertices,
                     {-gb - gc - gd, gb, gc, gd},
                     delta,
                     compliance * inv_dt2,
                     hinge.lambda,
                     bindings);
}

/* A membrane or sliding attachment can pull surface vertices across a very soft cell.
 * The elastic bulk constraint is compliant even at zero volume. Give severely compressed
 * cells a unilateral orientation constraint, retaining their ordinary material everywhere else. */
static void preserve_cell_orientation(Particles &sim, const Tetrahedron &tet)
{
  const double3x3 edges = edge_matrix(sim.positions, tet.vertices);
  const double3 gb = math::cross(edges[1], edges[2]) * tet.inverse_rest_determinant;
  const double ratio = math::dot(edges[0], gb);
  constexpr double min_ratio = 0.05;
  if (ratio >= min_ratio) {
    return;
  }
  const double3 gc = math::cross(edges[2], edges[0]) * tet.inverse_rest_determinant;
  const double3 gd = math::cross(edges[0], edges[1]) * tet.inverse_rest_determinant;
  double lambda = 0.0;
  project_constraint(
      sim, tet.vertices, {-gb - gc - gd, gb, gc, gd}, ratio - min_ratio, 0.0, lambda);
}

template<typename T, size_t N>
static Coloring color_by_vertices(const Span<T> constraints,
                                  const std::array<int, N> T::*vertices)
{
  Array<int> points(constraints.size() * N);
  for (const int i : constraints.index_range()) {
    for (const int j : IndexRange(N)) {
      points[i * N + j] = (constraints[i].*vertices)[j];
    }
  }
  return color_constraints(points, int(N));
}

void TetrahedronSet::update_coloring()
{
  this->coloring = color_by_vertices(this->cells.as_span(), &Tetrahedron::vertices);
  Array<int> points(this->orientation_cells.size() * 4);
  for (const int i : this->orientation_cells.index_range()) {
    for (const int j : IndexRange(4)) {
      points[i * 4 + j] = this->cells[this->orientation_cells[i]].vertices[j];
    }
  }
  this->orientation_coloring = color_constraints(points, 4);
}

void TetrahedronSet::begin_substep()
{
  for (Pressure &row : pressure) {
    row.lambda = 0;
  }
  for (Tetrahedron &tet : this->cells) {
    tet.shear_lambda = 0.0;
    tet.volume_lambda = 0.0;
    tet.fiber_lambda = 0.0;
  }
}

void TetrahedronSet::solve(Particles &particles, const double inverse_dt_squared)
{
  this->coloring.for_each([&](const int i) {
    solve_material(particles,
                   this->cells[i],
                   inverse_dt_squared,
                   this->contraction,
                   plastic.is_empty() ? nullptr : &plastic[i]);
  });
  if (pressure.is_empty()) {
    return;
  }
  volume_gradients.fill(double3(0));
  for (Pressure &row : pressure) {
    double volume = 0;
    for (const int i : row.cells) {
      const Tetrahedron &tet = cells[i];
      const double3x3 edges = edge_matrix(particles.positions, tet.vertices);
      const double sign = std::copysign(1.0 / 6.0, tet.inverse_rest_determinant);
      const auto gradients = tet_gradients(double3x3(math::cross(edges[1], edges[2]),
                                                     math::cross(edges[2], edges[0]),
                                                     math::cross(edges[0], edges[1])) *
                                           sign);
      volume += math::dot(edges[0], gradients[1]);
      for (const int j : IndexRange(4)) {
        volume_gradients[tet.vertices[j] - point_start] += gradients[j];
      }
    }
    const double alpha = inverse_dt_squared * row.compliance;
    const double residual = volume - row.rest_volume + alpha * row.lambda;
    double denominator = alpha;
    for (const int v : row.points) {
      double3 &g = volume_gradients[v - point_start];
      /* A resting contact cannot contribute downward mobility to the
       * pressure solve. Leave tangential motion and lift-off free. */
      if (floor && particles.positions[v].z <= *floor && g.z * residual > 0) {
        g.z = 0;
      }
      denominator += particles.inverse_masses[v] * math::length_squared(g);
    }
    const double step = -residual / denominator;
    row.lambda += step;
    for (const int v : row.points) {
      particles.positions[v] += volume_gradients[v - point_start] *
                                (step * particles.inverse_masses[v]);
    }
  }
}

/* Update stress-free strain once per tick, never once per iteration. Store the
 * deviator of twice Green strain in material coordinates so a rigid rotation
 * transports the dent. Limit permanent changes to keep a positive rest metric. */
void TetrahedronSet::evolve_plasticity(const Particles &particles,
                                       const double dt,
                                       const double yield,
                                       const double recovery)
{
  const double retention = std::exp(-dt * recovery);
  const auto norm = [](const double3x3 &m) {
    return std::sqrt(math::length_squared(m[0]) + math::length_squared(m[1]) +
                     math::length_squared(m[2]));
  };
  for (const int i : cells.index_range()) {
    const Tetrahedron &tet = cells[i];
    if (tet.plastic_rate == 0.0) {
      continue;
    }
    PlasticStrain &state = plastic[i];
    state.deviator *= retention;
    state.dilation *= retention;
    const double3x3 f = edge_matrix(particles.positions, tet.vertices) * tet.rest_inverse;
    const double ratio = math::dot(f[0], math::cross(f[1], f[2]));
    if (ratio <= 0.0) {
      continue;
    }
    const double flow = -std::expm1(-dt * tet.plastic_rate);
    double3x3 diff = math::transpose(f) * f;
    const double mean = (diff[0][0] + diff[1][1] + diff[2][2]) / 3.0;
    for (const int j : IndexRange(3)) {
      diff[j][j] -= mean;
    }
    diff -= state.deviator;
    const double shear = norm(diff) * 0.5;
    if (shear > yield) {
      state.deviator += diff * (flow * (1.0 - yield / shear));
      const double magnitude = norm(state.deviator);
      if (magnitude > 0.5) {
        state.deviator *= 0.5 / magnitude;
      }
    }
    const double volume = ratio - 1.0 - state.dilation;
    state.dilation = std::clamp(state.dilation +
                                    flow * (volume - std::clamp(volume, -yield, yield)),
                                -0.4,
                                0.4);
  }
}

void TetrahedronSet::preserve_orientation(Particles &particles) const
{
  this->orientation_coloring.for_each([&](const int i) {
    preserve_cell_orientation(particles, this->cells[this->orientation_cells[i]]);
  });
}

void TriangleStretchSet::update_coloring()
{
  this->coloring = color_by_vertices(this->triangles.as_span(), &SkinTriangle::vertices);
}

/* The inverse edge matrix in an orthonormal frame aligned with the first edge. */
static void set_stretch_rest(SkinTriangle &triangle,
                             const double3 &ab,
                             const double3 &ac,
                             const double twice_area)
{
  const double length = math::length(ab);
  triangle.inv_x = 1.0 / length;
  triangle.inv_xy = -math::dot(ab, ac) / (length * twice_area);
  triangle.inv_y = length / twice_area;
}

/* Resolve the material frame in edge coordinates. Use the longer of
 * the projected edges to avoid losing the axis on a warp-aligned edge. */
static double3 set_fabric_frame(Fabric &m,
                                const double4 &p,
                                const double3 &ab,
                                const double3 &ac,
                                const double area2)
{
  const double3 u = ab * p.x + ac * p.y;
  const double3 v = ab * p.z + ac * p.w;
  const bool first = math::length_squared(u) > math::length_squared(v);
  const double length = math::length(first ? u : v);
  if (!(length > 0)) {
    m = {};
    return double3(0);
  }
  const double3 warp = (first ? u : v) / length;
  m.ux = (first ? p.x : p.z) / length;
  m.uy = (first ? p.y : p.w) / length;
  m.vx = -math::dot(ac, warp) / area2;
  m.vy = math::dot(ab, warp) / area2;
  return warp;
}

void TriangleStretchSet::set_fit(const Span<double3> rest, const double2 shrink)
{
  if (this->fit == shrink) {
    return;
  }
  this->fit = shrink;
  threading::parallel_for(this->triangles.index_range(), 512, [&](const IndexRange range) {
    for (const int i : range) {
      SkinTriangle &triangle = this->triangles[i];
      const auto [a, b, c] = triangle.vertices;
      const double3 ab = rest[b] - rest[a], ac = rest[c] - rest[a];
      const double area2 = math::length(math::cross(ab, ac));
      const ClothFitTriangle fit_data = this->fit_triangles.is_empty() ? ClothFitTriangle{} :
                                                                         this->fit_triangles[i];
      const double su = std::max(0.01, 1.0 - fit_data.weight * shrink.x);
      const double sv = std::max(0.01, 1.0 - fit_data.weight * shrink.y);
      /* Scale both components by V, then correct only the U component. This preserves
       * the original angle between the two fabric directions even on a skewed UV island. */
      const double4 &p = fit_data.u_projection;
      const double3 fitted_ab = ab * sv + (ab * p.x + ac * p.y) * (su - sv);
      const double3 fitted_ac = ac * sv + (ab * p.z + ac * p.w) * (su - sv);
      set_stretch_rest(triangle, fitted_ab, fitted_ac, area2 * su * sv);
      if (triangle.fabric.warp > 0.0) {
        set_fabric_frame(triangle.fabric, p, fitted_ab, fitted_ac, area2 * su * sv);
      }
    }
  });
}

void TriangleStretchSet::begin_substep()
{
  for (SkinTriangle &triangle : this->triangles) {
    triangle.lambda = 0.0;
    for (double &lambda : triangle.direction_lambda) {
      lambda = 0.0;
    }
  }
}

void TriangleStretchSet::solve(Particles &particles, const double inverse_dt_squared)
{
  this->coloring.for_each([&](const int i) {
    solve_skin_stretch(particles, this->triangles[i], inverse_dt_squared);
  });
}

void HingeBendingSet::update_coloring()
{
  this->coloring = color_by_vertices(this->hinges.as_span(), &SkinHinge::vertices);
}

void HingeBendingSet::begin_substep()
{
  for (SkinHinge &hinge : this->hinges) {
    hinge.lambda = 0.0;
  }
}

void HingeBendingSet::solve(Particles &particles, const double inverse_dt_squared)
{
  this->coloring.for_each(
      [&](const int i) { solve_skin_bending(particles, this->hinges[i], inverse_dt_squared); });
}

void solve_embedded_membrane(World &world,
                             ConstraintSet &set,
                             const Span<int> bindings,
                             const double inverse_dt_squared)
{
  const MembraneBindings map{bindings, world.embeddings};
  /* The original coloring does not account for shared target vertices. */
  if (set.kind() == ConstraintSet::Kind::Stretch) {
    auto &stretch = static_cast<TriangleStretchSet &>(set);
    for (const int i : stretch.coloring.order) {
      solve_skin_stretch(world.particles, stretch.triangles[i], inverse_dt_squared, &map);
    }
  }
  else {
    auto &bend = static_cast<HingeBendingSet &>(set);
    for (const int i : bend.coloring.order) {
      solve_skin_bending(world.particles, bend.hinges[i], inverse_dt_squared, &map);
    }
  }
  /* These corrections have already reached the targets. */
  place_embedded(world);
}

/* Find the material boundary from the cell table, independently of displayed faces. Each face
 * is wound so that its normal points away from the fourth vertex of its cell. */
static Vector<int3> boundary_faces(const Particles &particles, const TetrahedronSet &volume)
{
  struct CellFace {
    std::array<int, 3> key;
    int3 face;
  };
  Vector<CellFace> faces;
  faces.reserve(4 * volume.cells.size());
  for (const Tetrahedron &tet : volume.cells) {
    const auto &v = tet.vertices;
    for (const int i : IndexRange(4)) {
      int3 face(v[i], v[(i + 1) % 4], v[(i + 2) % 4]);
      const double3 &a = particles.rest[face.x];
      const double3 normal = math::cross(particles.rest[face.y] - a, particles.rest[face.z] - a);
      if (math::dot(normal, particles.rest[v[(i + 3) % 4]] - a) > 0.0) {
        std::swap(face.y, face.z);
      }
      std::array<int, 3> key = {face.x, face.y, face.z};
      std::sort(key.begin(), key.end());
      faces.append({key, face});
    }
  }
  std::sort(faces.begin(), faces.end(), [](const CellFace &a, const CellFace &b) {
    return a.key < b.key;
  });
  Vector<int3> result;
  for (int64_t i = 0; i < faces.size();) {
    int64_t next = i + 1;
    while (next < faces.size() && faces[next].key == faces[i].key) {
      next++;
    }
    if (next - i == 1) {
      result.append(faces[i].face);
    }
    i = next;
  }
  return result;
}

/* Lump the nodal densities (kg/m^3) onto the four vertices of each cell, and set up the cells'
 * rest shapes. Positions are in meters. Adds to the masses in the inverse mass array. */
static bool lump_volume(Particles &sim, const Body &body, TetrahedronSet &set)
{
  const int offset = int(body.points.start());
  const auto local = [&](const std::array<int, 4> &vertices) {
    return std::array<int, 4>{vertices[0] - offset,
                              vertices[1] - offset,
                              vertices[2] - offset,
                              vertices[3] - offset};
  };
  /* Disconnected islands can have opposite winding after a reflection. Check winding
   * wherever cells share a vertex, which also detects an inverted cell within an island. */
  Array<int8_t> vertex_orientation(sim.rest.size(), 0);
  for (Tetrahedron &tet : set.cells) {
    const double3x3 edges = edge_matrix(sim.rest, tet.vertices);
    const double3 bc = math::cross(edges[1], edges[2]);
    const double det = math::dot(edges[0], bc);
    const double volume = std::abs(det) / 6.0;
    if (!(volume > 0.0) || !std::isfinite(1.0 / volume)) {
      return false;
    }
    const int8_t orientation = det < 0.0 ? -1 : 1;
    tet.inverse_rest_determinant = 1.0 / det;
    /* Sample the linearly interpolated compliances at the rest centroid. */
    const std::array<int, 4> local_vertices = local(tet.vertices);
    tet.shear_compliance = 2.0 * body.settings.shear_compliance.cell_mean(local_vertices) /
                           volume;
    tet.volume_compliance = body.settings.volume_compliance.cell_mean(local_vertices) / volume;
    tet.plastic_rate = body.settings.plasticity.cell_mean(local_vertices);
    if (tet.plastic_rate > 0.0 && set.plastic.is_empty()) {
      set.plastic = Array<PlasticStrain>(set.cells.size(), PlasticStrain{});
    }
    tet.rest_inverse = math::transpose(double3x3(
                           bc, math::cross(edges[2], edges[0]), math::cross(edges[0], edges[1]))) *
                       tet.inverse_rest_determinant;
    for (const int vertex : tet.vertices) {
      if (vertex_orientation[vertex] == -orientation) {
        return false;
      }
      vertex_orientation[vertex] = orientation;
      sim.inverse_masses[vertex] += body.settings.density[vertex - offset] * volume / 4.0;
    }
  }
  return true;
}

/* Lump the cloth's mass per area onto the three vertices of each triangle. */
static void lump_shell(Particles &sim, const Body &body)
{
  for (const int3 &face : body.shell_faces) {
    const double3 &a = sim.rest[face.x];
    const double area = 0.5 *
                        math::length(math::cross(sim.rest[face.y] - a, sim.rest[face.z] - a));
    for (const int vertex : {face.x, face.y, face.z}) {
      sim.inverse_masses[vertex] += body.settings.shell.density * area / 3.0;
    }
  }
}

/* Turn the lumped masses of the body's points into inverse masses. */
static bool invert_masses(Particles &sim, const Body &body)
{
  for (const int vertex : body.points) {
    double &mass = sim.inverse_masses[vertex];
    if (!(mass > 0.0) || !std::isfinite(mass)) {
      return false;
    }
    mass = 1.0 / mass;
  }
  sim.unpinned_inverse_masses.as_mutable_span()
      .slice(body.points)
      .copy_from(sim.inverse_masses.as_span().slice(body.points));
  return true;
}

/**
 * Build the stretch and bending constraints of a membrane over the triangles. Bending acts
 * across each edge that exactly two of the triangles share.
 */
static void build_membrane(const Particles &sim,
                           const Span<std::array<int, 3>> faces,
                           const double stretch_compliance,
                           const double bending_compliance,
                           TriangleStretchSet &stretch,
                           HingeBendingSet &bending)
{
  Map<OrderedEdge, int2> opposite_vertices;
  for (const std::array<int, 3> &face : faces) {
    const auto [a, b, c] = face;
    const double3 ab = sim.rest[b] - sim.rest[a];
    const double3 ac = sim.rest[c] - sim.rest[a];
    const double twice_area = math::length(math::cross(ab, ac));
    SkinTriangle triangle{};
    triangle.vertices = face;
    triangle.compliance = 2.0 * stretch_compliance / twice_area;
    set_stretch_rest(triangle, ab, ac, twice_area);
    stretch.triangles.append(triangle);
    for (const int i : IndexRange(3)) {
      const OrderedEdge edge(face[i], face[(i + 1) % 3]);
      int2 &pair = opposite_vertices.lookup_or_add(edge, int2(-1));
      const int opposite = face[(i + 2) % 3];
      if (pair.x == -1) {
        pair.x = opposite;
      }
      else {
        /* More than two incident triangles do not define a unique hinge. */
        pair.y = pair.y == -1 ? opposite : -2;
      }
    }
  }
  for (const auto item : opposite_vertices.items()) {
    const int c = item.value.x, d = item.value.y;
    if (d < 0) {
      continue;
    }
    const auto [a, b] = item.key;
    const double3 e = sim.rest[b] - sim.rest[a];
    const double3 n1 = math::cross(e, sim.rest[c] - sim.rest[a]);
    const double3 n2 = math::cross(sim.rest[d] - sim.rest[a], e);
    const double length = math::length(e);
    /* Discrete shell bending weight 3 L^2 / (A1 + A2), evaluated in the rest pose. */
    const double inverse_weight = (math::length(n1) + math::length(n2)) / (6.0 * length * length);
    bending.hinges.append({{a, b, c, d},
                           hinge_angle(e / length, n1, n2),
                           bending_compliance * inverse_weight});
  }
  stretch.update_coloring();
  bending.update_coloring();
}

/** The triangles that are not a face of any cell. */
static Vector<int> shell_face_indices(const TetrahedronSet &volume, const Span<int3> triangles)
{
  Vector<std::array<int, 3>> cell_faces;
  cell_faces.reserve(4 * volume.cells.size());
  for (const Tetrahedron &tet : volume.cells) {
    const auto &v = tet.vertices;
    for (const int i : IndexRange(4)) {
      std::array<int, 3> key = {v[i], v[(i + 1) % 4], v[(i + 2) % 4]};
      std::sort(key.begin(), key.end());
      cell_faces.append(key);
    }
  }
  std::sort(cell_faces.begin(), cell_faces.end());
  Vector<int> result;
  for (const int i : triangles.index_range()) {
    const int3 &triangle = triangles[i];
    std::array<int, 3> key = {triangle.x, triangle.y, triangle.z};
    std::sort(key.begin(), key.end());
    if (!std::binary_search(cell_faces.begin(), cell_faces.end(), key)) {
      result.append(i);
    }
  }
  return result;
}

/* Number the connected pieces of the body, after those of the bodies before it. Cells and cloth
 * triangles connect their points. */
static void set_pieces(Particles &particles, const Body &body, const TetrahedronSet &volume)
{
  const int offset = int(body.points.start());
  Array<int> parent(body.points.size());
  for (const int i : parent.index_range()) {
    parent[i] = i;
  }
  const auto find = [&](int i) {
    while (parent[i] != i) {
      parent[i] = parent[parent[i]];
      i = parent[i];
    }
    return i;
  };
  const auto join = [&](const int a, const int b) {
    const int root_a = find(a - offset), root_b = find(b - offset);
    parent[std::max(root_a, root_b)] = std::min(root_a, root_b);
  };
  for (const Tetrahedron &tet : volume.cells) {
    for (const int i : IndexRange(1, 3)) {
      join(tet.vertices[0], tet.vertices[i]);
    }
  }
  for (const int3 &face : body.shell_faces) {
    join(face.x, face.y);
    join(face.x, face.z);
  }
  for (const int2 &edge : body.strand_edges) {
    join(edge.x, edge.y);
  }
  const int first = offset == 0 ? 0 : *std::max_element(particles.pieces.begin(),
                                                        particles.pieces.begin() + offset) +
                                          1;
  Array<int> number(body.points.size(), -1);
  int count = 0;
  for (const int i : parent.index_range()) {
    const int root = find(i);
    if (number[root] == -1) {
      number[root] = count++;
    }
    particles.pieces[offset + i] = first + number[root];
  }
}

/* A constant pressure per tetrahedron overconstrains linear elements near
 * incompressibility. Split the bulk energy into a local dilation penalty and
 * a mean dilation term per connected solid. Their moduli add to the requested
 * bulk modulus under uniform compression. Keep the local inversion barrier
 * and volumetric damping, even for cells on the boundary. */
static void prepare_pressure(const Particles &sim, const Body &body, TetrahedronSet &set)
{
  const BodySettings &settings = body.settings;
  const double shear_compliance = settings.shear_compliance.base;
  const double bulk_compliance = settings.volume_compliance.base;
  if (set.cells.is_empty() || !set.plastic.is_empty() || settings.fiber_modulus > 0 ||
      !settings.shear_compliance.per_vertex.is_empty() ||
      !settings.volume_compliance.per_vertex.is_empty() || bulk_compliance <= 0 ||
      shear_compliance <= 100 * bulk_compliance)
  {
    return;
  }
  /* A prescribed displacement can sustain a pressure gradient across the
   * solid. Retain the local bulk response on pieces with anchored points. */
  Set<int> anchored;
  for (const int v : body.pins) {
    anchored.add(sim.pieces[v]);
  }
  const double local_modulus = 3.0 / shear_compliance;
  const double mean_modulus = 1.0 / bulk_compliance - local_modulus;
  set.floor = settings.use_floor ? std::optional(settings.floor_height) : std::nullopt;
  set.point_start = int(body.points.start());
  Map<int, int> pieces;
  for (const int i : set.cells.index_range()) {
    Tetrahedron &tet = set.cells[i];
    const int piece = sim.pieces[tet.vertices[0]];
    if (anchored.contains(piece)) {
      continue;
    }
    const int index = pieces.lookup_or_add_cb(piece, [&]() {
      return int(set.pressure.append_and_get_index({}));
    });
    TetrahedronSet::Pressure &row = set.pressure[index];
    const double volume = 1.0 / (6.0 * std::abs(tet.inverse_rest_determinant));
    tet.volume_compliance = 1.0 / (volume * local_modulus);
    row.cells.append(i);
    row.rest_volume += volume;
  }
  if (set.pressure.is_empty()) {
    return;
  }
  set.volume_gradients.reinitialize(body.points.size());
  for (const int v : body.points) {
    if (const int *index = pieces.lookup_ptr(sim.pieces[v])) {
      set.pressure[*index].points.append(v);
    }
  }
  for (auto &row : set.pressure) {
    row.compliance = row.rest_volume / mean_modulus;
  }
}

/** Extend the particle arrays to \a size, keeping their contents. */
template<typename T> static void grow(Array<T> &array, const int64_t size)
{
  Array<T> grown(size, T{});
  grown.as_mutable_span().take_front(array.size()).copy_from(array);
  array = std::move(grown);
}

static void shrink(Particles &particles, const int64_t size)
{
  for (Array<double3> *array :
       {&particles.rest, &particles.positions, &particles.previous, &particles.velocities})
  {
    *array = Array<double3>(array->as_span().take_front(size));
  }
  particles.pieces = Array<int>(particles.pieces.as_span().take_front(size));
  for (Array<double> *array : {&particles.inverse_masses, &particles.unpinned_inverse_masses}) {
    *array = Array<double>(array->as_span().take_front(size));
  }
}

/* Lump the strands' mass per length onto their points, and add their stretch and bending. */
static void add_strands(Particles &sim, Body &body, const Span<int2> edges)
{
  const StrandSettings &settings = body.settings.strand;
  auto set = std::make_unique<StrandSet>();
  Map<int, Vector<int>> neighbors;
  for (const int2 &edge : edges) {
    const double length = math::length(sim.rest[edge.x] - sim.rest[edge.y]);
    if (!(length > 0.0)) {
      continue;
    }
    body.strand_edges.append(edge);
    for (const int vertex : {edge.x, edge.y}) {
      sim.inverse_masses[vertex] += settings.density * length / 2.0;
    }
    /* The compliance of a length L of strand is L / (EA). */
    set->edges.append({edge, length, settings.stretch_compliance * length});
    neighbors.lookup_or_add_default(edge.x).append(edge.y);
    neighbors.lookup_or_add_default(edge.y).append(edge.x);
  }
  if (set->edges.is_empty()) {
    return;
  }
  /* Bend where exactly two strand edges meet. Visit points in order for a stable result. */
  Vector<int> points;
  for (const auto item : neighbors.items()) {
    points.append(item.key);
  }
  std::sort(points.begin(), points.end());
  for (const int point : points) {
    const Vector<int> &pair = neighbors.lookup(point);
    if (pair.size() != 2) {
      continue;
    }
    const double3 &p = sim.rest[point];
    const double3 centroid = (sim.rest[pair[0]] + sim.rest[pair[1]] + p) / 3.0;
    double rest_height = math::length(p - centroid);
    const double length = 0.5 * (math::length(sim.rest[pair[0]] - p) +
                                 math::length(sim.rest[pair[1]] - p));
    /* Treat a bend of less than about two degrees as straight. Measure it across the chord,
     * because single precision mesh positions leave uneven spacing along a straight strand, and
     * the distance form of the constraint has no direction to push in when it is that small. */
    const double3 chord = sim.rest[pair[1]] - sim.rest[pair[0]];
    const double3 offset = p - centroid;
    const double3 across = offset - chord * (math::dot(offset, chord) /
                                             std::max(math::length_squared(chord), 1e-300));
    if (math::length(across) < 0.01 * length) {
      rest_height = 0.0;
    }
    /* The bend's stiffness scales with EI / L^3. */
    set->bends.append({int3(pair[0], pair[1], point),
                       rest_height,
                       settings.bending_compliance * length * length * length});
  }
  set->oriented = settings.oriented;
  set->update_chains();
  if (!set->rods.is_empty()) {
    set->build_rods(sim, body);
    body.rod_set = set.get();
  }
  body.constraints.append(std::move(set));
}

std::optional<int> add_deformable_body(World &world,
                                       BodySettings settings,
                                       const Span<double3> rest,
                                       const Span<std::array<int, 4>> cells,
                                       const Span<int3> triangles,
                                       const Span<int2> strands,
                                       const Span<int> pins,
                                       contact::Surface surface,
                                       const bool kinematic_surface,
                                       const Span<ClothFitTriangle> fit_triangles)
{
  Particles &particles = world.particles;
  const IndexRange points(particles.rest.size(), rest.size());
  const int offset = int(points.start());
  grow(particles.rest, points.one_after_last());
  grow(particles.positions, points.one_after_last());
  grow(particles.previous, points.one_after_last());
  grow(particles.velocities, points.one_after_last());
  grow(particles.inverse_masses, points.one_after_last());
  grow(particles.unpinned_inverse_masses, points.one_after_last());
  grow(particles.pieces, points.one_after_last());
  particles.rest.as_mutable_span().slice(points).copy_from(rest);

  Body body;
  body.substep_decay = damping_factors(settings.damping, world.settings.step_seconds);
  body.settings = std::move(settings);
  body.points = points;
  body.pins.reserve(pins.size());
  for (const int pin : pins) {
    body.pins.append(pin + offset);
  }
  for (Vector<int3> *faces : {&surface.object_faces, &surface.self_faces}) {
    for (int3 &face : *faces) {
      face += int3(offset);
    }
  }
  body.surface = std::move(surface);
  if (kinematic_surface) {
    /* Animated attachment geometry has no material or mass. Loose points are valid. */
    for (const int3 &face : triangles) {
      body.boundary_faces.append(face + int3(offset));
    }
    world.bodies.append(std::move(body));
    return int(world.bodies.size() - 1);
  }
  auto volume = std::make_unique<TetrahedronSet>();
  volume->cells.reinitialize(cells.size());
  for (const int i : cells.index_range()) {
    for (const int j : IndexRange(4)) {
      volume->cells[i].vertices[j] = cells[i][j] + offset;
    }
  }
  Array<int3> world_triangles(triangles.size());
  for (const int i : triangles.index_range()) {
    world_triangles[i] = triangles[i] + int3(offset);
  }
  Vector<ClothFitTriangle> shell_fit;
  BLI_assert(fit_triangles.is_empty() || fit_triangles.size() == triangles.size());
  for (const int i : shell_face_indices(*volume, world_triangles)) {
    const int3 &face = world_triangles[i];
    const double3 &a = particles.rest[face.x];
    if (math::length_squared(math::cross(particles.rest[face.y] - a, particles.rest[face.z] - a)) >
        0.0)
    {
      body.shell_faces.append(face);
      if (!fit_triangles.is_empty()) {
        shell_fit.append(fit_triangles[i]);
      }
    }
  }
  if (!lump_volume(particles, body, *volume)) {
    shrink(particles, offset);
    return std::nullopt;
  }
  body.seam_lambda.reinitialize(body.settings.stitches.size());
  if (body.settings.pressure_scale > 0) {
    body.pressure_gradient.reinitialize(body.points.size());
    const double3 origin = particles.rest[offset];
    double volume = 0.0;
    for (const int3 &face : body.shell_faces) {
      const double3 a = particles.rest[face.x] - origin;
      const double3 b = particles.rest[face.y] - origin;
      const double3 c = particles.rest[face.z] - origin;
      volume += math::dot(a, math::cross(b, c)) / 6.0;
    }
    if (volume == 0.0) {
      shrink(particles, offset);
      return std::nullopt;
    }
    body.pressure_sign = std::copysign(1.0, volume);
    body.reference_volume = body.settings.target_volume < 0.0 ? std::abs(volume) :
                                                               body.settings.target_volume;
  }
  lump_shell(particles, body);
  Array<int2> world_strands(strands.size());
  for (const int i : strands.index_range()) {
    world_strands[i] = strands[i] + int2(offset);
  }
  add_strands(particles, body, world_strands);
  if (!invert_masses(particles, body)) {
    /* Leave the world as it was. */
    shrink(particles, offset);
    return std::nullopt;
  }
  if (!body.shell_faces.is_empty()) {
    auto stretch = std::make_unique<TriangleStretchSet>();
    auto bending = std::make_unique<HingeBendingSet>();
    Array<std::array<int, 3>> faces(body.shell_faces.size());
    for (const int i : faces.index_range()) {
      const int3 &face = body.shell_faces[i];
      faces[i] = {face.x, face.y, face.z};
    }
    build_membrane(particles,
                   faces,
                   body.settings.shell.stretch_compliance,
                   body.settings.shell.bending_compliance,
                   *stretch,
                   *bending);
    for (SkinHinge &hinge : bending->hinges) {
      hinge.relaxation_time = body.settings.shell.bending_relaxation;
    }
    const ShellSettings &shell = body.settings.shell;
    if (!shell_fit.is_empty()) {
      Map<OrderedEdge, double> bend_weights;
      for (const int i : stretch->triangles.index_range()) {
        SkinTriangle &tri = stretch->triangles[i];
        const auto [a, b, c] = tri.vertices;
        const double3 ab = particles.rest[b] - particles.rest[a];
        const double3 ac = particles.rest[c] - particles.rest[a];
        const double area2 = math::length(math::cross(ab, ac));
        Fabric &m = tri.fabric;
        const double4 scale = shell_fit[i].stiffness;
        tri.compliance /= scale.x;
        const double3 warp = shell.directional ?
                                 set_fabric_frame(m, shell_fit[i].u_projection, ab, ac, area2) :
                                 double3(0);
        const bool directional = !math::is_zero(warp);
        if (directional) {
          m.warp = tri.compliance;
          m.weft = 2.0 * shell.weft / (area2 * scale.x);
          m.compression = 2.0 * shell.compression / (area2 * scale.y);
          m.shear = 2.0 * shell.shear / (area2 * scale.z);
          m.stretch_time = shell.stretch_time;
          m.shear_time = shell.shear_time;
          m.compression_time = shell.compression_time;
        }
        else {
          tri.shear = scale.z;
        }
        /* Curvature across a hinge parallel to the warp bends the weft.
         * Average directional rigidities from both sides of UV seams. */
        for (const int j : IndexRange(3)) {
          const OrderedEdge edge(tri.vertices[j], tri.vertices[(j + 1) % 3]);
          const auto [v0, v1] = edge;
          const double3 axis = math::normalize(particles.rest[v1] - particles.rest[v0]);
          const double cosine = math::dot(warp, axis);
          const double w = std::clamp(cosine * cosine, 0.0, 1.0);
          const double across = directional ? shell.bending_compliance / shell.weft_bending : 1.0;
          bend_weights.lookup_or_add(edge, 0.0) += 0.5 * scale.w * std::lerp(1.0, across, w);
        }
      }
      for (SkinHinge &hinge : bending->hinges) {
        const OrderedEdge edge(hinge.vertices[0], hinge.vertices[1]);
        hinge.compliance /= bend_weights.lookup_default(edge, 1.0);
      }
    }
    stretch->fit_triangles = std::move(shell_fit);
    body.cloth_stretch = stretch.get();
    body.constraints.append(std::move(stretch));
    body.constraints.append(std::move(bending));
  }
  set_pieces(particles, body, *volume);
  prepare_pressure(particles, body, *volume);
  body.boundary_faces = boundary_faces(particles, *volume);
  /* A closed volume's object faces, wound like its boundary so that they face out. */
  if (!volume->cells.is_empty() && body.shell_faces.is_empty() && strands.is_empty() &&
      !body.surface.object_faces.is_empty())
  {
    const auto sorted = [](int3 face) {
      std::sort(&face.x, &face.x + 3);
      return face;
    };
    Map<int3, int3> outward;
    for (const int3 &face : body.boundary_faces) {
      outward.add(sorted(face), face);
    }
    Vector<int3> wound;
    for (const int3 &face : body.surface.object_faces) {
      const int3 *found = outward.lookup_ptr(sorted(face));
      if (!found) {
        wound.clear();
        break;
      }
      wound.append(*found);
    }
    body.surface.outward_faces = std::move(wound);
  }
  volume->update_coloring();
  body.volume = volume.get();
  body.constraints.append(std::move(volume));
  world.bodies.append(std::move(body));
  return int(world.bodies.size() - 1);
}

/* The skin's sets are solved first, so that the volume responds to surface corrections in the
 * same pass. */
static void replace_skin(Body &body,
                         std::unique_ptr<TriangleStretchSet> stretch,
                         std::unique_ptr<HingeBendingSet> bending)
{
  body.constraints.remove_if([&](const std::unique_ptr<ConstraintSet> &set) {
    return set.get() == body.skin_stretch || set.get() == body.skin_bending;
  });
  body.skin_stretch = stretch.get();
  body.skin_bending = bending.get();
  if (stretch) {
    body.constraints.insert(0, std::move(stretch));
    body.constraints.insert(1, std::move(bending));
  }
}

void set_skin(World &world, Body &body, const std::optional<SkinSettings> &settings,
              const bool sliding_volume)
{
  const Particles &sim = world.particles;
  TetrahedronSet &volume = *body.volume;
  body.skin = settings;
  volume.orientation_cells.clear_and_shrink();
  if (sliding_volume) {
    for (const int i : volume.cells.index_range()) {
      volume.orientation_cells.append(i);
    }
  }
  if (!settings) {
    volume.update_coloring();
    replace_skin(body, nullptr, nullptr);
    return;
  }
  /* A face shared by two cells is internal. Compute the material boundary once from the
   * cell table, independently of displayed faces and collision exclusions. */
  using Face = std::array<int, 3>;
  Vector<Face> faces;
  faces.reserve(4 * volume.cells.size());
  for (const Tetrahedron &tet : volume.cells) {
    for (const int i : IndexRange(4)) {
      Face face = {tet.vertices[i], tet.vertices[(i + 1) % 4], tet.vertices[(i + 2) % 4]};
      std::sort(face.begin(), face.end());
      faces.append(face);
    }
  }
  std::sort(faces.begin(), faces.end());
  Vector<Face> boundary;
  Array<bool> movable_skin_vertex(sim.rest.size(), false);
  for (auto first = faces.begin(); first != faces.end();) {
    const Face &face = *first++;
    if (first != faces.end() && *first == face) {
      first = std::find_if(first, faces.end(), [&](const Face &other) { return other != face; });
      continue;
    }
    boundary.append(face);
    for (const int i : IndexRange(3)) {
      movable_skin_vertex[face[i]] = sim.inverse_masses[face[i]] > 0.0;
    }
  }
  for (const int i : volume.cells.index_range()) {
    const auto &vertices = volume.cells[i].vertices;
    if (!sliding_volume && std::any_of(
            vertices.begin(), vertices.end(), [&](int v) { return movable_skin_vertex[v]; }))
    {
      volume.orientation_cells.append(i);
    }
  }
  auto stretch = std::make_unique<TriangleStretchSet>();
  auto bending = std::make_unique<HingeBendingSet>();
  build_membrane(
      sim, boundary, settings->stretch_compliance, settings->bending_compliance, *stretch, *bending);
  for (SkinTriangle &tri : stretch->triangles) {
    tri.shear = settings->shear;
  }
  volume.update_coloring();
  replace_skin(body, std::move(stretch), std::move(bending));
}

}  // namespace blender::xpbd
