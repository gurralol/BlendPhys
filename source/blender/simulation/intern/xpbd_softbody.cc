/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup sim
 */

#include <algorithm>
#include <array>
#include <cmath>
#include <iterator>
#include <numbers>

#include "BLI_map.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_vector.hh"
#include "BLI_ordered_edge.hh"

#include "SIM_xpbd_softbody.hh"

namespace blender::xpbd {

MaterialProperty damping_factors(const MaterialProperty &damping, const double dt)
{
  MaterialProperty decay{std::exp(-damping.base * dt), Array<double>(damping.per_vertex.size())};
  for (const int i : decay.per_vertex.index_range()) {
    decay.per_vertex[i] = std::exp(-damping.per_vertex[i] * dt);
  }
  return decay;
}

/**
 * Wind pressure in N/m^2 on a surface facing the wind, per m/s^2 of field value. A sheet of
 * 1 kg/m^2 facing the wind accelerates at the field's value. Heavier bodies accelerate less.
 */
constexpr double wind_areal_density = 1.0;

/**
 * Add one solver tick of field acceleration to the velocities of movable vertices.
 * - The air part pushes the boundary faces that face the oncoming air, in proportion to their
 *   area. For Wind, that is all of the field, by its Wind Factor.
 * - The body part accelerates every vertex equally, like gravity.
 */
static void apply_fields(SoftBody &sim,
                         FieldEvaluator *fields,
                         const double dt,
                         const uint32_t tick)
{
  if (!fields) {
    return;
  }
  Array<double3> body(sim.positions.size());
  Array<double3> air(sim.positions.size());
  const bool has_air = fields->evaluate(sim.positions, sim.velocities, tick, body, air);
  for (const int vertex : sim.positions.index_range()) {
    if (sim.inverse_masses[vertex] != 0.0) {
      sim.velocities[vertex] += body[vertex] * dt;
    }
  }
  if (!has_air) {
    return;
  }
  const Span<double3> positions = sim.positions;
  for (const int3 &face : sim.boundary_faces) {
    const double3 normal = math::cross(positions[face.y] - positions[face.x],
                                       positions[face.z] - positions[face.x]);
    const double3 oncoming = (air[face.x] + air[face.y] + air[face.z]) / 3.0;
    /* Twice the face area times the oncoming air along the outward normal. */
    const double flux = math::dot(oncoming, normal);
    const double length = math::length(normal);
    if (flux >= 0.0 || length == 0.0) {
      continue;
    }
    const double3 force = normal * (wind_areal_density * flux / (2.0 * length));
    for (const int vertex : {face.x, face.y, face.z}) {
      sim.velocities[vertex] += force * (sim.inverse_masses[vertex] * dt / 3.0);
    }
  }
}

static double3x3 edge_matrix(const Span<double3> positions, const std::array<int, 4> &vertices)
{
  const auto [a, b, c, d] = vertices;
  return {positions[b] - positions[a], positions[c] - positions[a], positions[d] - positions[a]};
}

static bool initialize_constraints(SoftBody &sim)
{
  /* World positions are in meters. Lump the nodal densities (kg/m^3) onto the four vertices. */
  sim.inverse_masses.fill(0.0);
  /* Disconnected islands can have opposite winding after a reflection. Check winding
   * wherever cells share a vertex, which also detects an inverted cell within an island. */
  Array<int8_t> vertex_orientation(sim.rest.size(), 0);
  for (Tetrahedron &tet : sim.tetrahedra) {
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
    tet.shear_compliance = 2.0 * sim.settings.shear_compliance.cell_mean(tet.vertices) / volume;
    tet.volume_compliance = sim.settings.volume_compliance.cell_mean(tet.vertices) / volume;
    tet.rest_inverse = math::transpose(double3x3(
                           bc, math::cross(edges[2], edges[0]), math::cross(edges[0], edges[1]))) *
                       tet.inverse_rest_determinant;
    for (const int vertex : tet.vertices) {
      if (vertex_orientation[vertex] == -orientation) {
        return false;
      }
      vertex_orientation[vertex] = orientation;
      sim.inverse_masses[vertex] += sim.settings.density[vertex] * volume / 4.0;
    }
  }
  for (double &mass : sim.inverse_masses) {
    if (!(mass > 0.0) || !std::isfinite(mass)) {
      return false;
    }
    mass = 1.0 / mass;
  }
  sim.unpinned_inverse_masses = sim.inverse_masses;
  return true;
}

/* Find the material boundary from the cell table, independently of displayed faces. Each face
 * is wound so that its normal points away from the fourth vertex of its cell. */
static void set_boundary_faces(SoftBody &sim)
{
  struct CellFace {
    std::array<int, 3> key;
    int3 face;
  };
  Vector<CellFace> faces;
  faces.reserve(4 * sim.tetrahedra.size());
  for (const Tetrahedron &tet : sim.tetrahedra) {
    const auto &v = tet.vertices;
    for (const int i : IndexRange(4)) {
      int3 face(v[i], v[(i + 1) % 4], v[(i + 2) % 4]);
      const double3 &a = sim.rest[face.x];
      const double3 normal = math::cross(sim.rest[face.y] - a, sim.rest[face.z] - a);
      if (math::dot(normal, sim.rest[v[(i + 3) % 4]] - a) > 0.0) {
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
  sim.boundary_faces.clear();
  for (int64_t i = 0; i < faces.size();) {
    int64_t next = i + 1;
    while (next < faces.size() && faces[next].key == faces[i].key) {
      next++;
    }
    if (next - i == 1) {
      sim.boundary_faces.append(faces[i].face);
    }
    i = next;
  }
}

bool initialize(SoftBody &sim)
{
  if (!initialize_constraints(sim)) {
    return false;
  }
  set_boundary_faces(sim);
  return true;
}

template<size_t Size>
static void project_constraint(SoftBody &sim,
                               const std::array<int, Size> &vertices,
                               const std::array<double3, Size> &gradients,
                               const double value,
                               const double alpha,
                               double &lambda)
{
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

static void solve_material(SoftBody &sim,
                           Tetrahedron &tet,
                           const double inverse_dt_squared)
{
  /* Green strain E = (F^T F - I)/2. The shear energy is G V0 ||dev(E)||^2.
   * With C = ||dev(F^T F)|| this gives an XPBD compliance of 2 / (G V0). */
  const double3x3 deformation = edge_matrix(sim.positions, tet.vertices) * tet.rest_inverse;
  double3x3 deviator = math::transpose(deformation) * deformation;
  const double mean = (deviator[0][0] + deviator[1][1] + deviator[2][2]) / 3.0;
  for (const int i : IndexRange(3)) {
    deviator[i][i] -= mean;
  }
  const double shear = std::sqrt(math::length_squared(deviator[0]) +
                                 math::length_squared(deviator[1]) +
                                 math::length_squared(deviator[2]));
  /* Dimensionless roundoff at rest or during a rigid motion. */
  if (shear > 1e-12) {
    const double3x3 gradient = deformation * deviator * math::transpose(tet.rest_inverse) *
                               (2.0 / shear);
    project_constraint(sim,
                       tet.vertices,
                       tet_gradients(gradient),
                       shear,
                       tet.shear_compliance * inverse_dt_squared,
                       tet.shear_lambda);
  }

  /* Re-evaluate after the shear projection. det(F) is the signed volume ratio, including
   * for a mirrored object. The bulk energy is K V0 (det(F) - 1)^2 / 2. */
  const double3x3 edges = edge_matrix(sim.positions, tet.vertices);
  const double3x3 gradient = double3x3(math::cross(edges[1], edges[2]),
                                       math::cross(edges[2], edges[0]),
                                       math::cross(edges[0], edges[1])) *
                             tet.inverse_rest_determinant;
  const double volume_ratio = math::dot(edges[0], gradient[0]);
  project_constraint(sim,
                     tet.vertices,
                     tet_gradients(gradient),
                     volume_ratio - 1.0,
                     tet.volume_compliance * inverse_dt_squared,
                     tet.volume_lambda);
}

static double hinge_angle(const double3 &edge_direction, const double3 &n1, const double3 &n2)
{
  return std::atan2(math::dot(edge_direction, math::cross(n1, n2)), math::dot(n1, n2));
}

void set_skin(SoftBody &sim, const std::optional<SkinSettings> &settings)
{
  sim.skin = settings;
  sim.skin_triangles.clear_and_shrink();
  sim.skin_hinges.clear_and_shrink();
  sim.cells_touching_skin.clear_and_shrink();
  if (!settings) {
    return;
  }
  /* A face shared by two cells is internal. Compute the material boundary once from the
   * cell table, independently of displayed faces and collision exclusions. */
  using Face = std::array<int, 3>;
  Vector<Face> faces;
  faces.reserve(4 * sim.tetrahedra.size());
  for (const Tetrahedron &tet : sim.tetrahedra) {
    for (const int i : IndexRange(4)) {
      Face face = {tet.vertices[i], tet.vertices[(i + 1) % 4], tet.vertices[(i + 2) % 4]};
      std::sort(face.begin(), face.end());
      faces.append(face);
    }
  }
  std::sort(faces.begin(), faces.end());
  Map<OrderedEdge, int2> opposite_vertices;
  Array<bool> movable_skin_vertex(sim.rest.size(), false);
  for (auto first = faces.begin(); first != faces.end();) {
    const Face &face = *first++;
    if (first != faces.end() && *first == face) {
      first = std::find_if(first, faces.end(), [&](const Face &other) { return other != face; });
      continue;
    }
    const auto [a, b, c] = face;
    const double3 ab = sim.rest[b] - sim.rest[a];
    const double3 ac = sim.rest[c] - sim.rest[a];
    const double length = math::length(ab);
    const double twice_area = math::length(math::cross(ab, ac));
    sim.skin_triangles.append({face,
                               1.0 / length,
                               -math::dot(ab, ac) / (length * twice_area),
                               length / twice_area,
                               2.0 * settings->stretch_compliance / twice_area});
    for (const int i : IndexRange(3)) {
      movable_skin_vertex[face[i]] = sim.inverse_masses[face[i]] > 0.0;
      const OrderedEdge edge(face[i], face[(i + 1) % 3]);
      int2 &pair = opposite_vertices.lookup_or_add(edge, int2(-1));
      const int opposite = face[(i + 2) % 3];
      if (pair.x == -1) {
        pair.x = opposite;
      }
      else {
        /* More than two incident boundary triangles do not define a unique hinge. */
        pair.y = pair.y == -1 ? opposite : -2;
      }
    }
  }
  for (const int i : sim.tetrahedra.index_range()) {
    const auto &vertices = sim.tetrahedra[i].vertices;
    if (std::any_of(
            vertices.begin(), vertices.end(), [&](int v) { return movable_skin_vertex[v]; }))
    {
      sim.cells_touching_skin.append(i);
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
    sim.skin_hinges.append({{a, b, c, d},
                            hinge_angle(e / length, n1, n2),
                            settings->bending_compliance * inverse_weight});
  }
}

static void solve_skin_stretch(SoftBody &sim, SkinTriangle &tri, const double inv_dt2)
{
  const auto [a, b, c] = tri.vertices;
  const double3 ab = sim.positions[b] - sim.positions[a];
  const double3 ac = sim.positions[c] - sim.positions[a];
  const double3 u = ab * tri.inv_x;
  const double3 v = ab * tri.inv_xy + ac * tri.inv_y;
  /* Frobenius norm of the in-plane Green strain. Its rest-area-weighted squared energy
   * penalizes stretch and shear equally in every orientation of the tangent frame. */
  const double xx = 0.5 * (math::dot(u, u) - 1.0);
  const double yy = 0.5 * (math::dot(v, v) - 1.0);
  const double xy = 0.5 * math::dot(u, v);
  const double strain = std::sqrt(xx * xx + yy * yy + 2.0 * xy * xy);
  if (strain <= 1e-12) {
    return;
  }
  const double3 du = (xx * u + xy * v) / strain;
  const double3 dv = (xy * u + yy * v) / strain;
  const double3 gb = du * tri.inv_x + dv * tri.inv_xy;
  const double3 gc = dv * tri.inv_y;
  project_constraint(
      sim, tri.vertices, {-gb - gc, gb, gc}, strain, tri.compliance * inv_dt2, tri.lambda);
}

static void solve_skin_bending(SoftBody &sim, SkinHinge &hinge, const double inv_dt2)
{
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
  const double delta = std::remainder(angle - hinge.rest_angle, 2.0 * std::numbers::pi);
  const double3 gc = n1 * (-length / n1_sq);
  const double3 gd = n2 * (-length / n2_sq);
  const double3 gb = -(math::dot(ac, e) * gc + math::dot(ad, e) * gd) / l2;
  project_constraint(sim,
                     hinge.vertices,
                     {-gb - gc - gd, gb, gc, gd},
                     delta,
                     hinge.compliance * inv_dt2,
                     hinge.lambda);
}

/* A membrane can pull neighboring surface vertices across a very soft cell during contact.
 * The elastic bulk constraint is compliant even at zero volume. Give severely compressed
 * cells a unilateral orientation constraint, retaining their ordinary material everywhere else. */
static void preserve_cell_orientation(SoftBody &sim, const Tetrahedron &tet)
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

static void advance_substep(SoftBody &sim,
                            const double dt,
                            const Span<double3> from_targets,
                            const Span<double> from_strengths,
                            const FrameInputs &inputs,
                            const double target_fraction,
                            const contact::Frame &colliders,
                            FieldEvaluator *fields,
                            const uint32_t tick)
{
  const SoftBodySettings &settings = sim.settings;
  const contact::Settings &collision = inputs.collision;
  const double inverse_dt_squared = 1.0 / (dt * dt);
  Array<double> strengths(sim.pins.size());
  Array<double3> targets(sim.pins.size());
  Array<double3> pin_lambdas(sim.pins.size(), double3(0));
  for (const int i : sim.pins.index_range()) {
    strengths[i] = std::lerp(from_strengths[i], inputs.pin_strengths[i], target_fraction);
    targets[i] = math::interpolate(from_targets[i], inputs.pins[i], target_fraction);
    const int vertex = sim.pins[i];
    sim.inverse_masses[vertex] = strengths[i] >= 1.0 ? 0.0 : sim.unpinned_inverse_masses[vertex];
  }
  apply_fields(sim, fields, dt, tick);
  sim.previous.as_mutable_span().copy_from(sim.positions);
  for (const int vertex : sim.positions.index_range()) {
    if (sim.inverse_masses[vertex] == 0.0) {
      continue;
    }
    sim.velocities[vertex] += settings.gravity * dt;
    sim.positions[vertex] += sim.velocities[vertex] * dt;
  }
  for (const int i : inputs.pins.index_range()) {
    if (strengths[i] >= 1.0) {
      sim.positions[sim.pins[i]] = targets[i];
    }
  }
  for (Tetrahedron &tet : sim.tetrahedra) {
    tet.shear_lambda = 0.0;
    tet.volume_lambda = 0.0;
  }
  for (SkinTriangle &triangle : sim.skin_triangles) {
    triangle.lambda = 0.0;
  }
  for (SkinHinge &hinge : sim.skin_hinges) {
    hinge.lambda = 0.0;
  }

  const int quality = colliders.has_contacts(sim.surface) ? collision.quality : 0;
  const int passes = std::max(settings.iterations, quality);
  for (const int i : IndexRange(passes)) {
    /* Interleave material and contact passes, and finish both on the last pass. */
    if ((i + 1) * settings.iterations / passes != i * settings.iterations / passes) {
      for (SkinTriangle &triangle : sim.skin_triangles) {
        solve_skin_stretch(sim, triangle, inverse_dt_squared);
      }
      for (SkinHinge &hinge : sim.skin_hinges) {
        solve_skin_bending(sim, hinge, inverse_dt_squared);
      }
      /* Let the volume respond to surface corrections before projecting contacts. */
      for (Tetrahedron &tet : sim.tetrahedra) {
        solve_material(sim, tet, inverse_dt_squared);
      }
      for (const int pin : sim.pins.index_range()) {
        const double strength = strengths[pin];
        if (strength <= 0.0 || strength >= 1.0) {
          continue;
        }
        const int vertex = sim.pins[pin];
        const double weight = sim.inverse_masses[vertex];
        /* A normalized XPBD attachment: at 60 Hz, strength is the correction fraction
         * of an isolated particle. Compliance keeps it independent of solver iterations
         * and the substep duration. The endpoints are exactly free and kinematic. */
        const double alpha = weight * (1.0 - strength) / strength *
                             (inverse_dt_squared / (60.0 * 60.0));
        const double3 correction = -(sim.positions[vertex] - targets[pin] +
                                     alpha * pin_lambdas[pin]) /
                                   (weight + alpha);
        pin_lambdas[pin] += correction;
        sim.positions[vertex] += weight * correction;
      }
    }
    if ((i + 1) * quality / passes != i * quality / passes) {
      colliders.solve(
          sim.surface, collision, sim.rest, sim.previous, sim.inverse_masses, sim.positions, dt);
    }
    for (const int cell : sim.cells_touching_skin) {
      preserve_cell_orientation(sim, sim.tetrahedra[cell]);
    }
    if (!settings.use_floor) {
      continue;
    }
    for (const int vertex : sim.positions.index_range()) {
      if (sim.inverse_masses[vertex] == 0.0) {
        continue;
      }
      double3 &position = sim.positions[vertex];
      const double penetration = settings.floor_height - position.z;
      if (penetration <= 0.0) {
        continue;
      }
      position.z = settings.floor_height;
      /* Apply Coulomb friction to the displacement while projecting contact. Correcting
       * velocity alone lets the material projection move resting vertices along the floor
       * on every substep, even when their final tangential velocity is zero. */
      const double2 slip = position.xy() - sim.previous[vertex].xy();
      const double distance = math::length(slip);
      if (distance > 0.0) {
        const double2 correction = slip *
                                   std::min(1.0, settings.floor_friction * penetration / distance);
        position.x -= correction.x;
        position.y -= correction.y;
      }
    }
  }

  std::optional<MaterialProperty> partial_decay;
  const MaterialProperty &decay = dt == settings.step_seconds ?
                                      sim.substep_decay :
                                      partial_decay.emplace(damping_factors(settings.damping, dt));
  for (const int vertex : sim.positions.index_range()) {
    const double3 &position = sim.positions[vertex];
    double3 velocity = (position - sim.previous[vertex]) / dt;
    if (settings.use_floor && position.z == settings.floor_height) {
      /* Inelastic contact. The stored strain provides the rebound. */
      velocity.z = 0.0;
    }
    sim.velocities[vertex] = velocity * decay[vertex];
  }
}

void advance(SoftBody &sim,
                    const Simulation &simulation,
                    const double time,
                    const FrameInputs &inputs,
                    const bool sample_remainder)
{
  /* The persistent state lives on a fixed grid measured from the cache start. A frame may
   * contain zero, one or several ticks. Only an output sample may take a final short step. */
  const double start = sim.step_at_frame(sim.frame);
  const double end = sim.step_at_frame(time);
  const double stop = sample_remainder ? end : std::floor(end);
  double step = std::floor(start);
  if (step >= stop) {
    return;
  }
  const FrameInputs &from = simulation.inputs_at(sim.frame);
  contact::Frame colliders(from.colliders, inputs.colliders);
  /* Like cloth, use the fields of the frame being solved for all of its ticks. */
  const std::unique_ptr<FieldEvaluator> fields = inputs.fields.empty() || !simulation.fields ?
                                                     nullptr :
                                                     simulation.fields(inputs.fields);
  const auto fraction_at = [&](const double tick) {
    return end == start ? 1.0 : std::clamp((tick - start) / (end - start), 0.0, 1.0);
  };
  while (step < stop) {
    const double next = std::min(step + 1.0, stop);
    const double factor = fraction_at(next);
    const double dt = (next - step) * sim.settings.step_seconds;
    const uint32_t tick = uint32_t(int64_t(step));
    if (step < start && !inputs.colliders.empty()) {
      /* A tick can straddle scene frames. Sweep from the pose at its actual start. */
      const double frame = sim.settings.start_frame + step / sim.steps_per_frame;
      const contact::Colliders previous = simulation.colliders_at(frame);
      const contact::Colliders current = contact::interpolate(
          from.colliders, inputs.colliders, factor);
      contact::Frame crossing(previous, current);
      crossing.set_substep(0.0, 1.0);
      advance_substep(
          sim, dt, from.pins, from.pin_strengths, inputs, factor, crossing, fields.get(), tick);
    }
    else {
      colliders.set_substep(fraction_at(step), factor);
      advance_substep(
          sim, dt, from.pins, from.pin_strengths, inputs, factor, colliders, fields.get(), tick);
    }
    step = next;
  }
}

/* A static collider or field may be moved, added or removed while paused after impact.
 * Replaying just the last frame would leave a body that already fell through the old empty
 * space there, or was pushed by the old field. Preserve animated samples and pin poses when
 * replacing a static input. */
template<typename Samples>
static void update_static_samples(Simulation &simulation,
                                  const int frame,
                                  Samples FrameInputs::*member,
                                  const Samples &edited)
{
  const Samples before = simulation.inputs_at(frame).*member;
  const auto end = simulation.history.upper_bound(frame);
  const auto replace = [&](const unsigned int id, const typename Samples::mapped_type &pose) {
    const auto original = before.find(id);
    for (auto it = simulation.history.begin(); it != end; ++it) {
      const Samples &samples = it->second.*member;
      const auto sample = samples.find(id);
      if ((sample == samples.end()) != (original == before.end()) ||
          (sample != samples.end() && sample->second != original->second))
      {
        return;
      }
    }
    for (auto it = simulation.history.begin(); it != end; ++it) {
      if (pose) {
        (it->second.*member)[id] = pose;
      }
      else {
        (it->second.*member).erase(id);
      }
    }
  };
  for (const auto &[id, pose] : edited) {
    const auto original = before.find(id);
    if (original == before.end() || original->second != pose) {
      replace(id, pose);
    }
  }
  for (const auto &[id, pose] : before) {
    if (!edited.contains(id)) {
      replace(id, nullptr);
    }
  }
}

void advance_to_frame(Simulation &simulation, const double time, const FrameInputs &inputs)
{
  SoftBody &sim = simulation.body;
  const int whole_frame = int(std::floor(time));
  /* Re-solve after a rig or collider edit at a previously evaluated frame. */
  if (time == whole_frame && whole_frame <= simulation.history_end &&
      !(simulation.inputs_at(whole_frame) == inputs))
  {
    const contact::Settings previous = simulation.inputs_at(whole_frame).collision;
    const Array<double> previous_strengths = simulation.inputs_at(whole_frame).pin_strengths;
    if (previous_strengths != inputs.pin_strengths) {
      /* Treat an edited constant strength as a new setup, while preserving recorded fades
       * on other vertices. Normal animated playback simply appends a new frame below. */
      const auto end = simulation.history.upper_bound(whole_frame);
      for (const int pin : previous_strengths.index_range()) {
        if (previous_strengths[pin] != inputs.pin_strengths[pin] &&
            std::all_of(simulation.history.begin(), end, [&](const auto &entry) {
              return entry.second.pin_strengths[pin] == previous_strengths[pin];
            }))
        {
          for (auto it = simulation.history.begin(); it != end; ++it) {
            it->second.pin_strengths[pin] = inputs.pin_strengths[pin];
          }
        }
      }
      sim.reset();
    }
    if (previous != inputs.collision) {
      /* Replaying after a static property edit should also reproduce the earlier impact.
       * A channel with recorded animation retains its earlier samples. */
      const auto end = simulation.history.upper_bound(whole_frame);
      const auto update_channel = [&](auto member) {
        if (previous.*member == inputs.collision.*member ||
            !std::all_of(simulation.history.begin(), end, [&](const auto &entry) {
              return entry.second.collision.*member == previous.*member;
            }))
        {
          return;
        }
        for (auto it = simulation.history.begin(); it != end; ++it) {
          it->second.collision.*member = inputs.collision.*member;
        }
      };
      update_channel(&contact::Settings::quality);
      update_channel(&contact::Settings::distance);
      update_channel(&contact::Settings::impulse_clamp);
      update_channel(&contact::Settings::self_distance);
      update_channel(&contact::Settings::self_friction);
      update_channel(&contact::Settings::self_impulse_clamp);
      sim.reset();
    }
    if (simulation.inputs_at(whole_frame).colliders != inputs.colliders) {
      update_static_samples(simulation, whole_frame, &FrameInputs::colliders, inputs.colliders);
      sim.reset();
    }
    if (simulation.inputs_at(whole_frame).fields != inputs.fields) {
      update_static_samples(simulation, whole_frame, &FrameInputs::fields, inputs.fields);
      sim.reset();
    }
    simulation.history.erase(simulation.history.lower_bound(whole_frame),
                             simulation.history.end());
    simulation.history_end = std::max(sim.settings.start_frame, whole_frame - 1);
    if (whole_frame == sim.settings.start_frame) {
      simulation.history.emplace(whole_frame, inputs);
    }
  }
  if (whole_frame < sim.frame || sim.frame > simulation.history_end) {
    sim.reset();
  }
  while (sim.frame < std::min(whole_frame, simulation.history_end)) {
    advance(sim, simulation, sim.frame + 1, simulation.inputs_at(sim.frame + 1));
    sim.frame++;
  }
  while (sim.frame < whole_frame) {
    /* The depsgraph supplies one pose per evaluation. Interpolate across any skipped frames. */
    const FrameInputs &from = simulation.inputs_at(sim.frame);
    if (!(from == inputs)) {
      const double factor = 1.0 / (time - sim.frame);
      /* Fields are not interpolated. Skipped frames use the fields of the evaluated frame. */
      FrameInputs next{inputs.pins,
                       inputs.pin_strengths,
                       contact::interpolate(from.colliders, inputs.colliders, factor),
                       inputs.collision,
                       inputs.fields};
      for (const int i : next.pins.index_range()) {
        next.pins[i] = math::interpolate(from.pins[i], inputs.pins[i], factor);
        next.pin_strengths[i] = std::lerp(from.pin_strengths[i], inputs.pin_strengths[i], factor);
      }
      advance(sim, simulation, sim.frame + 1, next);
      simulation.history.emplace(sim.frame + 1, std::move(next));
    }
    else {
      advance(sim, simulation, sim.frame + 1, from);
    }
    sim.frame++;
    simulation.history_end = sim.frame;
  }
}

}  // namespace blender::xpbd
