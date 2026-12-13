/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup sim
 *
 * The world's tick loop: pins, force fields, prediction, interleaved material and contact
 * passes, the floor and the velocity update. Also the recorded inputs and their replay.
 */

#include <algorithm>
#include <atomic>
#include <bit>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <iterator>
#include <limits>
#include <map>
#include <numbers>

#include "BLI_disjoint_set.hh"
#include "BLI_kdtree.hh"
#include "BLI_map.hh"
#include "BLI_math_geom_c.hh"
#include "BLI_math_vector.hh"
#include "BLI_path_utils.hh"

#include "SIM_xpbd_world.hh"

namespace blender::xpbd {

#ifndef WITH_XPBD_CUDA
std::unique_ptr<DeviceSolver> create_cuda_solver(std::string &error)
{
  error = "This build does not include CUDA physics";
  return nullptr;
}
#endif

std::unique_ptr<rigid::Device> rigid::create_cuda_device()
{
  std::string error;
  return create_cuda_solver(error);
}

static rigid::Rotation to_rotation(const double4 &q)
{
  return rigid::normalize(rigid::Rotation{q.x, q.y, q.z, q.w});
}

Coloring color_constraints(const Span<int> points, const int stride)
{
  Coloring result;
  const int64_t size = stride == 0 ? 0 : points.size() / stride;
  if (size == 0) {
    return result;
  }
  /* Each point remembers the colors of its constraints so far, as a bit set. */
  constexpr int words = 4;
  constexpr int max_colors = 64 * words;
  const int point_count = *std::max_element(points.begin(), points.end()) + 1;
  Array<std::array<uint64_t, words>> used(point_count, std::array<uint64_t, words>{});
  Array<int> color_of(size);
  int colors = 0;
  bool overflow = false;
  for (const int64_t constraint : IndexRange(size)) {
    const Span<int> vertices = points.slice(constraint * stride, stride);
    std::array<uint64_t, words> taken{};
    for (const int vertex : vertices) {
      for (const int w : IndexRange(words)) {
        taken[w] |= used[vertex][w];
      }
    }
    int color = max_colors;
    for (const int w : IndexRange(words)) {
      if (~taken[w] != 0) {
        color = w * 64 + std::countr_zero(~taken[w]);
        break;
      }
    }
    color_of[constraint] = color;
    if (color == max_colors) {
      overflow = true;
      continue;
    }
    for (const int vertex : vertices) {
      used[vertex][color / 64] |= uint64_t(1) << (color % 64);
    }
    colors = std::max(colors, color + 1);
  }
  /* Constraints without a free color go last. */
  const int groups = colors + (overflow ? 1 : 0);
  const auto group_of = [&](const int color) { return color == max_colors ? colors : color; };
  result.offsets = Array<int>(groups + 1, 0);
  for (const int color : color_of) {
    result.offsets[group_of(color) + 1]++;
  }
  for (const int group : IndexRange(groups)) {
    result.offsets[group + 1] += result.offsets[group];
  }
  Array<int> next(result.offsets.as_span().drop_back(1));
  result.order.reinitialize(size);
  for (const int64_t constraint : IndexRange(size)) {
    result.order[next[group_of(color_of[constraint])]++] = int(constraint);
  }
  result.last_is_serial = overflow;
  return result;
}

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
 * Add one solver tick of field acceleration to the velocities of movable points.
 * - The air part pushes the boundary faces that face the oncoming air, in proportion to their
 *   area. For Wind, that is all of the field, by its Wind Factor.
 * - The body part accelerates every point equally, like gravity.
 */
static void apply_fields(World &world,
                         FieldEvaluator *fields,
                         const double dt,
                         const uint32_t tick)
{
  if (!fields) {
    return;
  }
  Particles &sim = world.particles;
  Array<double3> body(sim.positions.size());
  Array<double3> air(sim.positions.size());
  const bool has_air = fields->evaluate(sim.positions, sim.velocities, tick, body, air);
  threading::parallel_for(sim.positions.index_range(), 1024, [&](const IndexRange range) {
    for (const int vertex : range) {
      if (sim.inverse_masses[vertex] != 0.0) {
        sim.velocities[vertex] += body[vertex] * dt;
      }
    }
  });
  if (!has_air) {
    return;
  }
  const Span<double3> positions = sim.positions;
  /* A closed surface only catches the air on its faces that meet it. A sheet of cloth catches
   * it on whichever side faces it. */
  const auto press = [&](const int3 &face, const bool two_sided) {
    const double3 normal = math::cross(positions[face.y] - positions[face.x],
                                       positions[face.z] - positions[face.x]);
    const double3 oncoming = (air[face.x] + air[face.y] + air[face.z]) / 3.0;
    /* Twice the face area times the oncoming air along the outward normal. */
    const double flux = math::dot(oncoming, normal);
    const double length = math::length(normal);
    if ((flux >= 0.0 && !two_sided) || length == 0.0) {
      return;
    }
    const double3 force = normal * (wind_areal_density * flux / (2.0 * length));
    for (const int vertex : {face.x, face.y, face.z}) {
      sim.velocities[vertex] += force * (sim.inverse_masses[vertex] * dt / 3.0);
    }
  };
  for (const Body &body_data : world.bodies) {
    for (const int3 &face : body_data.boundary_faces) {
      press(face, false);
    }
    for (const int3 &face : body_data.shell_faces) {
      press(face, true);
    }
    /* A strand catches the air that crosses it, over its length times its diameter. */
    const double diameter = 2.0 * body_data.settings.strand.radius;
    for (const int2 &edge : body_data.strand_edges) {
      const double3 along = positions[edge.y] - positions[edge.x];
      const double length = math::length(along);
      if (length == 0.0 || diameter == 0.0) {
        continue;
      }
      const double3 direction = along / length;
      const double3 oncoming = (air[edge.x] + air[edge.y]) / 2.0;
      const double3 across = oncoming - direction * math::dot(oncoming, direction);
      const double3 force = across * (wind_areal_density * length * diameter);
      for (const int vertex : {edge.x, edge.y}) {
        sim.velocities[vertex] += force * (sim.inverse_masses[vertex] * dt / 2.0);
      }
    }
  }
}

/**
 * A damper beside each pin's spring. It slows only the point's motion relative to its target,
 * so a point that the target carries along doesn't trail behind. Its ratio is relative to the
 * spring: one settles a lone point onto its target without overshooting at any strength, and
 * the damper fades with the spring as the pin is released.
 */
static void damp_pins(const Body &body, const PinTick &pins, const double dt, Particles &sim)
{
  const Span<double> ratios = body.settings.pin_damping;
  if (ratios.is_empty()) {
    return;
  }
  for (const int pin : body.pins.index_range()) {
    const double strength = pins.strengths[pin];
    const int vertex = body.pins[pin];
    if (ratios[pin] <= 0.0 || strength <= 0.0 || strength >= 1.0 ||
        sim.inverse_masses[vertex] == 0.0)
    {
      continue;
    }
    /* The pin's compliance in #advance_substep makes its stiffness per unit mass
     * 3600 * strength / (1 - strength), whatever the point weighs. */
    const double frequency = 60.0 * std::sqrt(strength / (1.0 - strength));
    const double kept = std::exp(-2.0 * ratios[pin] * frequency * dt);
    const double3 &target_velocity = pins.target_velocities[pin];
    double3 &velocity = sim.velocities[vertex];
    velocity = target_velocity + (velocity - target_velocity) * kept;
  }
}

static double2 interpolate_cloth_fit(const double2 from, const double2 to, const double factor)
{
  /* Constant amounts must compare exactly equal to reuse the fitted material on each tick. */
  return {std::lerp(from.x, to.x, factor), std::lerp(from.y, to.y, factor)};
}

/* A fully bonded fabric patch and its substrate share the in-plane strain.
 * Keep half of each bonded triangle's stiffness in the membrane. Distribute
 * the other half as shear reinforcement through the supporting solid. Point
 * bindings alone concentrate the loading into ever smaller cells on refinement. */
static void reinforce_bonds(World &world, const Body &cloth)
{
  const Particles &sim = world.particles;
  const Span<int> bindings = world.membrane_bindings;
  const auto support = [&](int v) {
    return bindings[v] < 0 ? -1 : sim.pieces[world.embeddings[bindings[v]].triangle.x];
  };
  struct Sample {
    SkinTriangle *triangle;
    double3 center;
    double area;
    int piece;
  };
  Vector<Sample> samples;
  DisjointSet<int> islands(cloth.points.size());
  const int start = int(cloth.points.start());
  for (SkinTriangle &tri : cloth.cloth_stretch->triangles) {
    const auto [a, b, c] = tri.vertices;
    const int piece = support(a);
    if (piece < 0 || piece != support(b) || piece != support(c) || tri.fabric.warp > 0 ||
        tri.compliance <= 0)
    {
      continue;
    }
    const double3 center = (sim.rest[a] + sim.rest[b] + sim.rest[c]) / 3.0;
    const double area = 0.5 / (tri.inv_x * tri.inv_y);
    samples.append({&tri, center, area, piece});
    islands.join(a - start, b - start);
    islands.join(a - start, c - start);
  }
  if (samples.is_empty()) {
    return;
  }
  Map<int, Vector<int>> patches;
  for (const int i : samples.index_range()) {
    const int root = islands.find_root(samples[i].triangle->vertices[0] - start);
    patches.lookup_or_add_default(root).append(i);
  }
  for (Body &target : world.bodies) {
    if (!target.volume || target.volume->pressure.is_empty()) {
      continue;
    }
    for (const auto &row : target.volume->pressure) {
      const int piece = sim.pieces[row.points.first()];
      for (const Vector<int> &patch : patches.values()) {
        if (samples[patch.first()].piece != piece) {
          continue;
        }
        double area = 0;
        KDTree<double3> *tree = kdtree_new<double3>(patch.size());
        for (const int i : patch) {
          area += samples[i].area;
          kdtree_insert(tree, i, samples[i].center);
        }
        kdtree_balance(tree);
        /* Use the diameter of an equal-area disk, bounded for large sheets.
         * The biweight integrates to one on a ball. Double it for a surface
         * bond and use G = Y/2 for the isotropic membrane. */
        const double radius = std::min(2.0 * std::sqrt(area / std::numbers::pi),
                                       8.0 * std::sqrt(area / patch.size()));
        const double scale = 0.5 * 105.0 / (32.0 * std::numbers::pi * radius * radius * radius);
        std::atomic<bool> supported = false;
        threading::parallel_for(row.cells.index_range(), 256, [&](const IndexRange range) {
          for (const int j : range) {
            Tetrahedron &tet = target.volume->cells[row.cells[j]];
            const auto [a, b, c, d] = tet.vertices;
            const double3 center = (sim.rest[a] + sim.rest[b] + sim.rest[c] + sim.rest[d]) * 0.25;
            double extra = 0;
            kdtree_range_search_cb(tree, center, radius, [&](int i, const double3 &, double d2) {
              const double weight = 1.0 - d2 / (radius * radius);
              extra += weight * weight / samples[i].triangle->compliance;
              return true;
            });
            if (extra == 0) {
              continue;
            }
            supported.store(true, std::memory_order_relaxed);
            const double volume = 1.0 / (6.0 * std::abs(tet.inverse_rest_determinant));
            tet.shear_compliance /= 1.0 + 0.5 * tet.shear_compliance * volume * scale * extra;
          }
        });
        kdtree_free(tree);
        if (!supported) {
          continue;
        }
        for (const int i : patch) {
          samples[i].triangle->compliance *= 2.0;
        }
      }
    }
  }
}

static void prepare_membrane_bindings(World &world)
{
  /* A zero-offset surface binding is a linear combination of its corners.
   * Offset attachments also turn with the triangle and use the frame transport
   * path. Never mix the two formulations within a membrane. */
  if (world.embeddings.is_empty() || !world.membrane_bindings.is_empty()) {
    return;
  }
  world.membrane_bindings = Array<int>(world.particles.positions.size(), -1);
  world.embedded_membranes = Array<bool>(world.bodies.size(), false);
  MutableSpan<int> bindings = world.membrane_bindings;
  for (const int i : world.embeddings.index_range()) {
    bindings[world.embeddings[i].point] = i;
  }
  for (const int b : world.bodies.index_range()) {
    const Body &body = world.bodies[b];
    if (!body.cloth_stretch) {
      continue;
    }
    for (const int v : body.points) {
      if (bindings[v] < 0) {
        continue;
      }
      if (math::length_squared(world.embeddings[bindings[v]].offset) > 1e-16) {
        world.embedded_membranes[b] = false;
        break;
      }
      world.embedded_membranes[b] = true;
    }
    if (world.embedded_membranes[b]) {
      reinforce_bonds(world, body);
    }
  }
}

static bool sweep_converged(const Span<double3> before,
                            const Span<double3> after,
                            const double dt)
{
  /* Bound the largest velocity change in m/s, including for fractional steps.
   * Comparing each point avoids rounding differences from a parallel sum. */
  const double tolerance = 1e-10 * dt;
  for (const int v : before.index_range()) {
    if (!(math::distance_squared(before[v], after[v]) <= tolerance * tolerance)) {
      return false;
    }
  }
  return true;
}

/* Loose sewing edges constrain only separation. Leave a slack stitch free
 * to fold and clamp its accumulated impulse to the requested force in N. */
static void sew(Particles &sim, Body &body, const double tighten, const double dt)
{
  const auto &settings = body.settings;
  const double limit = settings.sewing_force * dt * dt;
  const int offset = int(body.points.start());
  for (const int i : settings.stitches.index_range()) {
    const int2 edge = settings.stitches[i] + int2(offset);
    const int a = edge.x, b = edge.y;
    const double wa = sim.inverse_masses[a], wb = sim.inverse_masses[b];
    const double3 span = sim.positions[b] - sim.positions[a];
    const double length = math::length(span);
    if (wa + wb == 0.0 || length < 1e-14) {
      continue;
    }
    const double target = math::distance(sim.rest[a], sim.rest[b]) * (1.0 - tighten);
    double &lambda = body.seam_lambda[i];
    double next = std::max(0.0, lambda + (length - target) / (wa + wb));
    if (limit > 0.0) {
      next = std::min(next, limit);
    }
    const double3 correction = span * ((next - lambda) / length);
    lambda = next;
    sim.positions[a] += wa * correction;
    sim.positions[b] -= wb * correction;
  }
}

/* A closed shell has one gas volume. Translate the origin to the body
 * to avoid cancellation far from the scene origin. Winding fixes the sign
 * once at rest, including for mirrored objects. */
static void inflate(Particles &sim, Body &body, double pressure, double dt)
{
  const int offset = int(body.points.start());
  const double3 origin = sim.positions[offset];
  body.pressure_gradient.fill(double3(0));
  double volume = 0.0;
  for (const int3 &face : body.shell_faces) {
    const double3 a = sim.positions[face.x] - origin;
    const double3 b = sim.positions[face.y] - origin;
    const double3 c = sim.positions[face.z] - origin;
    const double3 n = math::cross(b - a, c - a) * (body.pressure_sign / 6.0);
    volume += math::dot(a, n);
    for (const int j : IndexRange(3)) {
      body.pressure_gradient[face[j] - offset] += n;
    }
  }
  double weight = 0.0;
  for (const int i : body.points) {
    weight += sim.inverse_masses[i] * math::length_squared(body.pressure_gradient[i - offset]);
  }
  const double scale = body.settings.pressure_scale;
  const double rest = body.reference_volume;
  const double alpha = rest / (scale * dt * dt);
  const double delta = rest > 0.0 ?
                           (rest * (1.0 + pressure) - volume - alpha * body.pressure_lambda) /
                               (weight + alpha) :
                           scale * pressure * dt * dt - body.pressure_lambda;
  body.pressure_lambda += delta;
  for (const int i : body.points) {
    sim.positions[i] += body.pressure_gradient[i - offset] * (sim.inverse_masses[i] * delta);
  }
}

/* Only material constraints run concurrently. Contacts, sliders and rigid
 * links synchronize all islands between sweeps. Preserve body and embedding
 * order within each island, including when several garments share a target. */
struct MaterialIsland {
  Vector<int> bodies;
  Vector<int> embeddings;
  int quiet_sweeps = 0;
};

static Vector<MaterialIsland> material_islands(const World &world)
{
  const Particles &sim = world.particles;
  Array<int> owner(sim.positions.size());
  DisjointSet<int> sets(world.bodies.size());
  for (const int b : world.bodies.index_range()) {
    owner.as_mutable_span().slice(world.bodies[b].points).fill(b);
  }
  for (const Embedding &link : world.embeddings) {
    sets.join(owner[link.point], owner[link.triangle.x]);
  }
  for (const Body &body : world.bodies) {
    if (body.attachments) {
      for (const Attachment &link : body.attachments->attachments) {
        sets.join(owner[link.point], owner[link.triangle[0]]);
      }
    }
  }
  Array<int> indices(world.bodies.size(), -1);
  Vector<MaterialIsland> islands;
  for (const int b : world.bodies.index_range()) {
    int &index = indices[sets.find_root(b)];
    if (index < 0) {
      index = int(islands.append_and_get_index({}));
    }
    islands[index].bodies.append(b);
  }
  for (const int i : world.embeddings.index_range()) {
    const int root = sets.find_root(owner[world.embeddings[i].point]);
    islands[indices[root]].embeddings.append(i);
  }
  return islands;
}

/* Experimental final-tick orientation repair. Opt in before startup, and bake from scratch.
 * Use the same projection on CPU and CUDA. host_positions() marks the host authoritative;
 * update_velocities() uploads the resulting positions before computing device velocities. */
enum class VolumeMode { Off, Diagnose, Enforce };

static VolumeMode volume_mode()
{
  static const VolumeMode mode = [] {
    const char *value = BLI_getenv("BLENDPHYS_STRICT_VOLUME");
    if (value && std::strcmp(value, "2") == 0) {
      return VolumeMode::Enforce;
    }
    return value && std::strcmp(value, "1") == 0 ? VolumeMode::Diagnose : VolumeMode::Off;
  }();
  return mode;
}

struct OrientationResidual {
  double minimum = std::numeric_limits<double>::infinity();
  int body = -1;
  int cell = -1;
  int nonpositive = 0;
  int nonfinite = 0;
  int below_margin = 0;
};

/* Leave room for rounding on output. The initial target matches preserve_cell_orientation().
 * A positive residual below the margin is tracked separately from a true inversion. */
static constexpr double orientation_margin = 0.005;

static OrientationResidual orientation_residual(const World &world, MutableSpan<bool> active)
{
  OrientationResidual stats;
  const Span<double3> x = world.particles.positions;
  for (const int b : world.bodies.index_range()) {
    active[b] = false;
    const TetrahedronSet *set = world.bodies[b].volume;
    if (!set) {
      continue;
    }
    for (const int i : set->cells.index_range()) {
      const Tetrahedron &tet = set->cells[i];
      const auto &[a, p, q, r] = tet.vertices;
      const double ratio = math::dot(x[p] - x[a], math::cross(x[q] - x[a], x[r] - x[a])) *
                           tet.inverse_rest_determinant;
      if (!std::isfinite(ratio)) {
        stats.nonfinite++;
        stats.minimum = -std::numeric_limits<double>::infinity();
        stats.body = b;
        stats.cell = i;
        continue;
      }
      if (ratio < stats.minimum) {
        stats.minimum = ratio;
        stats.body = b;
        stats.cell = i;
      }
      if (ratio < orientation_margin) {
        stats.nonpositive += ratio <= 0.0;
        stats.below_margin++;
        active[b] = true;
      }
    }
  }
  return stats;
}

static bool tissue_enabled()
{
  static const bool enabled = [] {
    const char *value = BLI_getenv("BLENDPHYS_TISSUE");
    return value && std::strcmp(value, "1") == 0;
  }();
  return enabled;
}

/* Signed J uses the cell's rest winding, including mirrored islands. Use the current
 * substep's inverse masses, so animated full-strength pins cannot be displaced. */
static void correct_orientation(Particles &sim,
                                const BodySettings &settings,
                                const Tetrahedron &tet,
                                const Span<bool> embedded,
                                const double orientation_target,
                                const double fraction = 1.0,
                                const Span<double3> start = {})
{
  const auto &[a, b, c, d] = tet.vertices;
  const auto point_at = [&](const int i) {
    return fraction == 1.0 ? sim.positions[i] :
                             math::interpolate(start.is_empty() ? sim.previous[i] : start[i],
                                               sim.positions[i],
                                               fraction);
  };
  const double3 origin = point_at(a);
  const double3 e1 = point_at(b) - origin;
  const double3 e2 = point_at(c) - origin;
  const double3 e3 = point_at(d) - origin;
  const double3 g1 = math::cross(e2, e3) * tet.inverse_rest_determinant;
  const double ratio = math::dot(e1, g1);
  const bool expanded = fraction == 1.0 && ratio > 3.5 && tissue_enabled();
  if (!expanded && !(ratio < orientation_target)) {
    return;
  }
  const double3 g2 = math::cross(e3, e1) * tet.inverse_rest_determinant;
  const double3 g3 = math::cross(e1, e2) * tet.inverse_rest_determinant;
  double3 gradients[4] = {-g1 - g2 - g3, g1, g2, g3};
  double denominator = 0.0;
  double max_motion_squared = 0.0;
  for (int j = 0; j < 4; j++) {
    const int v = tet.vertices[j];
    if ((!embedded.is_empty() && embedded[v]) || sim.inverse_masses[v] == 0.0) {
      gradients[j] = double3(0);
      continue;
    }
    if (settings.use_floor && sim.positions[v].z <= settings.floor_height) {
      gradients[j].z = std::max(0.0, gradients[j].z);
    }
    const double w = sim.inverse_masses[v];
    const double weighted = w * math::length_squared(gradients[j]);
    denominator += weighted;
    max_motion_squared = std::max(max_motion_squared, w * weighted);
  }
  if (!(denominator > 0.0) || !std::isfinite(denominator)) {
    return;
  }
  /* Nearly collinear edges give tiny gradients. Bound each step relative to the rest
   * volume so this degeneracy cannot launch a vertex across the surrounding tissue. */
  const double limit = 0.1 * std::cbrt(std::abs(1.0 / tet.inverse_rest_determinant));
  const double desired = expanded ? 3.5 : orientation_target;
  const double bound = limit / std::sqrt(max_motion_squared);
  const double step = std::clamp(
      1.25 * (desired - ratio) / (denominator * fraction), -bound, bound);
  if (!std::isfinite(step)) {
    return;
  }
  for (int j = 0; j < 4; j++) {
    const int v = tet.vertices[j];
    if (sim.inverse_masses[v] == 0.0 || (!embedded.is_empty() && embedded[v])) {
      continue;
    }
    double3 &point = sim.positions[v];
    point += gradients[j] * (sim.inverse_masses[v] * step);
    if (settings.use_floor) {
      point.z = std::max(point.z, settings.floor_height);
    }
  }
}

/* Along the straight path between two particle samples the signed determinant is
 * cubic. Evaluating both endpoints alone misses a flip followed by a recovery. */
static double path_minimum(const Particles &sim,
                           const Tetrahedron &tet,
                           double &fraction,
                           const Span<double3> start)
{
  const auto &[v, x, y, z] = tet.vertices;
  const double3 a = start[x] - start[v];
  const double3 b = start[y] - start[v];
  const double3 c = start[z] - start[v];
  const double3 da = sim.positions[x] - sim.positions[v] - a;
  const double3 db = sim.positions[y] - sim.positions[v] - b;
  const double3 dc = sim.positions[z] - sim.positions[v] - c;
  const double3 yz = math::cross(b, c);
  const double3 mixed = math::cross(b, dc) + math::cross(db, c);
  const double3 delta = math::cross(db, dc);
  const double scale = tet.inverse_rest_determinant;
  const double p = scale * math::dot(a, yz);
  const double q = scale * (math::dot(da, yz) + math::dot(a, mixed));
  const double r = scale * (math::dot(da, mixed) + math::dot(a, delta));
  const double s = scale * math::dot(da, delta);
  const auto value = [&](const double t) { return p + t * (q + t * (r + t * s)); };
  double minimum = std::min(p, value(1.0));
  fraction = minimum == p ? 0.0 : 1.0;
  const double discriminant = r * r - 3.0 * s * q;
  if (discriminant > 0) {
    const double root = -r - std::copysign(std::sqrt(discriminant), r);
    const auto test = [&](const double t) {
      if (t > 0.0 && t < 1.0 && value(t) < minimum) {
        minimum = value(t);
        fraction = t;
      }
    };
    if (s != 0.0) {
      test(root / (3.0 * s));
    }
    if (root != 0.0) {
      test(q / root);
    }
  }
  return minimum;
}

struct OrientationReport {
  uint32_t tick;
  OrientationResidual initial, final;
  int sweeps;
  double path_min = std::numeric_limits<double>::infinity();
  int crossed = 0;
  int near_flat = 0;
  int restarts = 0;
  int part = 1, parts = 1;

  bool rejected() const
  {
    return final.nonfinite || final.nonpositive || crossed;
  }

  void trace(const char *event, const World &world) const
  {
    if (final.body != -1) {
      std::fprintf(stderr,
                   "%s tick=%u device=%s before=%d min_before=%.9g sweeps=%d "
                   "after=%d nonfinite=%d below_margin=%d min_after=%.9g body=%d cell=%d "
                   "part=%d parts=%d path_min=%.9g crossed=%d near_flat=%d restarts=%d\n",
                   event,
                   unsigned(tick),
                   world.device_solver ? "CUDA+host" : "CPU",
                   initial.nonpositive,
                   initial.minimum,
                   sweeps,
                   final.nonpositive,
                   final.nonfinite,
                   final.below_margin,
                   final.minimum,
                   final.body,
                   final.cell,
                   part,
                   parts,
                   path_min,
                   crossed,
                   near_flat,
                   restarts);
    }
  }
};

struct OrientationAttempt {
  Array<double3> frame_start;
  std::map<uint32_t, int> subdivisions;
  Vector<OrientationReport> reports;
  int part = 1, parts = 1;

  bool rejected() const
  {
    return !reports.is_empty() && reports.last().rejected();
  }
};

/* One bulk constraint on the signed volume of a fiber solid. Keep local shape changes
 * unconstrained here, since those are the responsibility of the cell material. */
static void conserve_fiber_volume(World &world,
                                  const Span<bool> embedded,
                                  const Span<bool> active = {})
{
  Particles &sim = world.particles;
  Array<double3> gradient(sim.positions.size(), double3(0));
  Array<bool> congested(sim.positions.size(), false);
  for (const int index : world.bodies.index_range()) {
    const Body &body = world.bodies[index];
    if ((!active.is_empty() && !active[index]) || !body.volume || body.volume->cells.is_empty() ||
        body.settings.fiber_modulus <= 0.0)
    {
      continue;
    }
    double rest = 0.0, current = 0.0;
    for (const Tetrahedron &tet : body.volume->cells) {
      const auto &[a, b, c, d] = tet.vertices;
      const double3 e1 = sim.positions[b] - sim.positions[a];
      const double3 e2 = sim.positions[c] - sim.positions[a];
      const double3 e3 = sim.positions[d] - sim.positions[a];
      const double sign = std::copysign(1.0, tet.inverse_rest_determinant);
      const double3 g1 = math::cross(e2, e3) * sign;
      const double3 g2 = math::cross(e3, e1) * sign;
      const double3 g3 = math::cross(e1, e2) * sign;
      gradient[a] -= g1 + g2 + g3;
      gradient[b] += g1;
      gradient[c] += g2;
      gradient[d] += g3;
      rest += sign / tet.inverse_rest_determinant;
      const double vol = math::dot(e1, g1);
      current += vol;
      /* Leave the orientation constraints in control at severely compressed cells. */
      if (vol * std::abs(tet.inverse_rest_determinant) < 0.12) {
        congested[a] = congested[b] = congested[c] = congested[d] = true;
      }
    }
    double denominator = 0.0, max_gradient = 0.0;
    for (const int v : body.points) {
      if (congested[v] || (!embedded.is_empty() && embedded[v])) {
        gradient[v] = double3(0);
        continue;
      }
      const double w = sim.inverse_masses[v];
      const double weighted = w * math::length_squared(gradient[v]);
      denominator += weighted;
      max_gradient = std::max(max_gradient, w * weighted);
    }
    if (!(denominator > 0.0) || !std::isfinite(current)) {
      continue;
    }
    const double limit = 0.13 * std::cbrt(rest / body.volume->cells.size()) /
                         std::sqrt(max_gradient);
    const double step = std::clamp((rest - current) / denominator, -limit, limit);
    for (const int v : body.points) {
      if (sim.inverse_masses[v] <= 0.0 || (!embedded.is_empty() && embedded[v])) {
        continue;
      }
      double3 &point = sim.positions[v];
      point += gradient[v] * (sim.inverse_masses[v] * step);
      if (body.settings.use_floor) {
        point.z = std::max(point.z, body.settings.floor_height);
      }
    }
  }
}

/* If local projections stall in a folded configuration, restart from the last
 * accepted configuration transported by the hard pin motion. This supplies a new
 * initial guess only. Re-evaluate every cell, and never move the pin targets. */
static void transport_guess(Particles &sim, const Body &body, const Span<bool> embedded)
{
  Vector<int> fixed;
  for (const int p : body.pins) {
    if (sim.inverse_masses[p] == 0.0) {
      fixed.append(p);
    }
  }
  for (const int v : body.points) {
    if (sim.inverse_masses[v] <= 0.0 || (!embedded.is_empty() && embedded[v])) {
      continue;
    }
    double weight = 0.0;
    double3 motion(0.0);
    for (const int p : fixed) {
      const double d = std::max(1.0e-16, math::distance_squared(sim.rest[v], sim.rest[p]));
      const double w = 1.0 / (d * d);
      motion += (sim.positions[p] - sim.previous[p]) * w;
      weight += w;
    }
    double3 &point = sim.positions[v];
    const double3 seed = sim.previous[v] + (weight > 0.0 ? motion / weight : double3(0));
    point = seed;
    if (body.settings.use_floor) {
      point.z = std::max(point.z, body.settings.floor_height);
    }
  }
}

/* A bounded recovery pass for points already behind a closed contact surface.
 * The usual swept contact solver handles entry. A deeply trapped point may no
 * longer be found by the normal margin query, particularly near moving pins. */
static void recover_tissue_contacts(World &world,
                                    const FrameInputs &inputs,
                                    const contact::Frame &colliders,
                                    const Span<int> attached_to,
                                    const Span<bool> embedded,
                                    const double dt)
{
  Particles &sim = world.particles;
  const Span<double3> x = sim.positions;
  Array<bool> visited(x.size(), false);
  Array<Vector<int>> sources(world.bodies.size());
  for (const int b : world.bodies.index_range()) {
    const Body &body = world.bodies[b];
    if (!body.volume || inputs.bodies[b].collision.impulse_clamp > 0.0) {
      continue;
    }
    for (const int3 &face : body.surface.object_faces) {
      for (const int j : IndexRange(3)) {
        const int v = face[j];
        if (!visited[v] && sim.inverse_masses[v] > 0.0 && (embedded.is_empty() || !embedded[v])) {
          sources[b].append(v);
          visited[v] = true;
        }
      }
    }
  }
  Array<double3> delta(x.size(), double3(0));
  Array<int> count(x.size(), 0);
  const auto recover =
      [&](const int target, const Span<int3> faces, const Span<double3> y, const double margin) {
        if (faces.is_empty()) {
          return;
        }
        double3 lo = y[faces.first().x], hi = lo;
        for (const int3 &f : faces) {
          for (const int i : IndexRange(3)) {
            lo = math::min(lo, y[f[i]]);
            hi = math::max(hi, y[f[i]]);
          }
        }
        for (const int b : world.bodies.index_range()) {
          const contact::Settings &settings = inputs.bodies[b].collision;
          if (b == target || sources[b].is_empty() ||
              (target >= 0 &&
               !contact::accepts(settings.filter, inputs.bodies[target].collision.filter)))
          {
            continue;
          }
          for (const int v : sources[b]) {
            const double3 p = x[v];
            if (p.z < lo.z || p.z > hi.z || p.y < lo.y || p.y > hi.y || p.x < lo.x || p.x > hi.x ||
                (target >= 0 && !attached_to.is_empty() && attached_to[v] == target))
            {
              continue;
            }
            /* Oriented crossing count along +X. Ignore projected degeneracies. */
            int winding = 0;
            for (const int3 &f : faces) {
              const double3 a = y[f.x], c = y[f.z], q = y[f.y];
              if (p.z < std::min({a.z, q.z, c.z}) || p.z > std::max({a.z, q.z, c.z}) ||
                  p.y < std::min({a.y, q.y, c.y}) || p.y > std::max({a.y, q.y, c.y}))
              {
                continue;
              }
              const double3 e = q - a, h = c - a, r = p - a;
              const double det = e.y * h.z - h.y * e.z;
              if (det == 0.0) {
                continue;
              }
              const double u = (r.y * h.z - r.z * h.y) / det;
              const double w = (r.z * e.y - r.y * e.z) / det;
              if (u >= 0.0 && w >= 0.0 && u + w <= 1.0 && e.x * u + h.x * w > r.x) {
                winding += det > 0.0 ? 1 : -1;
              }
            }
            if (winding <= 0) {
              continue;
            }
            double best = std::numeric_limits<double>::infinity();
            double3 offset(0), weights(0);
            int3 nearest(-1);
            for (const int3 &f : faces) {
              float3 closest, bary;
              closest_on_tri_to_point_v3(closest,
                                         bary,
                                         float3(0),
                                         float3(y[f.x] - p),
                                         float3(y[f.y] - p),
                                         float3(y[f.z] - p));
              const double d = math::length_squared(closest);
              if (d < best) {
                best = d;
                offset = double3(closest);
                weights = double3(bary);
                nearest = f;
              }
            }
            if (!(best > 1e-22) || nearest.x < 0) {
              continue;
            }
            const double depth = std::sqrt(best);
            const double gap = target >= 0 ? std::max(settings.distance, margin) :
                                             settings.distance + margin;
            const double3 push = offset * (std::min(depth + gap, dt * 0.9) / depth);
            double denom = sim.inverse_masses[v];
            if (target >= 0) {
              for (const int j : IndexRange(3)) {
                const int z = nearest[j];
                if ((!embedded.is_empty() && embedded[z]) ||
                    (!attached_to.is_empty() && attached_to[z] == b))
                {
                  weights[j] = 0.0;
                }
                denom += weights[j] * weights[j] * sim.inverse_masses[z];
              }
              for (const int j : IndexRange(3)) {
                const int z = nearest[j];
                if (weights[j] > 0.0 && sim.inverse_masses[z] > 0.0) {
                  delta[z] -= push * (sim.inverse_masses[z] * weights[j] / denom);
                  count[z]++;
                }
              }
            }
            delta[v] += push * (sim.inverse_masses[v] / denom);
            count[v]++;
          }
        }
      };
  for (const int b : world.bodies.index_range()) {
    const Body &body = world.bodies[b];
    const auto &settings = inputs.bodies[b].collision;
    if (body.volume && !body.boundary_faces.is_empty() &&
        body.boundary_faces.size() == body.surface.outward_faces.size() &&
        settings.impulse_clamp == 0.0)
    {
      recover(b, body.surface.outward_faces, x, settings.distance);
    }
  }
  for (const contact::Frame::Motion &motion : colliders.motions()) {
    if (motion.outward) {
      recover(-1,
              *motion.outward,
              motion.from ? motion.current.as_span() : motion.to->positions.as_span(),
              motion.to->thickness);
    }
  }
  for (const Body &body : world.bodies) {
    for (const int v : body.points) {
      if (count[v]) {
        sim.positions[v] += delta[v] /
                            std::max(double(count[v]), math::length(delta[v]) / (0.9 * dt));
        if (body.settings.use_floor) {
          sim.positions[v].z = std::max(sim.positions[v].z, body.settings.floor_height);
        }
      }
    }
  }
}

static bool repair_orientation(World &world,
                               const uint32_t tick,
                               OrientationAttempt *attempt,
                               const FrameInputs &inputs,
                               const contact::Frame &colliders,
                               const Span<int> attached_to,
                               const double dt)
{
  if (world.device_solver && !world.device_solver->host_positions(world)) {
    return false;
  }
  Particles &sim = world.particles;
  Array<bool> embedded;
  if (!world.embeddings.is_empty()) {
    embedded = Array<bool>(sim.positions.size(), false);
    for (const Embedding &binding : world.embeddings) {
      embedded[binding.point] = true;
    }
  }
  if (tissue_enabled()) {
    recover_tissue_contacts(world, inputs, colliders, attached_to, embedded, dt);
    for (int pass = 0; pass < 3; pass++) {
      conserve_fiber_volume(world, embedded);
    }
    if (!world.embeddings.is_empty()) {
      place_embedded(world);
    }
  }
  Array<bool> active(world.bodies.size(), false);
  const OrientationResidual initial = orientation_residual(world, active);
  OrientationResidual stats = initial;
  int sweeps = 0, restarts = 0;
  if (initial.below_margin > 0 && !initial.nonfinite) {
    /* Always visit neighbors too. A later constraint can undo an earlier one, so testing
     * only the previously inverted cells would incorrectly report success. Alternate the
     * order to reduce directional bias. Recheck all bodies after every group of sweeps,
     * including bodies moved indirectly through embeddings. */
    constexpr int sweep_limit = 512;
    while (sweeps < sweep_limit && stats.below_margin && !stats.nonfinite) {
      if (sweeps == 128 && stats.nonpositive) {
        for (const int b : world.bodies.index_range()) {
          if (active[b]) {
            transport_guess(sim, world.bodies[b], embedded);
            restarts++;
          }
        }
      }
      const int batch = sweeps < 4 ? 1 : (sweeps < 32 ? 4 : 16);
      for (int pass = 0; pass < batch; pass++, sweeps++) {
        for (const int b : world.bodies.index_range()) {
          if (!active[b]) {
            continue;
          }
          const Body &body = world.bodies[b];
          const Span<Tetrahedron> cells = body.volume->cells;
          for (const int j : cells.index_range()) {
            const int i = (sweeps & 1) ? int(cells.size()) - 1 - j : j;
            correct_orientation(sim,
                                body.settings,
                                cells[i],
                                embedded,
                                sweeps < 32 ? 0.05 : (sweeps < 128 ? 0.012 : 0.006));
          }
        }
        if (!world.embeddings.is_empty()) {
          place_embedded(world);
        }
      }
      if (tissue_enabled() && (sweeps <= 8 || sweeps == 144)) {
        conserve_fiber_volume(world, embedded, active);
        if (!world.embeddings.is_empty()) {
          place_embedded(world);
        }
      }
      stats = orientation_residual(world, active);
    }
  }
  OrientationReport report{tick, initial, stats, sweeps};
  const bool check_frame = attempt && !attempt->reports.is_empty();
  const auto minimum_path = [&](const Tetrahedron &tet, double &fraction, Span<double3> &start) {
    start = sim.previous;
    double minimum = path_minimum(sim, tet, fraction, start);
    if (check_frame) {
      /* A player interpolates the two cached samples, skipping intermediate
       * ticks. Keep this chord feasible as the solve advances through a frame. */
      double time;
      const double chord = path_minimum(sim, tet, time, attempt->frame_start);
      if (chord < minimum) {
        minimum = chord;
        fraction = time;
        start = attempt->frame_start;
      }
    }
    return minimum;
  };
  /* A positive endpoint can still hide a flip inside this tick. Project at the
   * minimum of the cubic using the derivative with respect to the endpoint.
   * Recheck the whole affected solid because cells share vertices. */
  for (const int index : world.bodies.index_range()) {
    const Body &body = world.bodies[index];
    if (!body.volume) {
      continue;
    }
    for (int pass = 0; pass < 448; pass++) {
      if (pass == 160 || pass == 288) {
        /* Do not let a soft quality margin turn a close but feasible path
         * into a failed tick. Retry from the last sample with full pins
         * held exactly, dropping the extra margin for these two attempts. */
        for (const int v : body.points) {
          if (sim.inverse_masses[v] > 0.0 && (embedded.is_empty() || !embedded[v])) {
            sim.positions[v] = sim.previous[v];
          }
        }
        if (pass == 288) {
          transport_guess(sim, body, embedded);
        }
        if (!world.embeddings.is_empty()) {
          place_embedded(world);
        }
        restarts++;
      }
      bool changed = false;
      for (const Tetrahedron &tet : body.volume->cells) {
        double fraction;
        Span<double3> start;
        const double minimum = minimum_path(tet, fraction, start);
        if (fraction > 0.0 &&
            (minimum <= 0.0 || (pass < 160 && minimum < (pass < 64 ? 0.0005 : 0.000025))))
        {
          correct_orientation(
              sim, body.settings, tet, embedded, pass < 288 ? 0.006 : 0.0001, fraction, start);
          changed = true;
        }
      }
      if (!changed) {
        break;
      }
      report.sweeps++;
      if (pass == 31 || pass == 63 || pass == 111) {
        /* Retain progress toward the material solution when restarting. Reusing the
         * transported state alone can leave a body stationary on every recovery tick. */
        const Array<double3> proposal(sim.positions.as_span().slice(body.points));
        transport_guess(sim, body, embedded);
        const double share = pass == 31 ? 0.3 : (pass == 63 ? 0.06 : 0.0);
        for (const int v : body.points) {
          if (sim.inverse_masses[v] > 0.0 && (embedded.is_empty() || !embedded[v])) {
            sim.positions[v] = math::interpolate(
                sim.positions[v], proposal[v - body.points.start()], share);
          }
        }
        if (tissue_enabled() && pass != 111) {
          active.as_mutable_span().fill(false);
          active[index] = true;
          conserve_fiber_volume(world, embedded, active);
        }
        restarts++;
      }
      if (!world.embeddings.is_empty()) {
        place_embedded(world);
      }
    }
  }
  report.final = orientation_residual(world, active);
  report.restarts = restarts;
  for (const Body &body : world.bodies) {
    if (body.volume) {
      for (const int i : body.volume->cells.index_range()) {
        double fraction;
        Span<double3> start;
        const double minimum = minimum_path(body.volume->cells[i], fraction, start);
        if (minimum < report.path_min) {
          report.path_min = minimum;
          if (!(minimum > 0.0)) {
            report.final.body = int(&body - world.bodies.data());
            report.final.cell = i;
          }
        }
        report.crossed += !(minimum > 0.0);
        report.near_flat += minimum < 0.05;
      }
    }
  }
  if (attempt) {
    attempt->reports.append(report);
    attempt->reports.last().part = attempt->part;
    attempt->reports.last().parts = attempt->parts;
    return !report.rejected();
  }
  report.trace("XPBD_VOLUME", world);
  if (report.final.nonfinite) {
    world.device_error = "Non-finite tetrahedral volume in strict volume solve";
    return false;
  }
  return true;
}

static void advance_substep(World &world,
                            Array<double3> &previous_sweep,
                            const double dt,
                            const FrameInputs &from,
                            const FrameInputs &inputs,
                            const double start_fraction,
                            const double target_fraction,
                            const contact::Frame &colliders,
                            FieldEvaluator *fields,
                            const uint32_t tick,
                            OrientationAttempt *attempt)
{
  Particles &sim = world.particles;
  const double inverse_dt_squared = 1.0 / (dt * dt);
  Array<PinTick> pin_ticks(world.bodies.size());
  for (const int b : world.bodies.index_range()) {
    const Body &body = world.bodies[b];
    const BodyInputs &from_body = from.bodies[b];
    const BodyInputs &body_inputs = inputs.bodies[b];
    if (body.volume) {
      body.volume->contraction = std::lerp(
          from_body.contraction, body_inputs.contraction, target_fraction);
    }
    if (body.cloth_stretch) {
      body.cloth_stretch->set_fit(sim.rest, interpolate_cloth_fit(from_body.cloth_fit,
                                                                  body_inputs.cloth_fit,
                                                                  target_fraction));
    }
    PinTick &pins = pin_ticks[b];
    pins.strengths.reinitialize(body.pins.size());
    pins.targets.reinitialize(body.pins.size());
    pins.lambdas = Array<double3>(body.pins.size(), double3(0));
    for (const int i : body.pins.index_range()) {
      pins.strengths[i] = std::lerp(
          from_body.pin_strengths[i], body_inputs.pin_strengths[i], target_fraction);
      pins.targets[i] = math::interpolate(from_body.pins[i], body_inputs.pins[i], target_fraction);
      const int vertex = body.pins[i];
      sim.inverse_masses[vertex] = pins.strengths[i] >= 1.0 ? 0.0 :
                                                              sim.unpinned_inverse_masses[vertex];
    }
    if (!body.settings.pin_damping.is_empty()) {
      pins.target_velocities.reinitialize(body.pins.size());
      for (const int i : body.pins.index_range()) {
        const double3 start = math::interpolate(
            from_body.pins[i], body_inputs.pins[i], start_fraction);
        pins.target_velocities[i] = (pins.targets[i] - start) / dt;
      }
    }
  }
  update_embedded_masses(world);
  /* Fields push the particles on the CPU. */
  if (fields && world.device_solver && !world.device_solver->host_positions(world)) {
    return;
  }
  apply_fields(world, fields, dt, tick);
  sim.previous.as_mutable_span().copy_from(sim.positions);
  if (world.device_solver) {
    if (!world.device_solver->predict(world, pin_ticks, dt)) {
      return;
    }
  }
  else {
    threading::parallel_for(sim.positions.index_range(), 1024, [&](const IndexRange range) {
      for (const int vertex : range) {
        if (sim.inverse_masses[vertex] == 0.0) {
          continue;
        }
        sim.velocities[vertex] += world.settings.gravity * dt;
        sim.positions[vertex] += sim.velocities[vertex] * dt;
      }
    });
    for (const int b : world.bodies.index_range()) {
      const Body &body = world.bodies[b];
      const PinTick &pins = pin_ticks[b];
      for (const int i : inputs.bodies[b].pins.index_range()) {
        if (pins.strengths[i] >= 1.0) {
          sim.positions[body.pins[i]] = pins.targets[i];
        }
      }
    }
  }
  const auto embed = [&](bool carry) {
    if (world.embeddings.is_empty()) {
      return true;
    }
    if (world.device_solver) {
      return world.device_solver->embed(world, carry);
    }
    if (carry) {
      carry_embedded(world);
    }
    else {
      place_embedded(world);
    }
    return true;
  };
  if (!embed(false)) {
    return;
  }
  /* Rigid bodies take the same substep: animated ones move along their animation, the others
   * integrate, and contacts with the deformable bodies are found after both have moved. */
  RigidContents *rigid = world.rigid.get();
  Vector<SoftRigidContact> soft_rigid;
  if (rigid) {
    if (world.device_solver && !world.device_solver->host_positions(world)) {
      return;
    }
    for (const int m : rigid->members.index_range()) {
      if (!rigid->members[m].kinematic || m >= from.rigid.size() || m >= inputs.rigid.size()) {
        continue;
      }
      rigid::RigidBody &body = rigid->body(m);
      body.state.position = math::interpolate(
          from.rigid[m].location, inputs.rigid[m].location, target_fraction);
      body.state.rotation = rigid::slerp(to_rotation(from.rigid[m].rotation),
                                         to_rotation(inputs.rigid[m].rotation),
                                         target_fraction);
    }
    /* Jiggle bones move their anchors along their animation. */
    for (JiggleLink &link : rigid->jiggle) {
      link.lambdas.fill(0.0);
      link.turned = double3(0);
      if (link.member < from.rigid.size() && link.member < inputs.rigid.size()) {
        const RigidInputs &a = from.rigid[link.member];
        const RigidInputs &b = inputs.rigid[link.member];
        const double3 head = math::interpolate(a.location, b.location, target_fraction);
        const rigid::Rotation rotation = rigid::slerp(
            to_rotation(a.rotation), to_rotation(b.rotation), target_fraction);
        link.previous_head = link.has_previous ? link.head : a.location;
        link.previous_rotation = link.has_previous ? link.rotation : to_rotation(a.rotation);
        link.head = head;
        link.rotation = rotation;
        link.has_previous = true;
      }
    }
    rigid->world.gravity = world.settings.gravity;
    rigid->world.bound_pairs.clear();
    for (const auto &link : rigid->body_attachments) {
      if (link.binding.damage < 1.0) {
        const auto *a = &rigid->body(link.a);
        const auto *b = &rigid->body(link.b);
        rigid->world.bound_pairs.append({std::min(a, b), std::max(a, b)});
      }
    }
    rigid->world.begin_step(dt);
    soft_rigid = find_soft_rigid_contacts(world, inputs, dt);
    for (auto &attachment : rigid->body_attachments) {
      attachment.lambda = 0.0;
    }
    for (RigidAttachment &attachment : rigid->attachments) {
      attachment.lambda = 0.0;
    }
  }
  /* A group with only rigid anchors uses the rigid world's solver iterations. */
  int passes = rigid ? std::max(1, rigid->attachment_iterations) : 0;
  for (SlideState &state : world.slide_states) {
    state.lambda = double3(0);
  }
  prepare_membrane_bindings(world);
  const Span<bool> embedded_bodies = world.embedded_membranes;
  Array<int> quality(world.bodies.size());
  for (const int b : world.bodies.index_range()) {
    Body &body = world.bodies[b];
    if (body.rod_set) {
      const auto &a = from.bodies[b];
      const auto &z = inputs.bodies[b];
      body.rod_set->predict_spin(dt,
                                 std::lerp(a.root_roll, z.root_roll, target_fraction),
                                 std::lerp(a.rest_twist, z.rest_twist, target_fraction));
    }
    body.seam_lambda.fill(0.0);
    body.pressure_lambda = 0.0;
    if (world.device_solver && body.routed_strand && !body.rod_set) {
      body.routed_strand->begin_substep();
    }
    if (!world.device_solver || body.rod_set || (body.attachments && body.attachments->has_patch) ||
        (!embedded_bodies.is_empty() && embedded_bodies[b]) ||
        (body.volume && (!body.volume->plastic.is_empty() || !body.volume->pressure.is_empty())))
    {
      for (std::unique_ptr<ConstraintSet> &set : body.constraints) {
        set->begin_substep();
      }
    }
    quality[b] = colliders.has_contacts(body.surface) ? inputs.bodies[b].collision.quality : 0;
    /* Stiff volume constraints can undo an external contact between
     * projections. Rebuild contacts at least every other material pass.
     * With a displacement cap the requested pass count defines the total
     * allowed correction, so it must remain exact. */
    if (quality[b] > 1 && inputs.bodies[b].collision.impulse_clamp == 0.0 &&
        !body.surface.outward_faces.is_empty()) {
      quality[b] = std::max(quality[b], (body.settings.iterations + 1) / 2);
    }
    if (quality[b] > 0 && !body.strand_edges.is_empty()) {
      /* A strand's direct solve moves its points by the whole correction in one pass, which
       * can carry them through a contact that is not projected again right after. */
      quality[b] = std::max(quality[b], body.settings.iterations);
    }
    passes = std::max({passes, body.settings.iterations, quality[b]});
  }
  /* Bodies of one world collide with each other through their collision faces. */
  Vector<contact::BodyFaces> between;
  int between_quality = 0;
  for (const int b : world.bodies.index_range()) {
    const contact::Surface &surface = world.bodies[b].surface;
    const contact::Settings &collision = inputs.bodies[b].collision;
    between.append({surface.object_faces,
                    collision.distance,
                    collision.self_friction,
                    collision.static_friction,
                    surface.outward_faces,
                    collision.filter});
    if (!surface.object_faces.is_empty()) {
      between_quality = std::max(between_quality, collision.quality);
    }
  }
  const int64_t colliding = std::count_if(between.begin(), between.end(), [](const auto &faces) {
    return !faces.faces.is_empty();
  });
  /* Two volumes need fresh closest features as compression redistributes
   * load, especially across a change in triangle size. */
  if (colliding >= 2 && between_quality > 1 &&
      std::all_of(between.begin(), between.end(), [](const auto &faces) {
        return faces.faces.is_empty() || !faces.outward.is_empty();
      }) &&
      std::none_of(inputs.bodies.begin(), inputs.bodies.end(), [](const BodyInputs &body) {
        return body.collision.impulse_clamp > 0;
      }))
  {
    between_quality = std::max(between_quality, (passes + 1) / 2);
  }
  if (colliding < 2) {
    between_quality = 0;
  }
  /* The body each point is attached to, so that the two don't collide. */
  Array<int> attached_to;
  if (between_quality > 0) {
    for (const int b : world.bodies.index_range()) {
      const AttachmentSet *set = world.bodies[b].attachments;
      if (!set) {
        continue;
      }
      if (attached_to.is_empty()) {
        attached_to = Array<int>(sim.positions.size(), -1);
      }
      for (const Attachment &attachment : set->attachments) {
        if (attachment.binding.damage >= 1.0) {
          continue;
        }
        for (const int t : world.bodies.index_range()) {
          if (world.bodies[t].points.contains(attachment.triangle[0])) {
            attached_to[attachment.point] = t;
            break;
          }
        }
      }
    }
    for (const PivotAttachment &pivot : world.pivots) {
      if (pivot.binding.damage >= 1.0) {
        continue;
      }
      if (attached_to.is_empty()) {
        attached_to = Array<int>(sim.positions.size(), -1);
      }
      attached_to[pivot.point] = pivot.target_body;
    }
    for (const SurfaceSlider &slider : world.sliders) {
      if (slider.binding.damage >= 1.0) {
        continue;
      }
      if (attached_to.is_empty()) {
        attached_to = Array<int>(sim.positions.size(), -1);
      }
      attached_to[slider.point] = slider.target_body;
    }
    for (const Embedding &embedding : world.embeddings) {
      if (attached_to.is_empty()) {
        attached_to = Array<int>(sim.positions.size(), -1);
      }
      for (const int t : world.bodies.index_range()) {
        if (world.bodies[t].points.contains(embedding.triangle.x)) {
          attached_to[embedding.point] = t;
          break;
        }
      }
    }
  }
  passes = std::max(passes, between_quality);

  /* Routed guides can read other bodies. External collision passes also
   * share diagnostic buffers. Keep both paths in their original order. */
  Vector<MaterialIsland> islands;
  if (!world.device_solver &&
      std::all_of(quality.begin(), quality.end(), [](const int q) { return q == 0; }) &&
      std::none_of(world.bodies.begin(),
                   world.bodies.end(),
                   [](const Body &body) { return body.routed_strand || body.rod_set; }))
  {
    islands = material_islands(world);
  }
  const bool check_residual = passes >= 3 && !islands.is_empty() && !rigid &&
                              world.eyelets.is_empty() && world.pivots.is_empty() &&
                              world.sliders.is_empty();
  contact::BetweenCache contact_cache;
  const bool measure = world.diagnostics && !world.device_solver;
  world.contact_samples.clear();
  world.residual_points.clear();
  world.max_attachment_force = 0;
  Array<double3> diagnostic_start;
  if (check_residual && previous_sweep.size() != sim.positions.size()) {
    previous_sweep.reinitialize(sim.positions.size());
  }
  for (const int i : IndexRange(passes)) {
    if (measure && i + 1 == passes) {
      diagnostic_start = sim.positions;
    }
    const auto solve_body = [&](const int b, const MaterialIsland *island) {
      Body &body = world.bodies[b];
      const bool coupled = !embedded_bodies.is_empty() && embedded_bodies[b];
      const BodySettings &settings = body.settings;
      /* Interleave material and contact passes, and finish both on the last pass. */
      if ((i + 1) * settings.iterations / passes != i * settings.iterations / passes) {
        if (body.routed_strand) {
          if (world.device_solver && !world.device_solver->host_positions(world)) {
            return false;
          }
          world.prepare_routes(b, from, inputs, target_fraction);
          if (world.device_solver && !body.rod_set) {
            body.routed_strand->solve(sim, inverse_dt_squared);
          }
        }
        /* Let the volume respond to surface corrections before projecting contacts. */
        /* Plastic strain and shared pressure use the host. Share the synchronized
         * path with embedded membranes so retries have a single history. */
        const bool host_volume = body.volume && (!body.volume->plastic.is_empty() ||
                                                 !body.volume->pressure.is_empty());
        const bool patch = body.attachments && body.attachments->has_patch;
        if (world.device_solver && !coupled && !host_volume && !body.rod_set && !patch) {
          if (!world.device_solver->solve_materials(sim,
                                                    body,
                                                    inverse_dt_squared,
                                                    i * settings.iterations / passes == 0,
                                                    world.device_error))
          {
            return false;
          }
        }
        else {
          /* The device coloring cannot be used for shared target vertices.
           * Synchronize only the affected membrane passes, as for routed strands. */
          if (world.device_solver) {
            if (!world.device_solver->host_positions(world)) {
              return false;
            }
            place_embedded(world);
          }
          for (std::unique_ptr<ConstraintSet> &set : body.constraints) {
            if (coupled &&
                (set->kind() == ConstraintSet::Kind::Stretch ||
                 set->kind() == ConstraintSet::Kind::Bending))
            {
              if (island) {
                carry_embedded(world, island->embeddings);
              }
              else {
                carry_embedded(world);
              }
              solve_embedded_membrane(world, *set, world.membrane_bindings, inverse_dt_squared);
              /* Corrections already reached the targets. Only refresh
               * points owned by this island while other islands run. */
              if (island) {
                place_embedded(world, island->embeddings);
              }
              else {
                place_embedded(world);
              }
            }
            else {
              set->solve(sim, inverse_dt_squared);
            }
          }
          PinTick &pins = pin_ticks[b];
          for (const int pin : body.pins.index_range()) {
            const double strength = pins.strengths[pin];
            if (strength <= 0.0 || strength >= 1.0) {
              continue;
            }
            const int vertex = body.pins[pin];
            const double weight = sim.inverse_masses[vertex];
            /* A normalized XPBD attachment: at 60 Hz, strength is the correction fraction
             * of an isolated particle. Compliance keeps it independent of solver iterations
             * and the substep duration. The endpoints are exactly free and kinematic. */
            const double alpha = weight * (1.0 - strength) / strength *
                                 (inverse_dt_squared / (60.0 * 60.0));
            const double3 correction = -(sim.positions[vertex] - pins.targets[pin] +
                                         alpha * pins.lambdas[pin]) /
                                       (weight + alpha);
            pins.lambdas[pin] += correction;
            sim.positions[vertex] += weight * correction;
          }
          if (world.device_solver) {
            carry_embedded(world);
            if (!embed(false)) {
              return false;
            }
          }
        }
      }
      if ((!body.seam_lambda.is_empty() || settings.pressure_scale > 0) &&
          (i + 1) * settings.iterations / passes != i * settings.iterations / passes)
      {
        if (world.device_solver && !world.device_solver->host_positions(world)) {
          return false;
        }
        const BodyInputs &start = from.bodies[b];
        const BodyInputs &end = inputs.bodies[b];
        if (!body.seam_lambda.is_empty()) {
          sew(sim, body, std::lerp(start.tightness, end.tightness, target_fraction), dt);
        }
        if (settings.pressure_scale > 0) {
          inflate(sim, body, std::lerp(start.pressure, end.pressure, target_fraction), dt);
        }
      }
      if ((i + 1) * quality[b] / passes != i * quality[b] / passes) {
        if (world.device_solver) {
          if (!world.device_solver->contacts(world, inputs, colliders, {}, b, dt)) {
            return false;
          }
        }
        else {
          /* Deformable bodies move each point by its average correction. */
          const auto apply = [&](MutableSpan<double3> corrections,
                                 MutableSpan<int> counts,
                                 const double max_displacement) {
            contact::apply_average(
                body.points, corrections, counts, sim.positions, max_displacement);
          };
          colliders.solve(body.surface,
                          inputs.bodies[b].collision,
                          sim.rest,
                          sim.previous,
                          sim.inverse_masses,
                          sim.pieces,
                          sim.positions,
                          dt,
                          apply,
                          world.diagnostics ? &world.contact_samples : nullptr);
        }
      }
      /* Whatever moved an embedded point, or its triangle, the two move together again. */
      if (island) {
        carry_embedded(world, island->embeddings);
        return true;
      }
      return embed(true);
    };
    if (islands.is_empty()) {
      for (const int b : world.bodies.index_range()) {
        if (!solve_body(b, nullptr)) {
          return;
        }
      }
    }
    else {
      threading::parallel_for(islands.index_range(), 1, [&](const IndexRange range) {
        for (const int j : range) {
          MaterialIsland &island = islands[j];
          const Body &first = world.bodies[island.bodies.first()];
          /* Sleep an isolated material after two quiet sweeps. Recheck
           * positions after each contact barrier and start awake next tick,
           * when fields, velocities, targets or material inputs can change. */
          const bool adaptive = check_residual && island.bodies.size() == 1 &&
                                !first.attachments && island.embeddings.is_empty() &&
                                first.settings.iterations == passes && !first.settings.use_floor;
          const Span<double3> current = sim.positions.as_span().slice(first.points);
          if (adaptive) {
            MutableSpan<double3> previous = previous_sweep.as_mutable_span().slice(first.points);
            /* A free elastic solid still at its unloaded rest shape after
             * prediction can sleep immediately. Contacts still test it. */
            if (i == 0 && first.volume && first.constraints.size() == 1 &&
                first.pins.is_empty() && first.volume->plastic.is_empty() &&
                first.settings.fiber_modulus == 0 && first.settings.pressure_scale == 0 &&
                first.seam_lambda.is_empty() &&
                current == sim.rest.as_span().slice(first.points) &&
                current == sim.previous.as_span().slice(first.points))
            {
              previous.copy_from(current);
              island.quiet_sweeps = 2;
              continue;
            }
            if (island.quiet_sweeps > 0) {
              if (!sweep_converged(previous, current, dt)) {
                island.quiet_sweeps = 0;
              }
              else if (island.quiet_sweeps >= 2) {
                continue;
              }
            }
            previous.copy_from(current);
          }
          for (const int b : island.bodies) {
            solve_body(b, &island);
          }
          if (adaptive) {
            const Span<double3> previous = previous_sweep.as_span().slice(first.points);
            island.quiet_sweeps = sweep_converged(previous, current, dt) ?
                                      island.quiet_sweeps + 1 : 0;
          }
        }
      });
    }
    if ((i + 1) * between_quality / passes != i * between_quality / passes) {
      if (world.device_solver) {
        if (!world.device_solver->contacts(world, inputs, colliders, attached_to, -1, dt)) {
          return;
        }
      }
      else {
        const auto apply = [&](MutableSpan<double3> corrections,
                               MutableSpan<int> counts,
                               const double /*max_displacement*/) {
          for (const int b : world.bodies.index_range()) {
            contact::apply_average(world.bodies[b].points,
                                   corrections,
                                   counts,
                                   sim.positions,
                                   inputs.bodies[b].collision.impulse_clamp * dt);
          }
        };
        contact::solve_between_bodies(contact_cache,
                                      between,
                                      sim.rest,
                                      sim.previous,
                                      sim.inverse_masses,
                                      sim.pieces,
                                      attached_to,
                                      world.sticking_faces,
                                      sim.positions,
                                      dt,
                                      apply,
                                      world.diagnostics ? &world.contact_samples : nullptr);
      }
      if (!embed(true)) {
        return;
      }
    }
    if (rigid) {
      if (world.device_solver && !world.device_solver->host_positions(world)) {
        return;
      }
      rigid->world.solve_pass(dt);
      solve_jiggle_links(world, inverse_dt_squared);
      solve_rigid_attachments(world, inverse_dt_squared);
      solve_soft_rigid_contacts(world, soft_rigid);
      if (!embed(true)) {
        return;
      }
    }
    if (world.device_solver) {
      if (!world.device_solver->finish_pass(world)) {
        return;
      }
    }
    else {
      for (const int b : world.bodies.index_range()) {
        Body &body = world.bodies[b];
        const BodySettings &settings = body.settings;
        if (body.volume) {
          body.volume->preserve_orientation(sim);
        }
        if (!settings.use_floor) {
          continue;
        }
        if (measure) {
          for (const int v : body.points) {
            if (world.contact_samples.size() >= 2048) {
              break;
            }
            const double3 point = sim.positions[v];
            const double depth = settings.floor_height - point.z;
            if (sim.inverse_masses[v] > 0 && depth > 0) {
              double3 slip = sim.previous[v] - point;
              slip.z = 0;
              const double length = math::length(slip);
              if (length > 0) {
                slip *= std::min(1.0, settings.floor_friction * depth / length);
              }
              world.contact_samples.append({point, double3(0, 0, 1), slip, depth});
            }
          }
        }
        threading::parallel_for(body.points, 1024, [&](const IndexRange range) {
          for (const int vertex : range) {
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
             * velocity alone lets the material projection move resting vertices along the
             * floor on every substep, even when their final tangential velocity is zero. */
            const double2 slip = position.xy() - sim.previous[vertex].xy();
            const double distance = math::length(slip);
            if (distance > 0.0) {
              const double2 correction = slip * std::min(1.0,
                                                         settings.floor_friction * penetration /
                                                             distance);
              position.x -= correction.x;
              position.y -= correction.y;
            }
          }
        });
      }
    }
    /* A slider can cross onto any neighboring triangle during this pass. Its fixed bind
     * coloring is therefore unusable. Solve in binding order on the shared particle state. */
    if (!world.sliders.is_empty() || !world.pivots.is_empty() || !world.eyelets.is_empty()) {
      if (world.device_solver && !world.device_solver->host_positions(world)) {
        return;
      }
      if (!world.sliders.is_empty()) {
        world.solve_sliders(dt, i == 0);
      }
      world.solve_pivots(dt, i == 0);
      world.solve_eyelets(from, inputs, target_fraction);
    }
    if (!embed(true)) {
      return;
    }
  }

  /* Floor, sliders and re-embedding can invalidate the last material projection. */
  if (volume_mode() != VolumeMode::Off &&
      !repair_orientation(world, tick, attempt, inputs, colliders, attached_to, dt))
  {
    return;
  }

  if (measure && passes > 0) {
    for (const int v : sim.positions.index_range()) {
      if (math::distance(sim.positions[v], diagnostic_start[v]) > 0.01 * dt) {
        world.residual_points.append(v);
      }
    }
  }
  world.release_bindings(dt);
  for (Body &body : world.bodies) {
    if (body.rod_set) {
      body.rod_set->finish_spin(dt, body.settings.damping.base);
    }
    if (body.volume && !body.volume->plastic.is_empty()) {
      if (world.device_solver && !world.device_solver->host_positions(world)) {
        return;
      }
      body.volume->evolve_plasticity(
          sim, dt, body.settings.yield_strain, body.settings.recovery_rate);
    }
  }
  world.settle_sliders();
  if (world.device_solver) {
    if (!world.device_solver->update_velocities(world, dt)) {
      return;
    }
  }
  else {
    for (const int b : world.bodies.index_range()) {
      const Body &body = world.bodies[b];
      const BodySettings &settings = body.settings;
      std::optional<MaterialProperty> partial_decay;
      const MaterialProperty &decay = dt == world.settings.step_seconds ?
                                          body.substep_decay :
                                          partial_decay.emplace(
                                              damping_factors(settings.damping, dt));
      threading::parallel_for(body.points, 1024, [&](const IndexRange range) {
        for (const int vertex : range) {
          const double3 &position = sim.positions[vertex];
          double3 velocity = (position - sim.previous[vertex]) / dt;
          if (settings.use_floor && position.z == settings.floor_height) {
            /* Inelastic contact. The stored strain provides the rebound. */
            velocity.z = 0.0;
          }
          sim.velocities[vertex] = velocity * decay[vertex - int(body.points.start())];
        }
      });
      damp_pins(body, pin_ticks[b], dt, sim);
    }
  }
  if (rigid) {
    rigid->world.iterations = passes;
    rigid->world.end_velocities(dt);
    solve_soft_rigid_velocities(world, soft_rigid);
    damp_jiggle_links(world, dt);
    rigid->world.finish_step(dt);
  }
}

/* A CUDA contact pass retains the active friction anchors until contacts_overflowed().
 * Roll back to that same boundary, including the accepted prefix of an unsuccessful frame.
 * Refine only the failed tick. The public time grid and field noise seed remain unchanged. */
template<typename RunFrame>
static void advance_with_volume_retries(World &world, const RunFrame &run_frame)
{
  const World::Checkpoint saved = world.snapshot();
  const Array<double3> previous = world.particles.previous;
  const Array<double> masses = world.particles.inverse_masses;
  const auto contacts = world.contact_samples;
  const auto residuals = world.residual_points;
  const double force = world.max_attachment_force;
  OrientationAttempt attempt;
  attempt.frame_start = world.particles.positions;
  int overflows = 0;
  for (;;) {
    attempt.reports.clear();
    run_frame(&attempt);
    bool overflowed = false;
    const bool completed = world.device_error.empty() &&
                           (!world.device_solver ||
                            (world.device_solver->host_positions(world) &&
                             world.device_solver->contacts_overflowed(world, overflowed)));
    if (completed && !overflowed && !attempt.rejected()) {
      /* A failed attempt's prefix must never count as accepted in the diagnostics. */
      for (const OrientationReport &report : attempt.reports) {
        report.trace("XPBD_VOLUME", world);
      }
      return;
    }
    const bool device_failure = !completed || (overflowed && (++overflows > 3 || world.rigid));
    const bool fallback = device_failure && world.device_solver && !world.rigid &&
                          world.settings.device == Device::Auto;
    if (device_failure && world.device_solver) {
      /* A failed stream may still have outstanding writes to host arrays. */
      if (world.rigid && world.rigid->world.device == world.device_solver.get()) {
        world.rigid->world.device = nullptr;
      }
      world.device_solver.reset();
    }
    world.restore(saved);
    world.particles.previous = previous;
    world.particles.inverse_masses = masses;
    world.contact_samples = contacts;
    world.residual_points = residuals;
    world.max_attachment_force = force;
    if (device_failure) {
      if (fallback) {
        world.device_error.clear();
        attempt.subdivisions.clear();
        continue;
      }
      if (world.device_error.empty()) {
        world.device_error = overflowed ? "Contacts found more hits than the device has room for" :
                                          "Physics device failed during strict volume solve";
      }
      return;
    }
    if (overflowed) {
      /* A missed contact can cause the inversion. Retry with full contacts first. */
      continue;
    }
    const OrientationReport &failed = attempt.reports.last();
    constexpr int max_parts = 4;
    if (failed.parts >= max_parts) {
      failed.trace("XPBD_VOLUME_FAIL", world);
      world.device_error = "Strict volume solve failed at tick " + std::to_string(failed.tick) +
                           ", part " + std::to_string(failed.part) + "/" +
                           std::to_string(failed.parts) + ", body " +
                           std::to_string(failed.final.body) + ", cell " +
                           std::to_string(failed.final.cell);
      return;
    }
    failed.trace("XPBD_VOLUME_RETRY", world);
    attempt.subdivisions[failed.tick] = 2 * failed.parts;
  }
}

void advance(World &world,
             const double time,
             const FrameInputs &inputs,
             const bool sample_remainder)
{
  /* The persistent state lives on a fixed grid measured from the cache start. A frame may
   * contain zero, one or several ticks. Only an output sample may take a final short step. */
  const double start = world.step_at_frame(world.frame);
  const double end = world.step_at_frame(time);
  const double stop = sample_remainder ? end : std::floor(end);
  const double first_step = std::floor(start);
  if (first_step >= stop) {
    return;
  }
  const FrameInputs &from = world.inputs_at(world.frame);
  contact::Frame colliders(from.colliders, inputs.colliders);
  /* Like cloth, use the fields of the frame being solved for all of its ticks. */
  const std::unique_ptr<FieldEvaluator> fields = inputs.fields.empty() || !world.fields ?
                                                     nullptr :
                                                     world.fields(inputs.fields);
  const auto fraction_at = [&](const double tick) {
    return end == start ? 1.0 : std::clamp((tick - start) / (end - start), 0.0, 1.0);
  };
  const auto advance_ticks = [&](OrientationAttempt *attempt = nullptr) {
    Array<double3> previous_sweep;
    double step = first_step;
    while (step < stop && world.device_error.empty()) {
      const double next = std::min(step + 1.0, stop);
      const double start_factor = fraction_at(step);
      const double factor = fraction_at(next);
      const double dt = (next - step) * world.settings.step_seconds;
      const uint32_t tick = uint32_t(int64_t(step));
      const auto solve = [&](contact::Frame &frame, const bool crossing) {
        int parts = 1;
        if (attempt && attempt->subdivisions.contains(tick)) {
          parts = attempt->subdivisions.at(tick);
        }
        for (int i = 0; i < parts; i++) {
          const double a = double(i) / parts, b = double(i + 1) / parts;
          const double lo = i == 0 ? start_factor : std::lerp(start_factor, factor, a);
          const double hi = i + 1 == parts ? factor : std::lerp(start_factor, factor, b);
          frame.set_substep(crossing ? a : lo, crossing ? b : hi);
          if (attempt) {
            attempt->part = i + 1;
            attempt->parts = parts;
          }
          advance_substep(world,
                          previous_sweep,
                          dt / parts,
                          from,
                          inputs,
                          lo,
                          hi,
                          frame,
                          fields.get(),
                          tick,
                          attempt);
          if (!world.device_error.empty() || (attempt && attempt->rejected())) {
            return false;
          }
        }
        return true;
      };
      if (step < start && !inputs.colliders.empty()) {
        /* A tick can straddle scene frames. Sweep from the pose at its actual start. */
        const double frame = world.settings.start_frame + step / world.steps_per_frame;
        const contact::Colliders previous = world.colliders_at(frame);
        const contact::Colliders current = contact::interpolate(
            from.colliders, inputs.colliders, factor);
        contact::Frame crossing(previous, current);
        if (!solve(crossing, true)) {
          return;
        }
      }
      else if (!solve(colliders, false)) {
        return;
      }
      step = next;
    }
  };
  if (volume_mode() == VolumeMode::Enforce &&
      std::any_of(world.bodies.begin(), world.bodies.end(), [](const Body &body) {
        return body.volume && !body.volume->cells.is_empty();
      }))
  {
    if (world.device_error.empty()) {
      advance_with_volume_retries(world, advance_ticks);
    }
    return;
  }
  if (!world.device_solver) {
    advance_ticks();
    return;
  }
  /* On the device, the particles stay there until the frame is done, and contacts don't wait
   * to learn whether they had room for every hit. If one didn't, the frame is solved again from
   * where it started, with room for them all. With rigid bodies, the particles come back every
   * substep, so contacts find out right away instead. */
  const bool retry = !world.rigid;
  Particles &sim = world.particles;
  Array<double3> start_positions, start_previous, start_velocities;
  Vector<double> start_damage;
  World::SpinSnapshot start_spin;
  World::PlasticSnapshot start_plastic;
  Vector<SlideState> start_sliders;
  Vector<EyeletPosition> start_eyelets;
  if (retry) {
    start_damage = world.save_damage();
    start_spin = world.save_spin();
    start_plastic = world.save_plasticity();
    start_sliders = world.slide_states;
    start_eyelets = world.eyelet_positions;
    start_positions = sim.positions;
    start_previous = sim.previous;
    start_velocities = sim.velocities;
  }
  for (int attempt = 0;; attempt++) {
    advance_ticks();
    bool overflowed = false;
    const bool completed = world.device_error.empty() &&
                           world.device_solver->host_positions(world) &&
                           world.device_solver->contacts_overflowed(world, overflowed);
    if (completed && !overflowed) {
      return;
    }
    const bool failed = !completed || attempt == 3 || !retry;
    if (failed && (!retry || world.settings.device != Device::Auto)) {
      if (completed) {
        world.device_error = "Contacts found more hits than the device has room for";
      }
      return;
    }
    if (failed) {
      /* Destroy the stream before restoring the host snapshot. A queued
       * transfer must not overwrite the CPU retry's initial conditions. */
      world.device_solver.reset();
      world.device_error.clear();
    }
    sim.positions.as_mutable_span().copy_from(start_positions);
    sim.previous.as_mutable_span().copy_from(start_previous);
    world.restore_damage(start_damage);
    world.restore_spin(start_spin);
    world.restore_plasticity(start_plastic);
    world.slide_states = start_sliders;
    world.eyelet_positions = start_eyelets;
    sim.velocities.as_mutable_span().copy_from(start_velocities);
    if (failed) {
      advance_ticks();
      return;
    }
  }
}

/* A static collider or field may be moved, added or removed while paused after impact.
 * Replaying just the last frame would leave a body that already fell through the old empty
 * space there, or was pushed by the old field. Preserve animated samples and pin poses when
 * replacing a static input. */
template<typename Samples>
static void update_static_samples(World &world,
                                  const int frame,
                                  Samples FrameInputs::*member,
                                  const Samples &edited)
{
  const Samples before = world.inputs_at(frame).*member;
  const auto end = world.history.upper_bound(frame);
  const auto replace = [&](const unsigned int id, const typename Samples::mapped_type &pose) {
    const auto original = before.find(id);
    for (auto it = world.history.begin(); it != end; ++it) {
      const Samples &samples = it->second.*member;
      const auto sample = samples.find(id);
      if ((sample == samples.end()) != (original == before.end()) ||
          (sample != samples.end() && sample->second != original->second))
      {
        return;
      }
    }
    for (auto it = world.history.begin(); it != end; ++it) {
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

/* Replaying after a static edit of one body's inputs should also reproduce the earlier run.
 * Inputs with recorded animation retain their earlier samples. */
static void update_static_body_inputs(World &world,
                                      const int whole_frame,
                                      const int b,
                                      const BodyInputs &edited)
{
  const contact::Settings previous = world.inputs_at(whole_frame).bodies[b].collision;
  const Array<double> previous_strengths = world.inputs_at(whole_frame).bodies[b].pin_strengths;
  const double2 previous_fit = world.inputs_at(whole_frame).bodies[b].cloth_fit;
  for (const auto member : {&BodyInputs::contraction,
                            &BodyInputs::pressure,
                            &BodyInputs::tightness,
                            &BodyInputs::root_roll,
                            &BodyInputs::rest_twist})
  {
    const double value = world.inputs_at(whole_frame).bodies[b].*member;
    if (value == edited.*member) {
      continue;
    }
    const auto end = world.history.upper_bound(whole_frame);
    if (std::all_of(world.history.begin(), end, [&](const auto &entry) {
          return entry.second.bodies[b].*member == value;
        }))
    {
      for (auto it = world.history.begin(); it != end; ++it) {
        it->second.bodies[b].*member = edited.*member;
      }
    }
    world.reset();
  }
  if (previous_fit != edited.cloth_fit) {
    const auto end = world.history.upper_bound(whole_frame);
    for (const int axis : IndexRange(2)) {
      if (previous_fit[axis] != edited.cloth_fit[axis] &&
          std::all_of(world.history.begin(), end, [&](const auto &entry) {
            return entry.second.bodies[b].cloth_fit[axis] == previous_fit[axis];
          }))
      {
        for (auto it = world.history.begin(); it != end; ++it) {
          it->second.bodies[b].cloth_fit[axis] = edited.cloth_fit[axis];
        }
      }
    }
    world.reset();
  }
  if (previous_strengths != edited.pin_strengths) {
    /* Treat an edited constant strength as a new setup, while preserving recorded fades
     * on other vertices. Normal animated playback simply appends a new frame below. */
    const auto end = world.history.upper_bound(whole_frame);
    for (const int pin : previous_strengths.index_range()) {
      if (previous_strengths[pin] != edited.pin_strengths[pin] &&
          std::all_of(world.history.begin(), end, [&](const auto &entry) {
            return entry.second.bodies[b].pin_strengths[pin] == previous_strengths[pin];
          }))
      {
        for (auto it = world.history.begin(); it != end; ++it) {
          it->second.bodies[b].pin_strengths[pin] = edited.pin_strengths[pin];
        }
      }
    }
    world.reset();
  }
  if (previous != edited.collision) {
    const auto end = world.history.upper_bound(whole_frame);
    const auto update_channel = [&](auto member) {
      if (previous.*member == edited.collision.*member ||
          !std::all_of(world.history.begin(), end, [&](const auto &entry) {
            return entry.second.bodies[b].collision.*member == previous.*member;
          }))
      {
        return;
      }
      for (auto it = world.history.begin(); it != end; ++it) {
        it->second.bodies[b].collision.*member = edited.collision.*member;
      }
    };
    update_channel(&contact::Settings::filter);
    update_channel(&contact::Settings::quality);
    update_channel(&contact::Settings::distance);
    update_channel(&contact::Settings::impulse_clamp);
    update_channel(&contact::Settings::self_distance);
    update_channel(&contact::Settings::self_friction);
    update_channel(&contact::Settings::static_friction);
    update_channel(&contact::Settings::self_impulse_clamp);
    world.reset();
  }
}

World::Checkpoint World::snapshot()
{
  Checkpoint state;
  state.positions = particles.positions;
  state.velocities = particles.velocities;
  state.sticking = sticking_faces;
  state.damage = save_damage();
  state.spin = save_spin();
  state.plastic = save_plasticity();
  state.eyelets = eyelet_positions;
  state.sliders = slide_states;
  if (rigid) {
    for (const int i : rigid->members.index_range()) {
      const auto &body = rigid->body(i);
      state.bodies.append({body.state, body.velocity_before, body.angular_velocity_before,
                           body.force, body.sleeping, body.still_time});
    }
    state.supports = rigid->supports;
    state.jiggle = rigid->jiggle;
    for (const auto *joint : rigid->world.joints) {
      state.broken.append(joint->broken);
    }
  }
  return state;
}

void World::restore(Checkpoint state)
{
  if (device_solver) {
    device_solver->invalidate_materials();
  }
  particles.positions = std::move(state.positions);
  particles.velocities = std::move(state.velocities);
  sticking_faces = std::move(state.sticking);
  restore_damage(state.damage);
  restore_spin(state.spin);
  restore_plasticity(state.plastic);
  eyelet_positions = std::move(state.eyelets);
  slide_states = std::move(state.sliders);
  if (rigid) {
    for (const int i : rigid->members.index_range()) {
      auto &body = rigid->body(i);
      const auto &saved = state.bodies[i];
      body.state = saved.state;
      body.velocity_before = saved.velocity_before;
      body.angular_velocity_before = saved.angular_velocity_before;
      body.force = saved.force;
      body.sleeping = saved.sleeping;
      body.still_time = saved.still_time;
    }
    rigid->supports = std::move(state.supports);
    rigid->jiggle = std::move(state.jiggle);
    for (const int i : rigid->world.joints.index_range()) {
      rigid->world.joints[i]->broken = state.broken[i];
    }
  }
}

void World::remember_frame()
{
  if ((frame - settings.start_frame) % 12 || !device_error.empty() ||
      checkpoints.contains(frame))
  {
    return;
  }
  /* Bound the number of particle-array copies retained per group. */
  if (checkpoints.size() >= 4) {
    checkpoints.erase(checkpoints.begin());
  }
  checkpoints.emplace(frame, snapshot());
}

void World::rewind_to(const int target)
{
  auto it = checkpoints.upper_bound(target);
  if (it == checkpoints.begin()) {
    reset(false);
    return;
  }
  --it;
  restore(it->second);
  last_checkpoint = frame = it->first;
  contact_samples.clear();
  residual_points.clear();
  max_attachment_force = 0;
}

void advance_to_frame(World &world, const double time, const FrameInputs &inputs)
{
  const int whole_frame = int(std::floor(time));
  const int start_frame = world.settings.start_frame;
  /* Re-solve after a rig or collider edit at a previously evaluated frame. */
  if (time == whole_frame && whole_frame <= world.history_end &&
      !(world.inputs_at(whole_frame) == inputs))
  {
    for (const int b : world.bodies.index_range()) {
      update_static_body_inputs(world, whole_frame, b, inputs.bodies[b]);
    }
    if (world.inputs_at(whole_frame).colliders != inputs.colliders) {
      update_static_samples(world, whole_frame, &FrameInputs::colliders, inputs.colliders);
      world.reset();
    }
    if (world.inputs_at(whole_frame).fields != inputs.fields) {
      update_static_samples(world, whole_frame, &FrameInputs::fields, inputs.fields);
      world.reset();
    }
    world.checkpoints.erase(world.checkpoints.lower_bound(whole_frame), world.checkpoints.end());
    world.history.erase(world.history.lower_bound(whole_frame), world.history.end());
    world.history_end = std::max(start_frame, whole_frame - 1);
    if (whole_frame == start_frame) {
      world.history.emplace(whole_frame, inputs);
    }
  }
  if (whole_frame < world.frame || world.frame > world.history_end) {
    world.rewind_to(std::min(whole_frame, world.history_end));
  }
  while (world.frame < std::min(whole_frame, world.history_end) && world.device_error.empty()) {
    advance(world, world.frame + 1, world.inputs_at(world.frame + 1));
    if (!world.device_error.empty() && volume_mode() == VolumeMode::Enforce) {
      return;
    }
    world.frame++;
  }
  while (world.frame < whole_frame && world.device_error.empty()) {
    /* The depsgraph supplies one pose per evaluation. Interpolate across any skipped frames. */
    const FrameInputs &from = world.inputs_at(world.frame);
    if (from == inputs) {
      advance(world, world.frame + 1, from);
      if (!world.device_error.empty() && volume_mode() == VolumeMode::Enforce) {
        return;
      }
    }
    else if (world.frame + 1 == time) {
      /* Record the sampled endpoint exactly. Even at factor one, interpolating
       * can renormalize a quaternion or round a pin. A later exact comparison
       * would mistake that for an edit and discard the following animation. */
      advance(world, world.frame + 1, inputs);
      if (!world.device_error.empty() && volume_mode() == VolumeMode::Enforce) {
        return;
      }
      world.history.emplace(world.frame + 1, inputs);
    }
    else {
      const double factor = 1.0 / (time - world.frame);
      /* Fields are not interpolated. Skipped frames use the fields of the evaluated frame. */
      FrameInputs next{inputs.bodies,
                       contact::interpolate(from.colliders, inputs.colliders, factor),
                       inputs.fields,
                       inputs.rigid};
      for (const int m : next.rigid.index_range()) {
        if (m < from.rigid.size()) {
          RigidInputs &pose = next.rigid[m];
          pose.location = math::interpolate(from.rigid[m].location, pose.location, factor);
          const rigid::Rotation turned = rigid::slerp(
              to_rotation(from.rigid[m].rotation), to_rotation(pose.rotation), factor);
          pose.rotation = double4(turned.w, turned.x, turned.y, turned.z);
        }
      }
      for (const int b : next.bodies.index_range()) {
        BodyInputs &body = next.bodies[b];
        const BodyInputs &from_body = from.bodies[b];
        const BodyInputs &to = inputs.bodies[b];
        body.contraction = std::lerp(from_body.contraction, to.contraction, factor);
        body.pressure = std::lerp(from_body.pressure, to.pressure, factor);
        body.root_roll = std::lerp(from_body.root_roll, to.root_roll, factor);
        body.rest_twist = std::lerp(from_body.rest_twist, to.rest_twist, factor);
        body.tightness = std::lerp(from_body.tightness, to.tightness, factor);
        body.cloth_fit = interpolate_cloth_fit(from_body.cloth_fit, to.cloth_fit, factor);
        for (const int i : body.guides.index_range()) {
          body.guides[i] = math::interpolate(from_body.guides[i], to.guides[i], factor);
        }
        for (const int i : body.pins.index_range()) {
          body.pins[i] = math::interpolate(from_body.pins[i], to.pins[i], factor);
          body.pin_strengths[i] = std::lerp(from_body.pin_strengths[i], to.pin_strengths[i], factor);
        }
      }
      advance(world, world.frame + 1, next);
      if (!world.device_error.empty() && volume_mode() == VolumeMode::Enforce) {
        return;
      }
      world.history.emplace(world.frame + 1, std::move(next));
    }
    world.frame++;
    world.history_end = world.frame;
    world.remember_frame();
  }
}

}  // namespace blender::xpbd
