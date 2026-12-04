/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup sim
 */

#include <algorithm>
#include <cmath>
#include <map>
#include <numbers>

#include "BLI_math_vector.hh"
#include "SIM_xpbd_world.hh"

namespace blender::xpbd {

void SlideSurface::build_neighbors()
{
  neighbors = Array<int3>(faces.size(), int3(-1));
  struct Side {
    int face, corner, from;
  };
  std::map<std::pair<int, int>, Side> edges;
  for (const int f : faces.index_range()) {
    for (const int i : IndexRange(3)) {
      const int a = faces[f][(i + 1) % 3], b = faces[f][(i + 2) % 3];
      auto [it, first] = edges.try_emplace(std::minmax(a, b), Side{f, i, a});
      if (first) {
        continue;
      }
      const Side &other = it->second;
      const int previous = neighbors[other.face][other.corner];
      if (previous >= 0) {
        /* More than two incident faces: close the previously opened crossing as well. */
        for (const int j : IndexRange(3)) {
          if (neighbors[previous][j] == other.face) {
            neighbors[previous][j] = -1;
          }
        }
      }
      if (previous == -1 && other.from == b) {
        neighbors[f][i] = other.face;
        neighbors[other.face][other.corner] = f;
      }
      else {
        neighbors[other.face][other.corner] = -2;
      }
    }
  }
}

void World::reset_sliders()
{
  slide_states.clear();
  for (const SurfaceSlider &slider : sliders) {
    SlideState state;
    state.current = slider.bind;
    state.path.append(slider.bind);
    slide_states.append(std::move(state));
  }
}

static double3 position(const Span<double3> x, const int3 &face, const double3 &weights)
{
  return x[face.x] * weights.x + x[face.y] * weights.y + x[face.z] * weights.z;
}

static double3 normal(const Span<double3> x, const int3 &f)
{
  return math::normalize(math::cross(x[f.y] - x[f.x], x[f.z] - x[f.x]));
}

/** Rotate a tangent vector across a shared edge by the dihedral angle. */
static double3 transport(const double3 &v,
                         const double3 &edge,
                         const double3 &from,
                         const double3 &to)
{
  return edge * math::dot(v, edge) + math::cross(to, edge) * math::dot(v, math::cross(from, edge));
}

static double3 edge_weights(const int3 &from, const double3 &weights, const int3 &to)
{
  double3 result(0);
  for (const int i : IndexRange(3)) {
    for (const int j : IndexRange(3)) {
      if (to[i] == from[j]) {
        result[i] = weights[j];
      }
    }
  }
  return result;
}

/** Follow a tangent displacement, unfolding the unspent part at each edge. */
static void walk(const SlideSurface &surface,
                 const SurfaceSlider &slider,
                 const Span<double3> x,
                 const double3 &point,
                 SlideState &state)
{
  SurfaceAnchor &anchor = state.current;
  const int3 &start = surface.faces[anchor.face];
  double3 displacement = point - position(x, start, anchor.weights);
  const double3 n = normal(x, start);
  displacement -= n * math::dot(displacement, n);
  /* At a vertex a zero-length crossing can be necessary. Bound that case independently of
   * travel distance; a finite displacement over well-formed faces consumes length. */
  int zero_crossings = 0;
  while (math::length_squared(displacement) > 1e-28) {
    const int3 &f = surface.faces[anchor.face];
    const double3 ab = x[f.y] - x[f.x], ac = x[f.z] - x[f.x];
    const double3 cross = math::cross(ab, ac);
    const double area2 = math::length_squared(cross);
    if (area2 <= 1e-32) {
      return;
    }
    const double b = math::dot(math::cross(displacement, ac), cross) / area2;
    const double c = math::dot(math::cross(ab, displacement), cross) / area2;
    const double3 change(-b - c, b, c);
    double fraction = 1.0;
    int side = -1;
    for (const int i : IndexRange(3)) {
      if (anchor.weights[i] + change[i] < -1e-12) {
        const double hit = -anchor.weights[i] / change[i];
        if (hit < fraction) {
          fraction = std::max(0.0, hit);
          side = i;
        }
      }
    }
    anchor.weights = math::max(anchor.weights + change * fraction, double3(0));
    anchor.weights /= anchor.weights.x + anchor.weights.y + anchor.weights.z;
    if (side == -1) {
      return;
    }
    const int next = surface.neighbors[anchor.face][side];
    const int a = (side + 1) % 3, z = (side + 2) % 3;
    const double3 edge = x[f[z]] - x[f[a]];
    displacement *= 1.0 - fraction;
    if (next < 0 || surface.faces[next].x == slider.point ||
        surface.faces[next].y == slider.point || surface.faces[next].z == slider.point ||
        math::is_zero(normal(x, surface.faces[next])))
    {
      /* Still free to move along the open edge. */
      const double t = std::clamp(anchor.weights[z] +
                                      math::dot(displacement, edge) / math::length_squared(edge),
                                  0.0,
                                  1.0);
      anchor.weights = double3(0);
      anchor.weights[a] = 1.0 - t;
      anchor.weights[z] = t;
      return;
    }
    zero_crossings = fraction <= 1e-12 ? zero_crossings + 1 : 0;
    if (zero_crossings > surface.faces.size()) {
      return;
    }
    const int3 &to = surface.faces[next];
    const double3 axis = math::normalize(edge);
    const double3 from_normal = cross / std::sqrt(area2), to_normal = normal(x, to);
    displacement = transport(displacement, axis, from_normal, to_normal);
    state.lambda = transport(state.lambda, axis, from_normal, to_normal);
    anchor = {next, edge_weights(f, anchor.weights, to)};
    /* Retrace the old corridor on return, and erase a loop if we reach it from another
     * direction. Circling a surface for many frames needs at most one entry per face. */
    int64_t keep = state.path.size();
    while (keep > 0 && state.path[keep - 1].face != next) {
      keep--;
    }
    if (keep > 0) {
      state.path.resize(keep);
      continue;
    }
    state.path.append(anchor);
  }
}

static int side_facing(const int3 &neighbors, const int face)
{
  BLI_assert(neighbors.x == face || neighbors.y == face || neighbors.z == face);
  return neighbors.x == face ? 0 : neighbors.y == face ? 1 : 2;
}

/** Rest-to-current displacement, unfolded into the plane of the current face. */
static double3 extension(const SlideSurface &surface, const SlideState &state, Span<double3> x)
{
  double3 length(0);
  double route_length = 0.0;
  for (const int i : state.path.index_range()) {
    const SurfaceAnchor &entry = state.path[i];
    const int3 &f = surface.faces[entry.face];
    if (i + 1 == state.path.size()) {
      const double3 last_segment = position(x, f, state.current.weights - entry.weights);
      length += last_segment;
      if (i == 0) {
        return length;
      }
      /* When the straight line in the unfolded faces would leave the corridor, guide the
       * point back through its last crossing. A spring across the gap in a U-shaped mesh
       * would otherwise keep pulling against the open edge forever. */
      const int previous = state.path[i - 1].face;
      const int side = side_facing(surface.neighbors[entry.face], previous);
      const double3 a = x[f[(side + 1) % 3]];
      const double3 edge = x[f[(side + 2) % 3]] - a;
      const double3 axis = math::normalize(edge);
      const double3 inward = math::normalize(math::cross(normal(x, f), axis));
      const double3 offset = position(x, f, state.current.weights) - a;
      const double toward_edge = math::dot(length, inward);
      if (toward_edge > 0) {
        const double hit = math::dot(offset, inward) / toward_edge;
        const double along = math::dot(offset - hit * length, axis);
        if (hit <= 1.0 && along >= 0.0 && along <= math::length(edge)) {
          return length;
        }
      }
      /* Aim just inside the preceding face so a point exactly on the edge crosses it. */
      const double3 direction = last_segment + inward * (1e-5 * math::length(edge));
      return math::normalize(direction) * (route_length + math::length(last_segment));
    }
    const SurfaceAnchor &next = state.path[i + 1];
    const int3 &to = surface.faces[next.face];
    const int side = side_facing(surface.neighbors[entry.face], next.face);
    const double3 edge = math::normalize(x[f[(side + 2) % 3]] - x[f[(side + 1) % 3]]);
    const double3 segment = position(x, to, next.weights) - position(x, f, entry.weights);
    route_length += math::length(segment);
    length += segment;
    length = transport(length, edge, normal(x, f), normal(x, to));
  }
  return length;
}

static double relative_inverse_mass(const Particles &sim,
                                    int point,
                                    const int3 &face,
                                    const double3 &weights)
{
  return sim.inverse_masses[point] + math::dot(weights * weights,
                                               double3(sim.inverse_masses[face.x],
                                                       sim.inverse_masses[face.y],
                                                       sim.inverse_masses[face.z]));
}

static void apply_slide_correction(
    Particles &sim, int point, const int3 &face, const double3 &weights, const double3 &correction)
{
  sim.positions[point] += correction * sim.inverse_masses[point];
  for (const int j : IndexRange(3)) {
    sim.positions[face[j]] -= correction * (weights[j] * sim.inverse_masses[face[j]]);
  }
}

void World::solve_sliders(const double dt)
{
  Particles &sim = particles;
  for (const int i : sliders.index_range()) {
    const SurfaceSlider &s = sliders[i];
    const SlideSurface &surface = slide_surfaces[s.surface];
    SlideState &state = slide_states[i];
    if (s.frequency > 0) {
      walk(surface, s, sim.positions, sim.positions[s.point], state);
    }
    const int3 &f = surface.faces[state.current.face];
    const double3 w = state.current.weights;
    const double3 n = normal(sim.positions, f);
    const double3 target = position(sim.positions, f, w) + s.gap * n;
    const double mass = relative_inverse_mass(sim, s.point, f, w);
    if (mass == 0) {
      continue;
    }
    double3 correction = (target - sim.positions[s.point]) / mass;
    if (s.frequency > 0) {
      /* Implicit, critically damped spring. Damping uses relative material motion, so a
       * resting spot carried by an animated target does not acquire a world-space drag. */
      const double omega_dt = 2.0 * std::numbers::pi * s.frequency * dt;
      const double alpha = 1.0 / (omega_dt * omega_dt), damping = 2.0 / omega_dt;
      const double3 previous_target = position(sim.previous, f, w) +
                                      s.gap * normal(sim.previous, f);
      /* Velocity is the point's motion relative to this material spot. */
      double3 relative = (sim.positions[s.point] - sim.previous[s.point]) -
                         (target - previous_target);
      relative -= n * math::dot(n, relative);
      const double3 stretch = s.settle >= 1.0 ? double3(0) :
                                                extension(surface, state, sim.positions);
      state.lambda -= n * math::dot(n, state.lambda);
      const double3 step = -(stretch + mass * alpha * state.lambda + damping * relative) /
                           (mass * (1.0 + alpha + damping));
      state.lambda += step;
      correction += step;
    }
    apply_slide_correction(sim, s.point, f, w, correction);
    if (s.frequency > 0) {
      const int before = state.current.face;
      walk(surface, s, sim.positions, sim.positions[s.point], state);
      const double3 &weights = state.current.weights;
      if (before != state.current.face || math::reduce_min(weights) <= 1e-12) {
        /* A stiff spring can reach the next face in the last pass of the tick. Apply its
         * new normal and boundary immediately, including when there is only one iteration. */
        const int3 &to = surface.faces[state.current.face];
        const double inv_mass = relative_inverse_mass(sim, s.point, to, weights);
        if (inv_mass > 0) {
          const double3 goal = position(sim.positions, to, weights) +
                               s.gap * normal(sim.positions, to);
          apply_slide_correction(
              sim, s.point, to, weights, (goal - sim.positions[s.point]) / inv_mass);
        }
      }
    }
  }
}

void World::settle_sliders()
{
  for (const int i : sliders.index_range()) {
    const SurfaceSlider &s = sliders[i];
    SlideState &state = slide_states[i];
    if (s.settle == 0.0 || s.frequency == 0.0) {
      continue;
    }
    if (s.settle == 1.0) {
      state.path.clear();
      state.path.append(state.current);
      continue;
    }
    /* Measure excursions in the rest mesh. Stretching a target under a stationary slider
     * must not paint a permanent displacement into that target. */
    const SlideSurface &surface = slide_surfaces[s.surface];
    const auto at = [&](const SurfaceAnchor &a) {
      return position(particles.rest, surface.faces[a.face], a.weights);
    };
    double distance = 0;
    for (const int j : state.path.index_range()) {
      const SurfaceAnchor &end = j + 1 < state.path.size() ? state.path[j + 1] : state.current;
      distance += math::distance(at(state.path[j]), at(end));
    }
    if (distance < 1e-8) {
      state.peak = 0;
    }
    if (distance <= state.peak) {
      continue;
    }
    double keep = (distance - state.peak) * s.settle;
    state.peak = distance - keep;
    int consumed = 0;
    while (keep > 0.0 && consumed < state.path.size()) {
      SurfaceAnchor &start = state.path[consumed];
      const bool last = consumed + 1 == state.path.size();
      const SurfaceAnchor &end = last ? state.current : state.path[consumed + 1];
      const double segment = math::distance(at(start), at(end));
      if (segment > keep || last) {
        const double3 weights = last ? end.weights :
                                       edge_weights(surface.faces[end.face],
                                                    end.weights,
                                                    surface.faces[start.face]);
        start.weights = math::interpolate(
            start.weights, weights, segment ? std::min(1.0, keep / segment) : 1.0);
        break;
      }
      keep -= segment;
      consumed++;
    }
    if (consumed) {
      state.path.remove(0, consumed);
    }
  }
}

}  // namespace blender::xpbd
