/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup sim
 *
 * Attachments: points held to the surface of a body, found once at rest.
 */

#include <algorithm>
#include <queue>

#include "BLI_kdopbvh.hh"
#include "BLI_math_vector.hh"
#include "BLI_set.hh"
#include "BLI_utildefines.hh"

#include "SIM_xpbd_world.hh"

namespace blender::xpbd {

/** Project onto the infinite edge line. The unclamped fraction tells us which neighbor to try. */
static double eyelet_fraction(const double3 &a, const double3 &b, const double3 &guide,
                              const double fallback)
{
  const double3 edge = b - a;
  const double length_sq = math::length_squared(edge);
  return length_sq > 1e-24 ? math::dot(guide - a, edge) / length_sq : fallback;
}

const char *World::bind_eyelet(const int b, const int guide, const double3 &origin,
                              const Span<int> selection, const bool unrestricted,
                              const double max_distance, const double smoothness, const bool routed)
{
  const Body &body = bodies[b];
  Array<bool> selected(body.points.size(), unrestricted);
  for (const int p : selection) {
    selected[p] = true;
  }
  Array<Vector<int>> neighbors(body.points.size());
  int2 closest(-1);
  double best = max_distance * max_distance;
  for (const int2 edge : body.strand_edges) {
    const int x = edge.x - body.points.start(), y = edge.y - body.points.start();
    neighbors[x].append(y);
    neighbors[y].append(x);
    if (!selected[x] && !selected[y]) {
      continue;
    }
    const double3 a = particles.rest[edge.x], c = particles.rest[edge.y];
    const double t = std::clamp(eyelet_fraction(a, c, origin, 0.0), 0.0, 1.0);
    const double d = math::distance_squared(origin, math::interpolate(a, c, t));
    if (d < best || (closest.x == -1 && d == best)) {
      best = d;
      closest = int2(x, y);
    }
  }
  if (closest.x == -1) {
    return "No selected strand edge within the eyelet bind distance";
  }
  /* Find an open end or return to our seed on a closed loop. */
  int start = closest.x, prev = closest.y;
  while (neighbors[start].size() == 2) {
    const int next = neighbors[start][neighbors[start][0] == prev ? 1 : 0];
    prev = start;
    start = next;
    if (start == closest.x) {
      break;
    }
  }
  StrandEyelet eyelet{{}, b, guide, -1, 0.0, smoothness, routed};
  int v = start;
  prev = -1;
  do {
    eyelet.chain.append(int(body.points.start()) + v);
    if (neighbors[v].size() > 2) {
      return "Sliding Eyelet needs an unbranched strand";
    }
    int next = -1;
    for (const int n : neighbors[v]) {
      if (n != prev) {
        next = n;
        break;
      }
    }
    if (next == -1) {
      break;
    }
    if ((v == closest.x && next == closest.y) || (v == closest.y && next == closest.x)) {
      eyelet.bind_edge = int(eyelet.chain.size()) - 1;
    }
    prev = v;
    v = next;
    if (v == start) {
      eyelet.chain.append(eyelet.chain.first());
      break;
    }
  } while (true);
  if (eyelet.bind_edge < 0) {
    return "Invalid eyelet strand topology";
  }
  eyelet.bind_fraction = std::clamp(eyelet_fraction(
      particles.rest[eyelet.chain[eyelet.bind_edge]],
      particles.rest[eyelet.chain[eyelet.bind_edge + 1]], origin, 0.0), 0.0, 1.0);
  if (routed) {
    if (eyelet.chain.first() == eyelet.chain.last()) {
      return "Bend at Guide needs an open mesh strand";
    }
    /* Rest mesh edge orientation and attachment list order do not define threading order. */
    if (eyelet.chain.first() > eyelet.chain.last()) {
      std::reverse(eyelet.chain.begin(), eyelet.chain.end());
      eyelet.bind_edge = int(eyelet.chain.size()) - 2 - eyelet.bind_edge;
      eyelet.bind_fraction = 1.0 - eyelet.bind_fraction;
    }
    for (auto &set : bodies[b].constraints) {
      if (set->kind() == ConstraintSet::Kind::Strand) {
        bodies[b].routed_strand = static_cast<StrandSet *>(set.get());
        break;
      }
    }
    if (!bodies[b].routed_strand) {
      return "Bend at Guide needs a strand stretch constraint";
    }
  }
  eyelet_positions.append({eyelet.bind_edge, eyelet.bind_fraction});
  eyelets.append(std::move(eyelet));
  if (routed) {
    auto &order = bodies[b].routed_strand->routed_eyelets;
    order.append(int(eyelets.size()) - 1);
    std::stable_sort(order.begin(), order.end(), [&](const int i, const int j) {
      const auto &a = eyelets[i], &b = eyelets[j];
      return std::pair(a.chain.first(), a.bind_edge + a.bind_fraction) <
             std::pair(b.chain.first(), b.bind_edge + b.bind_fraction);
    });
  }
  return nullptr;
}

/* Decide which material interval straddles the guide before linearizing the
 * stretch rows. Compare the signed distance from the guide on either leg:
 * when a point passes the guide its incoming leg changes sign. */
void World::prepare_routes(const int body, const FrameInputs &from, const FrameInputs &to, double fraction)
{
  auto &set = *bodies[body].routed_strand;
  set.routes.clear();
  const auto guide_at = [&](const int i) {
    const int g = eyelets[i].guide;
    return math::interpolate(from.bodies[body].guides[g], to.bodies[body].guides[g], fraction);
  };
  int previous = -1;
  for (const int i : set.routed_eyelets) {
    const StrandEyelet &eyelet = eyelets[i];
    const auto &chain = eyelet.chain;
    auto &state = eyelet_positions[i];
    const double3 guide = math::interpolate(from.bodies[eyelet.body].guides[eyelet.guide],
                                            to.bodies[eyelet.body].guides[eyelet.guide], fraction);
    const int last = int(chain.size()) - 2;
    int walked = 0;
    for (int step = 0; step <= last; ++step) {
      const int e = state.edge;
      const double3 a = particles.positions[chain[e]] - guide;
      const double3 b = particles.positions[chain[e + 1]] - guide;
      const double l = math::distance(particles.rest[chain[e]], particles.rest[chain[e + 1]]);
      const double da = math::length(a), db = math::length(b);
      const double3 left = e > 0 ? particles.positions[chain[e - 1]] - guide : -b;
      const double3 right = e < last ? particles.positions[chain[e + 2]] - guide : -a;
      const double travel = math::distance(from.bodies[body].guides[eyelet.guide],
                                           to.bodies[body].guides[eyelet.guide]);
      const bool past_a = da < db &&
                          ((e > 0 && (math::dot(a, left) < 0 ||
                                      (travel > l && math::dot(a, left - a) < 0))) ||
                           (db > l && (da < 0.1 * l || (e == 0 && math::dot(a, b) > 0))));
      const bool past_b = db < da &&
                          ((e < last && (math::dot(b, right) < 0 ||
                                         (travel > l && math::dot(b, right - b) < 0))) ||
                           (da > l && (db < 0.1 * l || (e == last && math::dot(a, b) > 0))));
      if (past_a && e > 0 && walked <= 0) {
        walked = -1;
        state.edge--;
        state.fraction = 1.0;
        continue;
      }
      if (past_b && e < last && walked >= 0) {
        walked = 1;
        state.edge++;
        state.fraction = 0.0;
        continue;
      }
      state.fraction = past_a ? 0.0 : past_b ? 1.0 :
                       da + db > 1e-14 * l ? da / (da + db) : state.fraction;
      break;
    }
    if (previous >= 0 && chain.first() == eyelets[previous].chain.first()) {
      state.edge = std::max(state.edge, eyelet_positions[previous].edge);
    }
    previous = i;
    const int2 edge(chain[state.edge], chain[state.edge + 1]);
    if (set.routes.is_empty() || set.routes.last().edge != edge) {
      set.routes.append({edge, guide, guide, 0.0});
    }
    else {
      auto &route = set.routes.last();
      route.interior_length += math::distance(route.last, guide);
      route.last = guide;
    }
  }

  /* Fractions on a shared edge measure distance along its complete polyline. */
  int start = 0;
  for (const auto &route : set.routes) {
    int end = start + 1;
    while (end < set.routed_eyelets.size()) {
      const int i = set.routed_eyelets[end];
      const int e = eyelet_positions[i].edge;
      if (eyelets[i].chain[e] != route.edge.x || eyelets[i].chain[e + 1] != route.edge.y) {
        break;
      }
      ++end;
    }
    if (end > start + 1) {
      double length = math::distance(particles.positions[route.edge.x], route.first);
      const double total = length + route.interior_length +
                           math::distance(route.last, particles.positions[route.edge.y]);
      for (int n = start; n < end; ++n) {
        const int i = set.routed_eyelets[n];
        if (n > start) {
          length += math::distance(guide_at(set.routed_eyelets[n - 1]), guide_at(i));
        }
        auto &state = eyelet_positions[i];
        const bool captured_start = n == start && state.edge == 0 && state.fraction == 0.0;
        const bool captured_end = n + 1 == end && state.edge + 2 == eyelets[i].chain.size() &&
                                  state.fraction == 1.0;
        if (total > 1e-14 && !captured_start && !captured_end) {
          state.fraction = std::clamp(length / total, 0.0, 1.0);
        }
      }
    }
    start = end;
  }
}

void World::solve_eyelets(const FrameInputs &from, const FrameInputs &to, const double fraction)
{
  for (const int i : eyelets.index_range()) {
    const StrandEyelet &eyelet = eyelets[i];
    const double3 guide = math::interpolate(from.bodies[eyelet.body].guides[eyelet.guide],
                                            to.bodies[eyelet.body].guides[eyelet.guide], fraction);
    if (eyelet.routed) {
      const auto &p = eyelet_positions[i];
      if ((p.edge == 0 && p.fraction == 0.0) ||
          (p.edge + 2 == eyelet.chain.size() && p.fraction == 1.0)) {
        const int tip = eyelet.chain[p.edge + int(p.fraction)];
        if (particles.inverse_masses[tip] > 0) {
          particles.positions[tip] = guide;
        }
      }
      continue;
    }
    const Span<int> chain = eyelet.chain;
    EyeletPosition &pos = eyelet_positions[i];
    const int edges = int(chain.size()) - 1;
    const bool cyclic = chain.first() == chain.last();
    const auto project = [&](const int e, const double fallback) {
      return eyelet_fraction(
          particles.positions[chain[e]], particles.positions[chain[e + 1]], guide, fallback);
    };
    /* When a moving guide leaves the common vertex of a hairpin, both rays
     * can project into their interiors. Compare just those two incident edges
     * before the local walk chooses a direction. */
    const auto within_guide_travel = [&]() {
      const double travel = math::distance(from.bodies[eyelet.body].guides[eyelet.guide],
                                           to.bodies[eyelet.body].guides[eyelet.guide]);
      const double length = math::distance(particles.positions[chain[pos.edge]],
                                           particles.positions[chain[pos.edge + 1]]);
      return length * std::min(pos.fraction, 1.0 - pos.fraction) <= travel;
    };
    if (eyelet.smoothness > 0.0 && within_guide_travel()) {
      const int other = pos.edge + (pos.fraction < 0.5 ? -1 : 1);
      if (cyclic || (other >= 0 && other < edges)) {
        const int next = (other + edges) % edges;
        const double t = project(next, pos.fraction < 0.5 ? 1.0 : 0.0);
        if (t > 0.0 && t < 1.0) {
          const auto distance_sq = [&](int e, double u) {
            return math::distance_squared(guide,
                                          math::interpolate(particles.positions[chain[e]],
                                                            particles.positions[chain[e + 1]],
                                                            u));
          };
          const double old = std::clamp(project(pos.edge, pos.fraction), 0.0, 1.0);
          if (distance_sq(next, t) < distance_sq(pos.edge, old)) {
            pos = {next, t};
          }
        }
      }
    }
    for (int step = 0; step < edges; ++step) {
      const double t = project(pos.edge, pos.fraction);
      pos.fraction = std::clamp(t, 0.0, 1.0);
      if (t > 0.0 && t < 1.0) {
        break;
      }
      const bool forward = t >= 1.0;
      int next = pos.edge + (forward ? 1 : -1);
      if (!cyclic && (next < 0 || next >= edges)) {
        break;
      }
      next = (next + edges) % edges;
      const double u = project(next, forward ? 0.0 : 1.0);
      /* Only move away from the shared vertex if that reduces distance on its neighbor. */
      if (forward ? u <= 0.0 : u >= 1.0) {
        break;
      }
      pos.edge = next;
      pos.fraction = std::clamp(u, 0.0, 1.0);
    }
    /* At a corner the closest point of both edges can be their shared vertex.
     * A pure closest-point walk then holds that vertex until a whole edge flips.
     * Near a crossing, estimate the threaded length from both legs: a free
     * eyelet shares axial strain between them, even for a hairpin turn. */
    const EyeletPosition projected = pos;
    const auto rest_length = [&](int e) {
      return math::distance(particles.rest[chain[e]], particles.rest[chain[e + 1]]);
    };
    /* Return the strain imbalance and turn factor at either end of the edge. */
    const auto estimate =
        [&](const int vertex, const double offset, const double width) -> double2 {
      if (!cyclic && (vertex == 0 || vertex == edges)) {
        return double2(0);
      }
      const int right = vertex % edges, left = (right + edges - 1) % edges;
      const int p = chain[left], q = chain[right], r = chain[right + 1];
      const double l = rest_length(left), h = rest_length(right);
      const double3 before = particles.positions[p] - guide;
      const double3 after = particles.positions[r] - guide;
      double dl = math::length(before), dh = math::length(after);
      if (dl == 0.0 || dh == 0.0) {
        return double2(0);
      }
      const double turn = std::clamp(0.5 + 0.5 * math::dot(before / dl, after / dh), 0.0, 1.0);
      const double3 left_leg = math::normalize(particles.positions[p] - particles.positions[q]) *
                               l;
      const double3 right_leg = math::normalize(particles.positions[r] - particles.positions[q]) *
                                h;
      const double3 rest_point = offset < 0.0 ? left_leg * -offset : right_leg * offset;
      double dl0 = math::distance(left_leg, rest_point);
      double dh0 = math::distance(right_leg, rest_point);
      if (width > 0.0) {
        /* Sample at most one more edge on each side. Bound its contribution by
         * the inner rest length so unequal edges cannot dominate the handoff. */
        const auto extend = [&](int outer, double inner, double &d, double &d0) {
          if (!cyclic && (outer < 0 || outer >= edges)) {
            return;
          }
          outer = (outer + edges) % edges;
          if (outer != left && outer != right) {
            const double rest = rest_length(outer);
            const double w = 0.5 * width * std::min(1.0, inner / rest);
            d += w * math::distance(particles.positions[chain[outer]],
                                    particles.positions[chain[outer + 1]]);
            d0 += w * rest;
          }
        };
        extend(left - 1, l, dl, dl0);
        extend(right + 1, h, dh, dh0);
      }
      return {(dl * dh0 - dh * dl0) / (dl + dh), turn};
    };
    const bool near_start = pos.fraction < 0.5;
    const int vertex = near_start ? pos.edge : pos.edge + 1;
    if (eyelet.smoothness < 1.0 && (cyclic || (vertex > 0 && vertex < edges))) {
      const int left = (vertex + edges - 1) % edges, right = vertex % edges;
      const double l = rest_length(left), h = rest_length(right);
      const double offset = near_start ? pos.fraction : pos.fraction - 1.0;
      const double2 local = estimate(vertex, offset, 0.0);
      const double blend = local.y * (1.0 - 2.0 * std::abs(offset));
      const double feed = offset * (offset < 0.0 ? l : h) + local.x * blend;
      pos.edge = feed < 0.0 ? left : right;
      pos.fraction = feed < 0.0 ? std::max(0.0, 1.0 + feed / l) : std::min(1.0, feed / h);
    }
    if (eyelet.smoothness > 0.0) {
      const int e = projected.edge;
      const double length = rest_length(e);
      /* Express both endpoint estimates as distances along the strand, including
       * candidates across the closing edge of a loop. */
      double legacy = pos.fraction * rest_length(pos.edge);
      if (pos.edge != e) {
        legacy += pos.edge == (e + 1) % edges ? length : -rest_length(pos.edge);
      }
      const double u = projected.fraction;
      const double t = u * u * (3.0 - 2.0 * u);
      const double2 a = estimate(e, u, eyelet.smoothness);
      const double2 b = estimate(e + 1, u - 1.0, eyelet.smoothness);
      const double delta = std::lerp(a.x * a.y, b.x * b.y, t);
      const double feed = std::lerp(legacy, u * length + delta, eyelet.smoothness);
      pos.edge = e;
      pos.fraction = std::clamp(feed / length, 0.0, 1.0);
      if (feed < 0.0 && (e > 0 || cyclic)) {
        pos.edge = (e + edges - 1) % edges;
        pos.fraction = std::max(0.0, 1.0 + feed / rest_length(pos.edge));
      }
      else if (feed > length && (e + 1 < edges || cyclic)) {
        pos.edge = (e + 1) % edges;
        pos.fraction = std::min(1.0, (feed - length) / rest_length(pos.edge));
      }
    }
    const int a = chain[pos.edge], b = chain[pos.edge + 1];
    const double u = pos.fraction, v = 1.0 - u;
    const double wa = particles.inverse_masses[a] * v, wb = particles.inverse_masses[b] * u;
    const double w = wa * v + wb * u;
    if (w > 0.0) {
      const double3 correction = (guide - math::interpolate(
          particles.positions[a], particles.positions[b], u)) / w;
      particles.positions[a] += wa * correction;
      particles.positions[b] += wb * correction;
    }
  }
}

double Binding::compliance(const double strength, const double weight, const double inv_dt2) const
{
  const double effective = strength * (1.0 - damage);
  if (stiffness > 0) {
    return inv_dt2 / (effective * stiffness);
  }
  return weight * (1.0 - effective) / effective * (inv_dt2 / 3600.0);
}

void Binding::assign(const PatchSettings &settings, const double share)
{
  stiffness = settings.stiffness * share;
  capacity = settings.capacity * share;
  duration = settings.duration;
}

void Binding::release(const double force, const double dt)
{
  if (capacity > 0 && force > capacity * (1.0 - damage)) {
    damage = duration > 0 ? std::min(1.0, damage + dt / duration) : 1.0;
  }
}

template<typename Fn> static void visit_bindings(World &world, const Fn &visit)
{
  for (Body &body : world.bodies) {
    if (body.attachments && (body.attachments->has_patch || world.diagnostics)) {
      for (Attachment &a : body.attachments->attachments) {
        visit(a.binding, math::length(a.lambda));
      }
    }
  }
  for (const int i : world.sliders.index_range()) {
    if (i < world.slide_states.size()) {
      const auto &state = world.slide_states[i];
      visit(world.sliders[i].binding, math::length(state.normal_lambda + state.lambda));
    }
  }
  for (PivotAttachment &p : world.pivots) {
    visit(p.binding, std::hypot(p.length_lambda, p.bend_lambda / p.radius));
  }
  if (world.rigid) {
    for (RigidAttachment &a : world.rigid->attachments) {
      visit(a.binding, std::abs(a.lambda));
    }
    for (auto &a : world.rigid->body_attachments) {
      visit(a.binding, std::abs(a.lambda));
    }
  }
}

Vector<double> World::save_damage()
{
  Vector<double> result;
  visit_bindings(*this, [&](Binding &binding, double) {
    if (binding.capacity > 0) {
      result.append(binding.damage);
    }
  });
  return result;
}

void World::restore_damage(const Span<double> snapshot)
{
  int i = 0;
  visit_bindings(*this, [&](Binding &binding, double) {
    if (binding.capacity > 0) {
      binding.damage = snapshot.is_empty() ? 0.0 : snapshot[i++];
    }
  });
}

void World::release_bindings(const double dt)
{
  visit_bindings(*this, [&](Binding &binding, const double lambda) {
    const double force = lambda / (dt * dt);
    if (diagnostics) {
      max_attachment_force = std::max(max_attachment_force, force);
    }
    binding.release(force, dt);
  });
}

Array<double> patch_shares(const Particles &sim,
                           const Body &body,
                           const Span<int> points,
                           const double falloff)
{
  if (points.is_empty()) {
    return {};
  }
  Array<double> measure(body.points.size(), 0.0);
  const auto local = [&](int point) { return point - body.points.start(); };
  for (const int2 &edge : body.strand_edges) {
    const double half = math::distance(sim.rest[edge.x], sim.rest[edge.y]) * 0.5;
    measure[local(edge.x)] += half;
    measure[local(edge.y)] += half;
  }
  const auto add_area = [&](const Span<int3> faces) {
    for (const int3 &face : faces) {
      const double3 a = sim.rest[face.y] - sim.rest[face.x];
      const double3 b = sim.rest[face.z] - sim.rest[face.x];
      const double third = math::length(math::cross(a, b)) / 6.0;
      for (int j = 0; j < 3; j++) {
        measure[local(face[j])] += third;
      }
    }
  };
  add_area(body.boundary_faces);
  add_area(body.shell_faces);
  double3 center(0);
  double total = 0;
  for (const int point : points) {
    const double w = measure[local(point)];
    center += sim.rest[point] * w;
    total += w;
  }
  if (total == 0) {
    return Array<double>(points.size(), 1.0 / points.size());
  }
  center /= total;
  double radius = 1e-12;
  for (const int point : points) {
    radius = std::max(radius, math::distance(center, sim.rest[point]));
  }
  Array<double> shares(points.size());
  const double mean = total / points.size();
  total = 0;
  for (const int i : points.index_range()) {
    const double u = math::distance(center, sim.rest[points[i]]) / radius;
    const double w = measure[local(points[i])];
    shares[i] = (w > 0 ? w : mean) * std::max(0.001, 1.0 - falloff * u * u);
    total += shares[i];
  }
  for (double &share : shares) {
    share /= total;
  }
  return shares;
}

void AttachmentSet::update_coloring()
{
  Array<int> points(this->attachments.size() * 4);
  for (const int i : this->attachments.index_range()) {
    const Attachment &attachment = this->attachments[i];
    points[i * 4] = attachment.point;
    for (const int j : IndexRange(3)) {
      points[i * 4 + 1 + j] = attachment.triangle[j];
    }
  }
  this->coloring = color_constraints(points, 4);
}

void AttachmentSet::begin_substep()
{
  for (Attachment &attachment : this->attachments) {
    attachment.lambda = double3(0);
  }
}

static void solve_attachment(Particles &sim, Attachment &attachment, const double inv_dt2)
{
  if (attachment.strength <= 0.0 || attachment.binding.damage >= 1.0) {
    return;
  }
  const auto [a, b, c] = attachment.triangle;
  const double3 &w = attachment.weights;
  const double3 target = sim.positions[a] * w.x + sim.positions[b] * w.y +
                         sim.positions[c] * w.z;
  const double3 delta = sim.positions[attachment.point] - target;
  const double point_weight = sim.inverse_masses[attachment.point];
  const double weight = point_weight + w.x * w.x * sim.inverse_masses[a] +
                        w.y * w.y * sim.inverse_masses[b] + w.z * w.z * sim.inverse_masses[c];
  if (weight == 0.0) {
    return;
  }
  /* The same normalized compliance as pins: at 60 Hz, strength is the correction fraction of
   * an isolated attachment, independent of iterations and the substep duration. */
  const double alpha = attachment.binding.compliance(attachment.strength, weight, inv_dt2);
  double3 correction;
  if (attachment.rest_length <= 0.0) {
    /* Hold the point on the surface: a vector constraint, smooth at zero distance. */
    correction = -(delta + alpha * attachment.lambda) / (weight + alpha);
    attachment.lambda += correction;
  }
  else {
    const double length = math::length(delta);
    if (length == 0.0) {
      return;
    }
    const double3 normal = delta / length;
    const double step = -(length - attachment.rest_length + alpha * attachment.lambda.x) /
                        (weight + alpha);
    attachment.lambda.x += step;
    correction = normal * step;
  }
  sim.positions[attachment.point] += correction * point_weight;
  sim.positions[a] -= correction * (w.x * sim.inverse_masses[a]);
  sim.positions[b] -= correction * (w.y * sim.inverse_masses[b]);
  sim.positions[c] -= correction * (w.z * sim.inverse_masses[c]);
}

void AttachmentSet::solve(Particles &particles, const double inverse_dt_squared)
{
  this->coloring.for_each([&](const int i) {
    solve_attachment(particles, this->attachments[i], inverse_dt_squared);
  });
}

/** Barycentric weights of the point of triangle abc nearest to \a p. */
static double3 closest_weights(const double3 &p,
                               const double3 &a,
                               const double3 &b,
                               const double3 &c)
{
  /* Ericson, Real-Time Collision Detection, 5.1.5. */
  const double3 ab = b - a, ac = c - a, ap = p - a;
  const double d1 = math::dot(ab, ap), d2 = math::dot(ac, ap);
  if (d1 <= 0.0 && d2 <= 0.0) {
    return {1, 0, 0};
  }
  const double3 bp = p - b;
  const double d3 = math::dot(ab, bp), d4 = math::dot(ac, bp);
  if (d3 >= 0.0 && d4 <= d3) {
    return {0, 1, 0};
  }
  const double vc = d1 * d4 - d3 * d2;
  if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) {
    const double v = d1 / (d1 - d3);
    return {1 - v, v, 0};
  }
  const double3 cp = p - c;
  const double d5 = math::dot(ab, cp), d6 = math::dot(ac, cp);
  if (d6 >= 0.0 && d5 <= d6) {
    return {0, 0, 1};
  }
  const double vb = d5 * d2 - d1 * d6;
  if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) {
    const double w = d2 / (d2 - d6);
    return {1 - w, 0, w};
  }
  const double va = d3 * d6 - d5 * d4;
  if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0) {
    const double w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
    return {0, 1 - w, w};
  }
  const double denominator = 1.0 / (va + vb + vc);
  const double v = vb * denominator, w = vc * denominator;
  return {1 - v - w, v, w};
}

struct NearestSearch {
  Span<double3> rest;
  Span<int3> faces;
  int point;
  /**
   * When attaching a body to itself: the points near #point along the body's edges, marked
   * with #point. Faces that touch them are skipped.
   */
  Span<int> near_mark;
  int first_point;
};

static bool is_near(const NearestSearch &search, const int point)
{
  return !search.near_mark.is_empty() &&
         search.near_mark[point - search.first_point] == search.point;
}

static void nearest_face(void *userdata, const int index, const float co[3], BVHTreeNearest *nearest)
{
  const NearestSearch &search = *static_cast<const NearestSearch *>(userdata);
  const int3 &face = search.faces[index];
  if (ELEM(search.point, face.x, face.y, face.z) || is_near(search, face.x) ||
      is_near(search, face.y) || is_near(search, face.z))
  {
    return;
  }
  const double3 p(float3(co[0], co[1], co[2]));
  const double3 w = closest_weights(
      p, search.rest[face.x], search.rest[face.y], search.rest[face.z]);
  const double3 closest = search.rest[face.x] * w.x + search.rest[face.y] * w.y +
                          search.rest[face.z] * w.z;
  const float distance_sq = float(math::length_squared(p - closest));
  if (distance_sq < nearest->dist_sq) {
    nearest->index = index;
    nearest->dist_sq = distance_sq;
  }
}

/** The body's edges, from its cells, triangles and strands, by local point index. */
static Array<Vector<int>> body_neighbors(const Body &body, const Span<int3> faces)
{
  Array<Vector<int>> neighbors(body.points.size());
  const int first = int(body.points.start());
  auto add = [&](const int a, const int b) {
    if (a != b) {
      neighbors[a - first].append(b);
      neighbors[b - first].append(a);
    }
  };
  if (body.volume) {
    for (const Tetrahedron &cell : body.volume->cells) {
      for (const int i : IndexRange(4)) {
        for (const int j : IndexRange(i + 1, 3 - i)) {
          add(cell.vertices[i], cell.vertices[j]);
        }
      }
    }
  }
  /* The faces include the strands, as triangles with two equal corners. */
  for (const int3 &face : faces) {
    add(face.x, face.y);
    add(face.y, face.z);
    add(face.z, face.x);
  }
  return neighbors;
}

/**
 * Mark the points within \a radius of \a point along the body's edges, and its direct
 * neighbors whatever their distance, with \a point.
 */
static void mark_near(const Span<double3> rest,
                      const Span<Vector<int>> neighbors,
                      const int first,
                      const int point,
                      const double radius,
                      MutableSpan<double> distances,
                      MutableSpan<int> mark)
{
  using Entry = std::pair<double, int>;
  std::priority_queue<Entry, std::vector<Entry>, std::greater<>> queue;
  mark[point - first] = point;
  distances[point - first] = 0.0;
  queue.push({0.0, point});
  while (!queue.empty()) {
    const auto [distance, current] = queue.top();
    queue.pop();
    if (distance > distances[current - first]) {
      continue;
    }
    for (const int next : neighbors[current - first]) {
      const double through = distance + math::distance(rest[current], rest[next]);
      if (current != point && through > radius) {
        continue;
      }
      const int local = next - first;
      if (mark[local] != point || through < distances[local]) {
        mark[local] = point;
        distances[local] = through;
        queue.push({through, next});
      }
    }
  }
}

/** An orthonormal frame of a triangle: along its first edge, across it, and its normal. */
static bool triangle_frame(const double3 &a, const double3 &b, const double3 &c, double3 r_frame[3])
{
  const double3 normal = math::cross(b - a, c - a);
  if (math::length_squared(normal) < 1e-24) {
    return false;
  }
  r_frame[0] = math::normalize(b - a);
  r_frame[2] = math::normalize(normal);
  r_frame[1] = math::cross(r_frame[2], r_frame[0]);
  return true;
}

/* Use the gradients of the rotating triangle frame as well as of the barycentric anchor.
 * The former transfer the reaction torque, including to a corner with zero bind weight. */
void World::solve_pivots(const double dt, const bool first_pass)
{
  Particles &sim = particles;
  for (PivotAttachment &p : pivots) {
    if (first_pass) {
      p.bend_lambda = p.length_lambda = 0;
    }
    if (p.binding.damage >= 1.0) {
      continue;
    }
    const int indices[] = {p.point, p.triangle.x, p.triangle.y, p.triangle.z};
    const auto offset = [&](const Span<double3> x) -> double3 {
      return x[p.point] - (p.weights.x * x[indices[1]] + p.weights.y * x[indices[2]] +
                           p.weights.z * x[indices[3]]);
    };
    const auto project = [&](const double3(&g)[4],
                             const double error,
                             const double strength,
                             double &lambda,
                             const double fraction = 1.0) {
      double w = 0;
      for (int j = 0; j < 4; j++) {
        w += sim.inverse_masses[indices[j]] * math::length_squared(g[j]);
      }
      if (w == 0 || strength <= 0) {
        return;
      }
      double alpha = p.binding.compliance(strength, w, 1.0 / (dt * dt));
      if (&lambda == &p.bend_lambda && p.binding.stiffness > 0) {
        alpha /= p.radius * p.radius;
      }
      const double step = -fraction * (error + alpha * lambda) / (w + alpha);
      lambda += step;
      for (int j = 0; j < 4; j++) {
        sim.positions[indices[j]] += (sim.inverse_masses[indices[j]] * step) * g[j];
      }
    };
    const auto bend =
        [&](const double3 &local, const double strength, double &lambda, const double fraction) {
          const double3 &a = sim.positions[indices[1]], &b = sim.positions[indices[2]],
                        &c = sim.positions[indices[3]];
          double3 frame[3];
          const double3 delta = offset(sim.positions);
          const double length = math::length(delta);
          if (length < 1e-12 || !triangle_frame(a, b, c, frame)) {
            return;
          }
          const auto &[u, v, n] = frame;
          const double3 goal = u * local.x + v * local.y + n * local.z;
          const double3 direction = delta / length;
          double3 axis = math::cross(goal, direction);
          const double sine = math::length(axis);
          const double cosine = math::dot(goal, direction);
          if (sine < 1e-12 && cosine >= 0) {
            return;
          }
          axis = sine > 1e-12 ? axis / sine :
                                math::normalize(math::cross(
                                    direction, std::abs(math::dot(direction, u)) < 0.8 ? u : v));
          const double3 grad = math::cross(axis, direction) / length;
          /* Virtual rotation of the frame about u comes from the third corner's height;
           * rotations about v and n come from the first edge's direction. */
          const double edge = math::length(b - a);
          const double3 gc = -math::dot(axis, u) * n / math::dot(c - a, v);
          const double3 gb = (math::dot(axis, v) * n - math::dot(axis, n) * v -
                              math::dot(c - a, u) * gc) /
                             edge;
          const double3 g[] = {grad,
                               -p.weights.x * grad - gb - gc,
                               -p.weights.y * grad + gb,
                               -p.weights.z * grad + gc};
          project(g, std::atan2(sine, cosine), strength, lambda, fraction);
        };

    if (first_pass && p.damping > 0) {
      double3 prev[3];
      const double3 last = math::normalize(offset(sim.previous));
      if (!math::is_zero(last) &&
          triangle_frame(
              sim.previous[indices[1]], sim.previous[indices[2]], sim.previous[indices[3]], prev))
      {
        /* Compare directions in material coordinates, removing translation and rotation
         * of the face. Apply once per substep, independently of solver iteration count. */
        const double3 local(
            math::dot(last, prev[0]), math::dot(last, prev[1]), math::dot(last, prev[2]));
        double lambda = 0;
        bend(local, 1, lambda, 1 - std::pow(1 - p.damping, dt * 60));
      }
    }
    if (p.stiffness > 0) {
      bend(p.local_direction, p.stiffness, p.bend_lambda, 1);
    }
    const double3 delta = offset(sim.positions);
    const double length = math::length(delta);
    double3 direction;
    if (length > 1e-12) {
      direction = delta / length;
    }
    else {
      double3 frame[3];
      if (!triangle_frame(sim.positions[indices[1]],
                          sim.positions[indices[2]],
                          sim.positions[indices[3]],
                          frame))
      {
        continue;
      }
      direction = frame[0] * p.local_direction.x + frame[1] * p.local_direction.y +
                  frame[2] * p.local_direction.z;
    }
    const double3 g[] = {
        direction, -p.weights.x * direction, -p.weights.y * direction, -p.weights.z * direction};
    project(g, length - p.radius, p.strength, p.length_lambda);
  }
}

double3 embedded_position(const Span<double3> positions, const Embedding &embedding)
{
  const double3 &a = positions[embedding.triangle.x];
  const double3 &b = positions[embedding.triangle.y];
  const double3 &c = positions[embedding.triangle.z];
  const double3 base = a * embedding.weights.x + b * embedding.weights.y +
                       c * embedding.weights.z;
  if (!embedding.turns_with_triangle) {
    return base + embedding.offset;
  }
  double3 frame[3];
  if (!triangle_frame(a, b, c, frame)) {
    return base;
  }
  return base + frame[0] * embedding.offset.x + frame[1] * embedding.offset.y +
         frame[2] * embedding.offset.z;
}

void update_embedded_masses(World &world)
{
  Particles &sim = world.particles;
  for (const Embedding &embedding : world.embeddings) {
    const int3 &t = embedding.triangle;
    const double3 &w = embedding.weights;
    sim.inverse_masses[embedding.point] = w.x * w.x * sim.inverse_masses[t.x] +
                                          w.y * w.y * sim.inverse_masses[t.y] +
                                          w.z * w.z * sim.inverse_masses[t.z];
  }
}

template<typename Indices> static void place_subset(World &world, const Indices indices)
{
  Particles &sim = world.particles;
  for (const int i : indices) {
    Embedding &embedding = world.embeddings[i];
    embedding.placed = embedded_position(sim.positions, embedding);
    sim.positions[embedding.point] = embedding.placed;
  }
}

void place_embedded(World &world)
{
  place_subset(world, world.embeddings.index_range());
}

void place_embedded(World &world, const Span<int> indices)
{
  place_subset(world, indices);
}

template<typename Indices> static void carry_subset(World &world, const Indices indices)
{
  if (indices.is_empty()) {
    return;
  }
  Particles &sim = world.particles;
  for (const int i : indices) {
    const Embedding &embedding = world.embeddings[i];
    const double3 moved = sim.positions[embedding.point] - embedding.placed;
    /* The point's inverse mass is that of its place on the triangle. Moving the triangle's
     * points by their inverse masses times their weights over it moves the place by as much. */
    const double weight = sim.inverse_masses[embedding.point];
    if (weight == 0.0 || math::is_zero(moved)) {
      continue;
    }
    const int3 &t = embedding.triangle;
    const double3 &w = embedding.weights;
    sim.positions[t.x] += moved * (w.x * sim.inverse_masses[t.x] / weight);
    sim.positions[t.y] += moved * (w.y * sim.inverse_masses[t.y] / weight);
    sim.positions[t.z] += moved * (w.z * sim.inverse_masses[t.z] / weight);
  }
  place_subset(world, indices);
}

void carry_embedded(World &world)
{
  carry_subset(world, world.embeddings.index_range());
}

void carry_embedded(World &world, const Span<int> indices)
{
  carry_subset(world, indices);
}

/**
 * Embed \a point in the triangle at \a weights, if that keeps every embedding simple: the
 * point isn't pinned, embedded already or a corner of another embedding's triangle, and no
 * corner of its triangle is embedded. Its mass then moves to the triangle's points.
 */
static bool embed(World &world,
                  const Set<int> &pinned,
                  const int point,
                  const int3 &triangle,
                  const double3 &weights)
{
  if (pinned.contains(point)) {
    return false;
  }
  for (const Embedding &other : world.embeddings) {
    if (ELEM(other.point, point, triangle.x, triangle.y, triangle.z) ||
        ELEM(point, other.triangle.x, other.triangle.y, other.triangle.z))
    {
      return false;
    }
  }
  Particles &sim = world.particles;
  Embedding embedding{point, triangle, weights, double3(0), false};
  const double3 &a = sim.rest[triangle.x];
  const double3 &b = sim.rest[triangle.y];
  const double3 &c = sim.rest[triangle.z];
  const double3 offset = sim.rest[point] - (a * weights.x + b * weights.y + c * weights.z);
  double3 frame[3];
  if (triangle_frame(a, b, c, frame)) {
    embedding.offset = {
        math::dot(offset, frame[0]), math::dot(offset, frame[1]), math::dot(offset, frame[2])};
    embedding.turns_with_triangle = true;
  }
  else {
    embedding.offset = offset;
  }
  const double point_inverse_mass = sim.unpinned_inverse_masses[point];
  if (point_inverse_mass > 0.0) {
    const double point_mass = 1.0 / point_inverse_mass;
    for (const int i : IndexRange(3)) {
      const int corner = triangle[i];
      if (sim.unpinned_inverse_masses[corner] <= 0.0) {
        continue;
      }
      const double mass = 1.0 / sim.unpinned_inverse_masses[corner] + weights[i] * point_mass;
      sim.unpinned_inverse_masses[corner] = 1.0 / mass;
      if (sim.inverse_masses[corner] > 0.0) {
        sim.inverse_masses[corner] = 1.0 / mass;
      }
    }
  }
  world.embeddings.append(embedding);
  world.membrane_bindings = {};
  return true;
}

static Vector<int3> attachment_faces(const Body &target)
{
  Vector<int3> faces;
  faces.extend(target.boundary_faces);
  faces.extend(target.shell_faces);
  for (const int2 &edge : target.strand_edges) {
    faces.append({edge.x, edge.y, edge.y});
  }
  return faces;
}

static contact::Tree attachment_tree(const Particles &sim, const Span<int3> faces)
{
  contact::Tree tree(BLI_bvhtree_new(faces.size(), 0.0f, 4, 6));
  for (const int i : faces.index_range()) {
    float3 corners[3] = {float3(sim.rest[faces[i].x]),
                         float3(sim.rest[faces[i].y]),
                         float3(sim.rest[faces[i].z])};
    BLI_bvhtree_insert(tree.get(), i, corners[0], 3);
  }
  BLI_bvhtree_balance(tree.get());
  return tree;
}

void add_rigid_surface_attachments(World &world,
                                   const int member,
                                   const Span<double3> anchors,
                                   const Body &target,
                                   const double max_distance,
                                   const double strength)
{
  const Vector<int3> faces = attachment_faces(target);
  if (faces.is_empty() || anchors.is_empty() || strength <= 0.0) {
    return;
  }
  const Particles &sim = world.particles;
  const contact::Tree tree = attachment_tree(sim, faces);
  NearestSearch search{sim.rest, faces, -1, {}, 0};
  const rigid::Body &body = world.rigid->body(member).state;
  for (const double3 &anchor : anchors) {
    BVHTreeNearest nearest{};
    nearest.index = -1;
    nearest.dist_sq = float(max_distance * max_distance);
    const float3 co(anchor);
    BLI_bvhtree_find_nearest(tree.get(), co, &nearest, nearest_face, &search);
    if (nearest.index < 0) {
      continue;
    }
    const int3 face = faces[nearest.index];
    const double3 weights = closest_weights(
        anchor, sim.rest[face.x], sim.rest[face.y], sim.rest[face.z]);
    const double3 closest = sim.rest[face.x] * weights.x + sim.rest[face.y] * weights.y +
                            sim.rest[face.z] * weights.z;
    const double3 local = rigid::rotate(rigid::conjugate(body.rotation), closest - body.position);
    world.rigid->attachments.append({member, face, local, strength, 0.0, weights});
  }
}

int add_attachments(World &world,
                    Body &body,
                    const Span<int> points,
                    const Body &target,
                    const double max_distance,
                    const double strength,
                    const SlideSettings *slide,
                    Vector<AttachmentPreviewAnchor> *preview,
                    const Span<float2> bend_weights,
                    const PatchSettings &patch)
{
  const Particles &sim = world.particles;
  Vector<int3> fixed_faces;
  Span<int3> faces;
  int surface = -1;
  const int target_body = int(&target - world.bodies.data());
  if (slide) {
    for (const int index : world.slide_surfaces.index_range()) {
      if (world.slide_surfaces[index].target_body == target_body) {
        surface = index;
        break;
      }
    }
    if (surface < 0) {
      SlideSurface topology;
      topology.target_body = target_body;
      topology.faces.extend(target.boundary_faces);
      topology.faces.extend(target.shell_faces);
      topology.faces.remove_if([&](const int3 &f) {
        return math::is_zero(math::cross(sim.rest[f.y] - sim.rest[f.x],
                                         sim.rest[f.z] - sim.rest[f.x]));
      });
      topology.build_neighbors();
      surface = int(world.slide_surfaces.append_and_get_index(std::move(topology)));
    }
    SlideSurface &topology = world.slide_surfaces[surface];
    if (slide->smoothing > 0 && topology.corner_fans.is_empty()) {
      topology.build_corner_fans();
    }
    faces = topology.faces;
  }
  else {
    if (!bend_weights.is_empty()) {
      fixed_faces.extend(target.boundary_faces);
      fixed_faces.extend(target.shell_faces);
      fixed_faces.remove_if([&](const int3 &f) {
        double3 frame[3];
        return !triangle_frame(sim.rest[f.x], sim.rest[f.y], sim.rest[f.z], frame);
      });
    }
    else {
      fixed_faces = attachment_faces(target);
    }
    faces = fixed_faces;
  }
  if (faces.is_empty() || points.is_empty()) {
    return 0;
  }
  contact::Tree tree = attachment_tree(sim, faces);

  AttachmentSet *set = body.attachments;
  if (!set) {
    auto created = std::make_unique<AttachmentSet>();
    set = created.get();
    body.attachments = set;
    /* Solved after the material, like pins. */
    body.constraints.append(std::move(created));
  }

  /* A body attached to itself skips the faces near each point along its own edges, so that a
   * point attaches to a fold or to another piece, never to the surface around it. A clasp joins
   * the two ends of one strand, which are far apart along it. */
  const bool self = &target == &body;
  const double near_radius = 2.0 * max_distance;
  Array<Vector<int>> neighbors;
  Array<double> near_distances;
  Array<int> near_mark;
  if (self) {
    neighbors = body_neighbors(body, faces);
    near_distances.reinitialize(body.points.size());
    near_mark = Array<int>(body.points.size(), -1);
  }
  NearestSearch search{sim.rest, faces, 0, near_mark, int(body.points.start())};
  Set<int> pinned;
  pinned.add_multiple(body.pins);
  const int first = set->attachments.size();
  const int first_pivot = world.pivots.size();
  const int first_slider = world.sliders.size();
  int attached = 0;
  for (const int index : points.index_range()) {
    const int point = points[index];
    search.point = point;
    if (self) {
      mark_near(sim.rest,
                neighbors,
                int(body.points.start()),
                point,
                near_radius,
                near_distances,
                near_mark);
    }
    const float3 co(sim.rest[point]);
    BVHTreeNearest nearest;
    nearest.index = -1;
    nearest.dist_sq = float(max_distance * max_distance);
    BLI_bvhtree_find_nearest(tree.get(), co, &nearest, nearest_face, &search);
    if (nearest.index == -1) {
      continue;
    }
    const int3 &face = faces[nearest.index];
    const double3 w = closest_weights(
        sim.rest[point], sim.rest[face.x], sim.rest[face.y], sim.rest[face.z]);
    const double3 closest = sim.rest[face.x] * w.x + sim.rest[face.y] * w.y +
                            sim.rest[face.z] * w.z;
    /* Points that touch the surface at rest are held onto it. */
    double rest_length = math::length(sim.rest[point] - closest);
    if (rest_length < 1e-6) {
      rest_length = 0.0;
    }
    if (preview) {
      preview->append({point, face, w});
    }
    attached++;
    if (!bend_weights.is_empty()) {
      if (strength > 0) {
        if (rest_length == 0) {
          set->attachments.append({point, {face.x, face.y, face.z}, w, 0, strength});
        }
        else {
          double3 frame[3];
          triangle_frame(sim.rest[face.x], sim.rest[face.y], sim.rest[face.z], frame);
          const double3 dir = (sim.rest[point] - closest) / rest_length;
          const double3 local(
              math::dot(dir, frame[0]), math::dot(dir, frame[1]), math::dot(dir, frame[2]));
          world.pivots.append({point,
                               target_body,
                               face,
                               w,
                               local,
                               rest_length,
                               strength,
                               bend_weights[index].x,
                               bend_weights[index].y});
        }
      }
      continue;
    }
    if (slide) {
      const float freedom = slide->weights[index].x;
      const float settle = slide->weights[index].y;
      if (!patch.enabled() && freedom == 0.0 && embed(world, pinned, point, face, w)) {
        continue;
      }
      const double3 normal = math::normalize(
          math::cross(sim.rest[face.y] - sim.rest[face.x], sim.rest[face.z] - sim.rest[face.x]));
      const double frequency = freedom > 0 ? slide->frequency / std::sqrt(freedom) : 0;
      const double gap = math::dot(sim.rest[point] - closest, normal);
      if (preview) {
        preview->last().slider = int(world.sliders.size());
      }
      world.sliders.append({point, surface, target_body, {nearest.index, w}, gap,
                            frequency, settle, freedom > 0 ? slide->smoothing : 0.0});
      continue;
    }
    if (!patch.enabled() && strength >= 1.0 && embed(world, pinned, point, face, w)) {
      continue;
    }
    set->attachments.append({point, {face.x, face.y, face.z}, w, rest_length, strength});
  }
  if (patch.enabled()) {
    Vector<int> matched;
    auto links = set->attachments.as_mutable_span().drop_front(first);
    auto pivots = world.pivots.as_mutable_span().drop_front(first_pivot);
    for (const Attachment &link : links) {
      matched.append(link.point);
    }
    for (const PivotAttachment &pivot : pivots) {
      matched.append(pivot.point);
    }
    auto sliders = world.sliders.as_mutable_span().drop_front(first_slider);
    for (const auto &slider : sliders) {
      matched.append(slider.point);
    }
    const Array<double> shares = patch_shares(sim, body, matched, patch.falloff);
    int i = 0;
    for (Attachment &link : links) {
      link.binding.assign(patch, shares[i++]);
    }
    for (PivotAttachment &pivot : pivots) {
      pivot.binding.assign(patch, shares[i++]);
    }
    for (auto &slider : sliders) {
      slider.binding.assign(patch, shares[i++]);
    }
    set->has_patch |= !links.is_empty();
  }
  set->update_coloring();
  return attached;
}

}  // namespace blender::xpbd
