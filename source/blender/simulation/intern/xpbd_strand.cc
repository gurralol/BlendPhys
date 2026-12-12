/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup sim
 *
 * Strands: stretching along edges and bending at the points where two edges meet, solved one
 * chain at a time as a banded linear system.
 */

#include <algorithm>
#include <numbers>

#include "BLI_map.hh"
#include "BLI_set.hh"
#include "BLI_math_vector.hh"

#include "SIM_xpbd_world.hh"

namespace blender::xpbd {

static bool is_edge(const int constraint)
{
  return constraint >= 0;
}

static int bend_index(const int constraint)
{
  return -1 - constraint;
}

void StrandSet::update_chains()
{
  /* The edges at each point. */
  Map<int, Vector<int>> point_edges;
  for (const int i : this->edges.index_range()) {
    const int2 &vertices = this->edges[i].vertices;
    point_edges.lookup_or_add_default(vertices.x).append(i);
    point_edges.lookup_or_add_default(vertices.y).append(i);
  }
  Map<int, int> bend_at;
  for (const int i : this->bends.index_range()) {
    bend_at.add(this->bends[i].vertices[2], i);
  }
  Vector<int> points;
  for (const auto item : point_edges.items()) {
    points.append(item.key);
  }
  /* Visit points in order for a stable result. */
  std::sort(points.begin(), points.end());

  this->rods.clear();
  this->chain_constraints.clear();
  this->chain_offsets = {0};
  this->loop_closures.clear();
  Vector<int> chain_ends;
  Array<bool> visited(this->edges.size(), false);
  const auto other_end = [&](const int edge, const int point) {
    const int2 &vertices = this->edges[edge].vertices;
    return vertices.x == point ? vertices.y : vertices.x;
  };
  /* Follow the edges from \a start through points where exactly two edges meet. */
  const auto walk = [&](const int start, const int first_edge, Vector<int> &r_points,
                        Vector<int> &r_edges) {
    r_points = {start};
    r_edges.clear();
    int point = start;
    int edge = first_edge;
    while (true) {
      visited[edge] = true;
      r_edges.append(edge);
      point = other_end(edge, point);
      r_points.append(point);
      const Span<int> next_edges = point_edges.lookup(point);
      if (point == start || next_edges.size() != 2) {
        return;
      }
      edge = next_edges[0] == edge ? next_edges[1] : next_edges[0];
      if (visited[edge]) {
        return;
      }
    }
  };
  const auto add_bend = [&](Vector<int> &r_constraints, const int point) {
    if (const int *bend = bend_at.lookup_ptr(point)) {
      r_constraints.append(-1 - *bend);
    }
  };

  Vector<int> chain_points;
  Vector<int> chain_edges;
  /* Chains from each end or branch point. */
  for (const int point : points) {
    if (point_edges.lookup(point).size() == 2) {
      continue;
    }
    for (const int edge : point_edges.lookup(point)) {
      if (visited[edge]) {
        continue;
      }
      walk(point, edge, chain_points, chain_edges);
      const bool rod = oriented && chain_points.first() != chain_points.last();
      if (rod) {
        RodChain chain{};
        chain.points = chain_points;
        for (const int index : chain_edges) {
          RodSegment segment{};
          segment.edge = index;
          chain.segments.append(segment);
        }
        rods.append(std::move(chain));
      }
      for (const int i : chain_edges.index_range()) {
        this->chain_constraints.append(chain_edges[i]);
        if (!rod && i + 1 < chain_edges.size()) {
          add_bend(this->chain_constraints, chain_points[i + 1]);
        }
      }
      this->chain_offsets.append(this->chain_constraints.size());
      chain_ends.extend({chain_points.first(), chain_points.last()});
    }
  }
  /* What is left are loops, where every point has two edges. Cut each open at its first point. */
  for (const int point : points) {
    for (const int edge : point_edges.lookup(point)) {
      if (visited[edge]) {
        continue;
      }
      walk(point, edge, chain_points, chain_edges);
      const int last = chain_edges.size() - 1;
      for (const int i : IndexRange(last)) {
        this->chain_constraints.append(chain_edges[i]);
        if (i + 1 < last) {
          add_bend(this->chain_constraints, chain_points[i + 1]);
        }
      }
      this->chain_offsets.append(this->chain_constraints.size());
      chain_ends.extend({point, point});
      this->loop_closures.append(chain_edges[last]);
      if (last > 0) {
        add_bend(this->loop_closures, chain_points[last]);
      }
      add_bend(this->loop_closures, point);
    }
  }
  this->chain_coloring = color_constraints(chain_ends, 2);

  Array<int> closure_points(this->loop_closures.size() * 3);
  for (const int i : this->loop_closures.index_range()) {
    const int constraint = this->loop_closures[i];
    if (is_edge(constraint)) {
      const int2 &vertices = this->edges[constraint].vertices;
      closure_points[i * 3] = vertices.x;
      closure_points[i * 3 + 1] = vertices.y;
      closure_points[i * 3 + 2] = vertices.y;
    }
    else {
      const int3 &vertices = this->bends[bend_index(constraint)].vertices;
      closure_points[i * 3] = vertices.x;
      closure_points[i * 3 + 1] = vertices.y;
      closure_points[i * 3 + 2] = vertices.z;
    }
  }
  this->closure_coloring = color_constraints(closure_points, 3);
}

void StrandSet::begin_substep()
{
  for (StrandEdge &edge : this->edges) {
    edge.lambda = 0.0;
  }
  for (StrandBend &bend : this->bends) {
    bend.lambda = double3(0);
  }
}

static void solve_stretch(Particles &sim, StrandEdge &edge, const double inv_dt2)
{
  const int a = edge.vertices[0];
  const int b = edge.vertices[1];
  const double3 delta = sim.positions[a] - sim.positions[b];
  const double length = math::length(delta);
  const double weight = sim.inverse_masses[a] + sim.inverse_masses[b];
  if (length == 0.0 || weight == 0.0) {
    return;
  }
  const double alpha = edge.compliance * inv_dt2;
  const double step = -(length - edge.rest_length + alpha * edge.lambda) / (weight + alpha);
  edge.lambda += step;
  const double3 direction = delta / length;
  sim.positions[a] += direction * (step * sim.inverse_masses[a]);
  sim.positions[b] -= direction * (step * sim.inverse_masses[b]);
}

static void solve_bend(Particles &sim, StrandBend &bend, const double inv_dt2)
{
  const int b0 = bend.vertices[0];
  const int b1 = bend.vertices[1];
  const int v = bend.vertices[2];
  const double3 centroid = (sim.positions[b0] + sim.positions[b1] + sim.positions[v]) / 3.0;
  const double3 offset = sim.positions[v] - centroid;
  /* The gradient is 2/3 for the point and -1/3 for each neighbor. */
  const double weight = (4.0 * sim.inverse_masses[v] + sim.inverse_masses[b0] +
                         sim.inverse_masses[b1]) /
                        9.0;
  if (weight == 0.0) {
    return;
  }
  const double alpha = bend.compliance * inv_dt2;
  double3 correction;
  if (bend.rest_height <= 0.0) {
    /* A straight strand: a vector constraint, smooth where the strand is straight. */
    correction = -(offset + alpha * bend.lambda) / (weight + alpha);
    bend.lambda += correction;
  }
  else {
    const double height = math::length(offset);
    if (height == 0.0) {
      return;
    }
    const double step = -(height - bend.rest_height + alpha * bend.lambda.x) / (weight + alpha);
    bend.lambda.x += step;
    correction = offset / height * step;
  }
  sim.positions[v] += correction * (2.0 / 3.0 * sim.inverse_masses[v]);
  sim.positions[b0] -= correction * (1.0 / 3.0 * sim.inverse_masses[b0]);
  sim.positions[b1] -= correction * (1.0 / 3.0 * sim.inverse_masses[b1]);
}

/** One constraint of a chain, linearized at the current positions. */
struct ChainRow {
  /** Up to three points, and the gradient of each of up to three rows at each point. */
  std::array<int, 3> points;
  int points_num;
  int rows;
  int first_row;
  std::array<std::array<double3, 3>, 3> gradient;
  std::array<double, 3> value;
  /** Unit vectors whose accumulated multiplier the rows of a straight bend hold. */
  std::array<double3, 2> axes;
  double alpha;
};

/**
 * Two rows of a chain couple when their constraints share a point. Along a chain of edges and
 * bends in order, that happens for constraints up to four apart.
 */
constexpr int chain_reach = 4;

static ChainRow linearize(const Particles &sim,
                          const StrandSet &set,
                          const int constraint,
                          const double inv_dt2)
{
  ChainRow row{};
  for (std::array<double3, 3> &gradient : row.gradient) {
    gradient.fill(double3(0));
  }
  row.value.fill(0.0);
  if (is_edge(constraint)) {
    const StrandEdge &edge = set.edges[constraint];
    const int a = edge.vertices[0];
    const int b = edge.vertices[1];
    row.points = {a, b, b};
    row.points_num = 2;
    row.rows = 1;
    row.alpha = edge.compliance * inv_dt2;
    for (const StrandSet::Route &route : set.routes) {
      const bool forward = route.edge == edge.vertices;
      if (!forward && route.edge != int2(b, a)) {
        continue;
      }
      const double3 left = sim.positions[a] - (forward ? route.first : route.last);
      const double3 right = sim.positions[b] - (forward ? route.last : route.first);
      row.gradient[0] = {math::normalize(left), math::normalize(right), double3(0)};
      row.value[0] = math::length(left) + route.interior_length + math::length(right) - edge.rest_length;
      return row;
    }
    const double3 delta = sim.positions[a] - sim.positions[b];
    const double length = math::length(delta);
    if (length > 0.0) {
      const double3 direction = delta / length;
      row.gradient[0] = {direction, -direction, double3(0)};
      row.value[0] = length - edge.rest_length;
    }
    return row;
  }
  const StrandBend &bend = set.bends[bend_index(constraint)];
  const int b0 = bend.vertices[0];
  const int b1 = bend.vertices[1];
  const int v = bend.vertices[2];
  /* The eyelet is a free hinge. Do not straighten its two legs across the guide. */
  for (const StrandSet::Route &route : set.routes) {
    if (v == route.edge.x || v == route.edge.y) {
      return row;
    }
  }
  row.points = {v, b0, b1};
  row.points_num = 3;
  row.alpha = bend.compliance * inv_dt2;
  const double3 offset = sim.positions[v] -
                         (sim.positions[b0] + sim.positions[b1] + sim.positions[v]) / 3.0;
  if (bend.rest_height <= 0.0) {
    /* Along the strand, the offset is what the stretch of the two edges already holds, which
     * would make the system singular. Only hold it across the strand. */
    row.rows = 2;
    const double3 tangent = sim.positions[b1] - sim.positions[b0];
    if (math::is_zero(tangent)) {
      row.rows = 0;
      return row;
    }
    const double3 along = math::normalize(tangent);
    row.axes[0] = math::normalize(math::orthogonal(along));
    row.axes[1] = math::cross(along, row.axes[0]);
    for (const int r : IndexRange(2)) {
      row.gradient[r] = {row.axes[r] * (2.0 / 3.0), row.axes[r] * (-1.0 / 3.0),
                         row.axes[r] * (-1.0 / 3.0)};
      row.value[r] = math::dot(offset, row.axes[r]);
    }
    return row;
  }
  row.rows = 1;
  const double height = math::length(offset);
  if (height > 0.0) {
    const double3 direction = offset / height;
    row.gradient[0] = {direction * (2.0 / 3.0), direction * (-1.0 / 3.0),
                       direction * (-1.0 / 3.0)};
    row.value[0] = height - bend.rest_height;
  }
  return row;
}

static double row_lambda(const StrandSet &set,
                         const int constraint,
                         const ChainRow &row,
                         const int r)
{
  if (is_edge(constraint)) {
    return set.edges[constraint].lambda;
  }
  const StrandBend &bend = set.bends[bend_index(constraint)];
  return row.rows == 2 ? math::dot(bend.lambda, row.axes[r]) : bend.lambda.x;
}

static void add_lambda(StrandSet &set, const int constraint, const ChainRow &row, const int r,
                       const double step)
{
  if (is_edge(constraint)) {
    set.edges[constraint].lambda += step;
    return;
  }
  StrandBend &bend = set.bends[bend_index(constraint)];
  if (row.rows == 2) {
    bend.lambda += row.axes[r] * step;
  }
  else {
    bend.lambda.x += step;
  }
}

/**
 * Solve every constraint of one chain at once: (J W J^T + alpha) dlambda = -C - alpha lambda,
 * then move the points by W J^T dlambda. The matrix is banded, so a banded Cholesky
 * factorization solves it in time linear in the chain's length.
 */
static void solve_chain(Particles &sim,
                        StrandSet &set,
                        const Span<int> constraints,
                        const double inv_dt2)
{
  const int count = int(constraints.size());
  Array<ChainRow, 32> rows(count);
  int rows_num = 0;
  for (const int k : IndexRange(count)) {
    rows[k] = linearize(sim, set, constraints[k], inv_dt2);
    rows[k].first_row = rows_num;
    rows_num += rows[k].rows;
  }
  if (rows_num == 0) {
    return;
  }
  const auto shares_point = [](const ChainRow &a, const ChainRow &b) {
    for (const int i : IndexRange(a.points_num)) {
      for (const int j : IndexRange(b.points_num)) {
        if (a.points[i] == b.points[j]) {
          return true;
        }
      }
    }
    return false;
  };
  int band = 0;
  for (const int k : IndexRange(count)) {
    band = std::max(band, rows[k].rows - 1);
    for (int other = k + 1; other < std::min(count, k + 1 + chain_reach); other++) {
      if (rows[k].rows > 0 && rows[other].rows > 0 && shares_point(rows[k], rows[other])) {
        band = std::max(band, rows[other].first_row + rows[other].rows - 1 - rows[k].first_row);
      }
    }
  }
  const int width = band + 1;
  /* The lower band: entry (i, j) for i - band <= j <= i. */
  Array<double, 1024> lower(rows_num * width, 0.0);
  const auto at = [&](const int i, const int j) -> double & {
    return lower[i * width + (i - j)];
  };
  Array<double, 128> solution(rows_num);

  for (const int k : IndexRange(count)) {
    const ChainRow &row = rows[k];
    for (int other = k; other < std::min(count, k + 1 + chain_reach); other++) {
      const ChainRow &next = rows[other];
      for (const int i : IndexRange(row.points_num)) {
        for (const int j : IndexRange(next.points_num)) {
          const int point = row.points[i];
          if (point != next.points[j] || sim.inverse_masses[point] == 0.0) {
            continue;
          }
          const double weight = sim.inverse_masses[point];
          for (const int a : IndexRange(row.rows)) {
            for (const int b : IndexRange(next.rows)) {
              const int r = next.first_row + b;
              const int c = row.first_row + a;
              if (r >= c) {
                at(r, c) += weight * math::dot(row.gradient[a][i], next.gradient[b][j]);
              }
            }
          }
        }
      }
    }
    for (const int a : IndexRange(row.rows)) {
      const int r = row.first_row + a;
      at(r, r) += row.alpha;
      solution[r] = -row.value[a] - row.alpha * row_lambda(set, constraints[k], row, a);
      if (!(at(r, r) > 0.0)) {
        /* No movable point and no compliance: leave the row alone. */
        at(r, r) = 1.0;
        solution[r] = 0.0;
      }
    }
  }

  /* Factor in place into L L^T. */
  for (const int i : IndexRange(rows_num)) {
    const int first = std::max(0, i - band);
    for (int j = first; j <= i; j++) {
      double sum = at(i, j);
      for (int k = first; k < j; k++) {
        sum -= at(i, k) * at(j, k);
      }
      if (i == j) {
        at(i, i) = std::sqrt(std::max(sum, 1e-300));
      }
      else {
        at(i, j) = sum / at(j, j);
      }
    }
  }
  /* Solve L y = b, then L^T x = y. */
  for (const int i : IndexRange(rows_num)) {
    double sum = solution[i];
    for (int k = std::max(0, i - band); k < i; k++) {
      sum -= at(i, k) * solution[k];
    }
    solution[i] = sum / at(i, i);
  }
  for (int i = rows_num - 1; i >= 0; i--) {
    double sum = solution[i];
    for (int k = i + 1; k <= std::min(rows_num - 1, i + band); k++) {
      sum -= at(k, i) * solution[k];
    }
    solution[i] = sum / at(i, i);
  }

  for (const int k : IndexRange(count)) {
    const ChainRow &row = rows[k];
    for (const int a : IndexRange(row.rows)) {
      const double step = solution[row.first_row + a];
      add_lambda(set, constraints[k], row, a, step);
      for (const int i : IndexRange(row.points_num)) {
        const int point = row.points[i];
        sim.positions[point] += row.gradient[a][i] * (step * sim.inverse_masses[point]);
      }
    }
  }
}

/* Minimal rotation taking one tangent onto the next. At an exact reversal
 * choose the first director as the axis of the half turn. */
static double3 transport_axis(const double3 &x, const double3 &a, const double3 &b)
{
  const double denominator = 1.0 + math::dot(a, b);
  const double3 y = denominator > 1e-10 ? x - (a + b) * (math::dot(x, b) / denominator) : x;
  return math::normalize(y - b * math::dot(y, b));
}

static double3 initial_axis(const double3 &t)
{
  const double3 seed = std::abs(t.x) < 0.95 ? double3(1, 0, 0) : double3(0, 1, 0);
  return math::normalize(seed - t * math::dot(seed, t));
}

void StrandSet::build_rods(Particles &sim, const Body &body)
{
  const StrandSettings &s = body.settings.strand;
  const Set<int> pinned(body.pins.as_span());
  for (RodChain &chain : rods) {
    Vector<int> &p = chain.points;
    if (!pinned.contains(p.first()) && pinned.contains(p.last())) {
      std::reverse(p.begin(), p.end());
      std::reverse(chain.segments.begin(), chain.segments.end());
    }
    const double3 first = sim.rest[p[1]] - sim.rest[p[0]];
    chain.tangent = math::normalize(first);
    chain.normal = initial_axis(chain.tangent);
    chain.spin_start = spin.size();
    double length = 0.0;
    for (RodSegment &seg : chain.segments) {
      seg.length = edges[seg.edge].rest_length;
      length += seg.length;
      spin.append(double2(0));
    }
    double3 t = chain.tangent, n = chain.normal;
    double arc = 0.0;
    for (const int j : chain.segments.index_range()) {
      RodSegment &seg = chain.segments[j];
      const double u = (arc + 0.5 * seg.length) / length;
      arc += seg.length;
      const double r = std::lerp(1.0, s.tip_ratio, u);
      const double area = r * r;
      const double inertia = area * area;
      const double mass = s.density * seg.length;
      const double change = 0.5 * mass * (area - 1.0);
      sim.inverse_masses[p[j]] += change;
      sim.inverse_masses[p[j + 1]] += change;
      edges[seg.edge].compliance /= area;
      const double radius = std::max(s.radius, 1e-5) * r;
      seg.inv_inertia = j ? 2.0 / (mass * area * radius * radius) : 0.0;
      if (!j) {
        continue;
      }
      const double3 next = math::normalize(sim.rest[p[j + 1]] - sim.rest[p[j]]);
      const double3 mid = math::normalize(t + next);
      const double3 x = transport_axis(n, t, mid);
      seg.rest_bend = double2(math::dot(next - t, x), math::dot(next - t, math::cross(mid, x)));
      n = transport_axis(n, t, next);
      t = next;
      const double l = 0.5 * (seg.length + chain.segments[j - 1].length);
      const double ends = chain.segments.first().length + chain.segments.last().length;
      seg.fraction = l / (length - 0.5 * ends);
      seg.twist_compliance = s.torsion * l / inertia;
      const double root = std::lerp(1.0, s.root_scale, (1.0 - u) * (1.0 - u));
      const double bend = s.bending_compliance * l / (root * inertia);
      seg.bend_compliance = double2(bend, bend / s.cross_scale);
    }
  }
  if (s.clumping > 0) {
    for (const int i : rods.index_range()) {
      const int leader = i - i % s.clump_size;
      if (leader == i) {
        continue;
      }
      const auto &guide = rods[leader].points;
      const auto &follower = rods[i].points;
      for (int j = 1; j < follower.size(); j++) {
        const double u = double(j) / (follower.size() - 1);
        const int a = follower[j], b = guide[int(std::round(u * (guide.size() - 1)))];
        const double distance = math::distance(sim.rest[a], sim.rest[b]);
        clumps.append({a, b, distance * (1.0 - s.clumping * u * u)});
      }
    }
  }
}

void StrandSet::predict_spin(const double dt, const double roll, const double twist)
{
  rest_twist = twist;
  for (RodChain &chain : rods) {
    for (const int j : chain.segments.index_range()) {
      RodSegment &seg = chain.segments[j];
      double2 &state = spin[chain.spin_start + j];
      seg.start_angle = state.x;
      state.x = j == 0 ? roll : state.x + dt * state.y;
      seg.twist_lambda = 0.0;
      seg.bend_lambda = double2(0);
    }
  }
  for (GuideLink &link : clumps) {
    link.lambda = 0.0;
  }
}

void StrandSet::finish_spin(const double dt, const double damping)
{
  const double decay = std::exp(-dt * damping);
  for (const RodChain &chain : rods) {
    for (const int j : chain.segments.index_range()) {
      double2 &state = spin[chain.spin_start + j];
      state.y = decay * (state.x - chain.segments[j].start_angle) / dt;
    }
  }
}

void StrandSet::solve_rods(Particles &sim, const double inv_dt2)
{
  for (RodChain &chain : rods) {
    const auto &p = chain.points;
    double3 t = math::normalize(sim.positions[p[1]] - sim.positions[p[0]]);
    double3 n = transport_axis(chain.normal, chain.tangent, t);
    for (int j = 1; j < chain.segments.size(); j++) {
      RodSegment &seg = chain.segments[j];
      const RodSegment &prev = chain.segments[j - 1];
      double &left = spin[chain.spin_start + j - 1].x;
      double &right = spin[chain.spin_start + j].x;
      const double alpha = seg.twist_compliance * inv_dt2;
      const double twist = right - left - rest_twist * seg.fraction;
      const double delta = -(twist + alpha * seg.twist_lambda) /
                           (prev.inv_inertia + seg.inv_inertia + alpha);
      seg.twist_lambda += delta;
      left -= prev.inv_inertia * delta;
      right += seg.inv_inertia * delta;

      const int a = p[j - 1], b = p[j], c = p[j + 1];
      const double3 e = sim.positions[b] - sim.positions[a];
      const double3 f = sim.positions[c] - sim.positions[b];
      const double le = math::length(e), lf = math::length(f);
      if (le <= 1e-12 || lf <= 1e-12) {
        continue;
      }
      const double3 u = e / le, v = f / lf;
      const double3 mid = math::normalize(u + v);
      const double3 x = transport_axis(n, t, mid);
      const double3 y = math::cross(mid, x);
      n = transport_axis(n, t, v);
      t = v;
      for (const int k : IndexRange(2)) {
        const double phi = 0.5 * (left + right) + k * std::numbers::pi / 2.0;
        const double3 d = x * std::cos(phi) + y * std::sin(phi);
        const double angular = 0.5 * math::dot(v - u, math::cross(mid, d));
        const double strain = math::dot(v - u, d) - seg.rest_bend[k];
        const double3 ga = (d - u * math::dot(u, d)) / le;
        const double3 gc = (d - v * math::dot(v, d)) / lf;
        const double3 gb = -ga - gc;
        const auto w = sim.inverse_masses.as_span();
        const double weight = w[a] * math::length_squared(ga) + w[b] * math::length_squared(gb) +
                              w[c] * math::length_squared(gc) +
                              (prev.inv_inertia + seg.inv_inertia) * angular * angular;
        const double compliance = seg.bend_compliance[k] * inv_dt2;
        if (weight + compliance <= 0.0) {
          continue;
        }
        const double dl = -(strain + compliance * seg.bend_lambda[k]) / (weight + compliance);
        seg.bend_lambda[k] += dl;
        sim.positions[a] += ga * (w[a] * dl);
        sim.positions[b] += gb * (w[b] * dl);
        sim.positions[c] += gc * (w[c] * dl);
        left += prev.inv_inertia * angular * dl;
        right += seg.inv_inertia * angular * dl;
      }
    }
  }
  for (GuideLink &link : clumps) {
    const double3 line = sim.positions[link.a] - sim.positions[link.b];
    const double length = math::length(line);
    if (length <= 1e-12) {
      continue;
    }
    const double wa = sim.inverse_masses[link.a], wb = sim.inverse_masses[link.b];
    const double alpha = 0.001 * inv_dt2;
    const double dl = -(length - link.target + alpha * link.lambda) / (wa + wb + alpha);
    const double next = std::min(0.0, link.lambda + dl);
    const double3 change = line * ((next - link.lambda) / length);
    link.lambda = next;
    sim.positions[link.a] += wa * change;
    sim.positions[link.b] -= wb * change;
  }
}

void StrandSet::solve(Particles &particles, const double inverse_dt_squared)
{
  this->chain_coloring.for_each([&](const int chain) {
    const IndexRange range = IndexRange::from_begin_end(this->chain_offsets[chain],
                                                        this->chain_offsets[chain + 1]);
    solve_chain(particles, *this, this->chain_constraints.as_span().slice(range), inverse_dt_squared);
  });
  if (!rods.is_empty()) {
    solve_rods(particles, inverse_dt_squared);
  }
  this->closure_coloring.for_each([&](const int i) {
    const int constraint = this->loop_closures[i];
    if (is_edge(constraint)) {
      solve_stretch(particles, this->edges[constraint], inverse_dt_squared);
    }
    else {
      solve_bend(particles, this->bends[bend_index(constraint)], inverse_dt_squared);
    }
  });
}

}  // namespace blender::xpbd
