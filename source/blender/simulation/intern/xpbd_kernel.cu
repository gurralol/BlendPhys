/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "xpbd_cuda_material.hh"
#include "xpbd_material_response.hh"

/* Packed triples match the contiguous xyz storage of the solver's double3 arrays. */
extern "C" __global__ void xpbd_predict(double *positions,
                                        double *velocities,
                                        const double *inverse_masses,
                                        const CudaParticleSettings *settings,
                                        const int count,
                                        const double gx,
                                        const double gy,
                                        const double gz,
                                        const double dt)
{
  const int vertex = blockIdx.x * blockDim.x + threadIdx.x;
  if (vertex >= count) {
    return;
  }
  const double gravity[3] = {gx, gy, gz};
  for (int axis = 0; axis < 3; axis++) {
    const size_t i = size_t(vertex) * 3 + axis;
    if (inverse_masses[vertex] != 0.0) {
      velocities[i] += gravity[axis] * dt;
      positions[i] += velocities[i] * dt;
    }
    if (settings[vertex].pin_strength >= 1.0) {
      positions[i] = settings[vertex].target[axis];
    }
  }
}

namespace {

using Vec = CudaVec;

__device__ Vec operator+(Vec a, Vec b)
{
  return {a.x + b.x, a.y + b.y, a.z + b.z};
}

__device__ Vec operator-(Vec a, Vec b)
{
  return {a.x - b.x, a.y - b.y, a.z - b.z};
}

__device__ Vec operator*(Vec a, double s)
{
  return {a.x * s, a.y * s, a.z * s};
}

__device__ double dot(Vec a, Vec b)
{
  return a.x * b.x + a.y * b.y + a.z * b.z;
}

__device__ Vec cross(Vec a, Vec b)
{
  return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

__device__ Vec combine(const Vec columns[3], double x, double y, double z)
{
  return columns[0] * x + columns[1] * y + columns[2] * z;
}

__device__ void project(Vec positions[4],
                        const double masses[4],
                        const Vec gradient[3],
                        double value,
                        double alpha,
                        double &lambda)
{
  const Vec gradients[4] = {
      (gradient[0] + gradient[1] + gradient[2]) * -1.0, gradient[0], gradient[1], gradient[2]};
  double divisor = alpha;
  for (int i = 0; i < 4; i++) {
    divisor += masses[i] * dot(gradients[i], gradients[i]);
  }
  if (divisor == 0.0) {
    return;
  }
  const double step = -(value + alpha * lambda) / divisor;
  lambda += step;
  for (int i = 0; i < 4; i++) {
    positions[i] = positions[i] + gradients[i] * (step * masses[i]);
  }
}

__device__ void solve_cell(Vec *world,
                           const Vec *previous,
                           const double *inverse_masses,
                           CudaTetrahedron &tet,
                           double contraction,
                           double inv_dt2,
                           bool reset)
{
  Vec p[4];
  double masses[4];
  for (int i = 0; i < 4; i++) {
    p[i] = world[tet.vertices[i]];
    masses[i] = inverse_masses[tet.vertices[i]];
  }
  if (reset) {
    tet.shear_lambda = tet.volume_lambda = tet.fiber_lambda = 0.0;
  }
  const Vec rest_edges[3] = {p[1] - p[0], p[2] - p[0], p[3] - p[0]};
  Vec deformation[3];
  for (int j = 0; j < 3; j++) {
    const double *r = tet.rest_inverse[j];
    deformation[j] = combine(rest_edges, r[0], r[1], r[2]);
  }
  double strain[3][3];
  for (int j = 0; j < 3; j++) {
    for (int k = 0; k < 3; k++) {
      strain[j][k] = dot(deformation[k], deformation[j]);
    }
  }
  const double mean = (strain[0][0] + strain[1][1] + strain[2][2]) / 3.0;
  Vec stress[3];
  double squared = 0.0;
  for (int j = 0; j < 3; j++) {
    strain[j][j] -= mean;
    const double *s = strain[j];
    squared += s[0] * s[0] + s[1] * s[1] + s[2] * s[2];
    stress[j] = combine(deformation, s[0], s[1], s[2]);
  }
  const double shear = sqrt(squared);
  Vec gradient[3];
  if (shear > 1e-12) {
    const auto response = blender::xpbd::material::shear(shear);
    for (int j = 0; j < 3; j++) {
      gradient[j] =
          combine(stress, tet.rest_inverse[0][j], tet.rest_inverse[1][j], tet.rest_inverse[2][j]) *
          (2.0 * response.slope / shear);
    }
    project(p, masses, gradient, response.value, tet.shear_compliance * inv_dt2, tet.shear_lambda);
  }
  if (tet.fiber_compliance > 0.0) {
    const Vec edges[3] = {p[1] - p[0], p[2] - p[0], p[3] - p[0]};
    const Vec axis = combine(edges, tet.fiber[0], tet.fiber[1], tet.fiber[2]);
    const double length = sqrt(dot(axis, axis));
    if (length > 1e-12) {
      const Vec n = axis * (1.0 / length);
      for (int j = 0; j < 3; j++) {
        gradient[j] = n * tet.fiber[j];
      }
      project(p,
              masses,
              gradient,
              length - (1.0 - contraction),
              tet.fiber_compliance * inv_dt2,
              tet.fiber_lambda);
    }
  }
  const Vec e[3] = {p[1] - p[0], p[2] - p[0], p[3] - p[0]};
  for (int j = 0; j < 3; j++) {
    gradient[j] = cross(e[(j + 1) % 3], e[(j + 2) % 3]) * tet.inverse_rest_determinant;
  }
  const Vec a = previous[tet.vertices[0]];
  const double before = dot(previous[tet.vertices[1]] - a,
                            cross(previous[tet.vertices[2]] - a, previous[tet.vertices[3]] - a)) *
                        tet.inverse_rest_determinant;
  const auto bulk = blender::xpbd::material::volume(dot(e[0], gradient[0]));
  const double gamma = blender::xpbd::material::damping(
      tet.volume_compliance, tet.inverse_rest_determinant, inv_dt2);
  const double delta = bulk.value - blender::xpbd::material::volume(before).value;
  for (int j = 0; j < 3; j++) {
    gradient[j] = gradient[j] * bulk.slope;
  }
  project(p,
          masses,
          gradient,
          (bulk.value + gamma * delta) / (1.0 + gamma),
          tet.volume_compliance * inv_dt2 / (1.0 + gamma),
          tet.volume_lambda);
  for (int i = 0; i < 4; i++) {
    world[tet.vertices[i]] = p[i];
  }
}

}  // namespace

namespace {

__device__ void solve_surface(Vec *world,
                              const Vec *previous,
                              const double *masses,
                              CudaSurfaceConstraint &s,
                              double inv_dt2,
                              bool reset,
                              int kind)
{
  if (reset) {
    s.lambda[0] = s.lambda[1] = s.lambda[2] = 0.0;
  }
  Vec p[4];
  double m[4];
  for (int i = 0; i < 4; i++) {
    p[i] = world[s.vertices[i]];
    m[i] = masses[s.vertices[i]];
  }
  if (kind == 4) {
    const Vec e[3] = {p[1] - p[0], p[2] - p[0], p[3] - p[0]};
    const Vec gradient[3] = {
        cross(e[1], e[2]) * s.rest, cross(e[2], e[0]) * s.rest, cross(e[0], e[1]) * s.rest};
    const double ratio = dot(e[0], gradient[0]);
    if (ratio < 0.05) {
      double lambda = 0.0;
      project(p, m, gradient, ratio - 0.05, 0.0, lambda);
      for (int i = 0; i < 4; i++) {
        world[s.vertices[i]] = p[i];
      }
    }
    return;
  }
  if (kind == 3) {
    if (s.compliance <= 0.0) {
      return;
    }
    const double *w = s.weights;
    const Vec delta = p[0] - combine(p + 1, w[0], w[1], w[2]);
    const double weight = m[0] + w[0] * w[0] * m[1] + w[1] * w[1] * m[2] + w[2] * w[2] * m[3];
    if (weight == 0.0) {
      return;
    }
    const double alpha = weight * (1.0 - s.compliance) / s.compliance * (inv_dt2 / 3600.0);
    Vec correction;
    if (s.rest <= 0.0) {
      const Vec lambda{s.lambda[0], s.lambda[1], s.lambda[2]};
      correction = (delta + lambda * alpha) * (-1.0 / (weight + alpha));
      s.lambda[0] += correction.x;
      s.lambda[1] += correction.y;
      s.lambda[2] += correction.z;
    }
    else {
      const double len = sqrt(dot(delta, delta));
      if (len == 0.0) {
        return;
      }
      const double step = -(len - s.rest + alpha * s.lambda[0]) / (weight + alpha);
      s.lambda[0] += step;
      correction = delta * (step / len);
    }
    world[s.vertices[0]] = world[s.vertices[0]] + correction * m[0];
    for (int i = 1; i < 4; i++) {
      /* Edge attachments can repeat a triangle corner. */
      world[s.vertices[i]] = world[s.vertices[i]] - correction * (w[i - 1] * m[i]);
    }
    return;
  }
  const Vec e = p[1] - p[0], ac = p[2] - p[0];
  Vec gradient[3]{};
  double value;
  double compliance = s.compliance;
  if (kind == 1 && s.fabric.warp > 0) {
    m[3] = 0.0;
    const Vec old_e = previous[s.vertices[1]] - previous[s.vertices[0]];
    const Vec old_f = previous[s.vertices[2]] - previous[s.vertices[0]];
    for (int i = 0; i < 3; i++) {
      const Vec ab = p[1] - p[0], f = p[2] - p[0];
      const auto row = blender::xpbd::fabric_row(s.fabric, i);
      const double strain = row.strain(dot(ab, ab), dot(f, f), dot(ab, f));
      const double before = row.strain(dot(old_e, old_e), dot(old_f, old_f), dot(old_e, old_f));
      const auto projection = blender::xpbd::fabric_projection(
          s.fabric, i, strain, before, sqrt(inv_dt2));
      gradient[0] = ab * (2.0 * row.a) + f * row.c;
      gradient[1] = f * (2.0 * row.b) + ab * row.c;
      project(p, m, gradient, projection.value, projection.alpha, s.lambda[i]);
    }
    for (int i = 0; i < 3; i++) {
      world[s.vertices[i]] = p[i];
    }
    return;
  }
  if (kind == 1) {
    const Vec u = e * s.weights[0], v = e * s.weights[1] + ac * s.weights[2];
    const double xx = 0.5 * (dot(u, u) - 1.0), yy = 0.5 * (dot(v, v) - 1.0), xy = 0.5 * dot(u, v);
    /* Triangle rows use the rest slot for the relative shear modulus. */
    const double mean = 0.5 * (xx + yy);
    const double sx = xx + (s.rest - 1.0) * (xx - mean);
    const double sy = yy + (s.rest - 1.0) * (yy - mean);
    const double sxy = xy * s.rest;
    value = sqrt(fmax(0.0, xx * sx + yy * sy + 2.0 * xy * sxy));
    if (value <= 1e-12) {
      return;
    }
    const Vec du = (u * sx + v * sxy) * (1.0 / value);
    const Vec dv = (u * sxy + v * sy) * (1.0 / value);
    gradient[0] = du * s.weights[0] + dv * s.weights[1];
    gradient[1] = dv * s.weights[2];
    m[3] = 0.0;
  }
  else {
    const Vec ad = p[3] - p[0], n1 = cross(e, ac), n2 = cross(ad, e);
    const double l2 = dot(e, e), n1_sq = dot(n1, n1), n2_sq = dot(n2, n2);
    if (l2 == 0.0 || n1_sq == 0.0 || n2_sq == 0.0) {
      return;
    }
    const double length = sqrt(l2);
    const double angle = atan2(dot(e * (1.0 / length), cross(n1, n2)), dot(n1, n2));
    value = remainder(angle - s.rest, 6.2831853071795864769);
    if (s.weights[0] > 0.0) {
      const Vec a = previous[s.vertices[0]], old_e = previous[s.vertices[1]] - a;
      const Vec f = cross(old_e, previous[s.vertices[2]] - a);
      const Vec g = cross(previous[s.vertices[3]] - a, old_e);
      if (dot(f, f) > 0 && dot(g, g) > 0) {
        const double before = atan2(dot(old_e, cross(f, g)) / sqrt(dot(old_e, old_e)), dot(f, g));
        const double gamma = s.weights[0] * sqrt(inv_dt2);
        value = (value + gamma * remainder(angle - before, 6.2831853071795864769)) /
                (1.0 + gamma);
        compliance /= 1.0 + gamma;
      }
    }
    gradient[1] = n1 * (-length / n1_sq);
    gradient[2] = n2 * (-length / n2_sq);
    gradient[0] = (gradient[1] * dot(ac, e) + gradient[2] * dot(ad, e)) * (-1.0 / l2);
  }
  project(p, m, gradient, value, compliance * inv_dt2, s.lambda[0]);
  for (int i = 0; i < (kind == 1 ? 3 : 4); i++) {
    world[s.vertices[i]] = p[i];
  }
}

}  // namespace

extern "C" __global__ void xpbd_particle_pass(double *positions,
                                              const double *previous,
                                              double *velocities,
                                              const double *masses,
                                              CudaParticleSettings *settings,
                                              int first,
                                              int count,
                                              int operation,
                                              double timestep)
{
  const int lane = blockIdx.x * blockDim.x + threadIdx.x;
  if (lane >= count) {
    return;
  }
  const int vertex = first + lane;
  CudaParticleSettings &s = settings[vertex];
  double *p = positions + size_t(vertex) * 3;
  const double *old = previous + size_t(vertex) * 3;
  if (operation == 0) {
    if (s.pin_strength <= 0.0 || s.pin_strength >= 1.0) {
      return;
    }
    const double w = masses[vertex];
    const double alpha = w * (1.0 - s.pin_strength) / s.pin_strength * (timestep / 3600.0);
    for (int i = 0; i < 3; i++) {
      const double correction = -(p[i] - s.target[i] + alpha * s.pin_lambda[i]) / (w + alpha);
      s.pin_lambda[i] += correction;
      p[i] += w * correction;
    }
  }
  else if (operation == 1) {
    const double depth = s.floor_height - p[2];
    if (!s.use_floor || masses[vertex] == 0.0 || depth <= 0.0) {
      return;
    }
    p[2] = s.floor_height;
    const double x = p[0] - old[0], y = p[1] - old[1];
    const double distance = sqrt(x * x + y * y);
    if (distance > 0) {
      const double factor = fmin(1.0, s.floor_friction * depth / distance);
      p[0] -= x * factor;
      p[1] -= y * factor;
    }
  }
  else {
    for (int i = 0; i < 3; i++) {
      double velocity = (p[i] - old[i]) / timestep;
      if (i == 2 && s.use_floor && p[2] == s.floor_height) {
        velocity = 0.0;
      }
      velocity *= s.velocity_decay;
      if (s.pin_damping != 1.0) {
        velocity = s.target_velocity[i] + (velocity - s.target_velocity[i]) * s.pin_damping;
      }
      velocities[size_t(vertex) * 3 + i] = velocity;
    }
  }
}

extern "C" __global__ void xpbd_embed(Vec *positions,
                                      const double *masses,
                                      CudaEmbedding *links,
                                      const int *offsets,
                                      const int *corners,
                                      int first,
                                      int count,
                                      int carry)
{
  /* The carry pass runs over a range of points, the placing pass over a range of embeddings. */
  const int offset = blockIdx.x * blockDim.x + threadIdx.x;
  if (offset >= count) {
    return;
  }
  const int index = first + offset;
  if (carry) {
    /* Each triangle vertex gathers displacements in the CPU attachment order. An embedded
     * point cannot itself be a triangle corner, so its displacement is stable in this pass. */
    if (offsets[index] == offsets[index + 1]) {
      return;
    }
    Vec position = positions[index];
    for (int i = offsets[index]; i < offsets[index + 1]; i++) {
      const int corner = corners[i];
      const CudaEmbedding &link = links[corner / 3];
      const double weight = masses[link.point];
      if (weight > 0) {
        const Vec placed{link.placed[0], link.placed[1], link.placed[2]};
        position = position + (positions[link.point] - placed) *
                                  (link.weights[corner % 3] * masses[index] / weight);
      }
    }
    positions[index] = position;
    return;
  }
  CudaEmbedding &link = links[index];
  const Vec a = positions[link.corners[0]], b = positions[link.corners[1]],
            c = positions[link.corners[2]];
  Vec placed = a * link.weights[0] + b * link.weights[1] + c * link.weights[2];
  if (link.rotates) {
    const Vec edge = b - a, normal = cross(edge, c - a);
    if (dot(normal, normal) >= 1e-24) {
      const Vec x = edge * (1.0 / sqrt(dot(edge, edge))),
                z = normal * (1.0 / sqrt(dot(normal, normal)));
      placed = placed + x * link.offset[0] + cross(z, x) * link.offset[1] + z * link.offset[2];
    }
  }
  else {
    placed = placed + Vec{link.offset[0], link.offset[1], link.offset[2]};
  }
  positions[link.point] = placed;
  link.placed[0] = placed.x;
  link.placed[1] = placed.y;
  link.placed[2] = placed.z;
}

#include "xpbd_cuda_strand.cuh"
#include "xpbd_cuda_contact.cuh"

/* For small volumes and surfaces, advance all independent color groups within one block.
 * The barrier enforces the same ordering as a kernel launch per group. */
template<bool Strand>
__device__ void solve_groups(Vec *positions,
                             const Vec *previous,
                             const double *masses,
                             void *data,
                             const int *offsets,
                             int start_group,
                             int end_group,
                             int serial_group,
                             int kind,
                             double inv_dt2,
                             int reset,
                             double contraction)
{
  for (int group = start_group; group < end_group; group++) {
    const bool serial = group == serial_group;
    const int lane = blockIdx.x * blockDim.x + threadIdx.x;
    if (!serial || lane == 0) {
      for (int i = offsets[group] + lane; i < offsets[group + 1];
           i += serial ? 1 : blockDim.x * gridDim.x)
      {
        if constexpr (Strand) {
          if (kind == 5) {
            solve_chain(positions, masses, static_cast<char *>(data), i, inv_dt2, reset);
          }
          else {
            solve_closure(
                positions, masses, static_cast<CudaStrandRow *>(data)[i], inv_dt2, reset);
          }
        }
        else if (kind == 0) {
          solve_cell(positions,
                     previous,
                     masses,
                     static_cast<CudaTetrahedron *>(data)[i],
                     contraction,
                     inv_dt2,
                     reset);
        }
        else {
          solve_surface(positions,
                        previous,
                        masses,
                        static_cast<CudaSurfaceConstraint *>(data)[i],
                        inv_dt2,
                        reset,
                        kind);
        }
      }
    }
    __syncthreads();
  }
}

extern "C" __global__ void xpbd_material_groups(Vec *p,
                                                const double *m,
                                                void *data,
                                                const int *offsets,
                                                int start,
                                                int end,
                                                int serial,
                                                int kind,
                                                double inv_dt2,
                                                int reset,
                                                const Vec *previous,
                                                double contraction)
{
  solve_groups<false>(
      p, previous, m, data, offsets, start, end, serial, kind, inv_dt2, reset, contraction);
}

extern "C" __global__ void xpbd_strand_groups(Vec *p,
                                              const double *m,
                                              void *data,
                                              const int *offsets,
                                              int start,
                                              int end,
                                              int serial,
                                              int kind,
                                              double inv_dt2,
                                              int reset,
                                              const Vec *previous,
                                              double contraction)
{
  solve_groups<true>(
      p, previous, m, data, offsets, start, end, serial, kind, inv_dt2, reset, contraction);
}

#include "xpbd_cuda_rigid.cuh"
