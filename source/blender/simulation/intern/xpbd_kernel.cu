/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/* Packed triples match the contiguous xyz storage of the solver's double3 arrays. */
extern "C" __global__ void xpbd_predict(double *positions,
                                        const double *velocities,
                                        const double *inverse_masses,
                                        const int count,
                                        const double gx,
                                        const double gy,
                                        const double gz,
                                        const double dt)
{
  const int vertex = blockIdx.x * blockDim.x + threadIdx.x;
  if (vertex >= count || inverse_masses[vertex] == 0.0) {
    return;
  }
  const double gravity[3] = {gx, gy, gz};
  for (int axis = 0; axis < 3; axis++) {
    const size_t i = size_t(vertex) * 3 + axis;
    positions[i] += (velocities[i] + gravity[axis] * dt) * dt;
  }
}
