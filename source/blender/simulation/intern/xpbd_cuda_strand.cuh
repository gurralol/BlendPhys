/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/* The direct chain solve in xpbd_strand.cc, one independent chain per lane. Rows are packed
 * by chain so a strand's length only affects device storage, never the thread stack. */
namespace {

__device__ Vec strand_orthogonal(Vec v)
{
  const double x = fabs(v.x), y = fabs(v.y), z = fabs(v.z);
  if (x > y && x > z) {
    return {-v.y - v.z, v.x, v.x};
  }
  if (y >= x && y > z) {
    return {v.y, -v.x - v.z, v.y};
  }
  return {v.z, v.z, -v.x - v.y};
}

__device__ void linearize_strand(const Vec *positions, CudaStrandRow &row)
{
  row.rows = 1;
  row.values[0] = row.values[1] = 0;
  for (int r = 0; r < 2; r++) {
    for (int i = 0; i < 3; i++) {
      row.gradients[r][i] = {};
    }
  }
  const Vec p = positions[row.points[0]], a = positions[row.points[1]];
  if (!row.bend) {
    const Vec delta = p - a;
    const double length = sqrt(dot(delta, delta));
    if (length > 0) {
      row.gradients[0][0] = delta * (1.0 / length);
      row.gradients[0][1] = row.gradients[0][0] * -1.0;
      row.values[0] = length - row.rest;
    }
    return;
  }
  const Vec b = positions[row.points[2]];
  const Vec offset = p - (a + b + p) * (1.0 / 3.0);
  if (row.rest <= 0) {
    const Vec tangent = b - a;
    if (dot(tangent, tangent) == 0) {
      row.rows = 0;
      return;
    }
    const Vec along = tangent * (1.0 / sqrt(dot(tangent, tangent)));
    const Vec axis = strand_orthogonal(along);
    row.axes[0] = axis * (1.0 / sqrt(dot(axis, axis)));
    row.axes[1] = cross(along, row.axes[0]);
    row.rows = 2;
  }
  else {
    const double height = sqrt(dot(offset, offset));
    if (height == 0) {
      return;
    }
    row.axes[0] = offset * (1.0 / height);
    row.values[0] = height - row.rest;
  }
  for (int r = 0; r < row.rows; r++) {
    const Vec direction = row.axes[r];
    row.gradients[r][0] = direction * (2.0 / 3.0);
    row.gradients[r][1] = row.gradients[r][2] = direction * (-1.0 / 3.0);
    if (row.rows == 2) {
      row.values[r] = dot(offset, direction);
    }
  }
}

__device__ void solve_chain(
    Vec *positions, const double *masses, char *base, int chain_index, double inv_dt2, bool reset)
{
  const CudaChain &chain = reinterpret_cast<const CudaChain *>(base)[chain_index];
  auto *rows = reinterpret_cast<CudaStrandRow *>(base + chain.row_offset);
  auto *lower = reinterpret_cast<double *>(base + chain.lower_offset);
  auto *solution = reinterpret_cast<double *>(base + chain.solution_offset);
  int total = 0;
  for (int k = 0; k < chain.count; k++) {
    CudaStrandRow &row = rows[k];
    if (reset) {
      row.lambda = {};
    }
    linearize_strand(positions, row);
    row.first = total;
    total += row.rows;
  }
  for (int i = 0; i < total * cuda_strand_width; i++) {
    lower[i] = 0;
  }
  const auto at = [&](int i, int j) -> double & { return lower[i * cuda_strand_width + i - j]; };
  for (int k = 0; k < chain.count; k++) {
    const CudaStrandRow &row = rows[k];
    for (int other = k; other < min(chain.count, k + 5); other++) {
      const CudaStrandRow &next = rows[other];
      for (int i = 0; i < 2 + row.bend; i++) {
        const int point = row.points[i];
        for (int j = 0; j < 2 + next.bend; j++) {
          if (point != next.points[j] || masses[point] == 0) {
            continue;
          }
          for (int a = 0; a < row.rows; a++) {
            for (int b = 0; b < next.rows; b++) {
              const int r = next.first + b, c = row.first + a;
              if (r >= c) {
                at(r, c) += masses[point] * dot(row.gradients[a][i], next.gradients[b][j]);
              }
            }
          }
        }
      }
    }
    const double alpha = row.compliance * inv_dt2;
    for (int a = 0; a < row.rows; a++) {
      const int r = row.first + a;
      at(r, r) += alpha;
      const double lambda = row.rows == 2 ? dot(row.lambda, row.axes[a]) : row.lambda.x;
      solution[r] = -row.values[a] - alpha * lambda;
      if (!(at(r, r) > 0)) {
        at(r, r) = 1;
        solution[r] = 0;
      }
    }
  }
  for (int i = 0; i < total; i++) {
    const int first = max(0, i - cuda_strand_width + 1);
    for (int j = first; j <= i; j++) {
      double sum = at(i, j);
      for (int k = first; k < j; k++) {
        sum -= at(i, k) * at(j, k);
      }
      at(i, j) = i == j ? sqrt(fmax(sum, 1e-300)) : sum / at(j, j);
    }
  }
  for (int i = 0; i < total; i++) {
    double sum = solution[i];
    for (int k = max(0, i - cuda_strand_width + 1); k < i; k++) {
      sum -= at(i, k) * solution[k];
    }
    solution[i] = sum / at(i, i);
  }
  for (int i = total - 1; i >= 0; i--) {
    double sum = solution[i];
    for (int k = i + 1; k < min(total, i + cuda_strand_width); k++) {
      sum -= at(k, i) * solution[k];
    }
    solution[i] = sum / at(i, i);
  }
  for (int k = 0; k < chain.count; k++) {
    CudaStrandRow &row = rows[k];
    for (int r = 0; r < row.rows; r++) {
      const double step = solution[row.first + r];
      if (row.rows == 2) {
        row.lambda = row.lambda + row.axes[r] * step;
      }
      else {
        row.lambda.x += step;
      }
      for (int i = 0; i < 2 + row.bend; i++) {
        const int v = row.points[i];
        positions[v] = positions[v] + row.gradients[r][i] * (step * masses[v]);
      }
    }
  }
}

__device__ void solve_closure(
    Vec *p, const double *m, CudaStrandRow &row, double inv_dt2, bool reset)
{
  if (reset) {
    row.lambda = {};
  }
  const int v = row.points[0], a = row.points[1], b = row.points[2];
  const double alpha = row.compliance * inv_dt2;
  const double weight = row.bend ? (4 * m[v] + m[a] + m[b]) / 9.0 : m[v] + m[a];
  if (weight == 0) {
    return;
  }
  const Vec delta = row.bend ? p[v] - (p[a] + p[b] + p[v]) * (1.0 / 3.0) : p[v] - p[a];
  Vec correction;
  if (row.bend && row.rest <= 0) {
    correction = (delta + row.lambda * alpha) * (-1.0 / (weight + alpha));
    row.lambda = row.lambda + correction;
  }
  else {
    const double length = sqrt(dot(delta, delta));
    if (length == 0) {
      return;
    }
    const double step = -(length - row.rest + alpha * row.lambda.x) / (weight + alpha);
    row.lambda.x += step;
    correction = delta * (step / length);
  }
  if (row.bend) {
    p[v] = p[v] + correction * (2.0 / 3.0 * m[v]);
    p[a] = p[a] - correction * (1.0 / 3.0 * m[a]);
    p[b] = p[b] - correction * (1.0 / 3.0 * m[b]);
  }
  else {
    p[v] = p[v] + correction * m[v];
    p[a] = p[a] - correction * m[a];
  }
}

}  // namespace
