/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "xpbd_cuda_contact_types.hh"
#include "xpbd_sweep.hh"

namespace {

__device__ Vec unit(Vec v)
{
  const double length = sqrt(dot(v, v));
  return length > 0 ? v * (1.0 / length) : Vec{};
}

__device__ Vec sep(const Vec p[4], const double w[4])
{
  return (p[1] - p[0]) * w[1] + (p[2] - p[0]) * w[2] + (p[3] - p[0]) * w[3];
}

__device__ bool face_weights(const Vec p[4], double w[4])
{
  const Vec u = p[2] - p[1], v = p[3] - p[1], q = p[0] - p[1], n = cross(u, v);
  const double area = dot(n, n);
  if (area == 0) {
    return false;
  }
  const double b = dot(cross(q, v), n) / area, c = dot(cross(u, q), n) / area, a = 1 - b - c;
  w[0] = 1;
  w[1] = -a;
  w[2] = -b;
  w[3] = -c;
  return fmin(a, fmin(b, c)) >= -1e-9;
}

__device__ double saturate(double v)
{
  return fmin(1.0, fmax(0.0, v));
}

__device__ void edge_weights(const Vec p[4], double w[4])
{
  const Vec a = p[1] - p[0], b = p[3] - p[2], r = p[0] - p[2], n = cross(a, b);
  const double aa = dot(a, a), bb = dot(b, b), ab = dot(a, b), ar = dot(a, r), br = dot(b, r),
               det = dot(n, n);
  const double s0 = det > 1e-14 * aa * bb ? saturate((ab * br - bb * ar) / det) : 0;
  const double t = bb > 0 ? saturate((ab * s0 + br) / bb) : 0;
  const double s = aa > 0 ? saturate((ab * t - ar) / aa) : 0;
  w[0] = 1 - s;
  w[1] = s;
  w[2] = t - 1;
  w[3] = -t;
}

__device__ double oriented(const Vec p[4])
{
  return dot(p[0] - p[1], cross(p[2] - p[1], p[3] - p[1]));
}

__device__ bool swept(const Vec old[4], const Vec now[4], bool edges,
                      double w[4],
                      Vec &normal,
                      bool entering_only = false)
{
  const Vec q0 = old[0] - old[1], q1 = now[0] - now[1];
  const Vec u0 = old[2] - old[1], u1 = now[2] - now[1];
  const Vec v0 = old[3] - old[1], v1 = now[3] - now[1];
  const Vec n0 = cross(u0, v0), n1 = cross(u1, v1);
  const Vec mixed = cross(u0, v1) + cross(u1, v0);
  const auto roots = blender::xpbd::sweep::crossings(dot(q0, n0),
                                                     dot(q1, n0) + dot(q0, mixed),
                                                     dot(q0, n1) + dot(q1, mixed),
                                                     dot(q1, n1));
  for (int root = 0; root < roots.count; root++) {
    const double t = roots.time[root];
    Vec hit[4];
    for (int j = 0; j < 4; j++) {
      hit[j] = old[j] * (1 - t) + now[j] * t;
    }
    if (edges) {
      edge_weights(hit, w);
      const Vec u = hit[1] - hit[0], v = hit[3] - hit[2], d = sep(hit, w);
      if (dot(d, d) > 1e-12 * (dot(u, u) + dot(v, v))) {
        continue;
      }
      normal = unit(cross(u, v));
    }
    else {
      if (!face_weights(hit, w)) {
        continue;
      }
      normal = unit(cross(hit[2] - hit[1], hit[3] - hit[1]));
    }
    if (dot(sep(old, w) - sep(now, w), normal) < 0) {
      if (entering_only) {
        continue;
      }
      normal = normal * -1;
    }
    if (dot(normal, normal) > 0) {
      return true;
    }
  }
  return false;
}

__device__ bool find_feature(CudaContact &out,
                             const Vec *positions,
                             const Vec *previous,
                             const Vec *normals,
                             const double *masses,
                             const CudaPointMeta *meta,
                             const CudaFacePairGroup &group,
                             bool edges,
                             bool closed_face,
                             bool any_closed,
                             bool covered_edges,
                             Vec layer_normal)
{
  Vec p[4], old[4];
  double m[4];
  for (int i = 0; i < 4; i++) {
    const int v = out.vertex[i];
    p[i] = positions[v];
    old[i] = previous[v];
    m[i] = masses[v];
  }
  double *w = out.weights;
  Vec n;
  const int first = edges ? 2 : 1;
  const double distance = group.distance;
  out.share = 1.0;
  out.pinch_depth = 0.0;
  out.clearance = distance;
  out.friction = group.friction;
  if (closed_face && !edges) {
    if (face_weights(p, w)) {
      n = unit(cross(p[2] - p[1], p[3] - p[1]));
    }
    else if (!swept(old, p, false, w, n, true)) {
      return false;
    }
    const double now = dot(sep(p, w), n), start = dot(sep(old, w), n);
    if (dot(n, n) == 0 || now >= distance) {
      return false;
    }
    if (now < 0 && start < 0) {
      const Vec own = normals[out.vertex[0]];
      if (start < -2 * distance || (dot(own, own) > 0 && dot(own, n) > -0.25) || m[0] == 0) {
        return false;
      }
      out.pinch_depth = now;
      out.share = 0.25;
      out.clearance = group.external ? distance : fmin(distance, group.push_out);
    }
    else if (!group.external) {
      out.clearance = fmin(distance, fmax(0.0, start) + group.push_out);
    }
  }
  else {
    if (edges && dot(layer_normal, layer_normal) > 0) {
      if (covered_edges) {
        return false;
      }
      edge_weights(p, w);
      const Vec delta = sep(p, w);
      const double side = dot(delta, layer_normal);
      if (dot(delta, delta) >= distance * distance) {
        if (!swept(old, p, true, w, n)) {
          return false;
        }
      }
      else {
        if (side * side + 1e-18 < 0.99 * dot(delta, delta)) {
          return false;
        }
        n = layer_normal;
      }
    }
    else if (dot(layer_normal, layer_normal) > 0 && face_weights(p, w) &&
        dot(sep(old, w), sep(old, w)) < distance * distance &&
        dot(sep(p, w), sep(p, w)) < distance * distance)
    {
      n = layer_normal;
    }
    else if (!swept(old, p, edges, w, n)) {
      if (edges) {
        if (covered_edges) {
          return false;
        }
        edge_weights(p, w);
      }
      else if (!face_weights(p, w)) {
        return false;
      }
      const Vec delta = sep(p, w);
      if (dot(delta, delta) >= distance * distance) {
        return false;
      }
      n = dot(layer_normal, layer_normal) > 0 ? layer_normal : unit(delta);
      if (dot(n, n) == 0) {
        n = unit(sep(old, w));
        if (dot(n, n) == 0) {
          return false;
        }
      }
      if (any_closed) {
        Vec side[2]{};
        for (int i = 0; i < 4; i++) {
          side[i >= first] = side[i >= first] + normals[out.vertex[i]] * fabs(w[i]);
        }
        if (dot(n, side[0]) > 0 || dot(n, side[1]) < 0) {
          return false;
        }
      }
    }
    if (!group.external) {
      if (meta[out.vertex[0]].piece == meta[out.vertex[first]].piece) {
        const Vec reference[4] = {meta[out.vertex[0]].rest,
                                  meta[out.vertex[1]].rest,
                                  meta[out.vertex[2]].rest,
                                  meta[out.vertex[3]].rest};
        const Vec d = sep(reference, w);
        out.clearance = fmin(distance, sqrt(dot(d, d)));
      }
      else {
        const double signed_gap = dot(sep(old, w), n);
        const double gap = dot(layer_normal, layer_normal) > 0 ? signed_gap : fmax(0.0, signed_gap);
        out.clearance = fmin(distance, gap + group.push_out);
      }
    }
  }
  double total[2]{}, movable[2]{};
  out.denominator = 0.0;
  for (int i = 0; i < 4; i++) {
    total[i >= first] += fabs(w[i]);
    movable[i >= first] += m[i] != 0 ? fabs(w[i]) : 0;
    out.denominator += m[i] * w[i] * w[i];
  }
  out.normal = n;
  return out.denominator > 0 && ((total[0] > 0 && movable[0] >= 0.5 * total[0]) ||
                                 (total[1] > 0 && movable[1] >= 0.5 * total[1]));
}

__device__ Vec lower(Vec a, Vec b)
{
  return {fmin(a.x, b.x), fmin(a.y, b.y), fmin(a.z, b.z)};
}
__device__ Vec upper(Vec a, Vec b)
{
  return {fmax(a.x, b.x), fmax(a.y, b.y), fmax(a.z, b.z)};
}
__device__ bool overlaps(CudaBounds a, CudaBounds b, double margin)
{
  return a.low.x <= b.high.x + margin && b.low.x <= a.high.x + margin &&
         a.low.y <= b.high.y + margin && b.low.y <= a.high.y + margin &&
         a.low.z <= b.high.z + margin && b.low.z <= a.high.z + margin;
}

/** Orders doubles like their values, for an atomic maximum. */
__device__ unsigned long long ordered_depth(double depth)
{
  const unsigned long long bits = (unsigned long long)__double_as_longlong(depth);
  return (bits >> 63) ? ~bits : (bits | 0x8000000000000000ull);
}

/** The order of hits found on the CPU: group, then faces, then feature. */
__device__ unsigned long long hit_key(const CudaContact &c)
{
  return ((unsigned long long)c.group << 52) | ((unsigned long long)c.face_a << 28) |
         ((unsigned long long)c.face_b << 4) | (unsigned long long)c.feature;
}

/** Pinches against external colliders are resolved independently per collider. */
__device__ size_t pinch_slot(const CudaContact &c, const CudaFacePairGroup *groups, int vertices)
{
  return size_t(groups[c.group].external ? c.group : 0) * size_t(vertices) + size_t(c.vertex[0]);
}

__device__ unsigned long long fixed(double value)
{
  const double limited = fmin(fmax(value, -cuda_contact_fixed_limit), cuda_contact_fixed_limit);
  return (unsigned long long)__double2ll_rn(limited * cuda_contact_fixed_scale);
}

/** Two faces whose boxes overlap, and which of their points are held by the other's body. */
struct Candidate {
  int a, b;
  /** Bits 0 to 2 for the points of face a, 3 to 5 for those of face b. */
  int held;
  bool covered;
};

/** Whether the faces of this thread's pair in the tiles may touch. */
__device__ bool candidate(const CudaPointMeta *meta,
                          const CudaFace *faces,
                          const CudaBounds *boxes,
                          const CudaFacePairGroup &g,
                          const CudaTilePair pair,
                          Candidate &out)
{
  const int ai = g.first_a + pair.a * cuda_contact_tile + int(threadIdx.x) / cuda_contact_tile;
  const int bi = g.first_b + pair.b * cuda_contact_tile + int(threadIdx.x) % cuda_contact_tile;
  if (ai >= g.first_a + g.size_a || bi >= g.first_b + g.size_b || (g.self && ai >= bi)) {
    return false;
  }
  if (!overlaps(boxes[ai], boxes[bi], g.broad_margin)) {
    return false;
  }
  const CudaFace &a = faces[ai], &b = faces[bi];
  int held = 0;
  for (int i = 0; i < 3; i++) {
    if (g.self) {
      for (int j = 0; j < 3; j++) {
        if (a.v[i] == b.v[j]) {
          return false;
        }
      }
    }
    held |= (g.owner_b >= 0 && meta[a.v[i]].attached == g.owner_b) << i;
    held |= (g.owner_a >= 0 && meta[b.v[i]].attached == g.owner_a) << (3 + i);
  }
  if ((held & 7) == 7 || (held >> 3) == 7) {
    return false;
  }
  out = {ai, bi, held, false};
  return true;
}

/** The features of a face pair: for each point i of face a, its point against face b, face
 * b's point i against face a, and its edge against each edge of face b. */
constexpr int face_pair_features = 15;

/** The points of one feature, or false when the attachments rule it out. */
__device__ bool feature_points(const Candidate &c,
                               const int feature,
                               const CudaFace *faces,
                               CudaContact &out,
                               bool &edges,
                               bool &closed_face,
                               bool &any_closed)
{
  const int i = feature / 5, j = feature % 5;
  const CudaFace &a = faces[c.a], &b = faces[c.b];
  const auto ah = [&](int k) { return (c.held >> k) & 1; };
  const auto bh = [&](int k) { return (c.held >> (3 + k)) & 1; };
  edges = j >= 2;
  closed_face = j == 0 ? b.closed : a.closed;
  any_closed = a.closed || b.closed;
  if (j == 0) {
    if (ah(i)) {
      return false;
    }
    out.vertex[0] = a.v[i];
    for (int k = 0; k < 3; k++) {
      out.vertex[k + 1] = b.v[k];
    }
    return true;
  }
  if (j == 1) {
    if (bh(i)) {
      return false;
    }
    out.vertex[0] = b.v[i];
    for (int k = 0; k < 3; k++) {
      out.vertex[k + 1] = a.v[k];
    }
    return true;
  }
  const int e = j - 2, an = (i + 1) % 3, bn = (e + 1) % 3;
  if (a.v[i] == a.v[an] || b.v[e] == b.v[bn] || (ah(i) && ah(an)) || (bh(e) && bh(bn))) {
    return false;
  }
  out.vertex[0] = a.v[i];
  out.vertex[1] = a.v[an];
  out.vertex[2] = b.v[e];
  out.vertex[3] = b.v[bn];
  return true;
}

/* Scheduling hint only. The full sweep also checks for two crossings in a tick. */
__device__ bool crosses(const CudaContact &out, const Vec *p, const Vec *old)
{
  Vec now[4], before[4];
  for (int k = 0; k < 4; k++) {
    now[k] = p[out.vertex[k]];
    before[k] = old[out.vertex[k]];
  }
  const double a = oriented(before), b = oriented(now);
  return !((a > 0) == (b > 0) || a == b);
}

/**
 * Test the faces of one pair of tiles. The pairs whose boxes overlap are gathered first, then
 * every thread takes one of their features at a time. Features that crossed their plane need a
 * long search for the moment they did, so they wait and are taken together after the others,
 * which keeps the threads of a warp on the same work. Call with the whole block.
 */
__device__ void search_tiles(const Vec *p,
                             const Vec *old,
                             const double *masses,
                             const CudaPointMeta *meta,
                             const CudaFace *faces,
                             const CudaBounds *boxes,
                             const Vec *normals,
                             const CudaFacePairGroup *groups,
                             const CudaTilePair pair,
                             CudaContact *found,
                             unsigned long long *count,
                             unsigned capacity)
{
  constexpr int face_pairs = cuda_contact_tile * cuda_contact_tile;
  __shared__ Candidate listed[face_pairs];
  __shared__ short crossing[face_pairs * face_pair_features];
  __shared__ int listed_num, crossing_num;
  const CudaFacePairGroup &g = groups[pair.group];
  if (threadIdx.x == 0) {
    listed_num = crossing_num = 0;
  }
  __syncthreads();
  Candidate mine;
  if (candidate(meta, faces, boxes, g, pair, mine)) {
    Candidate &c = mine;
    if (!g.external && !g.self && !c.held) {
      const CudaFace &a = faces[c.a], &b = faces[c.b];
      const auto normal = [&](const CudaFace &f) {
        return cross(p[f.v[1]] - p[f.v[0]], p[f.v[2]] - p[f.v[0]]);
      };
      const Vec na = normal(a), nb = normal(b);
      if (dot(na, nb) * dot(na, nb) > 0.999999 * dot(na, na) * dot(nb, nb)) {
        const auto covers = [&](const CudaFace &f, int point) {
          double w[4];
          const Vec q[4] = {p[point], p[f.v[0]], p[f.v[1]], p[f.v[2]]};
          return face_weights(q, w) && dot(sep(q, w), sep(q, w)) < g.distance * g.distance;
        };
        for (int i = 0; i < 3; i++) {
          if (covers(a, b.v[i]) || covers(b, a.v[i])) {
            c.covered = true;
            break;
          }
        }
      }
    }
    listed[atomicAdd(&listed_num, 1)] = mine;
  }
  __syncthreads();
  const auto test = [&](const int item, const bool defer) {
    const Candidate c = listed[item / face_pair_features];
    const int feature = item % face_pair_features;
    CudaContact out{};
    bool edges, closed_face, any_closed;
    if (!feature_points(c, feature, faces, out, edges, closed_face, any_closed)) {
      return;
    }
    if (defer && !(closed_face && !edges) && crosses(out, p, old)) {
      crossing[atomicAdd(&crossing_num, 1)] = short(item);
      return;
    }
    Vec layer_normal{};
    if (g.layer_order && !any_closed) {
      const CudaFace &f = faces[g.layer_order < 0 ? c.a : c.b];
      const Vec n = unit(cross(p[f.v[1]] - p[f.v[0]], p[f.v[2]] - p[f.v[0]]));
      layer_normal = n * ((g.layer_order < 0) == (feature % 5 != 1) ? -1.0 : 1.0);
    }
    if (find_feature(out, p, old, normals, masses, meta, g, edges, closed_face,
                     any_closed, c.covered, layer_normal)) {
      /* Hits past the end are counted but not kept, so the caller can tell. */
      const unsigned long long slot = atomicAdd(count, 1ull);
      if (slot < capacity) {
        const int a = faces[c.a].area_weight, b = faces[c.b].area_weight;
        out.area_weight = any_closed && !c.covered && !g.external && !g.self ? 32 :
                          edges ? max(1, (a * b + 16) / 32) : (feature % 5 == 0 ? a : b);
        if (!g.external && !g.self && !any_closed && !edges &&
            fmin(-out.weights[1], fmin(-out.weights[2], -out.weights[3])) <= 1e-9)
        {
          out.area_weight = max(1, out.area_weight / 2);
        }
        if (c.covered && !edges && masses[out.vertex[0]] == 0) {
          out.denominator = fmax(masses[out.vertex[1]],
                                 fmax(masses[out.vertex[2]], masses[out.vertex[3]]));
        }
        out.group = pair.group;
        out.face_a = c.a;
        out.face_b = c.b;
        out.feature = feature;
        found[slot] = out;
      }
    }
  };
  const int items = listed_num * face_pair_features;
  for (int item = threadIdx.x; item < items; item += blockDim.x) {
    test(item, true);
  }
  __syncthreads();
  for (int k = threadIdx.x; k < crossing_num; k += blockDim.x) {
    test(crossing[k], false);
  }
  /* The next pair reuses the lists. */
  __syncthreads();
}

}  // namespace

extern "C" __global__ void xpbd_contact_prepare(const Vec *p,
                                                const Vec *old,
                                                const CudaFace *faces,
                                                CudaBounds *boxes,
                                                Vec *face_normals,
                                                int count)
{
  const int i = blockIdx.x * blockDim.x + threadIdx.x;
  if (i >= count) {
    return;
  }
  const CudaFace &f = faces[i];
  Vec lo = p[f.v[0]], hi = lo;
  for (int k = 0; k < 3; k++) {
    lo = lower(lo, lower(p[f.v[k]], old[f.v[k]]));
    hi = upper(hi, upper(p[f.v[k]], old[f.v[k]]));
  }
  boxes[i] = {lo, hi};
  face_normals[i] = f.closed ? cross(p[f.v[1]] - p[f.v[0]], p[f.v[2]] - p[f.v[0]]) : Vec{};
}

extern "C" __global__ void xpbd_contact_normals(
    const Vec *face_normals, const int *offsets, const int *refs, Vec *normals, int count)
{
  const int i = blockIdx.x * blockDim.x + threadIdx.x;
  if (i >= count) {
    return;
  }
  Vec n{};
  for (int j = offsets[i]; j < offsets[i + 1]; j++) {
    n = n + face_normals[refs[j]];
  }
  normals[i] = unit(n);
}

/** The box around each tile's faces, from a lane per face. Launch whole warps. */
extern "C" __global__ void xpbd_contact_tiles(const CudaBounds *boxes,
                                              const CudaTile *tiles,
                                              CudaBounds *bounds,
                                              int count)
{
  const int index = blockIdx.x * blockDim.x + threadIdx.x;
  const int t = index / cuda_contact_tile, lane = index % cuda_contact_tile;
  const CudaTile tile = t < count ? tiles[t] : CudaTile{0, 0};
  /* Lanes past the end of a tile repeat its first face, which leaves the box unchanged. */
  CudaBounds box{};
  if (tile.size > 0) {
    box = boxes[tile.first + (lane < tile.size ? lane : 0)];
  }
  for (int offset = cuda_contact_tile / 2; offset > 0; offset /= 2) {
    CudaBounds other;
    other.low.x = __shfl_xor_sync(0xffffffffu, box.low.x, offset, cuda_contact_tile);
    other.low.y = __shfl_xor_sync(0xffffffffu, box.low.y, offset, cuda_contact_tile);
    other.low.z = __shfl_xor_sync(0xffffffffu, box.low.z, offset, cuda_contact_tile);
    other.high.x = __shfl_xor_sync(0xffffffffu, box.high.x, offset, cuda_contact_tile);
    other.high.y = __shfl_xor_sync(0xffffffffu, box.high.y, offset, cuda_contact_tile);
    other.high.z = __shfl_xor_sync(0xffffffffu, box.high.z, offset, cuda_contact_tile);
    box.low = lower(box.low, other.low);
    box.high = upper(box.high, other.high);
  }
  if (t < count && lane == 0) {
    bounds[t] = box;
  }
}

/** List the tile pairs whose boxes overlap, a thread per pair of every group. */
extern "C" __global__ void xpbd_contact_broad(const CudaBounds *bounds,
                                              const CudaFacePairGroup *groups,
                                              const int *pair_offsets,
                                              int group_count,
                                              CudaTilePair *pairs,
                                              unsigned *pair_count,
                                              unsigned pair_capacity)
{
  const int i = blockIdx.x * blockDim.x + threadIdx.x;
  if (i >= pair_offsets[group_count]) {
    return;
  }
  int lo = 0, hi = group_count - 1;
  while (lo < hi) {
    const int mid = (lo + hi + 1) / 2;
    if (pair_offsets[mid] <= i) {
      lo = mid;
    }
    else {
      hi = mid - 1;
    }
  }
  const CudaFacePairGroup &g = groups[lo];
  const int local = i - pair_offsets[lo], a = local / g.tiles_b, b = local % g.tiles_b;
  /* Every face of a later tile comes after every face of an earlier one. */
  if (g.self && a > b) {
    return;
  }
  if (overlaps(bounds[g.tile_a + a], bounds[g.tile_b + b], g.broad_margin)) {
    /* Pairs past the end are counted but not kept, so the caller can tell. */
    const unsigned slot = atomicAdd(pair_count, 1u);
    if (slot < pair_capacity) {
      pairs[slot] = {lo, a, b};
    }
  }
}

/** Search the listed tile pairs, a block per pair, with as many blocks as fill the device. */
extern "C" __global__ void xpbd_contact_find(const Vec *p,
                                             const Vec *old,
                                             const double *masses,
                                             const CudaPointMeta *meta,
                                             const CudaFace *faces,
                                             const CudaBounds *boxes,
                                             const Vec *normals,
                                             const CudaFacePairGroup *groups,
                                             const CudaTilePair *pairs,
                                             const unsigned *pair_count,
                                             unsigned pair_capacity,
                                             CudaContact *found,
                                             unsigned long long *count,
                                             unsigned capacity)
{
  const unsigned listed = min(*pair_count, pair_capacity);
  for (unsigned i = blockIdx.x; i < listed; i += gridDim.x) {
    search_tiles(
        p, old, masses, meta, faces, boxes, normals, groups, pairs[i], found, count, capacity);
  }
}

/**
 * The deepest pinch per point and collider. Also records the most hits and tile pairs any search
 * found, and whether this one found more than it kept.
 */
extern "C" __global__ void xpbd_contact_pinch(const CudaContact *contacts,
                                              const unsigned long long *count,
                                              unsigned capacity,
                                              const unsigned *pair_count,
                                              unsigned pair_capacity,
                                              const CudaFacePairGroup *groups,
                                              int vertices,
                                              unsigned long long *depths,
                                              unsigned long long *stats)
{
  const unsigned long long total = *count;
  if (blockIdx.x == 0 && threadIdx.x == 0) {
    const unsigned listed = *pair_count;
    atomicMax(&stats[0], total);
    atomicMax(&stats[1], (unsigned long long)listed);
    if (total > capacity || listed > pair_capacity) {
      stats[2] = 1;
    }
  }
  const unsigned kept = unsigned(min(total, (unsigned long long)capacity));
  for (unsigned i = blockIdx.x * blockDim.x + threadIdx.x; i < kept; i += gridDim.x * blockDim.x) {
    const CudaContact &c = contacts[i];
    if (c.pinch_depth != 0) {
      atomicMax(&depths[pinch_slot(c, groups, vertices)], ordered_depth(c.pinch_depth));
    }
  }
}

/** Of the pinches at the deepest depth, keep the first in the CPU's order. */
extern "C" __global__ void xpbd_contact_pick(const CudaContact *contacts,
                                             const unsigned long long *count,
                                             unsigned capacity,
                                             const CudaFacePairGroup *groups,
                                             int vertices,
                                             const unsigned long long *depths,
                                             unsigned long long *ties)
{
  const unsigned kept = unsigned(min(*count, (unsigned long long)capacity));
  for (unsigned i = blockIdx.x * blockDim.x + threadIdx.x; i < kept; i += gridDim.x * blockDim.x) {
    const CudaContact &c = contacts[i];
    if (c.pinch_depth != 0) {
      const size_t slot = pinch_slot(c, groups, vertices);
      if (ordered_depth(c.pinch_depth) == depths[slot]) {
        atomicMin(&ties[slot], hit_key(c));
      }
    }
  }
}

/** Project each kept contact and add its share to each point's sum, as fixed point. */
extern "C" __global__ void xpbd_contact_project(const Vec *pos,
                                                const Vec *previous,
                                                const double *masses,
                                                CudaContact *contacts,
                                                const unsigned long long *count,
                                                unsigned capacity,
                                                const CudaFacePairGroup *groups,
                                                int vertices,
                                                const unsigned long long *ties,
                                                int particles,
                                                unsigned long long *sums,
                                                int *counts,
                                                const int *supports,
                                                int *next)
{
  const unsigned kept = unsigned(min(*count, (unsigned long long)capacity));
  for (unsigned i = blockIdx.x * blockDim.x + threadIdx.x; i < kept; i += gridDim.x * blockDim.x) {
    CudaContact &c = contacts[i];
    if (c.pinch_depth != 0 && ties[pinch_slot(c, groups, vertices)] != hit_key(c)) {
      continue;
    }
    Vec p[4], old[4];
    for (int j = 0; j < 4; j++) {
      p[j] = pos[c.vertex[j]];
      old[j] = previous[c.vertex[j]];
    }
    const Vec delta = sep(p, c.weights);
    const double depth = fmax(0.0, c.share * (c.clearance - dot(delta, c.normal)));
    if (depth == 0 && c.load == 0) {
      continue;
    }
    Vec motion = delta - sep(old, c.weights);
    const int kind = c.feature % 5;
    const int face = supports && kind < 2 && c.share == 1.0 ?
                         (kind == 0 ? c.face_b : c.face_a) + 1 : 0;
    if (face && supports[c.vertex[0]] == face) {
      double anchor[4];
      if (face_weights(old, anchor) &&
          dot(sep(old, anchor), sep(old, anchor)) <= 1.21 * c.clearance * c.clearance)
      {
        motion = sep(p, anchor);
      }
    }
    const Vec slip = motion - c.normal * dot(motion, c.normal);
    const Vec trial = c.tangent - slip;
    const double length = sqrt(dot(trial, trial));
    c.load += depth;
    const double limit = c.friction * c.load;
    const double threshold = groups[c.group].static_friction * c.load;
    if (face && next && threshold > 0 && length <= threshold) {
      atomicMax(&next[c.vertex[0]], face);
    }
    const Vec tangent = length > threshold ? trial * (limit / length) : trial;
    const Vec step = c.normal * depth + (tangent - c.tangent);
    c.tangent = tangent;
    if (!(dot(step, step) > 0)) {
      continue;
    }
    for (int j = 0; j < 4; j++) {
      const int v = c.vertex[j];
      if (v >= particles || masses[v] == 0 || !(fabs(c.weights[j]) > 1e-12)) {
        continue;
      }
      const Vec d = step * (masses[v] * c.weights[j] / c.denominator);
      atomicAdd(&sums[3 * size_t(v)], fixed(d.x) * c.area_weight);
      atomicAdd(&sums[3 * size_t(v) + 1], fixed(d.y) * c.area_weight);
      atomicAdd(&sums[3 * size_t(v) + 2], fixed(d.z) * c.area_weight);
      atomicAdd(&counts[v], c.area_weight);
    }
  }
}

/** Move each point by the mean of its corrections, and clear the sums for the next sweep. */
extern "C" __global__ void xpbd_contact_apply(
    Vec *pos, const CudaPointMeta *meta, unsigned long long *sums, int *counts, int particles)
{
  const int v = blockIdx.x * blockDim.x + threadIdx.x;
  if (v >= particles || counts[v] == 0) {
    return;
  }
  const double fixed_unit = 1.0 / cuda_contact_fixed_scale;
  const Vec sum{double((long long)sums[3 * size_t(v)]) * fixed_unit,
                double((long long)sums[3 * size_t(v) + 1]) * fixed_unit,
                double((long long)sums[3 * size_t(v) + 2]) * fixed_unit};
  Vec d = sum * (1.0 / counts[v]);
  sums[3 * size_t(v)] = sums[3 * size_t(v) + 1] = sums[3 * size_t(v) + 2] = 0;
  counts[v] = 0;
  const double len = sqrt(dot(d, d));
  if (meta[v].clamp > 0 && len > meta[v].clamp) {
    d = d * (meta[v].clamp / len);
  }
  pos[v] = pos[v] + d;
}
