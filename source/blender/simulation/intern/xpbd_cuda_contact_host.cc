/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup sim
 *
 * Contacts found and projected on the device. A broad phase lists the pairs of 16-face tiles
 * whose boxes overlap, and a block tests each listed pair face by face. Each point's
 * corrections are summed as fixed point, and pinches are chosen by atomic maxima over the CPU's
 * order of hits, so the result is the same however the hits arrive. Nothing is read back.
 */

#include <algorithm>
#include <climits>
#include <cstdlib>
#include <cstring>
#include <map>
#include <numeric>

#include "xpbd_cuda_contact_host.hh"
#include "xpbd_cuda_contact_types.hh"

namespace blender::xpbd {
namespace {

struct Batch {
  Vector<CudaFace> faces;
  Vector<CudaFacePairGroup> groups;
  Vector<CudaTile> tiles;
  /** Where each group's tile pairs start in the broad phase, followed by their total. */
  Vector<int> pair_offsets = {0};
  /** The closed faces around each point, for its normal. */
  Array<int> normal_offsets;
  Vector<int> normal_refs;
  Vector<double3> external, external_previous;
  Vector<CudaPointMeta> meta;
  int particles, sweeps;
  /** The first tile of each face range that a group uses. */
  std::map<std::pair<int, int>, int> range_tiles;

  Batch(const World &world, const FrameInputs &inputs, Span<int> attached, int sweeps, double dt)
      : particles(int(world.particles.positions.size())), sweeps(sweeps)
  {
    /* Points outside every body never touch a face, but keep their entries defined. */
    meta.resize(particles, CudaPointMeta{{}, 0.0, -1, -1});
    for (const int b : world.bodies.index_range()) {
      for (const int i : world.bodies[b].points) {
        const double3 &p = world.particles.rest[i];
        meta[i] = {{p.x, p.y, p.z},
                   inputs.bodies[b].collision.impulse_clamp * dt,
                   world.particles.pieces[i],
                   attached.is_empty() ? -1 : attached[i]};
      }
    }
  }

  IndexRange add_faces(Span<int3> tris, bool closed, int point_offset = 0)
  {
    const IndexRange range(faces.size(), tris.size());
    for (const int3 &t : tris) {
      faces.append({{point_offset + t.x, point_offset + t.y, point_offset + t.z}, closed});
    }
    return range;
  }

  static int tile_count(const IndexRange range)
  {
    return int((range.size() + cuda_contact_tile - 1) / cuda_contact_tile);
  }

  int tiles_of(const IndexRange range)
  {
    const auto [it, added] = range_tiles.try_emplace({int(range.start()), int(range.size())},
                                                     int(tiles.size()));
    if (added) {
      for (int64_t f = range.start(); f < range.one_after_last(); f += cuda_contact_tile) {
        tiles.append(
            {int(f), int(std::min<int64_t>(cuda_contact_tile, range.one_after_last() - f))});
      }
    }
    return it->second;
  }

  void pair(IndexRange a,
            IndexRange b,
            int owner_a,
            int owner_b,
            bool external,
            bool self,
            double broad,
            double distance,
            double friction,
            double static_friction,
            double dt,
            int layer_order = 0)
  {
    if (a.is_empty() || b.is_empty()) {
      return;
    }
    const int tile_a = tiles_of(a), tile_b = tiles_of(b);
    groups.append({int(a.start()),
                   int(a.size()),
                   int(b.start()),
                   int(b.size()),
                   tile_a,
                   tile_count(a),
                   tile_b,
                   tile_count(b),
                   owner_a,
                   owner_b,
                   external,
                   self,
                   layer_order,
                   broad,
                   distance,
                   friction,
                   static_friction,
                   0.1 * dt});
    pair_offsets.append(pair_offsets.last() + tile_count(a) * tile_count(b));
  }

  void finish_normals()
  {
    const int vertices = int(meta.size());
    normal_offsets = Array<int>(vertices + 1, 0);
    for (const CudaFace &f : faces) {
      if (f.closed) {
        for (const int v : f.v) {
          normal_offsets[v + 1]++;
        }
      }
    }
    std::partial_sum(normal_offsets.begin(), normal_offsets.end(), normal_offsets.begin());
    Array<int> next(normal_offsets);
    normal_refs.resize(normal_offsets.last());
    for (const int i : faces.index_range()) {
      const CudaFace &f = faces[i];
      if (f.closed) {
        for (const int v : f.v) {
          normal_refs[next[v]++] = i;
        }
      }
    }
  }
};

class Contacts final : public CudaContacts {
 public:
  Contacts(CUstream stream, int processors) : stream(stream), processors(processors)
  {
    /* For tests: start with room for this many hits and tile pairs, so that searches overflow. */
    if (const char *room = getenv("XPBD_CUDA_CONTACT_ROOM")) {
      start_room = unsigned(std::max(1, atoi(room)));
    }
  }
  CUstream stream;
  /** Streaming multiprocessors, to size the searches that read their counts on the device. */
  int processors;
  CUresult status = CUDA_SUCCESS;
  CUfunction prepare{}, normals{}, tiles{}, broad{}, find{}, pinch{}, pick{}, project{}, apply{};
  struct Buffer {
    CUdeviceptr ptr = 0;
    size_t size = 0;
  };
  enum Slot {
    Positions,
    Previous,
    Masses,
    Boxes,
    FaceNormals,
    Normals,
    TileBounds,
    Pairs,
    Counters,
    Hits,
    PinchDepths,
    PinchTies,
    Sums,
    Counts,
    Supports,
    NextSupports,
    SlotCount
  };
  std::array<Buffer, SlotCount> buffers{};
  /** Counters on the device: hits and tile pairs of the current search, then the most of each
   * that any search found and whether one dropped some, since #overflowed last read them. */
  enum Counter { HitCount, PairCount, MostHits, MostPairs, Dropped, CounterCount };
  /** What describes one kind of search. It rarely changes, so it is uploaded when it does. */
  enum Shape { Meta, Faces, Groups, Tiles, PairOffsets, NormalOffsets, NormalRefs, ShapeCount };
  struct Topology {
    std::array<Vector<char>, ShapeCount> host;
    std::array<Buffer, ShapeCount> device;
  };
  /** By kind of search (between bodies, against colliders, self) and body. */
  std::map<std::pair<int, int>, Topology> topologies;
  /** Hits the buffer holds, and tile pairs the broad phase can list. */
  unsigned capacity = 0, pair_capacity = 0;
  /** The least room for hits and tile pairs. */
  unsigned start_room = 65536;
  int active_particles = 0;

  ~Contacts() override
  {
    for (const Buffer &buffer : buffers) {
      if (buffer.ptr) {
        cuMemFree(buffer.ptr);
      }
    }
    for (const auto &item : topologies) {
      for (const Buffer &buffer : item.second.device) {
        if (buffer.ptr) {
          cuMemFree(buffer.ptr);
        }
      }
    }
  }

  /** Grow \a b to hold \a bytes. Returns whether it was reallocated. */
  bool reserve(Buffer &b, size_t bytes)
  {
    bytes = std::max<size_t>(bytes, 16);
    if (status != CUDA_SUCCESS || b.size >= bytes) {
      return false;
    }
    CUdeviceptr grown = 0;
    status = cuMemAlloc(&grown, bytes);
    if (status != CUDA_SUCCESS) {
      return false;
    }
    if (b.ptr) {
      /* This waits for the work that may still use it. */
      cuMemFree(b.ptr);
    }
    b = {grown, bytes};
    return true;
  }
  CUdeviceptr reserve(Slot slot, size_t bytes)
  {
    reserve(buffers[slot], bytes);
    return buffers[slot].ptr;
  }
  /** A buffer that starts out as zeros. The kernels that use it leave it so. */
  CUdeviceptr reserve_zeroed(Slot slot, size_t bytes)
  {
    if (reserve(buffers[slot], bytes)) {
      memset(buffers[slot].ptr, 0, buffers[slot].size);
    }
    return buffers[slot].ptr;
  }
  void memset(CUdeviceptr ptr, unsigned char value, size_t bytes)
  {
    if (status == CUDA_SUCCESS && bytes) {
      status = cuMemsetD8Async(ptr, value, bytes, stream);
    }
  }
  void write(CUdeviceptr ptr, const void *data, size_t bytes)
  {
    if (status == CUDA_SUCCESS && bytes) {
      status = cuMemcpyHtoDAsync(ptr, data, bytes, stream);
    }
  }
  void copy(CUdeviceptr dst, CUdeviceptr src, size_t bytes)
  {
    if (status == CUDA_SUCCESS && bytes) {
      status = cuMemcpyDtoDAsync(dst, src, bytes, stream);
    }
  }
  void sync()
  {
    const CUresult finished = cuStreamSynchronize(stream);
    if (status == CUDA_SUCCESS) {
      status = finished;
    }
  }
  /** The device copy of \a data, uploaded only when it differs from the last upload. */
  template<typename T> CUdeviceptr shape(Topology &topology, Shape kind, Span<T> data)
  {
    const size_t bytes = data.size() * sizeof(T);
    Vector<char> &host = topology.host[kind];
    Buffer &device = topology.device[kind];
    if (device.ptr && size_t(host.size()) == bytes &&
        (bytes == 0 || std::memcmp(host.data(), data.data(), bytes) == 0))
    {
      return device.ptr;
    }
    reserve(device, bytes);
    host.resize(int64_t(bytes));
    if (bytes) {
      std::memcpy(host.data(), data.data(), bytes);
    }
    write(device.ptr, data.data(), bytes);
    return device.ptr;
  }
  template<typename... Args> void launch(CUfunction kernel, int grid, int block, Args &...args)
  {
    if (status == CUDA_SUCCESS && grid > 0) {
      void *params[] = {static_cast<void *>(&args)...};
      status = cuLaunchKernel(kernel, grid, 1, 1, block, 1, 1, 0, stream, params, nullptr);
    }
  }
  static int blocks(const int64_t count, const int block)
  {
    return count > 0 ? int(1 + (count - 1) / block) : 0;
  }
  /** Room for half again as many hits, so that the next frame rarely runs out. */
  static unsigned grown(const unsigned long long hits)
  {
    return unsigned(std::min<unsigned long long>(hits + hits / 2 + 1024, UINT_MAX / 2));
  }

  CUresult run(Batch &batch,
               Topology &topology,
               CUdeviceptr world_positions,
               CUdeviceptr world_previous,
               CUdeviceptr world_masses,
               bool deferred,
               const Array<int> *sticking_faces = nullptr)
  {
    if (batch.groups.is_empty()) {
      return CUDA_SUCCESS;
    }
    /* Each hit's place in the CPU's order must fit in 64 bits. */
    if (batch.faces.size() >= (1 << 24) || batch.groups.size() >= (1 << 12)) {
      return CUDA_ERROR_NOT_SUPPORTED;
    }
    status = CUDA_SUCCESS;
    batch.finish_normals();
    int vertices = int(batch.meta.size()), particles = batch.particles,
        faces_num = int(batch.faces.size()), tiles_num = int(batch.tiles.size()),
        groups_num = int(batch.groups.size());
    const int pairs_num = batch.pair_offsets.last();
    CUdeviceptr p = world_positions, old = world_previous, m = world_masses;
    if (!batch.external.is_empty()) {
      const size_t xyz = size_t(particles) * sizeof(double3);
      p = reserve(Positions, size_t(vertices) * sizeof(double3));
      old = reserve(Previous, size_t(vertices) * sizeof(double3));
      m = reserve(Masses, size_t(vertices) * sizeof(double));
      copy(p, world_positions, xyz);
      copy(old, world_previous, xyz);
      copy(m, world_masses, size_t(particles) * sizeof(double));
      write(p + xyz, batch.external.data(), batch.external.size() * sizeof(double3));
      write(old + xyz,
            batch.external_previous.data(),
            batch.external_previous.size() * sizeof(double3));
      memset(m + size_t(particles) * sizeof(double), 0, batch.external.size() * sizeof(double));
    }
    CUdeviceptr meta = shape(topology, Meta, batch.meta.as_span()),
                faces = shape(topology, Faces, batch.faces.as_span()),
                groups = shape(topology, Groups, batch.groups.as_span()),
                tile_list = shape(topology, Tiles, batch.tiles.as_span()),
                pair_offsets = shape(topology, PairOffsets, batch.pair_offsets.as_span()),
                normal_offsets = shape(topology, NormalOffsets, batch.normal_offsets.as_span()),
                normal_refs = shape(topology, NormalRefs, batch.normal_refs.as_span());
    CUdeviceptr boxes = reserve(Boxes, size_t(faces_num) * sizeof(CudaBounds));
    CUdeviceptr face_n = reserve(FaceNormals, size_t(faces_num) * sizeof(CudaVec));
    CUdeviceptr point_n = reserve(Normals, size_t(vertices) * sizeof(CudaVec));
    CUdeviceptr tile_bounds = reserve(TileBounds, size_t(tiles_num) * sizeof(CudaBounds));
    /* Every tile pair could overlap, but few do, so the list starts smaller and grows. */
    pair_capacity = std::max(pair_capacity, start_room);
    unsigned pair_room = std::min(unsigned(pairs_num), pair_capacity);
    capacity = std::max(capacity, start_room);
    CUdeviceptr pairs = reserve(Pairs, size_t(pair_room) * sizeof(CudaTilePair));
    CUdeviceptr hits = reserve(Hits, size_t(capacity) * sizeof(CudaContact));
    CUdeviceptr counters = reserve_zeroed(Counters, CounterCount * sizeof(unsigned long long));
    CUdeviceptr hit_count = counters + HitCount * sizeof(unsigned long long),
                pair_count = counters + PairCount * sizeof(unsigned long long),
                stats = counters + MostHits * sizeof(unsigned long long);
    launch(prepare, blocks(faces_num, 128), 128, p, old, faces, boxes, face_n, faces_num);
    launch(normals,
           blocks(vertices, 128),
           128,
           face_n,
           normal_offsets,
           normal_refs,
           point_n,
           vertices);
    launch(tiles,
           blocks(int64_t(tiles_num) * cuda_contact_tile, 128),
           128,
           boxes,
           tile_list,
           tile_bounds,
           tiles_num);
    const int find_grid = std::min(pairs_num, processors * 8);
    const auto search = [&](const bool broad_phase) {
      /* The tile pair count follows the hit count. */
      memset(hit_count, 0, (broad_phase ? 2 : 1) * sizeof(uint64_t));
      if (broad_phase) {
        launch(broad,
               blocks(pairs_num, 128),
               128,
               tile_bounds,
               groups,
               pair_offsets,
               groups_num,
               pairs,
               pair_count,
               pair_room);
      }
      launch(find,
             find_grid,
             256,
             p,
             old,
             m,
             meta,
             faces,
             boxes,
             point_n,
             groups,
             pairs,
             pair_count,
             pair_room,
             hits,
             hit_count,
             capacity);
    };
    search(true);
    /* Unless deferred, check the counts now and search again with room for what didn't fit. */
    while (!deferred && status == CUDA_SUCCESS) {
      uint64_t found[2] = {0, 0};
      status = cuMemcpyDtoHAsync(found, hit_count, sizeof(found), stream);
      sync();
      const uint64_t listed = uint32_t(found[1]);
      if (status != CUDA_SUCCESS || (found[0] <= capacity && listed <= pair_room)) {
        break;
      }
      if (found[0] >= UINT_MAX / 2) {
        return CUDA_ERROR_OUT_OF_MEMORY;
      }
      const bool rebuild_pairs = listed > pair_room;
      if (rebuild_pairs) {
        pair_capacity = grown(listed);
        pair_room = std::min(unsigned(pairs_num), pair_capacity);
        pairs = reserve(Pairs, size_t(pair_room) * sizeof(CudaTilePair));
      }
      if (found[0] > capacity) {
        capacity = grown(found[0]);
        hits = reserve(Hits, size_t(capacity) * sizeof(CudaContact));
      }
      search(rebuild_pairs);
    }
    /* A batch is either all against colliders, each with its own pinches, or has none. */
    const size_t slots = size_t(batch.groups.first().external ? groups_num : 1) * vertices;
    CUdeviceptr depths = reserve(PinchDepths, slots * sizeof(unsigned long long));
    CUdeviceptr ties = reserve(PinchTies, slots * sizeof(unsigned long long));
    memset(depths, 0, slots * sizeof(unsigned long long));
    memset(ties, 0xff, slots * sizeof(unsigned long long));
    const int stride_grid = std::min(blocks(capacity, 128), processors * 16);
    launch(pinch,
           stride_grid,
           128,
           hits,
           hit_count,
           capacity,
           pair_count,
           pair_room,
           groups,
           vertices,
           depths,
           stats);
    launch(pick, stride_grid, 128, hits, hit_count, capacity, groups, vertices, depths, ties);
    CUdeviceptr sums = reserve_zeroed(Sums, size_t(particles) * 3 * sizeof(unsigned long long));
    CUdeviceptr counts = reserve_zeroed(Counts, size_t(particles) * sizeof(int));
    /* Keep anchors resident. The host copy still describes the frame start
     * until the overflow check commits a successful solve. */
    CUdeviceptr supports = 0, next = 0;
    if (sticking_faces) {
      const size_t bytes = size_t(particles) * sizeof(int);
      supports = reserve(Supports, bytes);
      next = reserve(NextSupports, bytes);
      if (!active_particles) {
        if (sticking_faces->size() == particles) {
          write(supports, sticking_faces->data(), bytes);
        }
        else {
          memset(supports, 0, bytes);
        }
        active_particles = particles;
      }
      memset(next, 0, bytes);
    }
    for (int i = 0; i < batch.sweeps; i++) {
      CUdeviceptr output = i == batch.sweeps - 1 ? next : 0;
      launch(project,
             stride_grid,
             128,
             p,
             old,
             m,
             hits,
             hit_count,
             capacity,
             groups,
             vertices,
             ties,
             particles,
             sums,
             counts,
             supports,
             output);
      launch(apply, blocks(particles, 128), 128, p, meta, sums, counts, particles);
    }
    if (sticking_faces) {
      std::swap(buffers[Supports], buffers[NextSupports]);
    }
    if (p != world_positions) {
      copy(world_positions, p, size_t(particles) * sizeof(double3));
    }
    return status;
  }

  CUresult overflowed(bool &result, Array<int> &sticking_faces) override
  {
    result = false;
    const CUdeviceptr counters = buffers[Counters].ptr;
    if (!counters) {
      return CUDA_SUCCESS;
    }
    status = CUDA_SUCCESS;
    uint64_t read[3] = {0, 0, 0};
    const CUdeviceptr stats = counters + MostHits * sizeof(uint64_t);
    status = cuMemcpyDtoHAsync(read, stats, sizeof(read), stream);
    Array<int> completed(active_particles);
    if (active_particles && status == CUDA_SUCCESS) {
      status = cuMemcpyDtoHAsync(completed.data(),
                                 buffers[Supports].ptr,
                                 size_t(active_particles) * sizeof(int),
                                 stream);
    }
    active_particles = 0;
    sync();
    memset(stats, 0, sizeof(read));
    if (status != CUDA_SUCCESS) {
      return status;
    }
    result = read[2] != 0;
    if (!result) {
      sticking_faces = std::move(completed);
    }
    if (read[0] >= UINT_MAX / 2 || read[1] >= UINT_MAX / 2) {
      return CUDA_ERROR_OUT_OF_MEMORY;
    }
    if (read[0] > capacity / 4 * 3) {
      capacity = grown(read[0]);
    }
    if (read[1] > pair_capacity / 4 * 3) {
      pair_capacity = grown(read[1]);
    }
    return status;
  }

  CUresult solve(const World &world,
                 const FrameInputs &inputs,
                 const contact::Frame &frame,
                 Span<int> attached,
                 int body,
                 double dt,
                 CUdeviceptr positions,
                 CUdeviceptr previous,
                 CUdeviceptr masses,
                 bool deferred) override
  {
    if (body < 0) {
      Batch batch(world, inputs, attached, contact::between_sweeps, dt);
      Array<IndexRange> ranges(world.bodies.size());
      double margin = 0;
      for (const int b : world.bodies.index_range()) {
        const auto &s = world.bodies[b].surface;
        const bool closed = !s.outward_faces.is_empty();
        ranges[b] = batch.add_faces(closed ? s.outward_faces.as_span() : s.object_faces.as_span(),
                                    closed);
        const Array<int> weights = contact::face_area_weights(s.object_faces, world.particles.rest);
        for (const int i : weights.index_range()) {
          batch.faces[ranges[b].start() + i].area_weight = weights[i];
        }
        margin = std::max(margin, inputs.bodies[b].collision.distance);
      }
      const auto held = [&](int b, int other) {
        return !attached.is_empty() &&
               std::all_of(batch.faces.begin() + ranges[b].start(),
                           batch.faces.begin() + ranges[b].one_after_last(),
                           [&](const CudaFace &f) {
                             return attached[f.v[0]] == other && attached[f.v[1]] == other &&
                                    attached[f.v[2]] == other;
                           });
      };
      for (const int a : world.bodies.index_range()) {
        for (int b = a + 1; b < world.bodies.size(); b++) {
          if (ranges[a].is_empty() || ranges[b].is_empty() || held(a, b) || held(b, a)) {
            continue;
          }
          const auto &ca = inputs.bodies[a].collision, &cb = inputs.bodies[b].collision;
          if (!contact::accepts(ca.filter, cb.filter)) {
            continue;
          }
          batch.pair(ranges[a],
                     ranges[b],
                     a,
                     b,
                     false,
                     false,
                     margin,
                     std::max(ca.distance, cb.distance),
                     contact::mix_friction(ca.self_friction, cb.self_friction),
                     contact::mix_friction(ca.static_friction, cb.static_friction),
                     dt,
                     contact::layer_order(ca.filter, cb.filter));
        }
      }
      return run(batch, topologies[{0, -1}], positions, previous, masses, deferred,
                 &world.sticking_faces);
    }
    const auto &surface = world.bodies[body].surface;
    const auto &settings = inputs.bodies[body].collision;
    if (!surface.object_faces.is_empty() && !frame.motions().is_empty()) {
      Batch batch(world, inputs, {}, 1, dt);
      const bool closed = !surface.outward_faces.is_empty();
      const IndexRange a = batch.add_faces(
          closed ? surface.outward_faces.as_span() : surface.object_faces.as_span(), closed);
      for (const auto &motion : frame.motions()) {
        const auto &c = *motion.to;
        const IndexRange b = batch.add_faces(
            motion.outward ? motion.outward->as_span() : c.faces->as_span(),
            bool(motion.outward),
            int(batch.meta.size()));
        batch.external.extend(motion.from ? motion.current.as_span() : c.positions.as_span());
        batch.external_previous.extend(motion.from ? motion.previous.as_span() :
                                                     c.positions.as_span());
        batch.meta.append_n_times(CudaPointMeta{{}, 0, -1, -1}, c.positions.size());
        const double dist = settings.distance + c.thickness;
        batch.pair(a, b, -1, -1, true, false, dist, dist, c.friction, 1.25 * c.friction, dt);
      }
      const CUresult status = run(
          batch, topologies[{1, body}], positions, previous, masses, deferred);
      if (status != CUDA_SUCCESS) {
        return status;
      }
    }
    if (!surface.self_faces.is_empty()) {
      Batch batch(world, inputs, {}, 1, dt);
      for (const int i : world.bodies[body].points) {
        batch.meta[i].clamp = settings.self_impulse_clamp * dt;
      }
      const IndexRange a = batch.add_faces(surface.self_faces, false);
      batch.pair(a,
                 a,
                 -1,
                 -1,
                 false,
                 true,
                 settings.self_distance,
                 settings.self_distance,
                 settings.self_friction,
                 settings.static_friction,
                 dt);
      return run(batch, topologies[{2, body}], positions, previous, masses, deferred);
    }
    return CUDA_SUCCESS;
  }
};

}  // namespace

std::unique_ptr<CudaContacts> create_cuda_contacts(CUmodule module,
                                                   CUstream stream,
                                                   CUresult &status)
{
  CUdevice device = 0;
  int processors = 0;
  status = cuCtxGetDevice(&device);
  if (status == CUDA_SUCCESS) {
    status = cuDeviceGetAttribute(&processors, CU_DEVICE_ATTRIBUTE_MULTIPROCESSOR_COUNT, device);
  }
  if (status != CUDA_SUCCESS) {
    return nullptr;
  }
  auto c = std::make_unique<Contacts>(stream, std::max(processors, 1));
  for (auto [kernel, name] : {std::pair{&c->prepare, "xpbd_contact_prepare"},
                              {&c->normals, "xpbd_contact_normals"},
                              {&c->tiles, "xpbd_contact_tiles"},
                              {&c->broad, "xpbd_contact_broad"},
                              {&c->find, "xpbd_contact_find"},
                              {&c->pinch, "xpbd_contact_pinch"},
                              {&c->pick, "xpbd_contact_pick"},
                              {&c->project, "xpbd_contact_project"},
                              {&c->apply, "xpbd_contact_apply"}})
  {
    status = cuModuleGetFunction(kernel, module, name);
    if (status != CUDA_SUCCESS) {
      return nullptr;
    }
  }
  return c;
}

}  // namespace blender::xpbd
