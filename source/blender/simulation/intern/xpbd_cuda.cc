/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include <algorithm>
#include <array>
#include <cmath>
#include <bit>
#include <cstring>
#include <numeric>
#include <unordered_map>

#include "BLI_disjoint_set.hh"
#include "BLI_map.hh"
#include "BLI_math_vector.hh"

#include "SIM_xpbd_world.hh"

#include "cuew.h"
#include "xpbd_cuda_contact_host.hh"
#include "xpbd_cuda_driver.hh"
#include "xpbd_cuda_material.hh"
#include "xpbd_cuda_rigid.hh"

extern "C" const char datatoc_xpbd_kernel[];
#ifdef WITH_XPBD_CUDA_LEGACY
extern "C" const char datatoc_xpbd_kernel_legacy[];
#endif

namespace blender::xpbd {

namespace {

/* A depsgraph may evaluate the same world on different worker threads. Restore the calling
 * thread's context even on failure. The world owns all allocations and its stream. */
struct ContextScope {
  bool active;
  explicit ContextScope(CUcontext context) : active(cuCtxPushCurrent(context) == CUDA_SUCCESS) {}
  ~ContextScope()
  {
    if (active) {
      CUcontext previous;
      cuCtxPopCurrent(&previous);
    }
  }
};

/** Bodies whose points a launch touches, one bit each. Bodies past the last bit share it. */
using BodyMask = uint64_t;
constexpr BodyMask all_bodies = ~BodyMask(0);

static BodyMask body_bit(const int body)
{
  return BodyMask(1) << std::min(body, 63);
}

/**
 * A recorded kernel launch. Its arguments are kept by value, so that the same launches recorded
 * again compare equal and can replay one cached graph.
 */
struct Command {
  CUfunction kernel = nullptr;
  unsigned grid = 0, block = 0;
  BodyMask bodies = all_bodies;
  Vector<uint64_t, 24> words;
  Vector<int, 16> offsets;

  bool operator==(const Command &other) const
  {
    return kernel == other.kernel && grid == other.grid && block == other.block &&
           bodies == other.bodies && words.as_span() == other.words.as_span() &&
           offsets.as_span() == other.offsets.as_span();
  }

  template<typename T> void push(const T &value)
  {
    static_assert(std::is_trivially_copyable_v<T>);
    const int64_t start = words.size();
    offsets.append(int(start));
    words.append_n_times(0, int64_t((sizeof(T) + 7) / 8));
    std::memcpy(words.data() + start, &value, sizeof(T));
  }

  CUresult launch(CUstream stream) const
  {
    std::array<void *, 16> params;
    for (const int i : offsets.index_range()) {
      params[i] = const_cast<uint64_t *>(words.data() + offsets[i]);
    }
    return cuLaunchKernel(kernel, grid, 1, 1, block, 1, 1, 0, stream, params.data(), nullptr);
  }
};

static uint64_t hash_commands(const Span<Command> commands)
{
  uint64_t hash = 1469598103934665603ull;
  const auto mix = [&](const uint64_t value) { hash = (hash ^ value) * 1099511628211ull; };
  for (const Command &c : commands) {
    mix(uint64_t(reinterpret_cast<uintptr_t>(c.kernel)));
    mix((uint64_t(c.grid) << 32) | c.block);
    mix(c.bodies);
    for (const uint64_t word : c.words) {
      mix(word);
    }
  }
  return hash;
}

class CudaSolver final : public DeviceSolver {
 public:
  CUdevice device{};
  CUcontext context = nullptr;
  CUmodule module = nullptr;
  CUstream stream = nullptr;
  /**
   * Launches wait here until the host needs their results. Then they replay as a CUDA graph,
   * cached by the launches it holds, which cuts each launch's cost on the host to almost
   * nothing. Launches on separate bodies become parallel branches of the graph, so the bodies
   * of several characters advance side by side. Launches that share a body keep their order,
   * so the results are those of launching them one after another.
   */
  Vector<Command> pending;
  CudaGraphApi graph_api;
  bool use_graphs = false;
  struct CachedGraph {
    Vector<Command> commands;
    CudaGraphExec exec;
  };
  std::unordered_multimap<uint64_t, CachedGraph> graphs;
  /** The first branch is #stream. */
  static constexpr int branch_count = 8;
  std::array<CUstream, branch_count> branches{};
  std::array<CUevent, branch_count> branch_events{};
  CUevent fork_event = nullptr;
  /** The first error of a recorded launch, reported by the next operation. */
  CUresult deferred_status = CUDA_SUCCESS;
  /** The world's bodies' points, to find the bodies a constraint set or a range touches. */
  Vector<IndexRange> body_points;
  /** Bodies written since their embeddings were last placed. */
  BodyMask unplaced = all_bodies;
  struct EmbeddingGroup {
    IndexRange embeddings;
    /** The points of its bodies, as contiguous ranges. */
    Vector<IndexRange> points;
    BodyMask bodies = 0;
  };
  /** Embeddings that join the same bodies, placed and carried apart from the others. */
  Vector<EmbeddingGroup> embedding_groups;
  /** Whether the groups have no body bit in common, so a group of unchanged bodies can wait. */
  bool groups_disjoint = false;
  CUfunction predict_kernel = nullptr;
  CUfunction material_kernel = nullptr;
  CUfunction strand_kernel = nullptr;
  CUfunction particle_kernel = nullptr;
  CUfunction embedding_kernel = nullptr;
  std::unique_ptr<CudaContacts> contact_solver;
  CUdeviceptr links = 0, corner_offsets = 0, corners = 0;
  bool on_device = false;
  struct MaterialBuffer {
    CUdeviceptr elements = 0;
    CUdeviceptr offsets = 0;
    const Coloring *colors = nullptr;
    /** The bodies of the points its constraints move, such as an attachment's target. */
    BodyMask bodies = all_bodies;
    double2 cloth_fit = double2(0);
  };
  std::map<const ConstraintSet *, MaterialBuffer> materials;
  std::map<const TetrahedronSet *, MaterialBuffer> orientations;
  std::map<const StrandSet *, MaterialBuffer> closures;
  bool materials_dirty = false;
  CUdeviceptr storage = 0;
  CUdeviceptr velocities = 0, masses = 0, previous = 0, settings = 0;
  Array<CudaParticleSettings> particle_settings;
  int capacity = 0;
  Array<double3> result;
  /**
   * Page-locked copies of what each substep uploads. A copy from ordinary memory waits for the
   * device to catch up, which would leave it idle while the host queues the next substep. Each
   * buffer is refilled once the device has read it, so the host may run a few substeps ahead.
   */
  struct Staging {
    void *host = nullptr;
    size_t size = 0;
    CUevent copied = nullptr;
  };
  std::array<Staging, 3> staging;
  int next_staging = 0;

  struct Upload {
    CUdeviceptr to;
    const void *from;
    size_t bytes;
  };
  CUresult stage(const std::initializer_list<Upload> uploads)
  {
    Staging &s = staging[next_staging];
    next_staging = (next_staging + 1) % int(staging.size());
    size_t total = 0;
    for (const Upload &upload : uploads) {
      total += upload.bytes;
    }
    CUresult status = s.copied ? cuEventSynchronize(s.copied) :
                                 cuEventCreate(&s.copied, CU_EVENT_DISABLE_TIMING);
    if (status == CUDA_SUCCESS && s.size < total) {
      if (s.host) {
        cuMemFreeHost(s.host);
      }
      s.host = nullptr;
      s.size = 0;
      status = cuMemAllocHost(&s.host, total);
      if (status == CUDA_SUCCESS) {
        s.size = total;
      }
    }
    char *at = static_cast<char *>(s.host);
    for (const Upload &upload : uploads) {
      if (status != CUDA_SUCCESS) {
        break;
      }
      std::memcpy(at, upload.from, upload.bytes);
      status = cuMemcpyHtoDAsync(upload.to, at, upload.bytes, stream);
      at += upload.bytes;
    }
    if (status == CUDA_SUCCESS) {
      status = cuEventRecord(s.copied, stream);
    }
    return status;
  }

  /* Rigid broad phase and cross-domain contacts consume the bodies after
   * each pass. Publish only a fully completed batch. On failure no state
   * was committed, so the caller can immediately repeat the pass on CPU. */
  CUfunction integrate_kernel = nullptr, project_kernel = nullptr, coupling_kernel = nullptr;
  CUdeviceptr rigid_storage = 0;
  size_t rigid_capacity = 0;

  struct Buffer {
    void *data;
    size_t bytes;
    bool read_back;

    template<typename T> explicit Buffer(MutableSpan<T> span, bool read_back = true)
        : data(span.data()), bytes(span.size() * sizeof(T)), read_back(read_back)
    {
      static_assert(sizeof(T) % 8 == 0);
    }
  };

  template<typename Launch>
  bool rigid_batch(const std::initializer_list<Buffer> arrays, const Launch &launch)
  {
    if (failed) {
      return false;
    }
    ContextScope current(context);
    if (!current.active) {
      failed = true;
      return false;
    }
    size_t total = 0;
    for (const Buffer &buffer : arrays) {
      total += buffer.bytes;
    }
    if (total > rigid_capacity) {
      CUdeviceptr storage_new;
      if (cuMemAlloc(&storage_new, total) != CUDA_SUCCESS) {
        failed = true;
        return false;
      }
      if (rigid_storage) {
        cuMemFree(rigid_storage);
      }
      rigid_storage = storage_new;
      rigid_capacity = total;
    }
    std::array<CUdeviceptr, 5> pointers{};
    int index = 0;
    CUdeviceptr at = rigid_storage;
    CUresult status = CUDA_SUCCESS;
    for (const Buffer &buffer : arrays) {
      pointers[index++] = at;
      if (status == CUDA_SUCCESS && buffer.bytes) {
        status = cuMemcpyHtoDAsync(at, buffer.data, buffer.bytes, stream);
      }
      at += buffer.bytes;
    }
    if (status == CUDA_SUCCESS) {
      status = launch(pointers);
    }
    index = 0;
    for (const Buffer &buffer : arrays) {
      if (status == CUDA_SUCCESS && buffer.read_back && buffer.bytes) {
        status = cuMemcpyDtoHAsync(buffer.data, pointers[index], buffer.bytes, stream);
      }
      index++;
    }
    const CUresult finished = cuStreamSynchronize(stream);
    failed = status != CUDA_SUCCESS || finished != CUDA_SUCCESS;
    executed |= !failed;
    return !failed;
  }

  static xpbd_gpu::Vector pack(const double3 &v) { return {v.x, v.y, v.z}; }
  static xpbd_gpu::Rotation pack(const rigid::Rotation &r) { return {r.w, r.x, r.y, r.z}; }
  static double3 unpack(const xpbd_gpu::Vector &v) { return {v.x, v.y, v.z}; }

  static xpbd_gpu::Body pack(const rigid::RigidBody &body)
  {
    const rigid::Body &s = body.state;
    return {{pack(s.position), pack(s.previous_position), pack(s.rotation),
             pack(s.previous_rotation), pack(s.inverse_inertia), s.inverse_mass},
            pack(body.linear_factor), pack(body.angular_factor), pack(s.velocity),
            pack(s.angular_velocity), {}, 0, 0};
  }

  static void publish(rigid::Body &s, const xpbd_gpu::State &result)
  {
    s.position = unpack(result.position);
    const auto &q = result.rotation;
    s.rotation = {q.w, q.x, q.y, q.z};
  }

  bool integrate(Span<rigid::RigidBody *> bodies, const double3 &gravity, double dt) override
  {
    Vector<xpbd_gpu::Body> records;
    for (const rigid::RigidBody *body : bodies) {
      if (!body->is_moving()) {
        continue;
      }
      auto record = pack(*body);
      record.acceleration = pack(gravity * body->gravity_factor + body->force / body->mass);
      record.linear_decay = std::pow(std::clamp(1.0 - body->linear_damping, 0.0, 1.0), dt);
      record.angular_decay = std::pow(std::clamp(1.0 - body->angular_damping, 0.0, 1.0), dt);
      records.append(record);
    }
    int count = int(records.size());
    if (!count) {
      return true;
    }
    if (!rigid_batch({Buffer(records.as_mutable_span())}, [&](auto ptr) {
          void *args[] = {&ptr[0], &count, &dt};
          return cuLaunchKernel(integrate_kernel, blocks(count, 128), 1, 1, 128, 1, 1, 0,
                                stream, args, nullptr);
        }))
    {
      return false;
    }
    int i = 0;
    for (rigid::RigidBody *body : bodies) {
      if (body->is_moving()) {
        rigid::Body &s = body->state;
        body->velocity_before = s.velocity;
        body->angular_velocity_before = s.angular_velocity;
        s.previous_position = s.position;
        s.previous_rotation = s.rotation;
        const auto &record = records[i++];
        publish(s, record.state);
        s.velocity = unpack(record.velocity);
        s.angular_velocity = unpack(record.angular_velocity);
      }
    }
    return true;
  }

  bool project(Span<rigid::RigidBody *> bodies,
               Span<rigid::RigidJoint *> joints,
               MutableSpan<rigid::Contact> contacts,
               double dt) override
  {
    if (joints.is_empty() && contacts.is_empty()) {
      return true;
    }
    DisjointSet<int> sets(bodies.size());
    Map<const rigid::RigidBody *, int> ids;
    Vector<xpbd_gpu::Body> states;
    for (const int i : bodies.index_range()) {
      ids.add_new(bodies[i], i);
      states.append(pack(*bodies[i]));
    }
    for (const auto *joint : joints) {
      if (joint->enabled && !joint->broken) {
        sets.join(ids.lookup(joint->a), ids.lookup(joint->b));
      }
    }
    for (const auto &contact : contacts) {
      sets.join(ids.lookup(contact.a), ids.lookup(contact.b));
    }
    struct Component {
      Vector<rigid::RigidJoint *> joints;
      Vector<rigid::Contact *> contacts;
    };
    Map<int, Component> components;
    for (auto *joint : joints) {
      if (joint->enabled && !joint->broken) {
        components.lookup_or_add_default(sets.find_root(ids.lookup(joint->a))).joints.append(joint);
      }
    }
    for (auto &contact : contacts) {
      components.lookup_or_add_default(sets.find_root(ids.lookup(contact.a))).contacts.append(&contact);
    }
    Vector<xpbd_gpu::Island> islands;
    Vector<xpbd_gpu::Joint> constraints;
    Vector<xpbd_gpu::Contact> hits;
    Vector<xpbd_gpu::Plane> planes;
    Map<const rigid::RigidBody *, int> plane_offsets;
    for (const Component &component : components.values()) {
      xpbd_gpu::Island island{};
      island.first_joint = int(constraints.size());
      island.first_contact = int(hits.size());
      for (const auto *j : component.joints) {
        xpbd_gpu::Joint row{};
        row.a = ids.lookup(j->a);
        row.b = ids.lookup(j->b);
        row.point_a = pack(j->point_a);
        row.point_b = pack(j->point_b);
        row.frame_a = pack(j->frame_a);
        row.frame_b = pack(j->frame_b);
        row.linear_load = pack(j->linear_load);
        row.angular_load = pack(j->angular_load);
        row.linear_lambda = j->linear_lambda;
        row.angular_lambda = j->angular_lambda;
        for (const int i : IndexRange(6)) {
          const auto &axis = j->axes[i];
          row.axes[i] = {axis.lower, axis.upper, axis.stiffness, axis.equilibrium, axis.spring};
          row.spring_lambdas[i] = j->spring_lambdas[i];
        }
        constraints.append(row);
      }
      for (const auto *c : component.contacts) {
        rigid::ContactShape shape;
        if (!rigid::contact_shape(*c->b, shape)) {
          /* Host BVHs and recursive compounds keep the complete ordered
           * sweep on the host, including any connected joints. */
          return false;
        }
        static_assert(int(rigid::ShapeType::ConvexHull) == int(xpbd_gpu::Hull));
        const auto type = static_cast<xpbd_gpu::Shape>(shape.type);
        const int offset = plane_offsets.lookup_or_add_cb(c->b, [&]() {
          const int first = int(planes.size());
          for (const double4 &p : shape.planes) {
            planes.append({{p.x, p.y, p.z}, p.w});
          }
          return first;
        });
        hits.append({ids.lookup(c->a), ids.lookup(c->b), pack(c->local), pack(c->local_normal),
                     pack(c->normal), pack(c->arm_a), pack(c->arm_b), c->radius,
                     c->allowed_overlap, c->friction, c->lambda_normal, c->lambda_tangent,
                     type, pack(shape.half_extents), shape.radius, shape.half_height,
                     shape.face_tolerance, shape.skin, offset, int(shape.planes.size()),
                     shape.thin_axis, shape.thin_center, shape.thin_half, c->side});
      }
      island.end_joint = int(constraints.size());
      island.end_contact = int(hits.size());
      islands.append(island);
    }
    int count = int(islands.size()), nj = int(joints.size()), nc = int(contacts.size());
    if (!count) {
      return true;
    }
    if (!rigid_batch({Buffer(states.as_mutable_span()), Buffer(constraints.as_mutable_span()),
                      Buffer(hits.as_mutable_span()), Buffer(islands.as_mutable_span(), false),
                      Buffer(planes.as_mutable_span(), false)},
                     [&](auto ptr) {
                       void *args[] = {&ptr[0], &ptr[1], &ptr[2], &ptr[3], &ptr[4],
                                       &count, &dt, &nj, &nc};
                       return cuLaunchKernel(project_kernel, blocks(count, 32), 1, 1, 32, 1, 1,
                                             0, stream, args, nullptr);
                     }))
    {
      return false;
    }
    for (const int i : bodies.index_range()) {
      publish(bodies[i]->state, states[i].state);
    }
    int ji = 0, ci = 0;
    for (const Component &component : components.values()) {
      for (auto *j : component.joints) {
        const auto &row = constraints[ji++];
        j->linear_load = unpack(row.linear_load);
        j->angular_load = unpack(row.angular_load);
        j->linear_lambda = row.linear_lambda;
        j->angular_lambda = row.angular_lambda;
        std::copy_n(row.spring_lambdas, 6, j->spring_lambdas.begin());
      }
      for (auto *c : component.contacts) {
        const auto &hit = hits[ci++];
        c->side = hit.side;
        c->lambda_normal = hit.lambda_normal;
        c->lambda_tangent = hit.lambda_tangent;
        c->arm_a = unpack(hit.arm_a);
        c->arm_b = unpack(hit.arm_b);
        c->normal = unpack(hit.normal);
      }
    }
    return true;
  }

  bool solve_coupling(Span<double> matrix, MutableSpan<double> impulses) override
  {
    int n = int(impulses.size());
    Array<double> result{Span<double>(impulses)};
    Array<double> factors(matrix);
    if (!rigid_batch({Buffer(factors.as_mutable_span(), false), Buffer(result.as_mutable_span())},
                     [&](auto ptr) {
                       void *args[] = {&ptr[0], &ptr[1], &n};
                       return cuLaunchKernel(coupling_kernel, 1, 1, 1, 128, 1, 1, 0,
                                             stream, args, nullptr);
                     }) ||
        !std::isfinite(result[0]))
    {
      return false;
    }
    impulses.copy_from(result);
    return true;
  }

  ~CudaSolver() override
  {
    if (!context) {
      return;
    }
    {
      ContextScope current(context);
      if (current.active) {
        if (stream) {
          cuStreamSynchronize(stream);
        }
        clear_graphs();
        contact_solver.reset();
        clear_materials();
        if (rigid_storage) {
          cuMemFree(rigid_storage);
        }
        if (storage) {
          cuMemFree(storage);
        }
        for (int i = 1; i < branch_count; i++) {
          if (branches[i]) {
            cuStreamDestroy(branches[i]);
          }
        }
        for (CUevent event : branch_events) {
          if (event) {
            cuEventDestroy(event);
          }
        }
        if (fork_event) {
          cuEventDestroy(fork_event);
        }
        for (const Staging &s : staging) {
          if (s.host) {
            cuMemFreeHost(s.host);
          }
          if (s.copied) {
            cuEventDestroy(s.copied);
          }
        }
        if (stream) {
          cuStreamDestroy(stream);
        }
        if (module) {
          cuModuleUnload(module);
        }
      }
    }
    cuDevicePrimaryCtxRelease(device);
  }

  CUresult initialize(const int ordinal)
  {
    CUresult status = cuDeviceGet(&device, ordinal);
    if (status == CUDA_SUCCESS) {
      status = cuDevicePrimaryCtxRetain(&context, device);
    }
    if (status != CUDA_SUCCESS) {
      return status;
    }
    ContextScope current(context);
    if (!current.active) {
      return CUDA_ERROR_INVALID_CONTEXT;
    }
    status = cuModuleLoadData(&module, datatoc_xpbd_kernel);
#ifdef WITH_XPBD_CUDA_LEGACY
    if (status != CUDA_SUCCESS) {
      status = cuModuleLoadData(&module, datatoc_xpbd_kernel_legacy);
    }
#endif
    if (status == CUDA_SUCCESS) {
      status = cuModuleGetFunction(&predict_kernel, module, "xpbd_predict");
    }
    if (status == CUDA_SUCCESS) {
      status = cuModuleGetFunction(&material_kernel, module, "xpbd_material_groups");
    }
    if (status == CUDA_SUCCESS) {
      status = cuModuleGetFunction(&strand_kernel, module, "xpbd_strand_groups");
    }
    if (status == CUDA_SUCCESS) {
      status = cuModuleGetFunction(&particle_kernel, module, "xpbd_particle_pass");
    }
    if (status == CUDA_SUCCESS) {
      status = cuModuleGetFunction(&embedding_kernel, module, "xpbd_embed");
    }
    if (status == CUDA_SUCCESS) {
      status = cuModuleGetFunction(&integrate_kernel, module, "xpbd_rigid_integrate");
    }
    if (status == CUDA_SUCCESS) {
      status = cuModuleGetFunction(&project_kernel, module, "xpbd_rigid_project");
    }
    if (status == CUDA_SUCCESS) {
      status = cuModuleGetFunction(&coupling_kernel, module, "xpbd_rigid_coupling");
    }
    if (status == CUDA_SUCCESS) {
      status = cuStreamCreate(&stream, CU_STREAM_NON_BLOCKING);
    }
    branches[0] = stream;
    for (int i = 1; i < branch_count && status == CUDA_SUCCESS; i++) {
      status = cuStreamCreate(&branches[i], CU_STREAM_NON_BLOCKING);
    }
    for (int i = 0; i < branch_count && status == CUDA_SUCCESS; i++) {
      status = cuEventCreate(&branch_events[i], CU_EVENT_DISABLE_TIMING);
    }
    if (status == CUDA_SUCCESS) {
      status = cuEventCreate(&fork_event, CU_EVENT_DISABLE_TIMING);
    }
    if (status == CUDA_SUCCESS) {
      contact_solver = create_cuda_contacts(module, stream, status);
    }
    /* Without graphs, the recorded launches run one after another as before. */
    use_graphs = status == CUDA_SUCCESS && graph_api.load();
    return status;
  }

  /** Record a launch of \a grid blocks of \a block threads that touches \a bodies. */
  template<typename... Args>
  void record(CUfunction kernel, int grid, int block, BodyMask bodies, const Args &...args)
  {
    if (grid <= 0) {
      return;
    }
    pending.append_as();
    Command &command = pending.last();
    command.kernel = kernel;
    command.grid = unsigned(grid);
    command.block = unsigned(block);
    command.bodies = bodies ? bodies : all_bodies;
    (command.push(args), ...);
    unplaced |= command.bodies;
  }

  static int blocks(const int count, const int block)
  {
    return count > 0 ? 1 + (count - 1) / block : 0;
  }

  /** Run the recorded launches. Call before anything else uses #stream. */
  CUresult flush()
  {
    if (pending.is_empty() || deferred_status != CUDA_SUCCESS) {
      pending.clear();
      return deferred_status;
    }
    CUresult status = use_graphs ? launch_graph() : launch_direct();
    pending.clear();
    if (status != CUDA_SUCCESS) {
      deferred_status = status;
    }
    return status;
  }

  CUresult launch_direct()
  {
    for (const Command &command : pending) {
      const CUresult status = command.launch(stream);
      if (status != CUDA_SUCCESS) {
        return status;
      }
    }
    return CUDA_SUCCESS;
  }

  CUresult launch_graph()
  {
    const uint64_t key = hash_commands(pending);
    const auto [first, last] = graphs.equal_range(key);
    for (auto it = first; it != last; ++it) {
      if (it->second.commands.as_span() == pending.as_span()) {
        return graph_api.launch(it->second.exec, stream);
      }
    }
    CudaGraphExec exec = nullptr;
    if (capture(exec) != CUDA_SUCCESS) {
      /* Capture failed, so launch as before from now on. */
      use_graphs = false;
      clear_graphs();
      return launch_direct();
    }
    if (graphs.size() >= 256) {
      clear_graphs();
    }
    const CUresult status = graph_api.launch(exec, stream);
    graphs.emplace(key, CachedGraph{pending, exec});
    return status;
  }

  /** Record the pending launches into a graph, a branch per body as far as they allow. */
  CUresult capture(CudaGraphExec &exec)
  {
    CUresult status = graph_api.begin_capture(stream, CudaGraphApi::capture_relaxed);
    if (status != CUDA_SUCCESS) {
      return status;
    }
    std::array<int, 64> last_branch;
    last_branch.fill(-1);
    std::array<bool, branch_count> joined{};
    joined[0] = true;
    status = cuEventRecord(fork_event, stream);
    for (const Command &command : pending) {
      const int branch = std::countr_zero(command.bodies) % branch_count;
      CUstream target = branches[branch];
      if (status == CUDA_SUCCESS && !joined[branch]) {
        status = cuStreamWaitEvent(target, fork_event, 0);
        joined[branch] = true;
      }
      /* Wait for whichever branches touched these bodies last. */
      uint32_t waits = 0;
      for (BodyMask bits = command.bodies; bits; bits &= bits - 1) {
        const int other = last_branch[std::countr_zero(bits)];
        if (other >= 0 && other != branch) {
          waits |= 1u << other;
        }
      }
      for (; waits && status == CUDA_SUCCESS; waits &= waits - 1) {
        status = cuStreamWaitEvent(target, branch_events[std::countr_zero(waits)], 0);
      }
      if (status == CUDA_SUCCESS) {
        status = command.launch(target);
      }
      if (status == CUDA_SUCCESS) {
        status = cuEventRecord(branch_events[branch], target);
      }
      for (BodyMask bits = command.bodies; bits; bits &= bits - 1) {
        last_branch[std::countr_zero(bits)] = branch;
      }
    }
    /* Every branch joins the stream again before the capture ends. */
    for (int i = 1; i < branch_count && status == CUDA_SUCCESS; i++) {
      if (joined[i]) {
        status = cuEventRecord(branch_events[i], branches[i]);
        if (status == CUDA_SUCCESS) {
          status = cuStreamWaitEvent(stream, branch_events[i], 0);
        }
      }
    }
    CudaGraph graph = nullptr;
    const CUresult ended = graph_api.end_capture(stream, &graph);
    if (status == CUDA_SUCCESS) {
      status = ended;
    }
    if (status == CUDA_SUCCESS) {
      status = graph_api.instantiate(&exec, graph, 0);
    }
    if (graph) {
      graph_api.destroy(graph);
    }
    return status;
  }

  void clear_graphs()
  {
    for (const auto &item : graphs) {
      graph_api.destroy_exec(item.second.exec);
    }
    graphs.clear();
  }

  BodyMask bodies_of(const IndexRange points) const
  {
    BodyMask mask = 0;
    for (const int b : body_points.index_range()) {
      if (!body_points[b].intersect(points).is_empty()) {
        mask |= body_bit(b);
      }
    }
    return mask ? mask : all_bodies;
  }

  int body_of(const int point) const
  {
    for (const int b : body_points.index_range()) {
      if (body_points[b].contains(point)) {
        return b;
      }
    }
    return 63;
  }

  /** The bodies of every point index in \a points. */
  BodyMask bodies_of(const Span<int> points) const
  {
    BodyMask mask = 0;
    for (const int point : points) {
      mask |= body_bit(body_of(point));
    }
    return mask ? mask : all_bodies;
  }

  bool predict(World &world, Span<PinTick> pins, double dt) override
  {
    Particles &particles = world.particles;
    double3 gravity = world.settings.gravity;
    static_assert(sizeof(double3) == 3 * sizeof(double));
    int count = int(particles.positions.size());
    if (!count) {
      return true;
    }
    ContextScope current(context);
    CUresult status = current.active ? flush() : CUDA_ERROR_INVALID_CONTEXT;
    if (current.active && materials_dirty) {
      clear_materials();
    }
    body_points.clear();
    for (const Body &body : world.bodies) {
      body_points.append(body.points);
    }
    const size_t vectors = size_t(count) * sizeof(double3);
    if (status == CUDA_SUCCESS && count > capacity) {
      CUdeviceptr grown = 0;
      status = cuMemAlloc(
          &grown, 3 * vectors + size_t(count) * (sizeof(double) + sizeof(CudaParticleSettings)));
      if (status == CUDA_SUCCESS) {
        if (storage) {
          cuStreamSynchronize(stream);
          clear_graphs();
          cuMemFree(storage);
        }
        storage = grown;
        capacity = count;
      }
    }
    velocities = storage + vectors;
    masses = velocities + vectors;
    previous = masses + size_t(count) * sizeof(double);
    settings = previous + vectors;
    particle_settings.reinitialize(count);
    for (const int b : world.bodies.index_range()) {
      const Body &body = world.bodies[b];
      std::optional<MaterialProperty> partial;
      const MaterialProperty &decay = dt == world.settings.step_seconds ?
                                          body.substep_decay :
                                          partial.emplace(
                                              damping_factors(body.settings.damping, dt));
      for (const int vertex : body.points) {
        CudaParticleSettings &p = particle_settings[vertex];
        p = {};
        p.velocity_decay = decay[vertex - int(body.points.start())];
        p.use_floor = body.settings.use_floor;
        p.floor_height = body.settings.floor_height;
        p.floor_friction = body.settings.floor_friction;
        p.pin_damping = 1.0;
      }
      for (const int i : body.pins.index_range()) {
        const int vertex = body.pins[i];
        CudaParticleSettings &p = particle_settings[vertex];
        p.pin_strength = pins[b].strengths[i];
        std::copy_n(&pins[b].targets[i].x, 3, p.target);
        if (!pins[b].target_velocities.is_empty() && p.pin_strength > 0 && p.pin_strength < 1 &&
            body.settings.pin_damping[i] > 0 && particles.inverse_masses[vertex] > 0)
        {
          std::copy_n(&pins[b].target_velocities[i].x, 3, p.target_velocity);
          const double frequency = 60.0 * std::sqrt(p.pin_strength / (1.0 - p.pin_strength));
          p.pin_damping = std::exp(-2.0 * body.settings.pin_damping[i] * frequency * dt);
        }
      }
    }
    /* After the first substep of a frame, the particles are still on the device. */
    if (status == CUDA_SUCCESS && !on_device) {
      status = cuMemcpyHtoDAsync(storage, particles.positions.data(), vectors, stream);
    }
    if (status == CUDA_SUCCESS && !on_device) {
      status = cuMemcpyHtoDAsync(velocities, particles.velocities.data(), vectors, stream);
    }
    if (status == CUDA_SUCCESS) {
      status = stage({{masses, particles.inverse_masses.data(), count * sizeof(double)},
                      {settings,
                       particle_settings.data(),
                       size_t(count) * sizeof(CudaParticleSettings)}});
    }
    if (status == CUDA_SUCCESS) {
      status = cuMemcpyDtoDAsync(previous, storage, vectors, stream);
    }
    if (status == CUDA_SUCCESS) {
      record(predict_kernel,
             blocks(count, 256),
             256,
             all_bodies,
             storage,
             velocities,
             masses,
             settings,
             count,
             gravity.x,
             gravity.y,
             gravity.z,
             dt);
    }
    if (status == CUDA_SUCCESS && world.rigid) {
      status = flush();
      if (status == CUDA_SUCCESS) {
        status = cuMemcpyDtoHAsync(particles.velocities.data(), velocities, vectors, stream);
      }
    }
    on_device = status == CUDA_SUCCESS;
    return check(status, world.device_error);
  }

  static bool check(CUresult status, std::string &error)
  {
    if (status == CUDA_SUCCESS) {
      return true;
    }
    const char *description = nullptr;
    cuGetErrorString(status, &description);
    error = description ? description : "CUDA physics kernel failed";
    return false;
  }

  CUresult ensure_positions(const Particles &particles)
  {
    if (on_device) {
      return deferred_status;
    }
    CUresult status = flush();
    if (status == CUDA_SUCCESS) {
      status = cuMemcpyHtoDAsync(storage,
                                 particles.positions.data(),
                                 particles.positions.size() * sizeof(double3),
                                 stream);
    }
    /* The host may have moved any point. */
    unplaced = all_bodies;
    on_device = status == CUDA_SUCCESS;
    return status;
  }

  bool host_positions(World &world) override
  {
    if (!on_device) {
      return true;
    }
    ContextScope current(context);
    Particles &particles = world.particles;
    const size_t bytes = particles.positions.size() * sizeof(double3);
    CUresult status = current.active ? flush() : CUDA_ERROR_INVALID_CONTEXT;
    if (status == CUDA_SUCCESS) {
      status = cuMemcpyDtoHAsync(particles.velocities.data(), velocities, bytes, stream);
    }
    if (status == CUDA_SUCCESS) {
      status = cuMemcpyDtoHAsync(particles.previous.data(), previous, bytes, stream);
    }
    return read_positions(particles, status, current, world.device_error);
  }

  bool contacts_overflowed(World &world, bool &overflowed) override
  {
    overflowed = false;
    if (!contact_solver) {
      return true;
    }
    ContextScope current(context);
    CUresult status = current.active ? flush() : CUDA_ERROR_INVALID_CONTEXT;
    if (status == CUDA_SUCCESS) {
      status = contact_solver->overflowed(overflowed, world.sticking_faces);
    }
    return check(status, world.device_error);
  }

  bool read_positions(Particles &particles,
                      CUresult status,
                      const ContextScope &current,
                      std::string &error)
  {
    if (status == CUDA_SUCCESS) {
      status = flush();
    }
    if (status == CUDA_SUCCESS) {
      result.reinitialize(particles.positions.size());
      status = cuMemcpyDtoHAsync(result.data(), storage, result.size() * sizeof(double3), stream);
    }
    if (current.active) {
      const CUresult finished = cuStreamSynchronize(stream);
      if (status == CUDA_SUCCESS) {
        status = finished;
      }
    }
    if (!check(status, error)) {
      return false;
    }
    on_device = false;
    particles.positions.as_mutable_span().copy_from(result);
    return true;
  }

  void clear_materials()
  {
    /* Cached graphs launch into these buffers. */
    pending.clear();
    if (stream) {
      cuStreamSynchronize(stream);
    }
    clear_graphs();
    if (links) {
      cuMemFree(links);
      links = corner_offsets = corners = 0;
    }
    embedding_groups.clear();
    for (const auto &item : orientations) {
      if (item.second.elements) {
        cuMemFree(item.second.elements);
      }
    }
    orientations.clear();
    for (const auto &item : closures) {
      if (item.second.elements) {
        cuMemFree(item.second.elements);
      }
    }
    closures.clear();
    for (const auto &item : materials) {
      if (item.second.elements) {
        cuMemFree(item.second.elements);
      }
    }
    materials.clear();
    materials_dirty = false;
  }

  void invalidate_materials() override
  {
    materials_dirty = true;
  }

  BodyMask element_bodies(const CudaTetrahedron &element) const
  {
    return bodies_of(Span<int>(element.vertices, 4));
  }
  BodyMask element_bodies(const CudaSurfaceConstraint &element) const
  {
    return bodies_of(Span<int>(element.vertices, 4));
  }
  BodyMask element_bodies(const CudaStrandRow &element) const
  {
    return bodies_of(Span<int>(element.points, 3));
  }

  template<typename T>
  CUresult upload(Span<T> packed, const Coloring &colors, MaterialBuffer &buffer)
  {
    buffer.colors = &colors;
    if (packed.is_empty()) {
      return CUDA_SUCCESS;
    }
    buffer.bodies = 0;
    for (const T &element : packed) {
      buffer.bodies |= element_bodies(element);
    }
    const size_t bytes = packed.size() * sizeof(T);
    const size_t offsets_bytes = colors.offsets.size() * sizeof(int);
    CUresult status = cuMemAlloc(&buffer.elements, bytes + offsets_bytes);
    if (status == CUDA_SUCCESS) {
      buffer.offsets = buffer.elements + bytes;
      status = cuMemcpyHtoDAsync(buffer.elements, packed.data(), bytes, stream);
    }
    if (status == CUDA_SUCCESS) {
      status = cuMemcpyHtoDAsync(buffer.offsets, colors.offsets.data(), offsets_bytes, stream);
    }
    const CUresult finished = cuStreamSynchronize(stream);
    return status == CUDA_SUCCESS ? finished : status;
  }

  CUresult upload_volume(const TetrahedronSet &volume, MaterialBuffer &buffer)
  {
    Array<CudaTetrahedron> packed(volume.cells.size());
    for (const int i : volume.coloring.order.index_range()) {
      const Tetrahedron &tet = volume.cells[volume.coloring.order[i]];
      CudaTetrahedron &out = packed[i];
      std::copy_n(tet.vertices.data(), 4, out.vertices);
      out.inverse_rest_determinant = tet.inverse_rest_determinant;
      out.shear_compliance = tet.shear_compliance;
      out.volume_compliance = tet.volume_compliance;
      out.fiber_compliance = tet.fiber_compliance;
      out.fiber_lambda = 0.0;
      for (int j = 0; j < 3; j++) {
        out.fiber[j] = tet.fiber[j];
      }
      for (int j = 0; j < 3; j++) {
        for (int k = 0; k < 3; k++) {
          out.rest_inverse[j][k] = tet.rest_inverse[j][k];
        }
      }
      out.shear_lambda = out.volume_lambda = 0.0;
    }
    return upload(packed.as_span(), volume.coloring, buffer);
  }

  static CudaStrandRow strand_row(const StrandSet &set, int constraint)
  {
    CudaStrandRow row{};
    if (constraint >= 0) {
      const auto &edge = set.edges[constraint];
      row.points[0] = edge.vertices.x;
      row.points[1] = row.points[2] = edge.vertices.y;
      row.rest = edge.rest_length;
      row.compliance = edge.compliance;
    }
    else {
      const auto &bend = set.bends[-1 - constraint];
      row.points[0] = bend.vertices.z;
      row.points[1] = bend.vertices.x;
      row.points[2] = bend.vertices.y;
      row.bend = 1;
      row.rest = bend.rest_height;
      row.compliance = bend.compliance;
    }
    return row;
  }

  CUresult upload_chains(const StrandSet &set, MaterialBuffer &buffer)
  {
    const auto &colors = set.chain_coloring;
    Array<CudaChain> chains(colors.order.size());
    Array<CudaStrandRow> rows(set.chain_constraints.size());
    const size_t rows_base = chains.size() * sizeof(CudaChain);
    const size_t lower_base = rows_base + rows.size() * sizeof(CudaStrandRow);
    const size_t solution_base = lower_base +
                                 size_t(rows.size()) * 2 * cuda_strand_width * sizeof(double);
    const size_t offsets_base = solution_base + size_t(rows.size()) * 2 * sizeof(double);
    const size_t offsets_bytes = colors.offsets.size() * sizeof(int);
    buffer.colors = &colors;
    if (!rows.is_empty()) {
      buffer.bodies = 0;
      for (const int j : rows.index_range()) {
        rows[j] = strand_row(set, set.chain_constraints[j]);
        buffer.bodies |= element_bodies(rows[j]);
      }
      for (const int i : chains.index_range()) {
        const int c = colors.order[i];
        const size_t first = set.chain_offsets[c];
        chains[i] = {rows_base + first * sizeof(CudaStrandRow),
                     lower_base + first * 2 * cuda_strand_width * sizeof(double),
                     solution_base + first * 2 * sizeof(double),
                     set.chain_offsets[c + 1] - set.chain_offsets[c]};
      }
      CUresult status = cuMemAlloc(&buffer.elements, offsets_base + offsets_bytes);
      if (status == CUDA_SUCCESS) {
        buffer.offsets = buffer.elements + offsets_base;
        status = cuMemcpyHtoDAsync(buffer.elements, chains.data(), rows_base, stream);
      }
      if (status == CUDA_SUCCESS) {
        status = cuMemcpyHtoDAsync(
            buffer.elements + rows_base, rows.data(), rows.size() * sizeof(CudaStrandRow), stream);
      }
      if (status == CUDA_SUCCESS) {
        status = cuMemcpyHtoDAsync(buffer.offsets, colors.offsets.data(), offsets_bytes, stream);
      }
      const CUresult finished = cuStreamSynchronize(stream);
      if (status != CUDA_SUCCESS || finished != CUDA_SUCCESS) {
        return status == CUDA_SUCCESS ? finished : status;
      }
    }
    Array<CudaStrandRow> loop(set.loop_closures.size());
    for (const int i : loop.index_range()) {
      loop[i] = strand_row(set, set.loop_closures[set.closure_coloring.order[i]]);
    }
    return upload(loop.as_span(), set.closure_coloring, closures[&set]);
  }

  CUresult upload_set(const ConstraintSet &set, MaterialBuffer &buffer)
  {
    if (set.kind() == ConstraintSet::Kind::Strand) {
      return upload_chains(static_cast<const StrandSet &>(set), buffer);
    }
    if (set.kind() == ConstraintSet::Kind::Volume) {
      return upload_volume(static_cast<const TetrahedronSet &>(set), buffer);
    }
    if (set.kind() == ConstraintSet::Kind::Stretch) {
      const auto &stretch = static_cast<const TriangleStretchSet &>(set);
      Array<CudaSurfaceConstraint> packed(stretch.triangles.size());
      for (const int i : packed.index_range()) {
        const SkinTriangle &t = stretch.triangles[stretch.coloring.order[i]];
        packed[i] = {{t.vertices[0], t.vertices[1], t.vertices[2], t.vertices[0]},
                     {t.inv_x, t.inv_xy, t.inv_y},
                     t.shear,
                     t.compliance,
                     {},
                     t.fabric};
      }
      buffer.cloth_fit = stretch.fit;
      if (buffer.elements) {
        /* The preceding substep has already been queued by predict(). Update the rest
         * matrices in place, keeping graph pointers and coloring valid. The first material
         * pass of each tick starts with zero multipliers. */
        return stage({{buffer.elements, packed.data(), size_t(packed.size()) * sizeof(packed[0])}});
      }
      return upload(packed.as_span(), stretch.coloring, buffer);
    }
    if (set.kind() == ConstraintSet::Kind::Bending) {
      const auto &bend = static_cast<const HingeBendingSet &>(set);
      Array<CudaSurfaceConstraint> packed(bend.hinges.size());
      for (const int i : packed.index_range()) {
        const SkinHinge &h = bend.hinges[bend.coloring.order[i]];
        packed[i] = {{h.vertices[0], h.vertices[1], h.vertices[2], h.vertices[3]},
                     {h.relaxation_time, 0, 0},
                     h.rest_angle,
                     h.compliance,
                     {}};
      }
      return upload(packed.as_span(), bend.coloring, buffer);
    }
    const auto &attachments = static_cast<const AttachmentSet &>(set);
    Array<CudaSurfaceConstraint> packed(attachments.attachments.size());
    for (const int i : packed.index_range()) {
      const Attachment &a = attachments.attachments[attachments.coloring.order[i]];
      packed[i] = {{a.point, a.triangle[0], a.triangle[1], a.triangle[2]},
                   {a.weights.x, a.weights.y, a.weights.z},
                   a.rest_length,
                   a.strength,
                   {}};
    }
    return upload(packed.as_span(), attachments.coloring, buffer);
  }

  CUresult solve_set(MaterialBuffer &buffer,
                     CUdeviceptr masses,
                     int kind,
                     double inv_dt2,
                     int reset,
                     double contraction = 0.0)
  {
    const Coloring &colors = *buffer.colors;
    const int groups = int(colors.offsets.size()) - 1;
    int serial = colors.last_is_serial ? groups - 1 : -1;
    const bool single_block = colors.order.size() <= (kind == 5 ? 128 : 2048);
    /* Double precision runs on few units per multiprocessor, so a color's constraints are spread
     * over as many multiprocessors as possible, a warp each. */
    const int block = single_block ? 128 : 32;
    for (int group = 0; group < groups;) {
      int end = single_block ? groups : group + 1;
      const int count = colors.offsets[end] - colors.offsets[group];
      if (count) {
        record(kind >= 5 ? strand_kernel : material_kernel,
               single_block ? 1 : blocks(count, block),
               block,
               buffer.bodies,
               storage,
               masses,
               buffer.elements,
               buffer.offsets,
               group,
               end,
               serial,
               kind,
               inv_dt2,
               reset,
               previous,
               contraction);
      }
      group = end;
    }
    return deferred_status;
  }

  bool solve_materials(Particles &particles,
                       Body &body,
                       double inv_dt2,
                       bool first_pass,
                       std::string &error) override
  {
    ContextScope current(context);
    CUresult status = current.active ? CUDA_SUCCESS : CUDA_ERROR_INVALID_CONTEXT;
    for (auto &set : body.constraints) {
      if (status != CUDA_SUCCESS) {
        break;
      }
      if (set.get() == body.routed_strand) {
        continue; /* Variable stretch gradients were solved on the host. */
      }
      auto [it, inserted] = materials.try_emplace(set.get());
      MaterialBuffer &buffer = it->second;
      if (inserted || (set.get() == body.cloth_stretch &&
                       buffer.cloth_fit != body.cloth_stretch->fit))
      {
        status = upload_set(*set, buffer);
      }
      if (status != CUDA_SUCCESS) {
        continue;
      }
      const bool strand = set->kind() == ConstraintSet::Kind::Strand;
      if (!buffer.elements && !strand) {
        continue;
      }
      status = ensure_positions(particles);
      if (status == CUDA_SUCCESS && buffer.elements) {
        status = solve_set(buffer,
                           masses,
                           strand ? 5 : int(set->kind()),
                           inv_dt2,
                           first_pass,
                           set.get() == body.volume ? body.volume->contraction : 0.0);
      }
      if (status == CUDA_SUCCESS && strand) {
        MaterialBuffer &loop = closures.at(static_cast<const StrandSet *>(set.get()));
        if (loop.elements) {
          status = solve_set(loop, masses, 6, inv_dt2, first_pass);
        }
      }
    }
    if (status == CUDA_SUCCESS && !body.pins.is_empty()) {
      status = ensure_positions(particles);
      if (status == CUDA_SUCCESS) {
        status = particle_pass(body.points, 0, inv_dt2);
      }
    }
    return check(status, error);
  }

  CUresult particle_pass(IndexRange points, int operation, double timestep)
  {
    const int start = int(points.start()), count = int(points.size());
    record(particle_kernel,
           blocks(count, 256),
           256,
           bodies_of(points),
           storage,
           previous,
           velocities,
           masses,
           settings,
           start,
           count,
           operation,
           timestep);
    return deferred_status;
  }

  bool finish_pass(World &world) override
  {
    const bool floor = std::any_of(world.bodies.begin(), world.bodies.end(), [](const Body &b) {
      return b.settings.use_floor;
    });
    const bool orientation = std::any_of(
        world.bodies.begin(), world.bodies.end(), [](const Body &b) {
          return b.volume && !b.volume->orientation_cells.is_empty();
        });
    if (!floor && !orientation) {
      return true;
    }
    Particles &p = world.particles;
    ContextScope current(context);
    CUresult status = current.active ? ensure_positions(p) : CUDA_ERROR_INVALID_CONTEXT;
    for (const Body &b : world.bodies) {
      if (status != CUDA_SUCCESS || !b.volume || b.volume->orientation_cells.is_empty()) {
        continue;
      }
      auto [it, inserted] = orientations.try_emplace(b.volume);
      MaterialBuffer &buffer = it->second;
      if (inserted) {
        const Coloring &colors = b.volume->orientation_coloring;
        Array<CudaSurfaceConstraint> packed(colors.order.size());
        for (const int i : packed.index_range()) {
          const auto &tet = b.volume->cells[b.volume->orientation_cells[colors.order[i]]];
          packed[i] = {{tet.vertices[0], tet.vertices[1], tet.vertices[2], tet.vertices[3]},
                       {},
                       tet.inverse_rest_determinant,
                       0,
                       {}};
        }
        status = upload(packed.as_span(), colors, buffer);
      }
      if (status == CUDA_SUCCESS) {
        status = solve_set(buffer, masses, 4, 0, false);
      }
    }
    /* A pass per body, so that the bodies stay on their own branches. */
    for (const Body &b : world.bodies) {
      if (status == CUDA_SUCCESS && b.settings.use_floor) {
        status = particle_pass(b.points, 1, 0);
      }
    }
    return check(status, world.device_error);
  }

  bool update_velocities(World &world, double dt) override
  {
    Particles &p = world.particles;
    const size_t bytes = p.positions.size() * sizeof(double3);
    ContextScope current(context);
    CUresult status = current.active ? ensure_positions(p) : CUDA_ERROR_INVALID_CONTEXT;
    if (status == CUDA_SUCCESS) {
      status = particle_pass(p.positions.index_range(), 2, dt);
    }
    /* The particles stay on the device for the next substep, unless rigid bodies use them. */
    if (!world.rigid) {
      if (status == CUDA_SUCCESS) {
        status = deferred_status;
      }
      return check(status, world.device_error);
    }
    if (status == CUDA_SUCCESS) {
      status = flush();
    }
    if (status == CUDA_SUCCESS) {
      status = cuMemcpyDtoHAsync(p.velocities.data(), velocities, bytes, stream);
    }
    return read_positions(p, status, current, world.device_error);
  }

  /**
   * Group the embeddings by the bodies they join, such as each character's cloth and flesh, in
   * their order otherwise. Each point then gathers its triangles' corners in the same order.
   */
  Array<int> group_embeddings(const World &world)
  {
    const int bodies = int(world.bodies.size());
    Array<int> parent(bodies + 1);
    std::iota(parent.begin(), parent.end(), 0);
    const auto find = [&](int b) {
      while (parent[b] != b) {
        b = parent[b] = parent[parent[b]];
      }
      return b;
    };
    /* Points outside every body share the last entry. */
    Array<int> body(world.particles.positions.size(), bodies);
    for (const int b : IndexRange(bodies)) {
      body.as_mutable_span().slice(world.bodies[b].points).fill(b);
    }
    for (const Embedding &e : world.embeddings) {
      for (const int corner : {e.triangle.x, e.triangle.y, e.triangle.z}) {
        parent[find(body[corner])] = find(body[e.point]);
      }
    }
    Map<int, int> group_of_root;
    Array<int> group(world.embeddings.size());
    for (const int i : world.embeddings.index_range()) {
      const int root = find(body[world.embeddings[i].point]);
      group[i] = group_of_root.lookup_or_add(root, int(group_of_root.size()));
    }
    Array<int> order(world.embeddings.size());
    std::iota(order.begin(), order.end(), 0);
    std::stable_sort(
        order.begin(), order.end(), [&](const int a, const int b) { return group[a] < group[b]; });
    embedding_groups.clear();
    embedding_groups.resize(group_of_root.size());
    for (const int b : IndexRange(bodies + 1)) {
      if (const int *index = group_of_root.lookup_ptr(find(b))) {
        embedding_groups[*index].bodies |= b < bodies ? body_bit(b) : all_bodies;
      }
    }
    /* A point gathers every displacement on it, so each group carries over its own points only:
     * those of its bodies, and for the group of points outside the bodies, those points. */
    for (const int point : body.index_range()) {
      const int *index = group_of_root.lookup_ptr(find(body[point]));
      if (!index) {
        continue;
      }
      Vector<IndexRange> &points = embedding_groups[*index].points;
      if (!points.is_empty() && points.last().one_after_last() == point) {
        points.last() = IndexRange(points.last().start(), points.last().size() + 1);
      }
      else {
        points.append(IndexRange(point, 1));
      }
    }
    for (const int i : order.index_range()) {
      EmbeddingGroup &g = embedding_groups[group[order[i]]];
      g.embeddings = g.embeddings.is_empty() ?
                         IndexRange(i, 1) :
                         IndexRange(g.embeddings.start(), g.embeddings.size() + 1);
    }
    groups_disjoint = true;
    BodyMask seen = 0;
    for (const EmbeddingGroup &g : embedding_groups) {
      groups_disjoint &= (seen & g.bodies) == 0;
      seen |= g.bodies;
    }
    return order;
  }

  CUresult upload_embeddings(const World &world)
  {
    const Array<int> order = group_embeddings(world);
    Array<CudaEmbedding> packed(world.embeddings.size());
    Array<int> offsets(world.particles.positions.size() + 1, 0);
    for (const int i : packed.index_range()) {
      const Embedding &e = world.embeddings[order[i]];
      packed[i] = {e.point,
                   {e.triangle.x, e.triangle.y, e.triangle.z},
                   {e.weights.x, e.weights.y, e.weights.z},
                   {e.offset.x, e.offset.y, e.offset.z},
                   {},
                   e.turns_with_triangle};
      for (int j = 0; j < 3; j++) {
        offsets[e.triangle[j] + 1]++;
      }
    }
    std::partial_sum(offsets.begin(), offsets.end(), offsets.begin());
    Array<int> next(offsets);
    Array<int> refs(3 * packed.size());
    for (const int i : packed.index_range()) {
      for (int j = 0; j < 3; j++) {
        refs[next[packed[i].corners[j]]++] = i * 3 + j;
      }
    }
    const size_t bytes = packed.size() * sizeof(CudaEmbedding);
    CUresult status = cuMemAlloc(&links, bytes + (offsets.size() + refs.size()) * sizeof(int));
    if (status == CUDA_SUCCESS) {
      corner_offsets = links + bytes;
      corners = corner_offsets + offsets.size() * sizeof(int);
      status = cuMemcpyHtoDAsync(links, packed.data(), bytes, stream);
    }
    if (status == CUDA_SUCCESS) {
      status = cuMemcpyHtoDAsync(
          corner_offsets, offsets.data(), offsets.size() * sizeof(int), stream);
    }
    if (status == CUDA_SUCCESS) {
      status = cuMemcpyHtoDAsync(corners, refs.data(), refs.size() * sizeof(int), stream);
    }
    const CUresult finished = cuStreamSynchronize(stream);
    return status == CUDA_SUCCESS ? finished : status;
  }

  bool contacts(World &world,
                const FrameInputs &inputs,
                const contact::Frame &frame,
                Span<int> attached,
                int body,
                double dt) override
  {
    ContextScope current(context);
    CUresult status = current.active ? ensure_positions(world.particles) :
                                       CUDA_ERROR_INVALID_CONTEXT;
    /* The contact solver launches on the stream itself, after what was recorded before it. */
    if (status == CUDA_SUCCESS) {
      status = flush();
    }
    if (status == CUDA_SUCCESS) {
      status = contact_solver->solve(
          world, inputs, frame, attached, body, dt, storage, previous, masses, !world.rigid);
    }
    unplaced |= body >= 0 ? body_bit(body) : all_bodies;
    return check(status, world.device_error);
  }

  bool embed(World &world, bool carry) override
  {
    ContextScope current(context);
    CUresult status = current.active ? ensure_positions(world.particles) :
                                       CUDA_ERROR_INVALID_CONTEXT;
    if (status == CUDA_SUCCESS && !links) {
      status = flush();
      if (status == CUDA_SUCCESS) {
        status = upload_embeddings(world);
      }
    }
    for (const EmbeddingGroup &group : embedding_groups) {
      if (status != CUDA_SUCCESS) {
        break;
      }
      /* Embeddings already placed on bodies that haven't moved since would stay where they are,
       * so they wait. The other character's embeddings then don't hold up this one's bodies. */
      if (carry && groups_disjoint && !(unplaced & group.bodies)) {
        continue;
      }
      if (carry) {
        for (const IndexRange points : group.points) {
          record(embedding_kernel,
                 blocks(int(points.size()), 128),
                 128,
                 group.bodies,
                 storage,
                 masses,
                 links,
                 corner_offsets,
                 corners,
                 int(points.start()),
                 int(points.size()),
                 1);
        }
      }
      record(embedding_kernel,
             blocks(int(group.embeddings.size()), 128),
             128,
             group.bodies,
             storage,
             masses,
             links,
             corner_offsets,
             corners,
             int(group.embeddings.start()),
             int(group.embeddings.size()),
             0);
      if (groups_disjoint) {
        unplaced &= ~group.bodies;
      }
    }
    if (status == CUDA_SUCCESS) {
      status = deferred_status;
    }
    return check(status, world.device_error);
  }
};

}  // namespace

std::unique_ptr<DeviceSolver> create_cuda_solver(std::string &error)
{
  static const int loader = cuewInit(CUEW_INIT_CUDA);
  if (loader != CUEW_SUCCESS) {
    error = "CUDA driver unavailable";
    return nullptr;
  }
  int count = 0;
  CUresult status = cuInit(0);
  if (status == CUDA_SUCCESS) {
    status = cuDeviceGetCount(&count);
  }
  /* A display adapter may precede the first usable compute device. Destroy each failed
   * attempt (including its retained primary context) before trying the next one. */
  for (int ordinal = 0; ordinal < count; ordinal++) {
    auto backend = std::make_unique<CudaSolver>();
    status = backend->initialize(ordinal);
    if (status == CUDA_SUCCESS) {
      return backend;
    }
  }
  const char *description = nullptr;
  cuGetErrorString(status == CUDA_SUCCESS ? CUDA_ERROR_NO_DEVICE : status, &description);
  error = description ? description : "Could not initialize CUDA physics";
  return nullptr;
}

}  // namespace blender::xpbd
