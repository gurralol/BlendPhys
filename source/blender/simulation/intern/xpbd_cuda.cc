/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include <numeric>

#include "SIM_xpbd_world.hh"

#include "cuew.h"
#include "xpbd_cuda_material.hh"

extern "C" const char datatoc_xpbd_kernel_ptx[];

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

class CudaSolver final : public DeviceSolver {
 public:
  CUdevice device{};
  CUcontext context = nullptr;
  CUmodule module = nullptr;
  CUstream stream = nullptr;
  CUfunction predict_kernel = nullptr;
  CUfunction material_kernel = nullptr;
  CUfunction strand_kernel = nullptr;
  CUfunction particle_kernel = nullptr;
  CUfunction embedding_kernel = nullptr;
  CUdeviceptr links = 0, corner_offsets = 0, corners = 0;
  bool on_device = false;
  struct MaterialBuffer {
    CUdeviceptr elements = 0;
    CUdeviceptr offsets = 0;
    const Coloring *colors = nullptr;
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

  ~CudaSolver() override
  {
    if (!context) {
      return;
    }
    {
      ContextScope current(context);
      if (current.active) {
        clear_materials();
        if (storage) {
          cuMemFree(storage);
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

  CUresult initialize()
  {
    CUresult status = cuInit(0);
    if (status == CUDA_SUCCESS) {
      status = cuDeviceGet(&device, 0);
    }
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
    status = cuModuleLoadData(&module, datatoc_xpbd_kernel_ptx);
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
      status = cuStreamCreate(&stream, CU_STREAM_NON_BLOCKING);
    }
    return status;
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
    CUresult status = current.active ? CUDA_SUCCESS : CUDA_ERROR_INVALID_CONTEXT;
    if (current.active && materials_dirty) {
      clear_materials();
    }
    const size_t vectors = size_t(count) * sizeof(double3);
    if (status == CUDA_SUCCESS && count > capacity) {
      CUdeviceptr grown = 0;
      status = cuMemAlloc(
          &grown, 3 * vectors + size_t(count) * (sizeof(double) + sizeof(CudaParticleSettings)));
      if (status == CUDA_SUCCESS) {
        if (storage) {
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
    if (status == CUDA_SUCCESS) {
      status = cuMemcpyHtoDAsync(storage, particles.positions.data(), vectors, stream);
    }
    if (status == CUDA_SUCCESS) {
      status = cuMemcpyHtoDAsync(velocities, particles.velocities.data(), vectors, stream);
    }
    if (status == CUDA_SUCCESS) {
      status = cuMemcpyHtoDAsync(
          masses, particles.inverse_masses.data(), count * sizeof(double), stream);
    }
    if (status == CUDA_SUCCESS) {
      status = cuMemcpyDtoDAsync(previous, storage, vectors, stream);
    }
    if (status == CUDA_SUCCESS) {
      status = cuMemcpyHtoDAsync(settings,
                                 particle_settings.data(),
                                 size_t(count) * sizeof(CudaParticleSettings),
                                 stream);
    }
    if (status == CUDA_SUCCESS) {
      void *args[] = {&storage,
                      &velocities,
                      &masses,
                      &settings,
                      &count,
                      &gravity.x,
                      &gravity.y,
                      &gravity.z,
                      &dt};
      status = cuLaunchKernel(
          predict_kernel, 1 + (count - 1) / 256, 1, 1, 256, 1, 1, 0, stream, args, nullptr);
    }
    if (status == CUDA_SUCCESS && world.rigid) {
      status = cuMemcpyDtoHAsync(particles.velocities.data(), velocities, vectors, stream);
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
      return CUDA_SUCCESS;
    }
    const CUresult status = cuMemcpyHtoDAsync(
        storage, particles.positions.data(), particles.positions.size() * sizeof(double3), stream);
    on_device = status == CUDA_SUCCESS;
    return status;
  }

  bool host_positions(World &world) override
  {
    if (!on_device) {
      return true;
    }
    ContextScope current(context);
    return read_positions(world.particles,
                          current.active ? CUDA_SUCCESS : CUDA_ERROR_INVALID_CONTEXT,
                          current,
                          world.device_error);
  }

  bool read_positions(Particles &particles,
                      CUresult status,
                      const ContextScope &current,
                      std::string &error)
  {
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
    if (links) {
      cuMemFree(links);
      links = corner_offsets = corners = 0;
    }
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

  template<typename T>
  CUresult upload(Span<T> packed, const Coloring &colors, MaterialBuffer &buffer)
  {
    buffer.colors = &colors;
    if (packed.is_empty()) {
      return CUDA_SUCCESS;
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
      for (const int j : rows.index_range()) {
        rows[j] = strand_row(set, set.chain_constraints[j]);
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
                     0,
                     t.compliance,
                     {}};
      }
      return upload(packed.as_span(), stretch.coloring, buffer);
    }
    if (set.kind() == ConstraintSet::Kind::Bending) {
      const auto &bend = static_cast<const HingeBendingSet &>(set);
      Array<CudaSurfaceConstraint> packed(bend.hinges.size());
      for (const int i : packed.index_range()) {
        const SkinHinge &h = bend.hinges[bend.coloring.order[i]];
        packed[i] = {{h.vertices[0], h.vertices[1], h.vertices[2], h.vertices[3]},
                     {},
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

  CUresult solve_set(
      MaterialBuffer &buffer, CUdeviceptr masses, int kind, double inv_dt2, int reset)
  {
    const Coloring &colors = *buffer.colors;
    const int groups = int(colors.offsets.size()) - 1;
    int serial = colors.last_is_serial ? groups - 1 : -1;
    const bool single_block = colors.order.size() <= (kind == 5 ? 128 : 2048);
    for (int group = 0; group < groups;) {
      int end = single_block ? groups : group + 1;
      const int count = colors.offsets[end] - colors.offsets[group];
      if (count) {
        void *args[] = {&storage,
                        &masses,
                        &buffer.elements,
                        &buffer.offsets,
                        &group,
                        &end,
                        &serial,
                        &kind,
                        &inv_dt2,
                        &reset};
        const CUresult status = cuLaunchKernel(kind >= 5 ? strand_kernel : material_kernel,
                                               single_block ? 1 : 1 + (count - 1) / 128,
                                               1,
                                               1,
                                               128,
                                               1,
                                               1,
                                               0,
                                               stream,
                                               args,
                                               nullptr);
        if (status != CUDA_SUCCESS) {
          return status;
        }
      }
      group = end;
    }
    return CUDA_SUCCESS;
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
      auto [it, inserted] = materials.try_emplace(set.get());
      MaterialBuffer &buffer = it->second;
      if (inserted) {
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
        status = solve_set(buffer, masses, strand ? 5 : int(set->kind()), inv_dt2, first_pass);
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
    int start = int(points.start()), count = int(points.size());
    if (count == 0) {
      return CUDA_SUCCESS;
    }
    void *args[] = {&storage,
                    &previous,
                    &velocities,
                    &masses,
                    &settings,
                    &start,
                    &count,
                    &operation,
                    &timestep};
    return cuLaunchKernel(
        particle_kernel, 1 + (count - 1) / 256, 1, 1, 256, 1, 1, 0, stream, args, nullptr);
  }

  bool finish_pass(World &world) override
  {
    const bool floor = std::any_of(world.bodies.begin(), world.bodies.end(), [](const Body &b) {
      return b.settings.use_floor;
    });
    const bool orientation = std::any_of(
        world.bodies.begin(), world.bodies.end(), [](const Body &b) {
          return b.volume && !b.volume->cells_touching_skin.is_empty();
        });
    if (!floor && !orientation) {
      return true;
    }
    Particles &p = world.particles;
    ContextScope current(context);
    CUresult status = current.active ? ensure_positions(p) : CUDA_ERROR_INVALID_CONTEXT;
    for (const Body &b : world.bodies) {
      if (status != CUDA_SUCCESS || !b.volume || b.volume->cells_touching_skin.is_empty()) {
        continue;
      }
      auto [it, inserted] = orientations.try_emplace(b.volume);
      MaterialBuffer &buffer = it->second;
      if (inserted) {
        const Coloring &colors = b.volume->touching_skin_coloring;
        Array<CudaSurfaceConstraint> packed(colors.order.size());
        for (const int i : packed.index_range()) {
          const auto &tet = b.volume->cells[b.volume->cells_touching_skin[colors.order[i]]];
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
    if (status == CUDA_SUCCESS && floor) {
      status = particle_pass(p.positions.index_range(), 1, 0);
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
    if (status == CUDA_SUCCESS) {
      status = cuMemcpyDtoHAsync(p.velocities.data(), velocities, bytes, stream);
    }
    return read_positions(p, status, current, world.device_error);
  }

  CUresult upload_embeddings(const World &world)
  {
    Array<CudaEmbedding> packed(world.embeddings.size());
    Array<int> offsets(world.particles.positions.size() + 1, 0);
    for (const int i : packed.index_range()) {
      const Embedding &e = world.embeddings[i];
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

  bool embed(World &world, bool carry) override
  {
    ContextScope current(context);
    CUresult status = current.active ? ensure_positions(world.particles) :
                                       CUDA_ERROR_INVALID_CONTEXT;
    if (status == CUDA_SUCCESS && !links) {
      status = upload_embeddings(world);
    }
    for (int project = int(carry); project >= 0 && status == CUDA_SUCCESS; project--) {
      int count = project ? int(world.particles.positions.size()) : int(world.embeddings.size());
      void *args[] = {&storage, &masses, &links, &corner_offsets, &corners, &count, &project};
      status = cuLaunchKernel(
          embedding_kernel, 1 + (count - 1) / 128, 1, 1, 128, 1, 1, 0, stream, args, nullptr);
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
  auto backend = std::make_unique<CudaSolver>();
  const CUresult status = backend->initialize();
  if (status != CUDA_SUCCESS) {
    const char *description = nullptr;
    cuGetErrorString(status, &description);
    error = description ? description : "Could not initialize CUDA physics";
    return nullptr;
  }
  return backend;
}

}  // namespace blender::xpbd
