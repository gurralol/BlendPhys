/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "SIM_xpbd_world.hh"

#include "cuew.h"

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

class CudaPredictor final : public DevicePredictor {
 public:
  CUdevice device{};
  CUcontext context = nullptr;
  CUmodule module = nullptr;
  CUstream stream = nullptr;
  CUfunction predict_kernel = nullptr;
  CUdeviceptr storage = 0;
  int capacity = 0;
  Array<double3> result;

  ~CudaPredictor() override
  {
    if (!context) {
      return;
    }
    {
      ContextScope current(context);
      if (current.active) {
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
      status = cuStreamCreate(&stream, CU_STREAM_NON_BLOCKING);
    }
    return status;
  }

  bool predict(Particles &particles, double3 gravity, double dt, std::string &error) override
  {
    static_assert(sizeof(double3) == 3 * sizeof(double));
    int count = int(particles.positions.size());
    if (!count) {
      return true;
    }
    ContextScope current(context);
    CUresult status = current.active ? CUDA_SUCCESS : CUDA_ERROR_INVALID_CONTEXT;
    const size_t vectors = size_t(count) * sizeof(double3);
    if (status == CUDA_SUCCESS && count > capacity) {
      CUdeviceptr grown = 0;
      status = cuMemAlloc(&grown, 2 * vectors + size_t(count) * sizeof(double));
      if (status == CUDA_SUCCESS) {
        if (storage) {
          cuMemFree(storage);
        }
        storage = grown;
        capacity = count;
      }
    }
    CUdeviceptr velocities = storage + vectors;
    CUdeviceptr masses = velocities + vectors;
    if (status == CUDA_SUCCESS) {
      status = cuMemcpyHtoDAsync(storage, particles.positions.data(), vectors, stream);
    }
    if (status == CUDA_SUCCESS) {
      status = cuMemcpyHtoDAsync(velocities, particles.velocities.data(), vectors, stream);
    }
    if (status == CUDA_SUCCESS) {
      status = cuMemcpyHtoDAsync(masses, particles.inverse_masses.data(), count * sizeof(double), stream);
    }
    if (status == CUDA_SUCCESS) {
      void *args[] = {&storage, &velocities, &masses, &count, &gravity.x, &gravity.y, &gravity.z, &dt};
      status = cuLaunchKernel(predict_kernel, 1 + (count - 1) / 256, 1, 1, 256, 1, 1, 0, stream, args, nullptr);
    }
    if (status == CUDA_SUCCESS) {
      result.reinitialize(count);
      status = cuMemcpyDtoHAsync(result.data(), storage, vectors, stream);
    }
    if (current.active) {
      const CUresult finished = cuStreamSynchronize(stream);
      if (status == CUDA_SUCCESS) {
        status = finished;
      }
    }
    if (status != CUDA_SUCCESS) {
      const char *description = nullptr;
      cuGetErrorString(status, &description);
      error = description ? description : "CUDA prediction failed";
      return false;
    }
    particles.positions.as_mutable_span().copy_from(result);
    return true;
  }
};

}  // namespace

std::unique_ptr<DevicePredictor> create_cuda_predictor(std::string &error)
{
  static const int loader = cuewInit(CUEW_INIT_CUDA);
  if (loader != CUEW_SUCCESS) {
    error = "CUDA driver unavailable";
    return nullptr;
  }
  auto backend = std::make_unique<CudaPredictor>();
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
