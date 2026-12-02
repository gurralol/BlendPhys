/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include "cuew.h"

namespace blender::xpbd {

/** A function of the CUDA driver that `cuew` loaded, or null when it has none by that name. */
void *cuda_driver_symbol(const char *name);

using CudaGraph = struct CUgraph_st *;
using CudaGraphExec = struct CUgraphExec_st *;

/** CUDA graphs, which `cuew` doesn't wrap. Complete only when every entry was found. */
struct CudaGraphApi {
  /** `CU_STREAM_CAPTURE_MODE_RELAXED`. */
  static constexpr int capture_relaxed = 2;
  CUresult(CUDAAPI *begin_capture)(CUstream stream, int mode) = nullptr;
  CUresult(CUDAAPI *end_capture)(CUstream stream, CudaGraph *graph) = nullptr;
  CUresult(CUDAAPI *instantiate)(CudaGraphExec *exec,
                                 CudaGraph graph,
                                 unsigned long long flags) = nullptr;
  CUresult(CUDAAPI *launch)(CudaGraphExec exec, CUstream stream) = nullptr;
  CUresult(CUDAAPI *destroy_exec)(CudaGraphExec exec) = nullptr;
  CUresult(CUDAAPI *destroy)(CudaGraph graph) = nullptr;

  bool load()
  {
    begin_capture = reinterpret_cast<decltype(begin_capture)>(
        cuda_driver_symbol("cuStreamBeginCapture_v2"));
    end_capture = reinterpret_cast<decltype(end_capture)>(
        cuda_driver_symbol("cuStreamEndCapture"));
    instantiate = reinterpret_cast<decltype(instantiate)>(
        cuda_driver_symbol("cuGraphInstantiateWithFlags"));
    launch = reinterpret_cast<decltype(launch)>(cuda_driver_symbol("cuGraphLaunch"));
    destroy_exec = reinterpret_cast<decltype(destroy_exec)>(
        cuda_driver_symbol("cuGraphExecDestroy"));
    destroy = reinterpret_cast<decltype(destroy)>(cuda_driver_symbol("cuGraphDestroy"));
    return begin_capture && end_capture && instantiate && launch && destroy_exec && destroy;
  }
};

}  // namespace blender::xpbd
