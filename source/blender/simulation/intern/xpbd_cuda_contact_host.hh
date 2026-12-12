/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include "SIM_xpbd_world.hh"
#include "cuew.h"

namespace blender::xpbd {

class CudaContacts {
 public:
  virtual ~CudaContacts() = default;
  /**
   * Find and project the contacts of \a body, or those between the bodies when it is negative,
   * all on the device. With \a deferred nothing waits for the device: hits that don't fit the
   * buffer are counted and dropped, and #overflowed reports them once the frame is done.
   * Otherwise the search is repeated with a larger buffer right away.
   */
  virtual CUresult solve(const World &world,
                         const FrameInputs &inputs,
                         const contact::Frame &frame,
                         Span<int> attached_to,
                         int body,
                         double dt,
                         CUdeviceptr positions,
                         CUdeviceptr previous,
                         CUdeviceptr masses,
                         bool deferred) = 0;
  /**
   * Whether a deferred search since the last call dropped hits, so that its frame must be solved
   * again. Grows the buffer to hold the most hits any search found. Waits for the device.
   */
  virtual CUresult overflowed(bool &result, Array<int> &sticking_faces) = 0;
};

std::unique_ptr<CudaContacts> create_cuda_contacts(CUmodule module,
                                                   CUstream stream,
                                                   CUresult &status);

}  // namespace blender::xpbd
