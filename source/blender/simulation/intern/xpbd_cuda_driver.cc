/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup sim
 *
 * Driver entry points that `cuew` doesn't wrap, looked up in the driver it already loaded.
 * Kept apart so that the system headers don't leak into the solver.
 */

#include "xpbd_cuda_driver.hh"

#ifdef _WIN32
#  ifndef NOMINMAX
#    define NOMINMAX
#  endif
#  ifndef WIN32_LEAN_AND_MEAN
#    define WIN32_LEAN_AND_MEAN
#  endif
#  include <windows.h>
#else
#  include <dlfcn.h>
#endif

namespace blender::xpbd {

void *cuda_driver_symbol(const char *name)
{
#ifdef _WIN32
  const HMODULE driver = GetModuleHandleA("nvcuda.dll");
  return driver ? reinterpret_cast<void *>(GetProcAddress(driver, name)) : nullptr;
#else
  void *driver = dlopen("libcuda.so.1", RTLD_NOW | RTLD_NOLOAD);
  return driver ? dlsym(driver, name) : nullptr;
#endif
}

}  // namespace blender::xpbd
