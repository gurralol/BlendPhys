# SPDX-FileCopyrightText: 2014 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

set(INC
  .
  intern
  ../makesrna
  ../../../intern/rigidbody
)

set(INC_SYS
)

set(SRC
  intern/SIM_mass_spring.cc
  intern/hair_volume.cc
  intern/implicit_blender.cc
  intern/implicit_eigen.cc
  intern/xpbd_attachment.cc
  intern/xpbd_surface_slide.cc
  intern/xpbd_contact.cc
  intern/rb_xpbd_api.cc
  intern/xpbd_rigid.cc
  intern/xpbd_rigid_soft.cc
  intern/xpbd_rigid_world.cc
  intern/xpbd_strand.cc
  intern/xpbd_tetrahedral.cc
  intern/xpbd_world.cc

  intern/ConstrainedConjugateGradient.h
  intern/eigen_utils.h
  intern/implicit.h
  intern/xpbd_sweep.hh
  intern/xpbd_material_response.hh
  intern/xpbd_rigid_projection.hh

  SIM_mass_spring.h
  SIM_xpbd_contact.hh
  SIM_xpbd_rigid.hh
  SIM_xpbd_rigid_world.hh
  SIM_xpbd_world.hh
  SIM_xpbd_fabric.hh
)

set(LIB
  PRIVATE bf::blenkernel
  PRIVATE bf::blenlib
  PRIVATE bf::depsgraph
  PRIVATE bf::dna
  PRIVATE bf::functions
  PRIVATE bf::imbuf
  PRIVATE bf::intern::guardedalloc
  PRIVATE bf::nodes
  PRIVATE bf::dependencies::eigen
)


if(WITH_XPBD_CUDA)
  find_package(CUDAToolkit REQUIRED)
  set(_xpbd_host_compiler "${CMAKE_CXX_COMPILER}")
  if(CUDA_HOST_COMPILER)
    set(_xpbd_host_compiler "${CUDA_HOST_COMPILER}")
  endif()
  # Keep the older toolkit's image separate so older drivers can load it independently.
  set(XPBD_CUDA_ARCHS "75" CACHE STRING "CUDA SM versions for physics (lowest also emits PTX)")
  set(XPBD_CUDA12_ARCHS "" CACHE STRING "Additional physics SM versions built with CUDA 12")
  macro(xpbd_cuda_image name compiler archs)
    set(_archs ${archs})
    list(SORT _archs COMPARE NATURAL)
    list(GET _archs 0 _base)
    set(_flags "--generate-code=arch=compute_${_base},code=compute_${_base}")
    foreach(_sm IN LISTS _archs)
      list(APPEND _flags "--generate-code=arch=compute_${_sm},code=sm_${_sm}")
    endforeach()
    set(kernel "${CMAKE_CURRENT_BINARY_DIR}/${name}.fatbin")
    add_custom_command(
      OUTPUT "${kernel}"
      COMMAND "${compiler}" --fatbin ${_flags} --fmad=false --compiler-bindir "${_xpbd_host_compiler}"
              "${CMAKE_CURRENT_SOURCE_DIR}/intern/xpbd_kernel.cu" -o "${kernel}"
      DEPENDS "${compiler}" SIM_xpbd_fabric.hh intern/xpbd_material_response.hh
              intern/xpbd_kernel.cu intern/xpbd_cuda_material.hh intern/xpbd_cuda_strand.cuh
              intern/xpbd_cuda_rigid.hh intern/xpbd_cuda_rigid.cuh intern/xpbd_rigid_projection.hh
              intern/xpbd_cuda_contact_types.hh intern/xpbd_cuda_contact.cuh intern/xpbd_sweep.hh
      VERBATIM
    )
    data_to_c("${kernel}" "${kernel}.c" SRC ${name})
  endmacro()
  xpbd_cuda_image(xpbd_kernel "${CUDAToolkit_NVCC_EXECUTABLE}" "${XPBD_CUDA_ARCHS}")
  if(XPBD_CUDA12_ARCHS)
    if(NOT EXISTS "${CUDA12_NVCC_EXECUTABLE}")
      message(FATAL_ERROR "XPBD_CUDA12_ARCHS requires CUDA12_NVCC_EXECUTABLE")
    endif()
    xpbd_cuda_image(xpbd_kernel_legacy "${CUDA12_NVCC_EXECUTABLE}" "${XPBD_CUDA12_ARCHS}")
    add_definitions(-DWITH_XPBD_CUDA_LEGACY)
  endif()
  list(APPEND SRC intern/xpbd_cuda.cc intern/xpbd_cuda_contact_host.cc intern/xpbd_cuda_driver.cc)
  list(APPEND INC ../../../extern/cuew/include)
  list(APPEND LIB extern_cuew)
  add_definitions(-DWITH_XPBD_CUDA)
endif()

blender_add_lib(bf_simulation "${SRC}" "${INC}" "${INC_SYS}" "${LIB}")
