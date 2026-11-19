# SPDX-License-Identifier: GPL-2.0-or-later

# TetGen 1.6.0, libigl/tetgen 4f3bfba3997f20aa1f96cfaff604313a8c2c85b6.
add_library(extern_tetgen STATIC tetgen.cxx predicates.cxx)
add_library(bf::extern::tetgen ALIAS extern_tetgen)
target_include_directories(extern_tetgen SYSTEM PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_compile_definitions(extern_tetgen PRIVATE TETLIBRARY)
# The adaptive geometric predicates require IEEE arithmetic without contraction.
if(MSVC)
  target_compile_options(extern_tetgen PRIVATE /fp:strict /EHsc)
else()
  target_compile_options(extern_tetgen PRIVATE -fno-fast-math -ffp-contract=off -fexceptions)
endif()
