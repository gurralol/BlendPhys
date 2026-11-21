/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include "GEO_mesh_tetrahedra.hh"

namespace blender {
struct Object;
}

namespace blender::tetrahedralize {

Mesh *conform_mesh(const Mesh &surface,
                   const Object &object,
                   float target_size,
                   const char *&error);

}  // namespace blender::tetrahedralize
