/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include "GEO_mesh_tetrahedra.hh"

namespace blender {
struct ModifierData;
struct Object;
}

namespace blender::tetrahedralize {

Mesh *conform_mesh(const Mesh &surface,
                   const Object &object,
                   float target_size,
                   const char *&error);

/**
 * Mirror a mesh across the plane where the object-space \a axis is zero, like the Mirror
 * modifier: the cells are mirrored with it, vertices exactly on the plane merge, the faces
 * between the two halves are removed and .L/.R vertex groups swap on the mirror image.
 * Returns a new mesh and leaves \a mesh as it is. Warnings go to \a md.
 */
Mesh *mirror_volume(Mesh *mesh, Object *ob, ModifierData *md, int axis);

}  // namespace blender::tetrahedralize
