/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include <memory>
#include <string>

#include "BLI_vector.hh"
#include "DNA_customdata_types.h"

namespace blender {

struct Depsgraph;
struct Mesh;
struct Object;
namespace jiggle {
struct History;
}

/** Standalone jiggle history owned by this evaluated armature's graph node. */
std::shared_ptr<jiggle::History> &DEG_jiggle_history(Depsgraph &graph, const Object &object);

/** Viewport mesh after the reusable leading modifiers of a tetrahedral body. */
struct PhysicsMeshCheckpoint {
  std::shared_ptr<const Mesh> mesh;
  std::shared_ptr<const Mesh> leading_deform;
  bool constructive = false;
  Vector<std::string> modifier_names;
  CustomData_MeshMasks mask{};
  int last_uid = 0;
};

/** Owned by the evaluated object's ID node. Rebuilding relations discards it. */
PhysicsMeshCheckpoint *DEG_physics_mesh_checkpoint(Depsgraph &graph, Object &object, bool create);

}  // namespace blender
