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
struct bPose;
namespace bke {
struct GeometrySet;
}

/** Owned intermediate geometry and modifier continuation data for one graph. */
struct PhysicsGeometryInput {
  std::shared_ptr<const bke::GeometrySet> geometry;
  std::shared_ptr<const Mesh> leading, orco, cloth_orco;
  CustomData_MeshMasks mask{};
  bool mapping = false;
  int cut_uid = 0;
  bool constructive = false;
  bool multires_applied = false;
};

PhysicsGeometryInput *DEG_physics_input(Depsgraph &graph, const Object &object, bool create = false);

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
