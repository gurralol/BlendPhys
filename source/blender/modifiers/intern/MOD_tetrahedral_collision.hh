/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/** \file
 * \ingroup modifiers
 *
 * Feeds Blender data to the XPBD contact solver: the body's collision faces from its mesh,
 * and the surfaces of Collision objects.
 */

#include <string>

#include "SIM_xpbd_contact.hh"

namespace blender {
struct Collection;
struct Mesh;
struct ModifierEvalContext;
struct Object;
}  // namespace blender

namespace blender::tetrahedral_collision {

/** The collision settings of a physics body, whichever modifier it comes from. */
struct CollisionSettings {
  /** Collide with Collision objects and with the other bodies of its world. */
  bool use_collision = false;
  bool use_self_collision = false;
  /** Vertex groups whose faces are left out, or empty. */
  std::string object_collision_group;
  std::string self_collision_group;
  /** Only the Collision objects of this collection, or all of them. */
  Collection *collection = nullptr;
};

/**
 * The body's collision faces, plus its strand edges as triangles with two equal corners. Hair
 * curves have no mesh.
 */
xpbd::contact::Surface surface_from_mesh(const Mesh *mesh,
                                         const CollisionSettings &settings,
                                         Span<int2> strands);

/** Sample the Collision objects. A collider that did not change keeps its sample in \a known. */
xpbd::contact::Colliders sample_colliders(const ModifierEvalContext &ctx,
                                          const CollisionSettings &settings,
                                          double meters_per_unit,
                                          const xpbd::contact::Colliders &known,
                                          Span<Object *> world_members);

}  // namespace blender::tetrahedral_collision
