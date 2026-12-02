/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/** \file
 * \ingroup modifiers
 *
 * The shared adapter between Blender's physics body modifiers (Tetrahedral Soft Body for flesh,
 * Cloth, Strand) and the XPBD world in `SIM_xpbd_world.hh`. It reads a body from whichever
 * modifier holds it, simulates the bodies of one world together on the object that hosts the
 * world, and lets the other members copy their results.
 */

#include "BLI_math_vector_types.hh"
#include "BLI_span.hh"

namespace blender {
namespace bke {
class CurvesGeometry;
}
struct Mesh;
struct ModifierData;
struct ModifierEvalContext;
struct ModifierUpdateDepsgraphContext;
struct Object;
}  // namespace blender

namespace blender::physics_world {

/** Whether the modifier simulates a body in a world. */
bool is_body_modifier(const ModifierData &md);

/** Device used by a live solver on its evaluated host, or automatic for no live solver. */
int active_device(const ModifierData &md);

/** The object's physics body modifier, if it has one. */
const ModifierData *find_body_modifier(const Object &object);

/**
 * Evaluate a body modifier on its mesh. On the object that hosts the world, simulate every body
 * of the world. On a member, copy the member's positions from the host.
 */
void deform(ModifierData *md,
            const ModifierEvalContext *ctx,
            Mesh *mesh,
            MutableSpan<float3> positions);

/** Evaluate the Strand modifier on hair curves, like #deform on a mesh. */
void deform_curves(ModifierData *md, const ModifierEvalContext *ctx, bke::CurvesGeometry &curves);

/** The relations of a body modifier: its world, colliders, fields, pins and driver. */
void update_depsgraph(ModifierData *md, const ModifierUpdateDepsgraphContext *ctx);

/** Free the world that a body modifier keeps in its runtime data. */
void free_runtime(void *runtime);

/** Let the Rigid Body World hand the rigid bodies that share a world of deformable bodies to
 * that world's host. */
void register_rigid_world_members();

}  // namespace blender::physics_world
