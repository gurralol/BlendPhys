/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/** \file
 * \ingroup modifiers
 *
 * The shared adapter between Blender's physics body modifiers (Tetrahedral Soft Body for flesh,
 * Cloth, Strand) and the XPBD world in `SIM_xpbd_world.hh`. It reads a body from whichever
 * modifier holds it. The scene evaluates each group and the members publish its results.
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
struct Scene;
}  // namespace blender

namespace blender::physics_world {

/** Whether the modifier simulates a body in a world. */
bool is_body_modifier(const ModifierData &md);

/** Device used by a live evaluated group, or automatic when there is no live solver. */
int active_device(const Object &object);
int active_device(const Scene &scene, int group_id);

/** Live counts and wall time. Cache playback has no solver time. */
struct GroupStatistics {
  int particles = 0;
  int tetrahedra = 0;
  int cloth_faces = 0;
  int strand_edges = 0;
  int rigid_bodies = 0;
  int embedded_points = 0;
  float solve_ms = 0;
  float peak_strain = 0;
  int inverted_cells = 0;
  int sleeping_bodies = 0;
  int unsettled_points = 0;
  float peak_penetration = 0;
  float peak_friction = 0;
  float attachment_force = 0;
  float state_kib = 0;
  int checkpoint_count = 0;
  int restored_frame = 0;
  const char *invalidation_reason = "";
};
GroupStatistics group_statistics(const Scene &scene, int group_id);

/** The object's physics body modifier, if it has one. */
const ModifierData *find_body_modifier(const Object &object);

/**
 * Copy the member's evaluated positions into its modifier stack.
 */
void deform(ModifierData *md,
            const ModifierEvalContext *ctx,
            Mesh *mesh,
            MutableSpan<float3> positions);

Mesh *eyelet_mesh(const ModifierEvalContext &ctx, Mesh &mesh);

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
