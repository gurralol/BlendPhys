/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/** \file
 * \ingroup bke
 *
 * Jiggle bones: bones with a Jiggle constraint swing as rigid bodies jointed at their heads,
 * while a spring pulls them toward their animation. One solver step per armature simulates them
 * together, between their constraint stacks and their final matrices.
 */

#include "BLI_vector.hh"

namespace blender {

struct Depsgraph;
struct Object;
struct Scene;
struct bPoseChannel;

/** Whether any bone of the armature object has a Jiggle constraint, muted or not. */
bool BKE_pose_has_jiggle_bones(const Object &object);

/**
 * The bones the jiggle solver step moves: those with a Jiggle constraint and all bones below
 * them, in the pose's order, parents before children.
 */
Vector<bPoseChannel *> BKE_pose_jiggle_moved_bones(Object &object);

/** Whether the collider object is deformed by or parented to the armature object. */
bool BKE_pose_jiggle_collider_depends_on(const Object &collider, const Object &armature);

/** The jiggle solver step of an armature, run by the depsgraph. */
void BKE_pose_jiggle_evaluate(Depsgraph *depsgraph, Scene *scene, Object *object);

}  // namespace blender
