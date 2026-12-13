/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include <memory>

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
struct bJiggleConstraint;
struct bPoseChannel;
struct bPose;

/** Derive skinning matrices from the constrained pose before World jiggle. */
std::shared_ptr<bPose> BKE_pose_physics_input(Object &object);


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

/* -------------------------------------------------------------------- */
/** \name Jiggle Bones in Worlds of Deformable Bodies
 * \{ */

/** Whether the rig's jiggle bones simulate in a world of flesh, cloth, strands and rigid
 * bodies: when any unmuted Jiggle constraint has its World checkbox on. */
bool BKE_pose_jiggle_uses_world(const Object &object);

struct JiggleBone {
  bPoseChannel *pchan;
  const bJiggleConstraint *settings;
  /** The index of the bone's parent in the list when it is a jiggle bone too, else -1. */
  int parent;
};

/** The rig's unmuted jiggle bones, parents before children. */
Vector<JiggleBone> BKE_pose_jiggle_bones(Object &object);

/**
 * Provided by the hosts of those worlds. Return 0 when the rig doesn't simulate in a world. Else
 * return 1 with the bone's simulated world matrix in \a r_matrix (its head and rotation, without
 * scale), or 2 when the world hasn't simulated it yet.
 */
using JiggleWorldFn = int (*)(Depsgraph *depsgraph,
                              Object *object,
                              const char *bone,
                              float (*r_matrix)[4]);
void BKE_pose_jiggle_set_world_fn(JiggleWorldFn fn);

/** \} */

}  // namespace blender
