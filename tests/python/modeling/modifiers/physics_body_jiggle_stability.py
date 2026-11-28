# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Jiggle chains stay stable at any stiffness: they swing, settle and stay jointed, whether
they point up or sideways, with or without gravity, and however many bones they have."""

import math

import bpy
import numpy as np
from mathutils import Vector

# After the root stops, a bone that turns more than this in a frame is thrashing, not swinging.
MAX_TURN = 15.0
# Four seconds after the root stops, every bone has settled below this, in degrees per frame.
SETTLED_TURN = 0.5


def chain(jiggles, axis=(0, 0, 1), length=1.0, stiffness=0.1, gravity=1.0):
    """A root bone and \\a jiggles connected jiggle bones above it along \\a axis, the way Add
    Armature and Extrude make them. The root moves 0.3 m sideways from frame 1 to 10."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    armature = bpy.data.armatures.new("Rig")
    obj = bpy.data.objects.new("Rig", armature)
    bpy.context.collection.objects.link(obj)
    bpy.context.view_layer.objects.active = obj
    bpy.ops.object.mode_set(mode='EDIT')
    step = Vector(axis) * length
    parent = None
    names = []
    for i in range(1 + jiggles):
        bone = armature.edit_bones.new("Bone" if i == 0 else "Bone.%03d" % i)
        bone.head = step * i
        bone.tail = step * (i + 1)
        if parent:
            bone.parent = parent
            bone.use_connect = True
        parent = bone
        names.append(bone.name)
    bpy.ops.object.mode_set(mode='OBJECT')
    for name in names[1:]:
        constraint = obj.pose.bones[name].constraints.new('JIGGLE')
        constraint.stiffness = stiffness
        constraint.gravity = gravity
    root = obj.pose.bones["Bone"]
    root.keyframe_insert("location", frame=1)
    # The root's local Y is along the chain. Move it across.
    root.location = (0.3, 0, 0) if abs(axis[2]) > 0.5 else (0, 0, 0.3)
    root.keyframe_insert("location", frame=10)
    return obj, names[1:]


def play(obj, names, frames=130):
    """The largest turn of any jiggle bone between frames, from frame 11 on and in the last 30
    frames, and the largest gap between a bone's head and its parent's tail."""
    previous = None
    turns = {}
    gap = 0.0
    bones = obj.data.bones
    for frame in range(1, frames + 1):
        bpy.context.scene.frame_set(frame)
        pose = obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).pose
        matrices = [np.array(pose.bones[name].matrix) for name in names]
        directions = [m[:3, 1] / np.linalg.norm(m[:3, 1]) for m in matrices]
        for name, m in zip(names, matrices):
            parent = np.array(pose.bones[bones[name].parent.name].matrix)
            tail = parent[:3, 3] + parent[:3, 1] / np.linalg.norm(parent[:3, 1]) * bones[name].parent.length
            gap = max(gap, float(np.linalg.norm(m[:3, 3] - tail)))
        if previous is not None:
            turns[frame] = max(math.degrees(math.acos(np.clip(np.dot(a, b), -1.0, 1.0)))
                               for a, b in zip(previous, directions))
        previous = directions
    after_stop = max(turn for frame, turn in turns.items() if frame > 10)
    late = max(turn for frame, turn in turns.items() if frame > frames - 30)
    return after_stop, late, gap


def check(label, obj, names):
    after_stop, late, gap = play(obj, names)
    assert after_stop < MAX_TURN, (label, "thrashes", after_stop)
    assert late < SETTLED_TURN, (label, "doesn't settle", late)
    assert gap < 0.001, (label, "comes apart", gap)


def check_stability_map():
    """Chains of one to three jiggle bones, up and sideways, with and without gravity, from soft to
    nearly rigid."""
    for axis in ((0, 0, 1), (1, 0, 0)):
        for gravity in (0.0, 1.0):
            for jiggles in (1, 2, 3):
                for stiffness in (0.1, 0.3, 0.5, 0.7, 0.9):
                    obj, names = chain(jiggles, axis, stiffness=stiffness, gravity=gravity)
                    check((axis, gravity, jiggles, stiffness), obj, names)


def check_reported_rig():
    """Add Armature, extrude twice, and a Jiggle constraint with its defaults on the last two
    bones, at the default stiffness and stiffer."""
    for stiffness in (None, 0.5, 0.9):
        bpy.ops.wm.read_factory_settings(use_empty=True)
        bpy.ops.object.armature_add()
        obj = bpy.context.object
        bpy.ops.object.mode_set(mode='EDIT')
        bones = obj.data.edit_bones
        for i in range(2):
            parent = bones[-1]
            bone = bones.new("Bone.%03d" % (i + 1))
            bone.head = parent.tail
            bone.tail = parent.tail + (parent.tail - parent.head)
            bone.parent = parent
            bone.use_connect = True
        bpy.ops.object.mode_set(mode='POSE')
        for name in ("Bone.001", "Bone.002"):
            constraint = obj.pose.bones[name].constraints.new('JIGGLE')
            if stiffness is not None:
                constraint.stiffness = stiffness
        root = obj.pose.bones["Bone"]
        root.keyframe_insert("location", frame=1)
        root.location = (0.5, 0, 0)
        root.keyframe_insert("location", frame=10)
        bpy.ops.object.mode_set(mode='OBJECT')
        check(("reported rig", stiffness), obj, ["Bone.001", "Bone.002"])


check_reported_rig()
check_stability_map()
print("Jiggle stability checks passed")
