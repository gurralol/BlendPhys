# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Jiggle chains stay stable at any stiffness: they swing, settle and stay jointed, whether
they point up or sideways, with or without gravity, however many bones they have, and however
their mass is spread. Each bone's spring holds the bones it carries."""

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


def mass_chain(masses, axis=(1, 0, 0), stiffness=0.3):
    """A chain of jiggle bones with the given masses, root to tip, under gravity."""
    obj, names = chain(len(masses), axis, stiffness=stiffness)
    for name, mass in zip(names, masses):
        obj.pose.bones[name].constraints["Jiggle"].mass = mass
    return obj, names


def tip_path(obj, names, frames):
    """Where the last bone's tail is at each frame."""
    path = []
    for frame in range(1, frames + 1):
        bpy.context.scene.frame_set(frame)
        matrix = np.array(obj.evaluated_get(
            bpy.context.evaluated_depsgraph_get()).pose.bones[names[-1]].matrix)
        axis = matrix[:3, 1] / np.linalg.norm(matrix[:3, 1])
        path.append(matrix[:3, 3] + axis * obj.data.bones[names[-1]].length)
    return np.array(path)


def check_uniform_mass():
    """The same mass on every bone moves a chain exactly alike: its gravity, springs and damping
    don't depend on the mass, only on how it is spread."""
    paths = [tip_path(*mass_chain((mass,) * 3), 60) for mass in (0.01, 0.5, 50.0)]
    for path in paths[1:]:
        np.testing.assert_allclose(path, paths[0], rtol=0, atol=1e-5)


MIXED_MASSES = (
    (0.05, 0.05, 5.0),  # A heavy tip on light bones.
    (0.05, 5.0, 0.05),  # A heavy middle.
    (0.05, 0.5, 5.0),  # Rising.
    (5.0, 5.0, 0.05),  # A light tip on heavy bones.
    (5.0, 0.5, 0.05),  # Falling.
    (0.5, 0.5, 1.5),
    (0.5, 1.5, 5.0),
)


def check_mixed_masses():
    """Neighbors up to a hundred times heavier or lighter than each other stay jointed and
    settle. A light tip on heavy bones whips, so its turn per frame isn't limited."""
    for masses in MIXED_MASSES:
        for axis in ((0, 0, 1), (1, 0, 0)):
            for stiffness in (0.1, 0.5, 0.9):
                obj, names = mass_chain(masses, axis, stiffness)
                _, late, gap = play(obj, names, frames=200)
                assert late < SETTLED_TURN, (masses, axis, stiffness, "doesn't settle", late)
                assert gap < 0.001, (masses, axis, stiffness, "comes apart", gap)


def check_springs_hold_their_load():
    """Each bone's spring holds itself and the bones beyond it. A heavy tip on light bones sags
    no further than the same chain with even masses, and a light tip swings much further than a
    heavy one."""
    for stiffness in (0.1, 0.3):
        even = tip_path(*mass_chain((0.5, 0.5, 0.5), stiffness=stiffness), 200)
        heavy = tip_path(*mass_chain((0.05, 0.05, 5.0), stiffness=stiffness), 200)
        light = tip_path(*mass_chain((5.0, 5.0, 0.05), stiffness=stiffness), 200)
        assert heavy[-1, 2] > even[-1, 2] - 0.005, (stiffness, heavy[-1, 2], even[-1, 2])

        def swing(path):
            return np.abs(path[:40, 2] - path[-1, 2]).max()

        assert swing(light) > 1.5 * swing(heavy), (stiffness, swing(light), swing(heavy))


check_reported_rig()
check_stability_map()
check_uniform_mass()
check_mixed_masses()
check_springs_hold_their_load()
print("Jiggle stability checks passed")
