# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Jiggle chains stay stable at any stiffness: they swing, settle and stay jointed, whether
they point up or sideways, with or without gravity, however many bones they have, and however
their mass is spread. The springs are real springs, so heavy bones sag and weigh down the bones
holding them. Damping slows the swing, not the motion a bone is carried along with."""

import math

import bpy
import numpy as np
from mathutils import Vector

# After the root stops, a bone that turns more than this in a frame is thrashing, not swinging.
# A chain too heavy for its springs topples, and falls at up to about 25 degrees per frame. The
# flips of an unstable solve were 140 to 170.
MAX_TURN = 30.0
# By the end, every bone has settled below this, in degrees per frame.
SETTLED_TURN = 0.5
# Long enough for a chain that topples to fall and come to rest.
FRAMES = 300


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


def play(obj, names, frames=FRAMES):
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


def settled_directions(obj, names, frames=FRAMES):
    """Each bone's direction once the chain has come to rest."""
    for frame in range(1, frames + 1):
        bpy.context.scene.frame_set(frame)
    pose = obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).pose
    directions = []
    for name in names:
        axis = np.array(pose.bones[name].matrix)[:3, 1]
        directions.append(axis / np.linalg.norm(axis))
    return directions


def droop(direction, axis=(1, 0, 0)):
    """How far a bone of a sideways chain has turned from its animated direction, in degrees."""
    return math.degrees(math.acos(np.clip(np.dot(direction, axis), -1.0, 1.0)))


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
    """Neighbors up to a hundred times heavier or lighter than each other stay jointed, and
    come to rest, hanging where their springs are too weak to hold them up. A light tip on heavy
    bones whips, so the turn per frame isn't limited."""
    for masses in MIXED_MASSES:
        for axis in ((0, 0, 1), (1, 0, 0)):
            for stiffness in (0.1, 0.5, 0.9):
                obj, names = mass_chain(masses, axis, stiffness)
                _, late, gap = play(obj, names)
                assert late < SETTLED_TURN, (masses, axis, stiffness, "doesn't settle", late)
                assert gap < 0.001, (masses, axis, stiffness, "comes apart", gap)


def check_heavy_bone_weighs_down_its_parent():
    """The springs are real springs: their strength doesn't change with mass. Held sideways, a
    25 kg bone on a 0.5 kg parent drags the parent far down, where two 0.5 kg bones barely sag."""
    for stiffness in (0.5, 0.9):
        even = settled_directions(*mass_chain((0.5, 0.5), stiffness=stiffness))
        heavy = settled_directions(*mass_chain((0.5, 25.0), stiffness=stiffness))
        assert droop(heavy[0]) > droop(even[0]) + 10.0, (stiffness, droop(heavy[0]),
                                                        droop(even[0]))


def check_heavier_chains_sag_more():
    """The same springs hold a heavier chain less well: with both bones at 25 kg it sags much
    further than with both at 0.5 kg."""
    for stiffness in (0.5, 0.9):
        light = settled_directions(*mass_chain((0.5, 0.5), stiffness=stiffness))
        heavy = settled_directions(*mass_chain((25.0, 25.0), stiffness=stiffness))
        assert droop(heavy[-1]) > droop(light[-1]) + 10.0, (stiffness, droop(heavy[-1]),
                                                           droop(light[-1]))


def carried_lean(damping, frames=240):
    """How far an upright jiggle bone leans behind, in degrees, on average over the second half,
    while its root carries it sideways at a steady 1 m/s, without gravity."""
    obj, names = chain(1, gravity=0.0)
    obj.pose.bones[names[0]].constraints["Jiggle"].damping = damping
    obj.animation_data_clear()
    root = obj.pose.bones["Bone"]
    fps = bpy.context.scene.render.fps
    edit = bpy.context.preferences.edit
    interpolation = edit.keyframe_new_interpolation_type
    edit.keyframe_new_interpolation_type = 'LINEAR'
    for frame in (1, frames + 1):
        root.location = ((frame - 1) / fps, 0, 0)
        root.keyframe_insert("location", frame=frame)
    edit.keyframe_new_interpolation_type = interpolation
    leans = []
    for frame in range(1, frames + 1):
        bpy.context.scene.frame_set(frame)
        pose = obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).pose
        axis = np.array(pose.bones[names[0]].matrix)[:3, 1]
        leans.append(math.degrees(math.atan2(-axis[0], axis[2])))
    return float(np.mean(leans[frames // 2:]))


def check_damping_doesnt_drag():
    """Damping slows a bone's swing, not the motion it is carried along with: carried at a steady
    speed, a bone stands as upright with strong damping as with none. Damping that slowed all
    motion made it lean 4 degrees behind at a damping of 5."""
    for damping in (0.0, 2.0, 5.0):
        lean = carried_lean(damping)
        assert abs(lean) < 1.0, (damping, "leans behind", lean)


def check_damping_settles_swings():
    """The more damping, the faster a swing dies out once the root stops."""
    lates = []
    for damping in (0.0, 2.0, 5.0):
        obj, names = chain(1, gravity=0.0)
        obj.pose.bones[names[0]].constraints["Jiggle"].damping = damping
        _, late, _ = play(obj, names, frames=120)
        lates.append(late)
    assert lates[0] > 1.0 and lates[1] < lates[0] / 10.0 and lates[2] < lates[1], lates


check_reported_rig()
check_stability_map()
check_mixed_masses()
check_heavy_bone_weighs_down_its_parent()
check_heavier_chains_sag_more()
check_damping_doesnt_drag()
check_damping_settles_swings()
print("Jiggle stability checks passed")
