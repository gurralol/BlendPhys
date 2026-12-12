# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Jiggle chains stay stable at any stiffness: they swing, settle and stay jointed, whether
they point up or sideways, with or without gravity, however many bones they have, and however
their mass is spread. The springs are real springs, so heavy bones sag and weigh down the bones
holding them. Damping slows the swing, not the motion a bone is carried along with, and a
swinging chain never gains energy."""

import math

import bpy
import numpy as np
from mathutils import Matrix, Vector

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


def join_world(obj, names):
    for name in names:
        obj.pose.bones[name].constraints[0].use_world = True
    bpy.ops.mesh.primitive_cube_add(size=0.1, location=(5, 0, 0))
    pad = bpy.context.object
    pad.modifiers.new("Cells", 'TETRAHEDRALIZE').target_size = 0.1
    # Keep the distant pad cheap. Only the rig is under test.
    body = pad.modifiers.new("Flesh", 'TETRAHEDRAL_SOFT_BODY')
    body.use_collision = False
    body.use_floor = False
    body.iterations = 1


def check_world_playback():
    obj, names = chain(2, gravity=0.0)
    join_world(obj, names)
    scene = bpy.context.scene

    def sample(frame):
        scene.frame_set(frame)
        graph = bpy.context.evaluated_depsgraph_get()
        group = graph.scene_eval.physics_groups[0]
        if frame > 1:
            assert group.rigid_bodies == len(names) and group.tetrahedra > 0
        pose = obj.evaluated_get(graph).pose
        return np.array([pose.bones[name].matrix for name in names])

    poses = [sample(frame) for frame in range(1, 62, 2)]
    np.testing.assert_array_equal(sample(61), poses[-1])
    np.testing.assert_allclose(sample(11), poses[5], rtol=0, atol=1e-7)
    np.testing.assert_allclose(sample(61), poses[-1], rtol=0, atol=1e-7)
    for a, b in zip(poses, poses[1:]):
        for left, right in zip(a, b):
            cosine = np.dot(left[:3, 1], right[:3, 1])
            assert math.degrees(math.acos(np.clip(cosine, -1, 1))) < MAX_TURN

    # Pose the root by hand. The first joint follows, while its tail lags behind.
    obj.animation_data_clear()
    root = obj.pose.bones["Bone"]
    root.location.x = 0.0
    sample(1)
    for frame in range(2, 11):
        root.location.x += 0.03
        current = sample(frame)
    assert abs(current[0, 0, 3] - 0.27) < 0.001
    assert current[0, 0, 1] < -0.02


def check_stability_map(world=False):
    """Chains of one to three jiggle bones, up and sideways, with and without gravity, from soft to
    nearly rigid."""
    for axis in ((0, 0, 1), (1, 0, 0)):
        for gravity in (0.0, 1.0):
            for jiggles in (1, 2, 3):
                for stiffness in (0.1, 0.3, 0.5, 0.7, 0.9):
                    obj, names = chain(jiggles, axis, stiffness=stiffness, gravity=gravity)
                    if world:
                        join_world(obj, names)
                    check((world, axis, gravity, jiggles, stiffness), obj, names)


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


def turn_between(a, b):
    """The rotation vector, in the world, that turns the rotation matrix \\a a into \\a b."""
    turn = Matrix(b @ a.T).to_quaternion()
    if turn.w < 0.0:
        turn.negate()
    return np.array(turn.axis) * turn.angle


def chain_energy(obj, names, frames):
    """The jiggle bones' kinetic and gravitational energy in joules, from their motion between
    each frame and the next, taking each bone as a solid cylinder of its radius."""
    bones = obj.data.bones
    fps = bpy.context.scene.render.fps
    gravity = -bpy.context.scene.gravity[2]
    previous = None
    energies = []
    for frame in range(1, frames + 1):
        bpy.context.scene.frame_set(frame)
        pose = obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).pose
        current = []
        for name in names:
            m = np.array(pose.bones[name].matrix)
            rotation = m[:3, :3] / np.linalg.norm(m[:3, :3], axis=0)
            current.append((m[:3, 3] + rotation[:, 1] * 0.5 * bones[name].length, rotation))
        if previous is not None:
            energy = 0.0
            for name, (c0, r0), (c1, r1) in zip(names, previous, current):
                settings = obj.pose.bones[name].constraints["Jiggle"]
                mass, radius, length = settings.mass, settings.radius, bones[name].length
                across = mass * (3.0 * radius * radius + length * length) / 12.0
                along = 0.5 * mass * radius * radius
                velocity = (c1 - c0) * fps
                spin = r0.T @ turn_between(r0, r1) * fps
                energy += 0.5 * mass * velocity @ velocity
                energy += 0.5 * (across * (spin[0] ** 2 + spin[2] ** 2) + along * spin[1] ** 2)
                energy += mass * gravity * settings.gravity * 0.5 * (c0[2] + c1[2])
            energies.append(energy)
        previous = current
    return np.array(energies)


def two_second_means(values):
    n = 2 * bpy.context.scene.render.fps
    return [float(np.mean(values[i:i + n])) for i in range(0, len(values) - n + 1, n)]


def check_energy_never_grows():
    """A chain without springs swings freely under gravity for 20 s after the root stops, and
    its energy never grows. Without damping, the solver takes a little of it, about as much as a
    Damping of 0.05 would; with damping, it falls faster."""
    for damping in (0.0, 2.0):
        for jiggles in (1, 2):
            obj, names = chain(jiggles, (1, 0, 0), stiffness=0.0)
            for name in names:
                obj.pose.bones[name].constraints["Jiggle"].damping = damping
            means = two_second_means(chain_energy(obj, names, 24 * 20 + 11)[10:])
            for a, b in zip(means, means[1:]):
                assert b < a + 0.005, (damping, jiggles, "gains energy", means)


def check_twisting_chain_calms():
    """A sideways chain whose root turns it about its length while it swings spins about a
    tilted axis. Without damping, its swing doesn't grow over 20 s after the root stops."""
    for stiffness in (0.1, 0.5):
        obj, names = chain(2, (1, 0, 0), stiffness=stiffness)
        for name in names:
            obj.pose.bones[name].constraints["Jiggle"].damping = 0.0
        root = obj.pose.bones["Bone"]
        root.rotation_mode = 'XYZ'
        root.keyframe_insert("rotation_euler", frame=1)
        root.rotation_euler = (0.0, math.radians(120.0), 0.0)
        root.keyframe_insert("rotation_euler", frame=10)
        previous = None
        turns = []
        for frame in range(1, 24 * 20 + 11):
            bpy.context.scene.frame_set(frame)
            pose = obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).pose
            rotations = []
            for name in names:
                m = np.array(pose.bones[name].matrix)[:3, :3]
                rotations.append(m / np.linalg.norm(m, axis=0))
            if previous is not None and frame > 10:
                turns.append(max(math.degrees(np.linalg.norm(turn_between(a, b)))
                                 for a, b in zip(previous, rotations)))
            previous = rotations
        n = 2 * bpy.context.scene.render.fps
        largest = [max(turns[i:i + n]) for i in range(0, len(turns) - n + 1, n)]
        for a, b in zip(largest, largest[1:]):
            assert b < a + 0.25, (stiffness, "swings up", largest)


check_reported_rig()
check_stability_map()
check_stability_map(world=True)
check_world_playback()
check_mixed_masses()
check_heavy_bone_weighs_down_its_parent()
check_heavier_chains_sag_more()
check_damping_doesnt_drag()
check_damping_settles_swings()
check_energy_never_grows()
check_twisting_chain_calms()
print("Jiggle stability checks passed")
