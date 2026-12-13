# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Jiggle bones: bones with a Jiggle constraint swing as rigid bodies jointed at their heads,
while a spring pulls them toward their animation."""

import math

import bpy
import numpy as np


def rig(bones):
    """An armature from (name, head, tail, parent) tuples, in object space."""
    armature = bpy.data.armatures.new("Rig")
    obj = bpy.data.objects.new("Rig", armature)
    bpy.context.collection.objects.link(obj)
    bpy.context.view_layer.objects.active = obj
    bpy.ops.object.mode_set(mode='EDIT')
    for name, head, tail, parent in bones:
        bone = armature.edit_bones.new(name)
        bone.head = head
        bone.tail = tail
        if parent:
            bone.parent = armature.edit_bones[parent]
    bpy.ops.object.mode_set(mode='OBJECT')
    return obj


def matrix(obj, name, frame):
    bpy.context.scene.frame_set(frame)
    evaluated = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
    return np.array(evaluated.pose.bones[name].matrix)


def direction(obj, name, frame):
    """The bone's Y axis in object space."""
    axis = matrix(obj, name, frame)[:3, 1]
    return axis / np.linalg.norm(axis)


def angle(a, b):
    return math.degrees(math.acos(np.clip(np.dot(a, b), -1.0, 1.0)))


def play(last):
    for frame in range(1, last + 1):
        bpy.context.scene.frame_set(frame)


def swinging_rig(stiffness=0.1, gravity=0.0, chain=1):
    """A root bone pointing up that moves 0.5 along X from frame 1 to 10, with a chain of jiggle
    bones above it."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bones = [("Root", (0, 0, 0), (0, 0, 0.2), None)]
    for i in range(chain):
        parent = "Root" if i == 0 else f"Jiggle{i - 1}"
        bones.append((f"Jiggle{i}", (0, 0, 0.2 * (i + 1)), (0, 0, 0.2 * (i + 2)), parent))
    obj = rig(bones)
    root = obj.pose.bones["Root"]
    root.keyframe_insert("location", frame=1)
    # The root points along Z, so its local X is the object's X.
    root.location = (0.5, 0, 0)
    root.keyframe_insert("location", frame=10)
    constraints = []
    for i in range(chain):
        con = obj.pose.bones[f"Jiggle{i}"].constraints.new('JIGGLE')
        con.stiffness = stiffness
        con.gravity = gravity
        constraints.append(con)
    return obj, constraints


def check_swing_and_settle():
    """A jiggle bone lags behind as its parent moves, then swings back to its animation."""
    obj, _ = swinging_rig()
    up = np.array([0.0, 0.0, 1.0])
    deviations = []
    for frame in range(1, 121):
        deviations.append(angle(direction(obj, "Jiggle0", frame), up))
    assert deviations[0] < 1e-4, deviations[0]
    assert max(deviations[:12]) > 5.0, max(deviations[:12])
    assert deviations[-1] < 0.5, deviations[-1]
    # It swings rather than creeping back: the deviation changes sign past the animation.
    tip_x = [matrix(obj, "Jiggle0", frame)[0, 1] for frame in range(1, 60)]
    assert min(tip_x) < 0.0 < max(tip_x), (min(tip_x), max(tip_x))


def check_chain():
    """In a chain, each jiggle bone swings on the one below it, and the chain settles."""
    obj, _ = swinging_rig(chain=3)
    up = np.array([0.0, 0.0, 1.0])
    swing = [max(angle(direction(obj, f"Jiggle{i}", frame), up) for frame in range(1, 15))
             for i in range(3)]
    assert all(s > 2.0 for s in swing), swing
    settled = [angle(direction(obj, f"Jiggle{i}", 150), up) for i in range(3)]
    assert max(settled) < 1.0, settled
    # The bones stay jointed: each head stays at its parent's tail.
    for i in range(1, 3):
        parent = matrix(obj, f"Jiggle{i - 1}", 8)
        child = matrix(obj, f"Jiggle{i}", 8)
        tail = parent[:3, 3] + parent[:3, 1] / np.linalg.norm(parent[:3, 1]) * 0.2
        assert np.linalg.norm(child[:3, 3] - tail) < 1e-3, np.linalg.norm(child[:3, 3] - tail)


def check_full_stiffness():
    """At full stiffness the bones match their keyframes exactly."""
    obj, constraints = swinging_rig(stiffness=1.0, gravity=1.0, chain=2)
    simulated = [matrix(obj, "Jiggle1", frame) for frame in range(1, 16)]
    for con in constraints:
        con.mute = True
    animated = [matrix(obj, "Jiggle1", frame) for frame in range(1, 16)]
    np.testing.assert_allclose(simulated, animated, atol=1e-5)


def check_influence():
    """Influence blends the simulated pose with the animation, smoothly from 0 to 1."""
    up = np.array([0.0, 0.0, 1.0])
    swings = {}
    for influence in (0.0, 0.5, 1.0):
        obj, constraints = swinging_rig()
        constraints[0].influence = influence
        play(6)
        swings[influence] = angle(direction(obj, "Jiggle0", 6), up)
    assert swings[0.0] < 1e-4, swings
    assert swings[1.0] > 5.0, swings
    assert abs(swings[0.5] - 0.5 * swings[1.0]) < 0.05 * swings[1.0], swings


def check_scrubbing():
    """Jumping back replays the recorded frames exactly."""
    obj, _ = swinging_rig()
    poses = {}
    for frame in range(1, 41):
        bpy.context.scene.frame_set(frame)
        if frame in (8, 20, 40):
            poses[frame] = matrix(obj, "Jiggle0", frame)
    for frame in (20, 8, 40):
        np.testing.assert_array_equal(matrix(obj, "Jiggle0", frame), poses[frame])


def check_edit_resolves():
    """Changing a setting while paused re-solves the recorded frames with it."""
    obj, constraints = swinging_rig()
    play(20)
    soft = matrix(obj, "Jiggle0", 20)
    constraints[0].stiffness = 0.9
    stiff = matrix(obj, "Jiggle0", 20)
    assert not np.allclose(soft, stiff, atol=1e-4)
    constraints[0].stiffness = 0.1
    np.testing.assert_allclose(matrix(obj, "Jiggle0", 20), soft, atol=1e-9)


def check_angle_limit():
    """Max Angle limits how far the bone swings from its animated direction."""
    obj, constraints = swinging_rig(stiffness=0.0)
    constraints[0].max_angle = math.radians(10.0)
    up = np.array([0.0, 0.0, 1.0])
    worst = max(angle(direction(obj, "Jiggle0", frame), up) for frame in range(1, 40))
    assert 5.0 < worst < 10.5, worst


def check_hinge():
    """A hinge only turns about the bone's X axis."""
    obj, constraints = swinging_rig(stiffness=0.0)
    constraints[0].joint = 'HINGE'
    # The parent moves along X, which would swing a ball joint about Y.
    worst = 0.0
    for frame in range(1, 30):
        x_axis = matrix(obj, "Jiggle0", frame)[:3, 0]
        worst = max(worst, angle(x_axis / np.linalg.norm(x_axis), np.array([1.0, 0.0, 0.0])))
    assert worst < 0.5, worst
    # Moving along Y instead swings it about X.
    obj, constraints = swinging_rig(stiffness=0.0)
    constraints[0].joint = 'HINGE'
    root = obj.pose.bones["Root"]
    root.location = (0, 0, 0)
    root.keyframe_insert("location", frame=1)
    root.location = (0, 0, -0.5)
    root.keyframe_insert("location", frame=10)
    up = np.array([0.0, 0.0, 1.0])
    swing = max(angle(direction(obj, "Jiggle0", frame), up) for frame in range(1, 15))
    assert swing > 5.0, swing


def check_collider():
    """A floppy jiggle bone falls around its head and rests on a Collision plane below it."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    obj = rig([("Root", (0, 0, 0.3), (0, 0, 0.5), None),
               ("Flap", (0, 0, 0.3), (0.2, 0, 0.3), "Root")])
    con = obj.pose.bones["Flap"].constraints.new('JIGGLE')
    con.stiffness = 0.0
    con.radius = 0.01
    bpy.ops.mesh.primitive_plane_add(size=1.0, location=(0, 0, 0.2))
    plane = bpy.context.object
    plane.modifiers.new("Collision", 'COLLISION')
    plane.collision.thickness_outer = 0.001
    final = matrix(obj, "Flap", 60)
    play(60)
    final = matrix(obj, "Flap", 60)
    tail = final[:3, 3] + final[:3, 1] / np.linalg.norm(final[:3, 1]) * 0.2
    assert tail[2] > 0.2 + 0.001 + 0.01 - 0.003, tail
    # It did fall onto the plane rather than stay up.
    assert tail[2] < 0.25, tail
    # Without the plane it hangs straight down.
    bpy.data.objects.remove(plane)
    play(60)
    final = matrix(obj, "Flap", 60)
    tail = final[:3, 3] + final[:3, 1] / np.linalg.norm(final[:3, 1]) * 0.2
    assert tail[2] < 0.15, tail


def check_bone_collision():
    """Two jiggle bones side by side, animated to swing through each other, stay apart."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    obj = rig([("Root", (0, 0, 0), (0, 0, 0.2), None),
               ("Left", (-0.05, 0, 0.2), (-0.05, 0, 0.4), "Root"),
               ("Right", (0.05, 0, 0.2), (0.05, 0, 0.4), "Root")])
    for name, sign in (("Left", 1.0), ("Right", -1.0)):
        con = obj.pose.bones[name].constraints.new('JIGGLE')
        # They follow their animation, which crosses them, while their capsules keep them apart.
        con.stiffness = 0.5
        con.gravity = 0.0
        con.radius = 0.02
        bone = obj.pose.bones[name]
        bone.rotation_mode = 'XYZ'
        bone.keyframe_insert("rotation_euler", frame=1)
        # The bones point along Z, so their local Z is the object's -Y: this swings them in X.
        bone.rotation_euler = (0, 0, sign * -0.6)
        bone.keyframe_insert("rotation_euler", frame=3)
    closest = 1.0
    for frame in range(1, 40):
        left = matrix(obj, "Left", frame)
        right = matrix(obj, "Right", frame)
        left_tail = left[:3, 3] + left[:3, 1] / np.linalg.norm(left[:3, 1]) * 0.2
        right_tail = right[:3, 3] + right[:3, 1] / np.linalg.norm(right[:3, 1]) * 0.2
        closest = min(closest, abs(right_tail[0] - left_tail[0]))
        assert right_tail[0] > left_tail[0] - 1e-3, (frame, left_tail, right_tail)
    assert closest < 0.06, closest


def check_subframe():
    def sample(with_subframe):
        obj, constraints = swinging_rig()
        constraints[0].damping = 15
        scene = bpy.context.scene
        scene.render.fps = 60
        scene.physics_substeps = 1
        play(5)
        if with_subframe:
            start = matrix(obj, "Jiggle0", 5)
            scene.frame_set(5, subframe=0.5)
            evaluated = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
            assert not np.allclose(start, np.array(evaluated.pose.bones["Jiggle0"].matrix))
        return matrix(obj, "Jiggle0", 6)

    np.testing.assert_array_equal(sample(False), sample(True))


def check_graph_isolation():
    """A second scene can evaluate the same rig without changing the first scene's pose."""
    def simulate(other_evaluates):
        obj, _ = swinging_rig()
        other = bpy.data.scenes.new("Other")
        other.collection.objects.link(obj)
        other.render.fps = 60
        play(12)
        if other_evaluates:
            with bpy.context.temp_override(scene=other, view_layer=other.view_layers[0]):
                bpy.context.evaluated_depsgraph_get()
            for frame in range(1, 7):
                other.frame_set(frame)
        return matrix(obj, "Jiggle0", 13)

    np.testing.assert_array_equal(simulate(False), simulate(True))


def check_graph_rebuild():
    def simulate(rebuild):
        obj, _ = swinging_rig()
        play(12)
        if rebuild:
            marker = bpy.data.objects.new("Unrelated object", None)
            bpy.context.scene.collection.objects.link(marker)
            bpy.context.view_layer.update()
        return matrix(obj, "Jiggle0", 13)

    np.testing.assert_array_equal(simulate(False), simulate(True))


def check_batch_jiggle():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    obj = rig([("Long", (0, 0, 0), (1, 0, 0), None),
               ("Short", (0, 1, 0), (0.2, 1, 0), None),
               ("Existing", (0, 2, 0), (1, 2, 0), None)])
    bpy.ops.object.mode_set(mode='POSE')
    obj.data.bones.active = obj.data.bones["Long"]
    bpy.ops.pose.select_all(action='SELECT')
    con = obj.pose.bones["Long"].constraints.new('JIGGLE')
    con.stiffness = 0.1
    con.gravity = 1.0
    existing = obj.pose.bones["Existing"].constraints
    existing.new('JIGGLE').stiffness = 0.9
    with bpy.context.temp_override(constraint=con):
        assert bpy.ops.constraint.jiggle_selected(match_sag=True) == {'FINISHED'}
    assert len(existing) == 1 and abs(existing[0].stiffness - 0.9) < 1e-6
    short = obj.pose.bones["Short"].constraints
    assert abs(short[0].stiffness - 5 / 14) < 1e-6
    play(300)
    sag = [angle(direction(obj, name, 300), (1, 0, 0)) for name in ("Long", "Short")]
    assert min(sag) > 5 and abs(sag[0] - sag[1]) < 0.5, sag
    short.remove(short[0])
    with bpy.context.temp_override(constraint=con):
        assert bpy.ops.constraint.jiggle_selected(match_sag=False) == {'FINISHED'}
    assert short[0].stiffness == con.stiffness
    short.remove(short[0])
    con.use_frequency = True
    con.frequency = 2.0
    con.damping_ratio = 0.6
    con.max_twist = 0.3
    with bpy.context.temp_override(constraint=con):
        assert bpy.ops.constraint.jiggle_selected(match_sag=True) == {'FINISHED'}
    assert short[0].use_frequency and abs(short[0].frequency - 2 * math.sqrt(5)) < 1e-5
    assert short[0].max_twist == con.max_twist and short[0].damping_ratio == con.damping_ratio


def response(world, frequency, ratio, mass=0.5, twist=None):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.context.scene.render.fps = 60
    obj = rig([("Bone", (0, 0, 0), (0, 0.2, 0), None)])
    bone = obj.pose.bones["Bone"]
    con = bone.constraints.new('JIGGLE')
    con.gravity = 0
    con.stiffness = 1
    con.use_frequency = True
    con.frequency = frequency
    con.damping_ratio = ratio
    con.mass = mass
    if twist is not None:
        con.max_twist = twist
    bone.rotation_mode = 'XYZ'
    bone.keyframe_insert("rotation_euler", frame=1)
    bone.rotation_euler[1 if twist is not None else 0] = 0.2
    bone.keyframe_insert("rotation_euler", frame=2)
    if world:
        con.use_world = True
        bpy.ops.mesh.primitive_cube_add(size=0.1, location=(5, 0, 0))
        pad = bpy.context.object
        pad.modifiers.new("Cells", 'TETRAHEDRALIZE').target_size = 0.1
        body = pad.modifiers.new("Flesh", 'TETRAHEDRAL_SOFT_BODY')
        body.use_collision = False
        body.iterations = 1
    poses = np.array([matrix(obj, "Bone", f) for f in range(1, 33)])
    if twist is not None:
        return np.arctan2(poses[:, 0, 2], poses[:, 0, 0])
    return np.arctan2(poses[:, 2, 1], poses[:, 1, 1])


def check_frequency():
    """At 60 fps a half cycle takes 15 frames at 2 Hz, 7.5 at 4 Hz."""
    for world in (False, True):
        slow = response(world, 2, 0)
        np.testing.assert_allclose(response(world, 2, 0, mass=5), slow, atol=1e-5)
        assert abs(slow.argmax() - 15) <= 1 and slow.max() > 0.35, slow
        fast = response(world, 4, 0)
        assert abs(fast.argmax() - 8) <= 1, fast
        damped = response(world, 2, 1)
        assert abs(damped[-1] - 0.2) < 0.005 and damped.max() < 0.24, damped
        if not world:
            standalone = damped
        else:
            np.testing.assert_allclose(damped, standalone, atol=0.001)
        free = response(world, 0, 0, twist=math.pi)
        np.testing.assert_allclose(free, 0, atol=1e-5)
        limited = response(world, 0, 0, twist=0.05)
        assert np.max(np.abs(limited[1:] - 0.2)) < 0.0501, limited
        np.testing.assert_allclose(response(world, 0, 0, twist=0)[1:], 0.2, atol=1e-5)


if __name__ == "__main__":
    check_frequency()
    check_batch_jiggle()
    check_graph_rebuild()
    check_graph_isolation()
    check_subframe()
    check_swing_and_settle()
    check_chain()
    check_full_stiffness()
    check_influence()
    check_scrubbing()
    check_edit_resolves()
    check_angle_limit()
    check_hinge()
    check_collider()
    check_bone_collision()
    print("Jiggle bone checks passed")
