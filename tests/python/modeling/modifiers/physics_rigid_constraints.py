# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Blender's Rigid Body Constraints on the unified XPBD joints: hinges with limits, chains of
points, sliders and pistons, springs, motors and breaking."""

import math

import bpy
import numpy as np


def reset(gravity=True):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.use_gravity = gravity
    return scene


def box(location, scale=(1.0, 1.0, 1.0), kind='ACTIVE', shape='BOX', rotation=(0.0, 0.0, 0.0)):
    bpy.ops.mesh.primitive_cube_add(size=1.0, location=location, rotation=rotation)
    obj = bpy.context.object
    obj.scale = scale
    bpy.ops.rigidbody.object_add(type=kind)
    obj.rigid_body.collision_shape = shape
    return obj


def constraint(kind, first, second, location, rotation=(0.0, 0.0, 0.0), **settings):
    bpy.ops.object.empty_add(location=location, rotation=rotation)
    empty = bpy.context.object
    bpy.ops.rigidbody.constraint_add(type=kind)
    con = empty.rigid_body_constraint
    con.object1 = first
    con.object2 = second
    for name, value in settings.items():
        setattr(con, name, value)
    return con


def matrix(obj):
    depsgraph = bpy.context.evaluated_depsgraph_get()
    return np.array(obj.evaluated_get(depsgraph).matrix_world)


def frames(last, objects):
    """Each object's world matrix at frames 1 to \\a last."""
    result = {obj.name: [] for obj in objects}
    for frame in range(1, last + 1):
        bpy.context.scene.frame_set(frame)
        for obj in objects:
            result[obj.name].append(matrix(obj))
    return result


def check_hinge():
    """A trapdoor on a horizontal hinge swings down, within its limits when they are on, and
    keeps turning about the hinge only."""
    for limited in (False, True):
        reset()
        anchor = box((0.0, 0.0, 3.0), scale=(0.2, 0.2, 0.2), kind='PASSIVE')
        door = box((0.6, 0.0, 3.0), scale=(1.0, 0.5, 0.05))
        # The hinge turns about its Z axis, here the world's -Y.
        settings = {}
        if limited:
            settings = {"use_limit_ang_z": True,
                        "limit_ang_z_lower": math.radians(-45.0),
                        "limit_ang_z_upper": math.radians(45.0)}
        constraint('HINGE', anchor, door, (0.0, 0.0, 3.0), rotation=(math.radians(90.0), 0.0, 0.0),
                   **settings)
        history = frames(48, [door])[door.name]
        angles = []
        for m in history:
            x_axis = m[:3, 0]
            angles.append(math.degrees(math.atan2(-x_axis[2], x_axis[0])))
            # It turns about the hinge: the center keeps its distance and stays in the XZ plane.
            assert abs(np.linalg.norm(m[:3, 3] - np.array([0.0, 0.0, 3.0])) - 0.6) < 0.01, m[:3, 3]
            assert abs(m[1, 3]) < 1e-3, m[:3, 3]
        if limited:
            assert 43.0 < max(angles) < 47.0, max(angles)
        else:
            assert max(angles) > 80.0, max(angles)


def check_point_chain():
    """A chain of boxes joined at points hangs from a fixed one, swinging with its links held."""
    reset()
    links = [box((0.6 * i, 0.0, 4.0), scale=(0.5, 0.2, 0.2), kind='PASSIVE' if i == 0 else 'ACTIVE')
             for i in range(5)]
    for i in range(1, 5):
        constraint('POINT', links[i - 1], links[i], (0.6 * i - 0.3, 0.0, 4.0))
    history = frames(96, links)
    for frame in range(96):
        for i in range(1, 5):
            a = history[links[i - 1].name][frame]
            b = history[links[i].name][frame]
            # The joint point at the end of one link meets the start of the next.
            end_a = a @ np.array([0.6, 0.0, 0.0, 1.0])
            start_b = b @ np.array([-0.6, 0.0, 0.0, 1.0])
            assert np.linalg.norm(end_a[:3] - start_b[:3]) < 0.02, (frame, i)
    last = [m[2, 3] for m in history[links[-1].name]]
    assert min(last) < 2.0, min(last)


def check_slider():
    """A slider keeps a box on its axis and its rotation, and stops at the limit."""
    reset()
    anchor = box((0.0, 0.0, 3.0), scale=(0.2, 0.2, 0.2), kind='PASSIVE')
    slider = box((0.0, 0.0, 3.0), scale=(0.3, 0.3, 0.3), rotation=(0.0, math.radians(45.0), 0.0))
    # The slider moves along its X axis, here down a 45 degree slope.
    constraint('SLIDER', anchor, slider, (0.0, 0.0, 3.0), rotation=(0.0, math.radians(45.0), 0.0),
               use_limit_lin_x=True, limit_lin_x_lower=-1.0, limit_lin_x_upper=1.0)
    history = frames(72, [slider])[slider.name]
    axis = np.array([math.cos(math.radians(45.0)), 0.0, -math.sin(math.radians(45.0))])
    start = np.array([0.0, 0.0, 3.0])
    for m in history:
        offset = m[:3, 3] - start
        along = np.dot(offset, axis)
        assert np.linalg.norm(offset - along * axis) < 1e-3, offset
        np.testing.assert_allclose(m[:3, :3] @ np.diag([1 / 0.3] * 3), history[0][:3, :3] @
                                   np.diag([1 / 0.3] * 3), atol=1e-3)
    final = np.dot(history[-1][:3, 3] - start, axis)
    assert abs(final - 1.0) < 0.01, final


def check_piston():
    """A piston lets a box slide along its axis and turn about it, but not leave it."""
    reset()
    anchor = box((0.0, 0.0, 3.0), scale=(0.2, 0.2, 0.2), kind='PASSIVE')
    weight = box((0.0, 0.5, 3.0), scale=(0.3, 0.3, 0.3))
    tilt = math.radians(10.0)
    constraint('PISTON', anchor, weight, (0.0, 0.0, 3.0), rotation=(0.0, tilt, 0.0))
    history = frames(48, [weight])[weight.name]
    axis = np.array([math.cos(tilt), 0.0, -math.sin(tilt)])
    start = np.array([0.0, 0.0, 3.0])
    for m in history:
        offset = m[:3, 3] - start
        along = np.dot(offset, axis)
        # It turns about the axis at its starting distance from it.
        assert abs(np.linalg.norm(offset - along * axis) - 0.5) < 0.01, offset
    final = history[-1][:3, 3] - start
    assert np.dot(final, axis) > 0.3, final
    # It swung down around the axis.
    assert final[2] < -0.3, final


def check_spring():
    """A box on a vertical spring bounces around its loaded rest length and settles there, with
    either spring type: the first damps by a fraction of critical damping, the second by a
    rate. Both settings here damp to a tenth of critical."""
    for spring_type, damping in (('SPRING1', 0.1), ('SPRING2', 2.0)):
        reset()
        anchor = box((0.0, 0.0, 4.0), scale=(0.2, 0.2, 0.2), kind='PASSIVE')
        weight = box((0.0, 0.0, 3.0), scale=(0.3, 0.3, 0.3))
        weight.rigid_body.mass = 1.0
        stiffness = 100.0
        con = constraint('GENERIC_SPRING', anchor, weight, (0.0, 0.0, 3.5), spring_type=spring_type,
                         use_spring_z=True, spring_stiffness_z=stiffness, spring_damping_z=damping)
        for axis in ('lin_x', 'lin_y', 'ang_x', 'ang_y', 'ang_z'):
            setattr(con, "use_limit_" + axis, True)
            setattr(con, "limit_" + axis + "_lower", 0.0)
            setattr(con, "limit_" + axis + "_upper", 0.0)
        history = frames(150, [weight])[weight.name]
        z = np.array([m[2, 3] for m in history])
        rest = 3.0 - 1.0 * 9.81 / stiffness
        crossings = np.count_nonzero(np.diff(np.sign(z - rest)) != 0)
        assert crossings >= 3, (spring_type, crossings)
        assert abs(z[-1] - rest) < 0.01, (spring_type, z[-1], rest)
        assert np.allclose([m[0, 3] for m in history], 0.0, atol=1e-3), spring_type


def check_motor(sleeping=False):
    """A motor turns a wheel on a hinge at its target speed."""
    reset(gravity=False)
    anchor = box((0.0, 0.0, 0.0), scale=(0.2, 0.2, 0.2), kind='PASSIVE')
    bpy.ops.mesh.primitive_cylinder_add(radius=1.0, depth=0.2, location=(0.5, 0.0, 0.0),
                                        rotation=(0.0, math.radians(90.0), 0.0))
    wheel = bpy.context.object
    bpy.ops.rigidbody.object_add(type='ACTIVE')
    wheel.rigid_body.collision_shape = 'CYLINDER'
    wheel.rigid_body.use_deactivation = sleeping
    wheel.rigid_body.use_start_deactivated = sleeping
    # The hinge turns about its Z axis, here the world's X, like the motor's X axis.
    constraint('HINGE', anchor, wheel, (0.5, 0.0, 0.0), rotation=(0.0, math.radians(90.0), 0.0))
    constraint('MOTOR', anchor, wheel, (0.5, 0.0, 0.0), use_motor_ang=True,
               motor_ang_target_velocity=3.0, motor_ang_max_impulse=10.0)
    history = frames(72, [wheel])[wheel.name]
    fps = bpy.context.scene.render.fps
    for i in range(48, 71):
        relative = history[i][:3, :3].T @ history[i + 1][:3, :3]
        speed = math.acos(np.clip((np.trace(relative) - 1.0) / 2.0, -1.0, 1.0)) * fps
        assert abs(speed - 3.0) < 0.1, (i, speed)
        assert np.linalg.norm(history[i][:3, 3] - np.array([0.5, 0.0, 0.0])) < 1e-3


def check_breaking():
    """A fixed joint holds a box until the load passes its breaking threshold."""
    for threshold, breaks in ((10.0, False), (0.01, True)):
        reset()
        anchor = box((0.0, 0.0, 3.0), scale=(0.2, 0.2, 0.2), kind='PASSIVE')
        weight = box((0.0, 0.0, 2.5), scale=(0.3, 0.3, 0.3))
        constraint('FIXED', anchor, weight, (0.0, 0.0, 2.75), use_breaking=True,
                   breaking_threshold=threshold)
        z = frames(24, [weight])[weight.name][-1][2, 3]
        if breaks:
            assert z < 1.0, z
        else:
            assert abs(z - 2.5) < 0.01, z


def check_physical_limits():
    """A 1 kg cantilever exerts 9.81 N and a 4.905 N m moment at the support."""
    for steps in (5, 20):
        for force, torque, breaks in ((12, 6, False), (8, 0, True), (0, 4, True)):
            scene = reset()
            anchor = box((0, 0, 3), scale=(0.2,) * 3, kind='PASSIVE')
            weight = box((0.5, 0, 3), scale=(0.5,) * 3)
            scene.rigidbody_world.substeps_per_frame = steps
            scene.rigidbody_world.solver_iterations = 40
            constraint('FIXED', anchor, weight, (0, 0, 3), use_breaking=True,
                       breaking_force=force, breaking_torque=torque)
            z = frames(24, [weight])[weight.name][-1][2, 3]
            assert (z < 1 if breaks else abs(z - 3) < 0.001), (steps, force, torque, z)


def check_mass_chain():
    reset()
    anchor = box((0, 0, 4), scale=(0.1,) * 3, kind='PASSIVE')
    links = [box((0, 0, 3 - i), scale=(0.4,) * 3) for i in range(3)]
    links[-1].rigid_body.mass = 20
    for i in reversed(range(3)):
        constraint('POINT', links[i - 1] if i else anchor, links[i], (0, 0, 3.5 - i))
    poses = frames(50, links)
    np.testing.assert_allclose([poses[obj.name][-1][2, 3] for obj in links], [3, 2, 1], atol=0.001)


if __name__ == "__main__":
    check_physical_limits()
    check_mass_chain()
    check_hinge()
    check_point_chain()
    check_slider()
    check_piston()
    check_spring()
    check_motor()
    check_motor(sleeping=True)
    check_breaking()
    print("Rigid body constraint checks passed")
