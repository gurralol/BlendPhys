# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Blender's Rigid Body on the unified XPBD solver: bodies fall, stack, roll, slide, bounce,
sleep and wake, follow animation, respect collision collections, replay from the cache, bake
to keyframes and spin freely."""

import math

import bpy
import numpy as np
from mathutils import Matrix


def reset():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    return bpy.context.scene


def ground(rotation=(0.0, 0.0, 0.0), shape='BOX', size=40.0):
    bpy.ops.mesh.primitive_plane_add(size=size, rotation=rotation)
    obj = bpy.context.object
    bpy.ops.rigidbody.object_add(type='PASSIVE')
    obj.rigid_body.collision_shape = shape
    return obj


def cube(location, rotation=(0.0, 0.0, 0.0), shape='BOX', **settings):
    bpy.ops.mesh.primitive_cube_add(size=1.0, location=location, rotation=rotation)
    return make_active(bpy.context.object, shape, settings)


def sphere(location, radius=0.5, **settings):
    bpy.ops.mesh.primitive_uv_sphere_add(radius=radius, location=location)
    return make_active(bpy.context.object, 'SPHERE', settings)


def make_active(obj, shape, settings):
    bpy.ops.rigidbody.object_add(type='ACTIVE')
    obj.rigid_body.collision_shape = shape
    for name, value in settings.items():
        setattr(obj.rigid_body, name, value)
    return obj


def matrix(obj):
    depsgraph = bpy.context.evaluated_depsgraph_get()
    return np.array(obj.evaluated_get(depsgraph).matrix_world)


def play(last, first=1):
    for frame in range(first, last + 1):
        bpy.context.scene.frame_set(frame)


def on_slope(angle, distance, height):
    """A point on a plane tilted by \\a angle about Y, \\a distance up the slope from the origin,
    raised \\a height along the plane's normal."""
    normal = np.array([math.sin(angle), 0.0, math.cos(angle)])
    downhill = np.array([math.cos(angle), 0.0, -math.sin(angle)])
    return tuple(-distance * downhill + height * normal)


def check_fall_and_stack():
    """A cube dropped on the ground lands on its face, and five cubes rest in a stack."""
    reset()
    ground()
    dropped = cube((3.0, 0.0, 3.0))
    stack = [cube((0.0, 0.0, 0.5 + 1.02 * i)) for i in range(5)]
    play(150)
    m = matrix(dropped)
    assert abs(m[2, 3] - 0.5) < 0.01, m[2, 3]
    for i, obj in enumerate(stack):
        m = matrix(obj)
        assert abs(m[2, 3] - (0.5 + i)) < 0.02, (i, m[2, 3])
        assert math.hypot(m[0, 3], m[1, 3]) < 0.02, (i, m[:3, 3])
        assert m[2, 2] > 0.9999, (i, m[2, 2])


def check_sphere_rolls():
    """A sphere on a slope rolls down it rather than sliding."""
    reset()
    angle = math.radians(20.0)
    ground(rotation=(0.0, angle, 0.0))
    ball = sphere(on_slope(angle, 4.0, 0.5), friction=1.0)
    previous = matrix(ball)
    start = previous[:3, 3].copy()
    turned = 0.0
    for frame in range(1, 41):
        bpy.context.scene.frame_set(frame)
        m = matrix(ball)
        relative = previous[:3, :3].T @ m[:3, :3]
        turned += math.acos(np.clip((np.trace(relative) - 1.0) / 2.0, -1.0, 1.0))
        previous = m
    travelled = np.linalg.norm(previous[:3, 3] - start)
    assert travelled > 1.0, travelled
    assert previous[0, 3] > start[0], (start, previous[:3, 3])
    # Rolling without slipping turns the ball by the distance over the radius.
    assert abs(turned * 0.5 / travelled - 1.0) < 0.1, (turned, travelled)


def check_animated_push():
    """An animated passive body follows its keyframes and pushes an active one aside."""
    reset()
    ground()
    bpy.ops.mesh.primitive_cube_add(size=1.0, location=(-3.0, 0.0, 0.5))
    pusher = bpy.context.object
    bpy.ops.rigidbody.object_add(type='PASSIVE')
    pusher.rigid_body.collision_shape = 'BOX'
    pusher.rigid_body.kinematic = True
    pusher.keyframe_insert("location", frame=1)
    pusher.location.x = 1.0
    pusher.keyframe_insert("location", frame=40)
    target = cube((0.0, 0.0, 0.5))
    play(60)
    assert abs(matrix(pusher)[0, 3] - 1.0) < 1e-5, matrix(pusher)[0, 3]
    assert matrix(target)[0, 3] > 1.95, matrix(target)[0, 3]


def check_collision_collections():
    """Bodies only collide when they share a collision collection."""
    for shared, expected in ((False, None), (True, 1.5)):
        reset()
        ground()
        cube((0.0, 0.0, 0.5))
        upper = cube((0.0, 0.0, 2.0))
        upper.rigid_body.collision_collections = [i == 1 or (shared and i == 0) for i in range(20)]
        play(60)
        z = matrix(upper)[2, 3]
        if expected is None:
            assert z < -2.0, z
        else:
            assert abs(z - expected) < 0.02, z


def check_friction():
    """Without friction a box slides down a slope, with enough friction it sticks."""
    angle = math.radians(20.0)
    for friction in (0.0, 1.0):
        reset()
        slope = ground(rotation=(0.0, angle, 0.0))
        slope.rigid_body.friction = friction
        box = cube(on_slope(angle, 2.0, 0.5), rotation=(0.0, angle, 0.0), friction=friction)
        play(5)
        start = matrix(box)[:3, 3]
        play(48, 6)
        moved = np.linalg.norm(matrix(box)[:3, 3] - start)
        if friction == 0.0:
            assert moved > 0.5, moved
        else:
            assert moved < 0.01, moved


def check_bounciness():
    """Full bounciness on both bodies throws a ball back up, none lets it rest."""
    for restitution in (0.0, 1.0):
        reset()
        floor = ground()
        floor.rigid_body.restitution = restitution
        ball = sphere((0.0, 0.0, 3.0), restitution=restitution)
        heights = []
        for frame in range(1, 46):
            bpy.context.scene.frame_set(frame)
            heights.append(matrix(ball)[2, 3])
        lowest = int(np.argmin(heights))
        assert abs(heights[lowest] - 0.5) < 0.1, heights[lowest]
        rebound = max(heights[lowest:])
        if restitution == 0.0:
            assert rebound < 0.52, rebound
        else:
            assert rebound > 2.2, rebound


def check_wake():
    """A body that starts deactivated hangs in the air until another one hits it."""
    reset()
    ground()
    sleeper = cube((0.0, 0.0, 3.0), use_deactivation=True, use_start_deactivated=True)
    cube((0.0, 0.0, 5.0))
    play(6)
    assert abs(matrix(sleeper)[2, 3] - 3.0) < 1e-6, matrix(sleeper)[2, 3]
    play(120, 7)
    assert abs(matrix(sleeper)[2, 3] - 0.5) < 0.02, matrix(sleeper)[2, 3]


def pile():
    reset()
    ground()
    return [cube((0.1 * i, 0.05 * i, 1.0 + 1.2 * i), rotation=(0.3 * i, 0.2, 0.1 * i))
            for i in range(3)]


def check_scrubbing():
    """Jumping back replays the cached frames exactly."""
    bodies = pile()
    recorded = {}
    for frame in range(1, 61):
        bpy.context.scene.frame_set(frame)
        if frame in (20, 40, 60):
            recorded[frame] = [matrix(obj) for obj in bodies]
    for frame in (40, 20, 60):
        bpy.context.scene.frame_set(frame)
        for obj, expected in zip(bodies, recorded[frame]):
            np.testing.assert_array_equal(matrix(obj), expected)


def check_bake_to_keyframes():
    """Baking to keyframes reproduces the simulation as animation. Like the Bake to Keyframes
    operator, whose keyframe insertion needs an editor, this reads each object's transform
    frame by frame from the start, keys it, then removes the rigid bodies."""
    bodies = pile()
    recorded = []
    for frame in range(1, 41):
        bpy.context.scene.frame_set(frame)
        recorded.append([matrix(obj) for obj in bodies])
    # A second pass from the start, as the operator makes, reads the same cached frames.
    baked = []
    for frame in range(1, 41):
        bpy.context.scene.frame_set(frame)
        baked.append([obj.matrix_world.copy() for obj in bodies])
    for frame in range(1, 41):
        for obj, mat in zip(bodies, baked[frame - 1]):
            obj.rotation_mode = 'QUATERNION'
            obj.location = mat.to_translation()
            obj.rotation_quaternion = mat.to_quaternion()
            obj.keyframe_insert("location", frame=frame)
            obj.keyframe_insert("rotation_quaternion", frame=frame)
    for obj in bodies:
        bpy.context.view_layer.objects.active = obj
        bpy.ops.rigidbody.object_remove()
        assert obj.rigid_body is None
    for frame in range(1, 41):
        bpy.context.scene.frame_set(frame)
        for obj, expected in zip(bodies, recorded[frame - 1]):
            np.testing.assert_allclose(matrix(obj), expected, atol=1e-5)


def check_sweep():
    """The world's convex sweep test finds where a box dropped onto the ground stops."""
    reset()
    ground()
    box = cube((0.0, 0.0, 3.0))
    play(2)
    world = bpy.context.scene.rigidbody_world
    location, _hit_point, normal, hit = world.convex_sweep_test(box, (0.0, 0.0, 3.0), (0.0, 0.0, -3.0))
    assert hit == 1, hit
    assert 0.45 < location[2] < 0.6, location
    assert normal[2] > 0.99, normal


def free_spin(speed, tilt, frames=24 * 11, release=12):
    """A capsule spun up by a motor about an axis \\a tilt degrees from its own, let go at frame
    \\a release, without gravity. Its angular velocity in its own frame for each frame after,
    as how fast it turns across its axis and about it."""
    scene = reset()
    scene.use_gravity = False
    bpy.ops.mesh.primitive_cube_add(size=0.1, location=(0.0, 0.0, -3.0))
    anchor = bpy.context.object
    bpy.ops.rigidbody.object_add(type='PASSIVE')
    bpy.ops.mesh.primitive_cylinder_add(radius=0.05, depth=0.4)
    capsule = make_active(bpy.context.object, 'CAPSULE', {"linear_damping": 0.0,
                                                          "angular_damping": 0.0})
    scene.rigidbody_world.point_cache.frame_end = frames + 5
    bpy.ops.object.empty_add(rotation=(0.0, -math.radians(90.0 - tilt), 0.0))
    joint = bpy.context.object
    bpy.ops.rigidbody.constraint_add(type='MOTOR')
    motor = joint.rigid_body_constraint
    motor.object1 = anchor
    motor.object2 = capsule
    motor.use_motor_ang = True
    motor.motor_ang_target_velocity = speed
    motor.motor_ang_max_impulse = 100.0
    motor.keyframe_insert("enabled", frame=1)
    motor.enabled = False
    motor.keyframe_insert("enabled", frame=release)
    rotations = []
    for frame in range(1, frames + 1):
        scene.frame_set(frame)
        m = matrix(capsule)[:3, :3]
        rotations.append(m / np.linalg.norm(m, axis=0))
    spins = []
    for a, b in zip(rotations[release:], rotations[release + 1:]):
        turn = Matrix(b @ a.T).to_quaternion()
        if turn.w < 0.0:
            turn.negate()
        local = a.T @ (np.array(turn.axis) * turn.angle * scene.render.fps)
        spins.append((math.hypot(local[0], local[1]), local[2]))
    return np.array(spins)


def check_free_spin():
    """A capsule spinning freely about a tilted axis, as a tossed prop does, wobbles but keeps
    its spin for 10 s: how fast it turns across its axis and about it stay, so its energy and
    angular momentum do. Jiggle bones spin the same way. Before, a fast spin doubled its energy
    and a slow one lost a quarter of it."""
    for speed, tilt in ((2.0 * math.pi, 30.0), (4.0 * math.pi, 60.0)):
        spins = free_spin(speed, tilt)
        assert spins[0, 0] > 0.3 and spins[0, 1] > 5.0, (speed, tilt, spins[0])
        change = np.abs(spins / spins[0] - 1.0).max(axis=0)
        assert change.max() < 0.005, (speed, tilt, change)


def slope_travel(resistance):
    reset()
    angle = math.radians(10.0)
    ground(rotation=(0.0, angle, 0.0))
    ball = sphere(on_slope(angle, 4.0, 0.5), friction=1.0, rolling_resistance=resistance)
    start = matrix(ball)[:3, 3].copy()
    play(40)
    return np.linalg.norm(matrix(ball)[:3, 3] - start)


def check_stack_order():
    for reverse in (False, True):
        reset()
        ground()
        order = list(range(5))
        if reverse:
            order.reverse()
        stack = [cube((0, 0, i + 0.5), mass=5 if i == 4 else 1, use_deactivation=True) for i in order]
        play(90)
        np.testing.assert_allclose([matrix(obj)[2, 3] for obj in stack], np.array(order) + 0.5, atol=0.02)


assert 0 < slope_travel(0.1) < slope_travel(0) * 0.7
check_stack_order()
check_fall_and_stack()
check_sphere_rolls()
check_animated_push()
check_collision_collections()
check_friction()
check_bounciness()
check_wake()
check_scrubbing()
check_bake_to_keyframes()
check_sweep()
check_free_spin()
print("Rigid body checks passed")
