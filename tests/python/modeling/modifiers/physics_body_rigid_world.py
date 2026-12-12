# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Rigid bodies with their collisions on share the world of flesh, cloth and strands that have
theirs on, with contact both ways."""

import math

import bpy
import numpy as np


def reset():
    bpy.ops.wm.read_factory_settings(use_empty=True)


def coords(obj, frame):
    bpy.context.scene.frame_set(frame)
    depsgraph = bpy.context.evaluated_depsgraph_get()
    evaluated = obj.evaluated_get(depsgraph)
    mesh = evaluated.data
    out = np.empty((len(mesh.vertices), 3))
    mesh.vertices.foreach_get("co", out.ravel())
    matrix = np.array(evaluated.matrix_world)
    return out @ matrix[:3, :3].T + matrix[:3, 3]


def transform(obj, frame):
    bpy.context.scene.frame_set(frame)
    return np.array(obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).matrix_world)


def play(last):
    for frame in range(1, last + 1):
        bpy.context.scene.frame_set(frame)


def soft_pad():
    """A soft pad 12 cm wide and 4 cm thick, resting on its floor."""
    bpy.ops.mesh.primitive_cube_add(size=0.04)
    pad = bpy.context.object
    pad.name = "Pad"
    volume = pad.modifiers.new("Volume", 'TETRAHEDRALIZE')
    volume.allow_surface_modifications = True
    volume.target_size = 0.02
    bpy.ops.object.modifier_apply(modifier="Volume")
    pad.location = (0, 0, 0.02)
    pad.scale = (3.0, 3.0, 1.0)
    bpy.ops.object.transform_apply(location=False, scale=True)
    body = pad.modifiers.new("Simulation", 'TETRAHEDRAL_SOFT_BODY')
    body.use_floor = True
    body.edge_compliance = 0.002
    body.use_collision = True
    return pad, body


def rigid_box(location, size=0.03, mass=0.03, kind='ACTIVE', name="Box"):
    bpy.ops.mesh.primitive_cube_add(size=size, location=location)
    obj = bpy.context.object
    obj.name = name
    bpy.ops.rigidbody.object_add(type=kind)
    obj.rigid_body.collision_shape = 'BOX'
    obj.rigid_body.mass = mass
    return obj


def sheet(location, size=0.2, cuts=11):
    bpy.ops.mesh.primitive_grid_add(x_subdivisions=cuts, y_subdivisions=cuts, size=size,
                                    location=location)
    obj = bpy.context.object
    obj.name = "Sheet"
    cloth = obj.modifiers.new("Cloth", 'CLOTH')
    return obj, cloth


def box_bottom(obj, frame):
    m = transform(obj, frame)
    half = 0.5 * obj.dimensions.z
    return m[2, 3] - half * abs(m[2, 2]) - half * (abs(m[2, 0]) + abs(m[2, 1]))


def check_box_on_pad():
    """A rigid box dropped on a soft pad rests on it and presses it in, more when heavier."""
    dents = {}
    for mass in (0.03, 0.3):
        reset()
        pad, body = soft_pad()
        rest = coords(pad, 1)
        box = rigid_box((0, 0, 0.08), mass=mass)
        play(48)
        top = coords(pad, 48)
        bottom = box_bottom(box, 48)
        near = np.linalg.norm(rest[:, :2], axis=1) < 0.01
        upper = rest[:, 2] > 0.039
        pressed = top[near & upper, 2].max()
        assert abs(bottom - (pressed + body.distance_min)) < 0.004, (bottom, pressed)
        assert bottom > 0.03, bottom
        dents[mass] = (rest[near & upper, 2] - top[near & upper, 2]).mean()
        # It stays upright and centered.
        m = transform(box, 48)
        assert m[2, 2] > 0.99 and np.linalg.norm(m[:2, 3]) < 0.005, m
    assert dents[0.3] - dents[0.03] > 0.001, dents


def check_collisions_off():
    """A rigid body without collisions falls through the pad, simulated by the Rigid Body World."""
    reset()
    soft_pad()
    box = rigid_box((0, 0, 0.08))
    box.rigid_body.use_collision = False
    play(24)
    assert transform(box, 24)[2, 3] < -1.0, transform(box, 24)[2, 3]


def check_cloth_on_rigid_box():
    """A cloth sheet drapes over a passive rigid box."""
    reset()
    box = rigid_box((0, 0, 0.02), size=0.04, kind='PASSIVE')
    cloth_object, cloth = sheet((0, 0, 0.065))
    cloth.collision_settings.self_friction = 20.0
    play(30)
    cloth_points = coords(cloth_object, 30)
    center = cloth_points[np.argmin(np.linalg.norm(cloth_points[:, :2], axis=1))]
    distance = cloth.collision_settings.distance_min
    assert abs(center[2] - (0.04 + distance)) < 0.004, center
    assert cloth_points[:, 2].min() < 0.04 - 0.02, cloth_points[:, 2].min()
    # The box doesn't move.
    np.testing.assert_allclose(transform(box, 30)[:3, 3], (0, 0, 0.02), atol=1e-6)


def check_ball_on_held_cloth():
    """A rigid ball dropped on a cloth held at its edges sinks into it and rests there."""
    reset()
    cloth_object, cloth = sheet((0, 0, 0.1), cuts=15)
    edge = [i for i, v in enumerate(cloth_object.data.vertices)
            if max(abs(v.co.x), abs(v.co.y)) > 0.099]
    group = cloth_object.vertex_groups.new(name="Edge")
    group.add(edge, 1.0, 'REPLACE')
    cloth.settings.vertex_group_mass = "Edge"
    bpy.ops.mesh.primitive_uv_sphere_add(radius=0.02, location=(0, 0, 0.15))
    ball = bpy.context.object
    bpy.ops.rigidbody.object_add(type='ACTIVE')
    ball.rigid_body.collision_shape = 'SPHERE'
    ball.rigid_body.mass = 0.05
    play(48)
    cloth_points = coords(cloth_object, 48)
    center = transform(ball, 48)[:3, 3]
    under = cloth_points[np.linalg.norm(cloth_points[:, :2] - center[:2], axis=1) < 0.01]
    distance = cloth.collision_settings.distance_min
    # The ball is held up by the cloth, which sags under it.
    assert abs((center[2] - 0.02) - (under[:, 2].max() + distance)) < 0.004, (center, under)
    assert under[:, 2].max() < 0.1 - 0.005, under[:, 2].max()
    assert center[2] > 0.05, center


def check_strand_on_rigid_box():
    """A strand necklace dropped on a passive rigid box rests on top of it."""
    reset()
    box = rigid_box((0, 0, 0.0), size=0.08, kind='PASSIVE')
    ring = [(0.02 * math.cos(2 * math.pi * i / 24), 0.02 * math.sin(2 * math.pi * i / 24), 0.07)
            for i in range(24)]
    mesh = bpy.data.meshes.new("Necklace")
    mesh.from_pydata(ring, [(i, (i + 1) % 24) for i in range(24)], [])
    necklace = bpy.data.objects.new("Necklace", mesh)
    bpy.context.collection.objects.link(necklace)
    strand = necklace.modifiers.new("Strand", 'STRAND')
    strand.use_collision = True
    play(30)
    points = coords(necklace, 30)
    assert 0.04 < points[:, 2].min() < 0.04 + 0.01, points[:, 2].min()
    strand.collision_layers = (False, True) + (False,) * 18
    assert coords(necklace, 30)[:, 2].max() < -1.0
    strand.collision_pair_object = box
    strand.collision_pair_enabled = True
    np.testing.assert_array_equal(coords(necklace, 30), points)
    strand.collision_pair_object = None
    box.rigid_body.collision_collections = tuple(strand.collision_layers)
    np.testing.assert_array_equal(coords(necklace, 30), points)


def check_rigid_stack_on_pad():
    """Two rigid boxes stack on the pad: rigid bodies collide with each other in the world."""
    reset()
    pad, body = soft_pad()
    lower = rigid_box((0, 0, 0.065), name="Box Lower")
    upper = rigid_box((0, 0, 0.1), name="Box Upper")
    play(48)
    gap = box_bottom(upper, 48) - (transform(lower, 48)[2, 3] + 0.015)
    assert abs(gap) < 0.002, gap
    assert box_bottom(lower, 48) > 0.03, box_bottom(lower, 48)


def check_contact_subframes():
    """Sampling between ticks must not change the supporting faces for the next tick."""
    def drop(sample):
        reset()
        pad, _ = soft_pad()
        box = rigid_box((0.002, 0.001, 0.065))
        scene = bpy.context.scene
        history = []
        for frame in range(1, 21):
            history.append(transform(box, frame))
            if sample and frame >= 6:
                scene.frame_set(frame, subframe=0.37)
        return np.array(history), coords(pad, 21)

    reference = drop(False)
    sampled = drop(True)
    for expected, actual in zip(reference, sampled):
        np.testing.assert_array_equal(actual, expected)


def check_scrubbing():
    """Going back replays the rigid bodies of a world exactly."""
    reset()
    pad, _ = soft_pad()
    box = rigid_box((0.01, 0, 0.08))
    box.rotation_euler = (0.3, 0.2, 0.0)
    recorded = {}
    for frame in range(1, 31):
        bpy.context.scene.frame_set(frame)
        if frame in (10, 30):
            recorded[frame] = transform(box, frame)
    for frame in (10, 30):
        np.testing.assert_array_equal(transform(box, frame), recorded[frame])

    scene = bpy.context.scene
    scene.physics_groups[0].enabled = False
    graph = bpy.context.evaluated_depsgraph_get()
    np.testing.assert_allclose(np.array(box.evaluated_get(graph).matrix_world)[:3, 3],
                               box.location, atol=1e-6)


def check_separate_world_unchanged():
    """Rigid bodies that share no world with a deformable body simulate as before."""
    results = []
    for with_cloth in (False, True):
        reset()
        rigid_box((0, 0, -0.5), size=1.0, kind='PASSIVE', name="Ground")
        box = rigid_box((0, 0, 0.5), size=0.1, mass=1.0)
        if with_cloth:
            sheet_object, cloth = sheet((3, 0, 1))
            bpy.context.scene.physics_groups.new("Cloth").assign(sheet_object)
            cloth.collision_settings.use_collision = False
        play(30)
        results.append(transform(box, 30))
    np.testing.assert_array_equal(results[0], results[1])


def check_mesh_shape_edit():
    """Changing only the platform's face indices must rebuild the cached rigid shape."""
    reset()
    vertices = [(x, y, z) for z in (0.0, 0.04)
                for x, y in ((-0.1, -0.1), (0.1, -0.1), (0.1, 0.1), (-0.1, 0.1))]
    mesh = bpy.data.meshes.new("Platforms")
    obj = bpy.data.objects.new("Platform", mesh)
    bpy.context.collection.objects.link(obj)
    bpy.context.view_layer.objects.active = obj

    def platform(start):
        mesh.clear_geometry()
        mesh.from_pydata(vertices, [], [tuple(range(start, start + 4))])
        mesh.update()

    platform(0)
    bpy.ops.rigidbody.object_add(type='PASSIVE')
    obj.rigid_body.collision_shape = 'MESH'
    obj.rigid_body.mesh_source = 'BASE'
    fabric, _ = sheet((0, 0, 0.065), size=0.08, cuts=5)
    play(20)
    low = coords(fabric, 20)[:, 2].mean()
    platform(4)
    high = coords(fabric, 20)[:, 2].mean()
    assert abs(high - low - 0.04) < 0.002, (low, high)


check_mesh_shape_edit()
check_box_on_pad()
check_collisions_off()
check_cloth_on_rigid_box()
check_ball_on_held_cloth()
check_strand_on_rigid_box()
check_rigid_stack_on_pad()
check_contact_subframes()
check_scrubbing()
check_separate_world_unchanged()
print("Rigid world checks passed")
