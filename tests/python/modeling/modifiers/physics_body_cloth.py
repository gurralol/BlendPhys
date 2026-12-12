# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Blender's Cloth modifier on the unified solver: it hangs from its pin group, drapes over
soft bodies, and holds on through attachments."""

import math
from pathlib import Path

import bpy
import numpy as np


def world_coords(obj, frame):
    bpy.context.scene.frame_set(frame)
    mesh = obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data
    local = np.empty((len(mesh.vertices), 3))
    mesh.vertices.foreach_get("co", local.ravel())
    matrix = np.array(obj.matrix_world)
    return local @ matrix[:3, :3].T + matrix[:3, 3]


def play(objects, last):
    for frame in range(1, last):
        bpy.context.scene.frame_set(frame)
    return [world_coords(obj, last) for obj in objects]


def sheet(size, cuts, location, vertical=False):
    bpy.ops.mesh.primitive_grid_add(x_subdivisions=cuts + 1, y_subdivisions=cuts + 1, size=size,
                                    location=location,
                                    rotation=(math.pi / 2, 0, 0) if vertical else (0, 0, 0))
    obj = bpy.context.object
    bpy.ops.object.transform_apply(location=True, rotation=True)
    return obj


def add_cloth(obj):
    return obj.modifiers.new("Cloth", 'CLOTH')


def pad(location=(0, 0, 0.02)):
    bpy.ops.mesh.primitive_cube_add(size=1, location=location)
    obj = bpy.context.object
    obj.name = "Pad"
    obj.scale = (0.12, 0.12, 0.04)
    bpy.ops.object.transform_apply(location=True, scale=True)
    volume = obj.modifiers.new("Volume", 'TETRAHEDRALIZE')
    volume.allow_surface_modifications = True
    volume.target_size = 0.02
    bpy.ops.object.modifier_apply(modifier="Volume")
    body = obj.modifiers.new("Simulation", 'TETRAHEDRAL_SOFT_BODY')
    body.edge_compliance = 0.002
    held = obj.vertex_groups.new(name="All")
    held.add(range(len(obj.data.vertices)), 1.0, 'REPLACE')
    body.pin_groups.new().vertex_group = "All"
    return obj, body


def edges(positions, obj):
    return np.array([np.linalg.norm(positions[e.vertices[0]] - positions[e.vertices[1]])
                     for e in obj.data.edges])


def slide_distance(pad_friction, cloth_friction, static=None):
    # Tilt gravity 11.5 degrees relative to a pinned horizontal pad.
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.context.scene.gravity = (1.96, 0, -9.61)
    _, body = pad()
    body.self_friction = pad_friction
    obj = sheet(0.04, 3, (0, 0, 0.058))
    cloth = add_cloth(obj)
    cloth.collision_settings.self_friction = cloth_friction
    for modifier in (body, cloth):
        assert not modifier.use_custom_static_friction
        if static is not None:
            modifier.use_custom_static_friction = True
            modifier.static_friction = static
    cloth.settings.air_damping = 0.0
    final = play([obj], 5)[0]
    assert final[:, 2].min() > 0.04
    if static == 80:
        # Force a replay from rest with interleaved output samples. Sampling a
        # partial tick must not overwrite the next tick's sticking contacts.
        scene = bpy.context.scene
        fps = scene.render.fps
        scene.render.fps = fps + 1
        world_coords(obj, 1)
        scene.render.fps = fps
        for frame in range(1, 5):
            scene.frame_set(frame)
            scene.frame_set(frame, subframe=0.37)
        np.testing.assert_array_equal(world_coords(obj, 5), final)
    if static == 5:
        # Editing the sticking threshold at the current frame must replay the load.
        body.static_friction = cloth.static_friction = 80
        assert world_coords(obj, 5)[:, 0].mean() < 0.001
        body.static_friction = cloth.static_friction = static
        np.testing.assert_array_equal(world_coords(obj, 5), final)
    return final[:, 0].mean()


def check_pair_filter():
    """Filter edits replay at the same frame and an explicit exclusion wins on either side."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    base, solid = pad()
    obj = sheet(0.03, 2, (0, 0, 0.06))
    cloth = add_cloth(obj)
    for modifier in (solid, cloth):
        assert tuple(modifier.collision_layers) == (True,) + (False,) * 19
        assert modifier.collision_exclusion_group == 0
        assert modifier.collision_pair_object is None
        assert not modifier.collision_pair_enabled
    supported = play([obj], 6)[0]
    assert supported[:, 2].min() > 0.04

    def check(collide):
        current = world_coords(obj, 6)
        if collide:
            np.testing.assert_array_equal(current, supported)
        else:
            assert current[:, 2].max() < -0.05, current

    cloth.collision_layers = (False,) * 19 + (True,)
    check(False)
    solid.collision_layers[19] = True
    check(True)
    cloth.collision_exclusion_group = solid.collision_exclusion_group = 42
    check(False)
    solid.collision_exclusion_group = 41
    check(True)
    solid.collision_pair_object = obj
    check(False)
    solid.collision_layers[19] = False
    solid.collision_pair_enabled = True
    check(True)
    cloth.collision_pair_object = base
    check(False)
    cloth.collision_pair_enabled = True
    check(True)
    duplicate = obj.copy()
    copied = duplicate.modifiers[cloth.name]
    assert copied.collision_pair_object == base and copied.collision_pair_enabled
    assert tuple(copied.collision_layers) == tuple(cloth.collision_layers)
    assert copied.collision_exclusion_group == 42
    bpy.data.objects.remove(duplicate)
    cloth.collision_settings.use_collision = False
    check(False)


def check_incline():
    free = slide_distance(0, 60)
    sliding = slide_distance(5, 60)
    resting = slide_distance(60, 60)
    assert 0.025 < free < 0.03, free
    assert 0.015 < sliding < free - 0.003, sliding
    assert abs(resting) < 0.001, resting
    assert abs(slide_distance(60, 0) - free) < 1e-5
    assert abs(slide_distance(60, 5) - sliding) < 1e-5
    # Hold the sliding coefficient fixed while varying the breakaway threshold.
    assert slide_distance(5, 5, static=80) < 0.001
    assert slide_distance(5, 5, static=5) > 0.015
    assert abs(slide_distance(60, 60, static=1) - resting) < 1e-5


def moving_sheet(y_offset):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.render.fps = 60
    scene.physics_substeps = 1
    scene.use_gravity = False

    def face(t):
        return [(u + 0.08 * (t - 0.5), y, u * t + 0.08 * (0.5 * t - 0.1875))
                for u, y in ((0.005, -0.02), (0.035, -0.02), (0.02, 0.02))]

    mesh = bpy.data.meshes.new("Moving triangle")
    mesh.from_pydata(face(0), [], [(0, 1, 2)])
    wall = bpy.data.objects.new("Wall", mesh)
    bpy.context.collection.objects.link(wall)
    wall.shape_key_add(name="Basis")
    end = wall.shape_key_add(name="End")
    for v, p in zip(end.data, face(1)):
        v.co = p
    for frame, value in ((1, 0.0), (2, 1.0)):
        end.value = value
        end.keyframe_insert("value", frame=frame)
    wall.modifiers.new("Wall", 'COLLISION')
    wall.collision.thickness_outer = 0.0005
    bpy.ops.mesh.primitive_plane_add(size=0.002, location=(0, y_offset, 0))
    cloth = bpy.context.object
    body = cloth.modifiers.new("Sheet", 'CLOTH')
    body.collision_settings.distance_min = 0.0005
    body.collision_settings.collision_quality = 1
    scene.frame_set(1)
    scene.frame_set(2)
    result = cloth.evaluated_get(bpy.context.evaluated_depsgraph_get())
    return np.array([v.co.z for v in result.data.vertices])


def swept_box(offset, rigid):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.render.fps = 60
    scene.physics_substeps = 1
    scene.use_gravity = False
    bpy.ops.mesh.primitive_cube_add(size=0.04)
    box = bpy.context.object
    if rigid:
        bpy.ops.rigidbody.object_add(type='PASSIVE')
        box.rigid_body.kinematic = True
        box.rigid_body.collision_shape = 'BOX'
        box.rigid_body.use_margin = True
        box.rigid_body.collision_margin = 0.0005
        box.rigid_body.use_collision = True
    else:
        box.modifiers.new("Box", 'COLLISION')
        box.collision.thickness_outer = 0.0005
    for frame, x in ((1, -0.06), (2, 0.06)):
        box.location = (x, offset, x - 0.02)
        box.keyframe_insert("location", frame=frame)
    bpy.ops.mesh.primitive_plane_add(size=0.002, location=(0, 0.008, 0))
    cloth = bpy.context.object
    body = cloth.modifiers.new("Sheet", 'CLOTH')
    body.collision_settings.distance_min = 0.0005
    body.collision_settings.collision_quality = 1
    scene.frame_set(1)
    scene.frame_set(2)
    result = cloth.evaluated_get(bpy.context.evaluated_depsgraph_get())
    return np.array([v.co.z for v in result.data.vertices])


def patch_balance(cuts, diagonal, upper=True):
    """Two equal pinned squares press on a free sheet. Only the upper fan is subdivided."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.physics_substeps = 1
    scene.use_gravity = False
    points = []
    faces = []
    for z, count in ((-0.002, 1), (0.002, cuts)):
        if z > 0 and not upper:
            continue
        center = len(points)
        points.append((0, 0, z))
        rim = [(-0.02, -0.02), (0.02, -0.02), (0.02, 0.02), (-0.02, 0.02)]
        for a, b in zip(rim, rim[1:] + rim[:1]):
            for i in range(count):
                x, y = np.array(a) + (np.array(b) - a) * (i / count)
                points.append((x, y, z))
        for i in range(4 * count):
            faces.append((center, center + 1 + i, center + 1 + (i + 1) % (4 * count)))
    mesh = bpy.data.meshes.new("Patches")
    mesh.from_pydata(points, [], faces)
    obj = bpy.data.objects.new("Patches", mesh)
    bpy.context.collection.objects.link(obj)
    held = obj.vertex_groups.new(name="Fixed")
    held.add(range(len(points)), 1.0, 'REPLACE')
    wall = obj.modifiers.new("Pinned", 'CLOTH')
    wall.settings.vertex_group_mass = held.name
    if diagonal:
        bpy.ops.mesh.primitive_plane_add(size=0.1)
        sheet = bpy.context.object
    else:
        mesh = bpy.data.meshes.new("Free")
        mesh.from_pydata([(-0.15, -0.1, 0), (0.15, -0.1, 0), (0, 0.2, 0)], [], [(0, 1, 2)])
        sheet = bpy.data.objects.new("Free", mesh)
        bpy.context.collection.objects.link(sheet)
    body = sheet.modifiers.new("Free", 'CLOTH')
    for modifier in (wall, body):
        modifier.collision_settings.distance_min = 0.005
        modifier.collision_settings.collision_quality = 1
    scene.frame_set(1)
    scene.frame_set(2)
    result = sheet.evaluated_get(bpy.context.evaluated_depsgraph_get())
    return np.array([v.co.z for v in result.data.vertices])


def check_patch_balance():
    for diagonal in (False, True):
        assert patch_balance(1, diagonal, upper=False).max() > 0.001
        for cuts in (1, 2, 4, 8):
            np.testing.assert_allclose(patch_balance(cuts, diagonal), 0.0, atol=1e-6)


def check_closed_sweep():
    # The top face meets the sheet halfway through the tick. By the end
    # its projection no longer overlaps the sheet, and the box has exited.
    for rigid in (False, True):
        heights = swept_box(0.0, rigid)
        assert np.all((heights >= 0.06) & (heights <= 0.065)), (rigid, heights)
        np.testing.assert_allclose(swept_box(0.1, rigid), 0.0, atol=1e-7)


def check_rotating_sweep():
    # At x=0 the plane height is -0.08(t-0.25)(t-0.75). Both endpoints
    # are below the cloth. Only the first crossing is inside the triangle.
    height = moving_sheet(0)
    assert height.min() > 0.01, height
    np.testing.assert_allclose(moving_sheet(0.1), 0.0, atol=1e-7)


def check_hanging():
    """A flat sheet held along one edge by its pin group swings down and hangs without
    stretching much."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    obj = sheet(0.1, 6, (0, 0, 0.5))
    top = [v.index for v in obj.data.vertices if v.co.y > 0.049]
    group = obj.vertex_groups.new(name="Top")
    group.add(top, 1.0, 'REPLACE')
    cloth = add_cloth(obj)
    cloth.settings.vertex_group_mass = "Top"
    rest = world_coords(obj, 1)
    final = play([obj], 40)[0]
    np.testing.assert_allclose(final[top], rest[top], atol=1e-6)
    assert final[:, 2].min() < 0.5 - 0.08, final[:, 2].min()
    stretch = edges(final, obj) / edges(rest, obj)
    assert stretch.max() < 1.05, stretch.max()


def drape(cloth_collides):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    pad_obj, pad_body = pad()
    obj = sheet(0.2, 9, (0, 0, 0.07))
    cloth = add_cloth(obj)
    cloth.collision_settings.use_collision = cloth_collides
    return play([pad_obj, obj], 30), pad_body


def check_drape():
    """With collisions on, the cloth drapes over the soft body. With them off, it falls through."""
    (pad_pos, cloth_pos), pad_body = drape(True)
    center = cloth_pos[np.argmin(np.linalg.norm(cloth_pos[:, :2], axis=1))]
    gap = center[2] - pad_pos[:, 2].max()
    assert 0.0 < gap < 0.03, gap
    assert cloth_pos[:, 2].min() < pad_pos[:, 2].max() - 0.02, cloth_pos[:, 2].min()
    (pad_pos, cloth_pos), _ = drape(False)
    assert cloth_pos[:, 2].max() < 0.0, cloth_pos[:, 2].max()


def check_attachment():
    """A cloth tag attached to a held soft body by its top row hangs from it, with collisions
    off on both. Without a target it falls."""
    def hang(target):
        bpy.ops.wm.read_factory_settings(use_empty=True)
        pad_obj, pad_body = pad()
        pad_body.use_collision = False
        tag = sheet(0.04, 4, (0, 0, -0.022), vertical=True)
        top = tag.vertex_groups.new(name="Top")
        top.add([v.index for v in tag.data.vertices if v.co.z > -0.0021], 1.0, 'REPLACE')
        cloth = add_cloth(tag)
        cloth.collision_settings.use_collision = False
        attachment = cloth.attachments.new()
        attachment.vertex_group = "Top"
        attachment.max_distance = 0.005
        if target:
            attachment.target = pad_obj
        return play([tag], 30)[0]

    held = hang(True)
    assert held[:, 2].max() > -0.01, held[:, 2].max()
    loose = hang(False)
    assert loose[:, 2].max() < -0.5, loose[:, 2].max()


def check_classic_settings_hidden():
    """Pressure lives under Shape. The classic spring panels remain hidden."""
    assert hasattr(bpy.types, "PHYSICS_PT_cloth_attachments")
    assert hasattr(bpy.types, "PHYSICS_PT_cloth_fit")
    assert not hasattr(bpy.types, "PHYSICS_PT_cloth_pressure")
    assert not hasattr(bpy.types, "PHYSICS_PT_cloth_internal_springs")


def coords(obj, frame):
    bpy.context.scene.frame_set(frame)
    mesh = obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data
    out = np.empty((len(mesh.vertices), 3))
    mesh.vertices.foreach_get("co", out.ravel())
    return out


def check_floor_plane():
    """A sheet falls onto a Collision plane and lies flat on it without stretching."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.mesh.primitive_plane_add(size=1.0)
    plane = bpy.context.object
    plane.modifiers.new("Collision", 'COLLISION')
    plane.collision.thickness_outer = 0.001
    obj = sheet(0.3, 12, (0, 0, 0.2))
    cloth = add_cloth(obj)
    rest = world_coords(obj, 1)
    final = play([obj], 36)[0]
    expected = 0.001 + cloth.collision_settings.distance_min
    np.testing.assert_allclose(final[:, 2], expected, atol=0.002)
    ratio = edges(final, obj) / edges(rest, obj)
    assert np.abs(ratio - 1).max() < 0.02, ratio


def sew_panels(limit, tightness):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.render.fps = 60
    scene.use_gravity = False
    mesh = bpy.data.meshes.new("Seam")
    vertices = [(x, y, 0) for x in (-0.08, -0.02, 0.02, 0.08) for y in (-0.03, 0.03)]
    mesh.from_pydata(vertices, [(2, 4), (3, 5)], [(0, 2, 3, 1), (4, 6, 7, 5)])
    obj = bpy.data.objects.new("Panels", mesh)
    scene.collection.objects.link(obj)
    cloth = add_cloth(obj)
    cloth.collision_settings.use_collision = False
    settings = cloth.settings
    settings.use_sewing_springs = True
    settings.sewing_force_max = limit
    settings.air_damping = 20
    for frame, value in ((1, 0), (12, tightness), (24, tightness)):
        settings.sewing_tightness = value
        settings.keyframe_insert('sewing_tightness', frame=frame)
    final = play([obj], 24)[0]
    scene.frame_set(1)
    np.testing.assert_allclose(world_coords(obj, 24), final, atol=1e-6)
    return np.linalg.norm(final[[2, 3]] - final[[4, 5]], axis=1)


def inflate_shell(pressure, mirror=False):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.use_gravity = False
    scene.render.fps = 60
    bpy.ops.mesh.primitive_ico_sphere_add(subdivisions=2, radius=0.1)
    obj = bpy.context.object
    if mirror:
        obj.scale.x = -1
    cloth = add_cloth(obj)
    cloth.collision_settings.use_collision = False
    settings = cloth.settings
    settings.use_pressure = True
    settings.pressure_factor = 1.0
    settings.air_damping = 15
    for frame, value in ((1, 0), (12, pressure), (24, pressure)):
        settings.uniform_pressure_force = value
        settings.keyframe_insert('uniform_pressure_force', frame=frame)
    final = play([obj], 24)[0]
    scene.frame_set(1)
    np.testing.assert_allclose(world_coords(obj, 24), final, atol=1e-6)
    return np.mean(np.linalg.norm(final, axis=1))


def stack_layers(reverse):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.use_gravity = False
    if reverse:
        outer = sheet(0.06, 3, (0, 0, -0.0002))
    inner = sheet(0.12, 4, (0, 0, 0))
    if not reverse:
        outer = sheet(0.06, 3, (0, 0, -0.0002))
    held = inner.vertex_groups.new(name="Lining")
    held.add(range(len(inner.data.vertices)), 1.0, 'REPLACE')
    lining = add_cloth(inner)
    lining.settings.vertex_group_mass = held.name
    cloth = add_cloth(outer)
    assert lining.settings.fabric_layer == cloth.settings.fabric_layer == 0
    below = play([outer], 3)[0][:, 2]
    cloth.settings.fabric_layer = 2
    above = world_coords(outer, 3)[:, 2]
    lining.settings.fabric_layer = 3
    again = world_coords(outer, 3)[:, 2]
    assert below.max() < 0 and again.max() < 0
    assert 0.007 < above.min() <= above.max() < 0.009
    return above


def check_tailoring():
    np.testing.assert_allclose(sew_panels(0, 0), 0.04, atol=1e-6)
    # Stitches stop pulling when slack, so panels can close beyond half way.
    half = sew_panels(0, 0.5)
    assert np.all((half > 0.005) & (half < 0.021)), half
    assert sew_panels(0, 1).max() < 1e-5
    assert sew_panels(0.00001, 1).min() > 0.035
    rest, low, high = [inflate_shell(p) for p in (0, 0.5, 1)]
    assert abs(rest - 0.1) < 1e-6 and rest + 0.001 < low < high - 0.001
    np.testing.assert_allclose(inflate_shell(1, mirror=True), high, atol=1e-6)
    np.testing.assert_allclose(stack_layers(False), stack_layers(True), atol=1e-5)


def check_close_start():
    """A sheet that starts closer to a soft body than the contact distance is pushed out to it."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    pad_obj, _ = pad()
    obj = sheet(0.08, 4, (0, 0, 0.043))
    cloth = add_cloth(obj)
    pad_pos, cloth_pos = play([pad_obj, obj], 20)
    gap = cloth_pos[:, 2].mean() - pad_pos[:, 2].max()
    assert abs(gap - cloth.collision_settings.distance_min) < 0.003, gap


def pad_dent(density):
    """How far a sheet lying on a soft pad presses the middle of the pad's top down."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    pad_obj, pad_body = pad()
    pad_body.pin_groups[0].vertex_group = ""
    held = pad_obj.vertex_groups.new(name="Bottom")
    held.add([v.index for v in pad_obj.data.vertices if v.co.z < 0.001], 1.0, 'REPLACE')
    pad_body.pin_groups[0].vertex_group = "Bottom"
    obj = sheet(0.08, 4, (0, 0, 0.056))
    cloth = add_cloth(obj)
    cloth.settings.density = density
    rest = world_coords(pad_obj, 1)
    final = play([pad_obj], 24)[0]
    top = np.flatnonzero((rest[:, 2] > 0.039) & (np.linalg.norm(rest[:, :2], axis=1) < 0.02))
    assert len(top) > 0
    return (rest[top, 2] - final[top, 2]).mean()


def check_heavy_cloth():
    """A heavy sheet visibly dents the soft pad it lies on, beyond the pad's own sag."""
    light = pad_dent(0.2)
    heavy = pad_dent(30.0)
    assert heavy - light > 0.0015, (light, heavy)


def cantilever_droop(bending_stiffness):
    """How far the free edge of a sheet held flat along one edge droops."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    obj = sheet(0.1, 10, (0, 0, 0.5))
    held = obj.vertex_groups.new(name="Held")
    held.add([v.index for v in obj.data.vertices if v.co.y > 0.039], 1.0, 'REPLACE')
    cloth = add_cloth(obj)
    cloth.settings.vertex_group_mass = "Held"
    cloth.settings.bending_stiffness = bending_stiffness
    # Hinge bending converges in passes; compare at the soft body's 8 substeps.
    bpy.context.scene.physics_substeps = 8
    final = play([obj], 36)[0]
    return 0.5 - final[:, 2].min()


def bend_response(damping):
    """Gravity bends one free flap about a fixed edge. Measure its oscillation and rest height."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    mesh = bpy.data.meshes.new("Hinge")
    mesh.from_pydata([(-0.02, 0, 0), (0.02, 0, 0), (0, -0.02, 0), (0, 0.02, 0)],
                     [], [(1, 0, 2), (0, 1, 3)])
    obj = bpy.data.objects.new("Flap", mesh)
    bpy.context.collection.objects.link(obj)
    held = obj.vertex_groups.new(name="Fixed")
    held.add([0, 1, 2], 1.0, 'REPLACE')
    cloth = add_cloth(obj)
    cloth.settings.vertex_group_mass = held.name
    cloth.settings.air_damping = 0.0
    cloth.settings.bending_damping = damping
    cloth.settings.bending_stiffness = 0.1
    z = np.array([world_coords(obj, frame)[3, 2] for frame in range(1, 41)])
    return np.ptp(z[2:12]), z[-1]


def check_bending():
    """Stiffer bending holds the sheet up. Softer bending lets it hang."""
    stiff = cantilever_droop(50000.0)
    soft = cantilever_droop(0.05)
    assert stiff < 0.5 * soft, (stiff, soft)
    free, _ = bend_response(0.0)
    light, rest = bend_response(5.0)
    strong, damped_rest = bend_response(20.0)
    assert strong < 0.5 * light < 0.5 * free, (free, light, strong)
    assert abs(rest - damped_rest) < 0.0001, (rest, damped_rest)


def wind_drift(flip):
    """Wind pushes a sheet the same way whichever way its faces point."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.context.scene.use_gravity = False
    obj = sheet(0.2, 6, (0, 0, 0), vertical=True)
    if flip:
        obj.data.flip_normals()
    cloth = add_cloth(obj)
    cloth.settings.air_damping = 0.0
    bpy.ops.object.effector_add(type='WIND', rotation=(-math.pi / 2, 0.0, 0.0))
    field = bpy.context.object.field
    field.strength = 2.0
    field.flow = 0.0
    rest = coords(obj, 1)
    for frame in range(1, 13):
        bpy.context.scene.frame_set(frame)
    return (coords(obj, 13) - rest)[:, 1], bpy.context.scene.physics_substeps


def check_wind():
    drift, substeps = wind_drift(False)
    np.testing.assert_allclose(wind_drift(True)[0], drift, atol=1e-9)
    # 2 m/s^2 of wind on a 0.2 kg/m^2 sheet facing it accelerates it at 10 m/s^2.
    dt = 1 / (60 * substeps)
    t = 12 / 24
    np.testing.assert_allclose(drift, 0.5 * 10.0 * t * (t + dt), rtol=1e-6)


def fit_mesh(name, vertices, faces):
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(vertices, [], faces)
    mesh.update()
    obj = bpy.data.objects.new(name, mesh)
    bpy.context.collection.objects.link(obj)
    return obj


def swatch(cuts, angle, *, bending=False, shear=0.1, compression=2, push=False, mirror=False,
           damping=5, directional=True, collapsed=False, paint=None, preset=None):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    obj = sheet(0.1, cuts, (0, 0, 0))
    scene = bpy.context.scene
    scene.gravity = (0, 0, -9.81) if bending else (0, 9.81 if push else -9.81, 0)
    scene.physics_substeps = 8
    fabric = obj.data.uv_layers.new(name="Grain")
    c, s = math.cos(angle), math.sin(angle)
    for loop in obj.data.loops:
        x, y, _ = obj.data.vertices[loop.vertex_index].co
        u, v = x * c + y * s, y * c - x * s
        fabric.uv[loop.index].vector = (0, 0) if collapsed else ((-u if mirror else u), v)
    held = obj.vertex_groups.new(name="Held")
    edge = 0.049 - (0.1 / (cuts + 1) if bending else 0)
    held.add([v.index for v in obj.data.vertices if v.co.y > edge], 1.0, 'REPLACE')
    bottom = [v.index for v in obj.data.vertices if v.co.y < -0.049]
    cloth = add_cloth(obj)
    cloth.collision_settings.use_collision = False
    settings = cloth.settings
    settings.vertex_group_mass = held.name
    settings.fit_uv_map = fabric.name
    assert not settings.use_directional_fabric
    settings.use_directional_fabric = directional
    settings.tension_stiffness = 3
    settings.weft_stiffness = 0.08
    settings.shear_stiffness = shear
    settings.compression_stiffness = compression
    settings.bending_stiffness = 100
    settings.weft_bending = 0.5
    settings.tension_damping = damping
    if paint:
        channel, weight = paint
        group = obj.vertex_groups.new(name="Stiffness")
        group.add(range(len(obj.data.vertices)), weight, 'REPLACE')
        if channel == 'STRETCH':
            settings.vertex_group_structural_stiffness = group.name
            settings.tension_stiffness_max = 30
            settings.compression_stiffness_max = 20
        if channel == 'SHEAR':
            settings.vertex_group_shear_stiffness = group.name
            settings.shear_stiffness_max = 5
        if channel == 'BEND':
            settings.vertex_group_bending = group.name
            settings.bending_stiffness_max = 1000
    if preset:
        with bpy.context.temp_override(cloth=cloth):
            path = Path(__file__).resolve().parents[4] / "scripts/presets/cloth" / (preset + ".py")
            exec(compile(path.read_text(), str(path), "exec"), {"bpy": bpy})
    heights = []
    for frame in range(1, 25):
        pts = world_coords(obj, frame)
        heights.append(-pts[bottom, 2].mean() if bending else -pts[bottom, 1].mean() - 0.05)
    return np.array(heights)


def check_fabric():
    for cuts in (3, 7):
        weft = swatch(cuts, 0)
        warp = swatch(cuts, math.pi / 2)
        bias = swatch(cuts, math.pi / 4)
        braced = swatch(cuts, math.pi / 4, shear=5)
        assert 0 < warp[-1] < bias[-1] < weft[-1]
        assert braced[-1] < 0.8 * bias[-1]
        np.testing.assert_allclose(swatch(cuts, math.pi / 4, mirror=True), bias, atol=1e-7)
        compressed = swatch(cuts, 0, push=True, compression=0.1)
        assert compressed[-1] < 2 * swatch(cuts, 0, push=True)[-1] < 0
        soft_fold = swatch(cuts, 0, bending=True)
        stiff_fold = swatch(cuts, math.pi / 2, bending=True)
        assert soft_fold[-1] > 4 * stiff_fold[-1] > 0
        undamped = swatch(cuts, 0, damping=0)
        damped = swatch(cuts, 0, damping=40)
        assert np.ptp(damped[6:]) < np.ptp(undamped[6:]) / 5
        assert abs(damped[-1] - undamped[-1]) < 0.1 * undamped[-1]
    np.testing.assert_allclose(swatch(3, 0, collapsed=True), swatch(3, 0, directional=False), atol=1e-7)


def check_fabric_weights():
    for channel, angle, options in (
            ('STRETCH', 0, {}),
            ('SHEAR', math.pi / 4, {}),
            ('BEND', 0, {"bending": True}),
    ):
        soft, mid, stiff = [swatch(3, angle, paint=(channel, weight), **options)
                            for weight in (0, 0.5, 1)]
        np.testing.assert_allclose(soft, swatch(3, angle, **options), atol=1e-7)
        # A cantilever can be swinging back at the last frame. Compare both
        # peak and time-averaged deflection instead of sampling one phase.
        assert stiff.max() < mid.max() < soft.max(), channel
        assert stiff[6:].mean() < mid[6:].mean() < soft[6:].mean(), channel
    np.testing.assert_allclose(swatch(3, math.pi / 4, paint=('SHEAR', 1)),
                               swatch(3, math.pi / 4, shear=5), atol=1e-7)
    # Extension of a hanging strip from its own weight, to first order.
    # Allow for the pinned row and a coarse four-interval discretization.
    for name, density, u, v in (("Cotton", 0.15, 15, 11), ("Denim", 0.4, 40, 30),
                                ("Leather", 0.8, 80, 65), ("Rubber", 1.0, 15, 15),
                                ("Silk", 0.08, 5, 4)):
        warp = swatch(3, math.pi / 2, preset=name)
        weft = swatch(3, 0, preset=name)
        expected = 0.5 * density * 9.81 * 0.1 ** 2 * 0.015 / np.array([u, v])
        np.testing.assert_allclose([warp[-1], weft[-1]], expected, rtol=0.25, err_msg=name)
        if u == v:
            np.testing.assert_allclose(warp, weft, atol=1e-7)
        else:
            assert warp[-1] < weft[-1]


def check_fit_panels(directional=False):
    """Measure original 3D edge lengths on four independent square fabric swatches."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.context.scene.use_gravity = False
    corners = ((0, 0), (1, 0), (1, 1), (0, 1))
    vertices = [(0.1 * (x + 2 * panel), 0.1 * y, 0)
                for panel in range(4) for x, y in corners]
    obj = fit_mesh("Swatches", vertices, [tuple(range(i, i + 4)) for i in range(0, 16, 4)])
    group = obj.vertex_groups.new(name="Waist")
    group.add(range(4, 8), 0.5, 'REPLACE')
    group.add(range(8, 16), 1.0, 'REPLACE')
    mesh = obj.data
    mesh.uv_layers.new(name="Texture")
    fabric = mesh.uv_layers.new(name="Fabric")
    for face in mesh.polygons:
        for loop, (x, y) in zip(face.loop_indices, corners):
            # Rotated, mirrored, and collapsed UV islands. Map scale is arbitrary.
            uv = ((x, y), (y, -x), (-x, y), (0, 0))[face.index]
            fabric.uv[loop].vector = (0.25 * uv[0] + face.index, 3 * uv[1])
    mesh.uv_layers.active_index = 0
    cloth = add_cloth(obj)
    cloth.collision_settings.use_collision = False
    settings = cloth.settings
    settings.use_directional_fabric = directional
    assert (settings.fit_mode, settings.fit_amount, settings.fit_u, settings.fit_v) == (
        'UNIFORM', 0.0, 0.0, 0.0)

    def sizes():
        p = play([obj], 20)[0].reshape(4, 4, 3)
        return np.linalg.norm(p[:, [1, 3]] - p[:, [0, 0]], axis=2) / 0.1

    settings.fit_amount = -20
    np.testing.assert_allclose(sizes(), 1.2, atol=0.005)
    bpy.context.scene.frame_set(1)
    settings.vertex_group_shrink = group.name
    settings.fit_amount = 20
    np.testing.assert_allclose(sizes(), [[1, 1], [.9, .9], [.8, .8], [.8, .8]], atol=0.005)
    bpy.context.scene.frame_set(1)
    settings.fit_mode = 'UV'
    settings.fit_uv_map = fabric.name
    settings.fit_u = 20
    settings.fit_v = -10
    np.testing.assert_allclose(sizes(), [[1, 1], [1.05, .9], [.8, 1.1], [1, 1]], atol=0.005)
    bpy.context.scene.frame_set(1)
    settings.fit_uv_map = "Missing"
    np.testing.assert_allclose(sizes(), 1.0, atol=1e-5)


def check_fit_painted_triangle():
    """Fit a biased cut with a partially painted face, including its diagonal rest length."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.context.scene.use_gravity = False
    rest = np.array(((0, 0, 0), (0.12, 0, 0), (0.04, 0.1, 0)))
    obj = fit_mesh("Bias Cut", rest.tolist(), [(0, 1, 2)])
    layer = obj.data.uv_layers.new(name="Pattern")
    for corner, uv in zip(layer.uv, ((0, 0), (1, 0), (0, 1))):
        corner.vector = uv
    paint = obj.vertex_groups.new(name="Fit")
    paint.add([0], 1.0, 'REPLACE')
    paint.add([2], 0.5, 'REPLACE')
    cloth = add_cloth(obj)
    cloth.collision_settings.use_collision = False
    cloth.settings.vertex_group_shrink = paint.name
    cloth.settings.fit_mode = 'UV'
    cloth.settings.fit_u, cloth.settings.fit_v = 30, -10
    fitted = play([obj], 20)[0]
    target = rest.copy()
    target[1] *= 0.85
    target[2] *= 1.05
    np.testing.assert_allclose(edges(fitted, obj), edges(target, obj), rtol=0.005)


def check_fitted_dress():
    """Shrink the circumference onto a collider, hold, and release at the original hem length."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.use_gravity = False
    bpy.ops.mesh.primitive_cylinder_add(vertices=48, radius=0.1, depth=0.3)
    form = bpy.context.object
    form.modifiers.new("Dress Form", 'COLLISION')
    form.collision.thickness_outer = 0.001

    sides, rings = 24, 5
    radius, height = 0.12, 0.12
    circle = [(math.cos(i * math.tau / sides), math.sin(i * math.tau / sides)) for i in range(sides)]
    vertices = [(radius * x, radius * y, height * (j / (rings - 1) - 0.5))
                for j in range(rings) for x, y in circle]
    faces = [(j * sides + i, j * sides + (i + 1) % sides,
              (j + 1) * sides + (i + 1) % sides, (j + 1) * sides + i)
             for j in range(rings - 1) for i in range(sides)]
    dress = fit_mesh("Dress", vertices, faces)
    fabric = dress.data.uv_layers.new(name="Cut")
    for face in dress.data.polygons:
        j, i = divmod(face.index, sides)
        for loop, (u, v) in zip(face.loop_indices, ((i, j), (i + 1, j), (i + 1, j + 1), (i, j + 1))):
            fabric.uv[loop].vector = (u / sides, v / (rings - 1))
    cloth = add_cloth(dress)
    cloth.collision_settings.distance_min = 0.002
    cloth.settings.fit_mode = 'UV'
    for frame, amount in ((1, 0), (8, 0), (24, 25), (36, 25), (52, 0)):
        cloth.settings.fit_u = amount
        cloth.settings.keyframe_insert(data_path="fit_u", frame=frame)

    samples = {}
    for frame in range(1, 69):
        samples[frame] = coords(dress, frame).reshape(rings, sides, 3)

    def girth(p):
        return np.linalg.norm(np.roll(p, 1, axis=1) - p, axis=2).sum(axis=1)

    tight = samples[36]
    np.testing.assert_allclose(samples[8], samples[1], atol=1e-6)
    np.testing.assert_allclose(girth(tight) / girth(samples[1]), 0.103 / radius, atol=0.025)
    clearance = np.linalg.norm(tight[:, :, :2], axis=2) - 0.1
    assert clearance.min() > -0.0005, clearance.min()
    lengths = np.linalg.norm(np.diff(tight, axis=0), axis=2).sum(axis=0)
    np.testing.assert_allclose(lengths, height, rtol=0.02)
    np.testing.assert_allclose(girth(samples[68]) / girth(samples[1]), 1.0, atol=0.025)
    # Changing the frame rate invalidates the point cache and forces a solve from the recorded
    # inputs. Sample the tightening ramp as well as the hold and release after restoring it.
    fps = scene.render.fps
    scene.render.fps = fps + 1
    coords(dress, 36)
    scene.render.fps = fps
    for frame in (18, 36, 68):
        np.testing.assert_allclose(coords(dress, frame).reshape(rings, sides, 3), samples[frame], atol=1e-6)
    print(f"Dress fit: circumference {girth(tight).mean() / girth(samples[1]).mean():.1%} of start, "
          f"waist-to-hem length {lengths.mean() / height:.1%}, minimum clearance {1000 * clearance.min():.2f} mm")


check_patch_balance()
check_closed_sweep()
check_rotating_sweep()
check_pair_filter()
check_incline()
check_hanging()
check_floor_plane()
check_drape()
check_close_start()
check_tailoring()
check_heavy_cloth()
check_bending()
check_wind()
check_attachment()
check_classic_settings_hidden()
check_fabric()
check_fabric_weights()
check_fit_panels()
check_fit_panels(True)
check_fit_painted_triangle()
check_fitted_dress()
print("Cloth on the unified solver checks passed")
