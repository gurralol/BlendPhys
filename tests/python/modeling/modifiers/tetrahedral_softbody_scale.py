# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Drop a centimeter-sized cube on the built-in floor through the normal modifier stack."""

import os
import tempfile

import bpy
import numpy as np


def world_points(obj, meters_per_unit):
    evaluated = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
    mesh = evaluated.data
    local = np.empty((len(mesh.vertices), 3), dtype=np.float32)
    mesh.vertices.foreach_get("co", local.ravel())
    matrix = np.array(evaluated.matrix_world, dtype=np.float64)
    return (local @ matrix[:3, :3].T + matrix[:3, 3]) * meters_per_unit


def signed_volumes(points, cells):
    a, b, c, d = points[cells].transpose(1, 0, 2)
    return np.einsum("ij,ij->i", b - a, np.cross(c - a, d - a)) / 6


def drop(side, divisions, *, meters_per_unit=1.0, density=None, shear_compliance=None, volume_compliance=None,
         mirrored=False, live_stack=False):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.unit_settings.system = 'METRIC'
    scene.unit_settings.scale_length = meters_per_unit
    scene.render.fps = 60
    # Blender stores acceleration in scene units per second squared.
    scene.gravity = (0, 0, -9.81 / meters_per_unit)
    scene.frame_set(1)
    mesh_side = side / meters_per_unit if live_stack else 1.0
    bpy.ops.mesh.primitive_cube_add(size=mesh_side)
    obj = bpy.context.object
    volume = obj.modifiers.new("Conform", 'TETRAHEDRALIZE')
    volume.target_size = mesh_side / divisions
    if not live_stack:
        # Keep the reference topology identical for the unit-equivalence comparisons.
        bpy.ops.object.modifier_apply(modifier=volume.name)
        obj.scale = (side / meters_per_unit,) * 3
    if mirrored:
        obj.scale.x *= -1
    floor = 0.0 if live_stack else 0.01
    obj.location.z = (floor + 1.5 * side) / meters_per_unit
    body = obj.modifiers.new("Soft Body", 'TETRAHEDRAL_SOFT_BODY')
    body.use_floor = True
    body.floor_height = floor / meters_per_unit
    if density is not None:
        body.density = density
    if shear_compliance is not None:
        body.edge_compliance = shear_compliance
    if volume_compliance is not None:
        body.volume_compliance = volume_compliance
    rest = world_points(obj, meters_per_unit)
    attrs = obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data.attributes
    cells = np.array([(*a.value, *b.value) for a, b in
                      zip(attrs[".blendphys_tet_ab"].data, attrs[".blendphys_tet_cd"].data)
                      if a.value[0] >= 0])
    rest_volumes = signed_volumes(rest, cells)
    orientation = -1 if mirrored else 1
    assert np.all(orientation * rest_volumes > 0)
    corners = np.all(np.isclose(abs(rest[:, :2]), side / 2), axis=1)
    top = corners & np.isclose(rest[:, 2], floor + 2 * side)
    bottom = corners & np.isclose(rest[:, 2], floor + side)
    assert top.sum() == bottom.sum() == 4
    heights, volume_ratios = [], []
    max_width = side
    frames = range(2, 62)
    if live_stack:
        # At 60 fps a 1 cm cube can hit the floor and rebound between displayed frames.
        impact_frames = [2 + step / body.substeps for step in range(5 * body.substeps)]
        frames = [*impact_frames, *range(7, 241)]
    max_settled_motion = 0.0
    for frame in frames:
        scene.frame_set(int(frame), subframe=frame % 1)
        points = world_points(obj, meters_per_unit)
        if frame == 2:
            displacement = points - rest
            assert np.max(np.ptp(displacement, axis=0)) < side * 1e-5
            assert -0.0017 < displacement[:, 2].mean() < -0.0012
        if frame == 12:
            impact_state = points.copy()
        if live_stack and frame >= 61:
            if frame == 61:
                settled_points = points.copy()
            # Measure each vertex in 3D. The cube can slide or twist at constant height.
            motion = np.linalg.norm(points - settled_points, axis=1).max()
            max_settled_motion = max(max_settled_motion, motion)
            assert abs(points[:, 2].min() - floor) < side * 1e-5
        heights.append((points[top, 2].mean() - points[bottom, 2].mean()) / side)
        max_width = max(max_width, np.ptp(points[:, 0]))
        assert points[:, 2].min() >= floor - side * 1e-5
        volumes = signed_volumes(points, cells)
        assert np.all(volumes / rest_volumes > 0), (side, frame)
        volume_ratios.append(volumes.sum() / rest_volumes.sum())

    scene.frame_set(1)
    np.testing.assert_allclose(world_points(obj, meters_per_unit), rest, atol=side * 1e-6)
    scene.frame_set(12)
    np.testing.assert_allclose(world_points(obj, meters_per_unit), impact_state, atol=side * 1e-6)
    compression = 1 - min(heights)
    volume_loss = 1 - min(volume_ratios)
    print(f"{side * 100:g} cm, {len(cells)} tets: peak compression {compression:.1%}, "
          f"peak volume loss {volume_loss:.1%}, final height {heights[-1]:.1%}", flush=True)
    assert 0.015 < compression < 0.60
    assert max_width > side * 1.01
    assert heights[-1] > min(heights) + 0.01
    assert 0.85 < min(volume_ratios) <= max(volume_ratios) < 1.10
    if live_stack:
        print(f"Maximum vertex motion after frame 61: {max_settled_motion * 1e6:.3f} micrometers", flush=True)
        assert max_settled_motion < side * 1e-4
        assert 0.95 < heights[-1] < 1.01
    return np.array(heights), np.array(volume_ratios)


def check_floor_controls():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.render.fps = 60
    # Give the falling cube horizontal motion before impact, then keep pulling it sideways.
    scene.gravity = (1.0, 0.0, -9.81)
    bpy.ops.mesh.primitive_cube_add(size=0.01, location=(0, 0, 0.015))
    obj = bpy.context.object
    volume = obj.modifiers.new("Conform", 'TETRAHEDRALIZE')
    volume.target_size = 0.005
    body = obj.modifiers.new("Simulation", 'TETRAHEDRAL_SOFT_BODY')
    assert not body.use_floor and abs(body.floor_friction - 0.3) < 1e-6 and body.density == 1000.0
    body.use_floor = True
    scene.frame_set(20)
    gripping = world_points(obj, 1.0)

    # Editing contact settings at the same frame must also invalidate the cached simulation.
    body.floor_friction = 0.0
    sliding = world_points(obj, 1.0)
    assert abs(sliding[:, 2].min()) < 1e-7 and abs(gripping[:, 2].min()) < 1e-7
    assert sliding[:, 0].mean() - gripping[:, 0].mean() > 0.01
    body.use_floor = False
    falling = world_points(obj, 1.0)
    assert falling[:, 2].max() < -0.1
    body.density = 1500.0
    with tempfile.TemporaryDirectory() as temp:
        path = os.path.join(temp, "floor.blend")
        name = obj.name
        bpy.ops.wm.save_as_mainfile(filepath=path)
        bpy.ops.wm.open_mainfile(filepath=path)
        obj = bpy.data.objects[name]
        body = obj.modifiers["Simulation"]
        assert not body.use_floor and body.floor_friction == 0.0 and body.density == 1500.0
        # Uniform free fall is independent of density.
        np.testing.assert_allclose(world_points(obj, 1.0), falling, atol=1e-7)


def check_recovery(load):
    # A plane wind pushes the free vertex toward the pinned face or stretches
    # the cell away from it. Disable particle drag to isolate material damping.
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.render.fps = 60
    scene.physics_substeps = 8
    scene.use_gravity = False
    bpy.ops.object.effector_add(type='WIND')
    field = bpy.context.object.field
    field.shape = 'PLANE'
    field.wind_factor = field.flow = 0.0
    for frame, value in ((1, load), (31, load), (32, 0)):
        field.strength = value
        field.keyframe_insert('strength', frame=frame)

    mesh = bpy.data.meshes.new("Cell")
    mesh.from_pydata([(0, 0, 0), (0.125, 0, 0), (0, 0.125, 0), (0, 0, -0.125)], [], [(0, 1, 2)])
    mesh.attributes.new(".blendphys_tet_center", 'INT', 'FACE').data[0].value = 3
    obj = bpy.data.objects.new("Test Cell", mesh)
    scene.collection.objects.link(obj)
    pins = obj.vertex_groups.new(name="Top")
    pins.add([0, 1, 2], 1.0, 'REPLACE')
    body = obj.modifiers.new("Simulation", 'TETRAHEDRAL_SOFT_BODY')
    body.pin_vertex_group = pins.name
    body.use_collision = body.use_floor = False
    body.damping = 0.0
    body.edge_compliance = body.volume_compliance = 0.002
    ratios = []
    for frame in range(1, 122):
        scene.frame_set(frame)
        # With the base fixed, signed volume is proportional to height.
        ratios.append(-world_points(obj, 1.0)[3, 2] / 0.125)
    assert 0.05 < min(ratios) and max(ratios) < 2.0, (min(ratios), max(ratios))
    assert ratios[30] < 0.25 if load > 0 else ratios[30] > 1.5
    np.testing.assert_allclose(ratios[-1], 1.0, atol=0.01)
    assert np.ptp(ratios[-20:]) < 0.025


check_recovery(60)
check_recovery(-60)
coarse, coarse_volume = drop(0.05, 2)
fine, fine_volume = drop(0.05, 4)
assert abs(coarse.min() - fine.min()) < 0.05
assert abs(coarse_volume.min() - fine_volume.min()) < 0.025
centimeters, cm_volume = drop(0.05, 2, meters_per_unit=0.01)
np.testing.assert_allclose(centimeters, coarse, atol=2e-4)
np.testing.assert_allclose(cm_volume, coarse_volume, atol=2e-4)
soft, _ = drop(0.05, 2, shear_compliance=0.0008)
assert soft.min() < coarse.min() - 0.02
_, compressible = drop(0.05, 2, volume_compliance=0.0001)
assert compressible.min() < coarse_volume.min() - 0.01
heavy, _ = drop(0.05, 2, density=2000)
assert heavy.min() < coarse.min() - 0.01
drop(0.01, 2)
drop(0.01, 2, live_stack=True)
drop(0.02, 2, mirrored=True)
drop(0.10, 2)
check_floor_controls()
