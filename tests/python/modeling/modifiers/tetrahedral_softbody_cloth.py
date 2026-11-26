# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Cloth in the tetrahedral soft body: faces that belong to no tetrahedron."""

import math

import bpy
import numpy as np


def coords(obj, frame):
    bpy.context.scene.frame_set(frame)
    mesh = obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data
    out = np.empty((len(mesh.vertices), 3))
    mesh.vertices.foreach_get("co", out.ravel())
    return out


def play(obj, last):
    for frame in range(1, last):
        bpy.context.scene.frame_set(frame)
    return coords(obj, last)


def edge_lengths(obj, positions):
    edges = np.empty((len(obj.data.edges), 2), dtype=np.int64)
    obj.data.edges.foreach_get("vertices", edges.ravel())
    return np.linalg.norm(positions[edges[:, 0]] - positions[edges[:, 1]], axis=1)


def sheet(size, cuts, location=(0.0, 0.0, 0.0), rotation=(0.0, 0.0, 0.0)):
    bpy.ops.mesh.primitive_grid_add(
        x_subdivisions=cuts + 1, y_subdivisions=cuts + 1, size=size, location=location,
        rotation=rotation)
    obj = bpy.context.object
    bpy.ops.object.transform_apply(location=True, rotation=True)
    return obj


def pad(size, height, target_size):
    bpy.ops.mesh.primitive_cube_add(size=1, location=(0, 0, height / 2))
    obj = bpy.context.object
    obj.scale = (size, size, height)
    bpy.ops.object.transform_apply(location=True, scale=True)
    obj.modifiers.new("Volume", 'TETRAHEDRALIZE').target_size = target_size
    bpy.ops.object.modifier_apply(modifier="Volume")
    return obj


def check_floor():
    """A sheet without Tetrahedralize data is all cloth. It falls and lies flat on the floor."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    obj = sheet(0.3, 12, location=(0, 0, 0.2))
    obj.modifiers.new("Simulation", 'TETRAHEDRAL_SOFT_BODY')
    rest = coords(obj, 1)
    final = play(obj, 36)
    np.testing.assert_allclose(final[:, 2], 0.0, atol=1e-9)
    ratio = edge_lengths(obj, final) / edge_lengths(obj, rest)
    assert np.abs(ratio - 1).max() < 0.01, ratio


def check_hanging():
    """Cloth pinned along one edge hangs down without stretching much."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    obj = sheet(0.2, 10, location=(0, 0, 0.5))
    top = obj.vertex_groups.new(name="Edge")
    top.add([v.index for v in obj.data.vertices if v.co.y > 0.099], 1.0, 'REPLACE')
    body = obj.modifiers.new("Simulation", 'TETRAHEDRAL_SOFT_BODY')
    body.use_floor = False
    body.pin_groups[0].vertex_group = "Edge"
    rest = coords(obj, 1)
    final = play(obj, 48)
    free = [v.index for v in obj.data.vertices if v.co.y < 0.099]
    # The far edge swings down below the pinned edge.
    assert final[free, 2].min() < 0.5 - 0.12, final[free, 2].min()
    np.testing.assert_allclose(final[[v.index for v in obj.data.vertices if v.co.y > 0.099]],
                               rest[[v.index for v in obj.data.vertices if v.co.y > 0.099]],
                               atol=1e-6)
    ratio = edge_lengths(obj, final) / edge_lengths(obj, rest)
    assert ratio.max() < 1.05, ratio.max()


def check_drape():
    """A sheet joined into a soft pad's object rests on the pad, and its corners hang down."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    cloth = sheet(0.2, 8, location=(0, 0, 0.065))
    body_pad = pad(0.1, 0.04, 0.025)
    pad_count = len(body_pad.data.vertices)
    cloth.select_set(True)
    body_pad.select_set(True)
    bpy.context.view_layer.objects.active = body_pad
    bpy.ops.object.join()
    obj = bpy.context.object
    body = obj.modifiers.new("Simulation", 'TETRAHEDRAL_SOFT_BODY')
    body.use_self_collision = True
    final = play(obj, 30)
    pad_top = final[:pad_count, 2].max()
    cloth_part = final[pad_count:]
    center = cloth_part[np.argmin(np.linalg.norm(cloth_part[:, :2], axis=1))]
    assert abs(center[2] - (pad_top + body.self_distance_min)) < 0.004, (center, pad_top)
    assert cloth_part[:, 2].min() < pad_top - 0.02, cloth_part[:, 2].min()


def check_separate_pieces():
    """A sheet that starts closer to the pad than the contact distance is still pushed out to it.
    Only features of one connected piece keep their closer rest separation."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    cloth = sheet(0.08, 4, location=(0, 0, 0.043))
    body_pad = pad(0.1, 0.04, 0.025)
    pad_count = len(body_pad.data.vertices)
    cloth.select_set(True)
    body_pad.select_set(True)
    bpy.context.view_layer.objects.active = body_pad
    bpy.ops.object.join()
    obj = bpy.context.object
    body = obj.modifiers.new("Simulation", 'TETRAHEDRAL_SOFT_BODY')
    body.use_self_collision = True
    final = play(obj, 20)
    gap = final[pad_count:, 2].mean() - final[:pad_count, 2].max()
    assert abs(gap - body.self_distance_min) < 0.003, gap


def pad_dent(cloth_density):
    """How far a sheet lying on a soft pad presses the middle of the pad's top down."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    cloth = sheet(0.08, 4, location=(0, 0, 0.056))
    body_pad = pad(0.1, 0.04, 0.025)
    pad_count = len(body_pad.data.vertices)
    cloth.select_set(True)
    body_pad.select_set(True)
    bpy.context.view_layer.objects.active = body_pad
    bpy.ops.object.join()
    obj = bpy.context.object
    body = obj.modifiers.new("Simulation", 'TETRAHEDRAL_SOFT_BODY')
    body.use_self_collision = True
    body.edge_compliance = 0.002
    body.cloth_density = cloth_density
    rest = coords(obj, 1)[:pad_count]
    final = play(obj, 24)[:pad_count]
    top = np.flatnonzero((rest[:, 2] > 0.039) & (np.linalg.norm(rest[:, :2], axis=1) < 0.02))
    assert len(top) > 0
    return (rest[top, 2] - final[top, 2]).mean()


def check_heavy_cloth():
    """A heavy sheet visibly dents the soft pad it lies on, beyond the pad's own sag."""
    light = pad_dent(0.2)
    heavy = pad_dent(30.0)
    assert heavy - light > 0.0015, (light, heavy)


def cantilever_droop(bending_compliance):
    """How far the free edge of a sheet held flat along one edge droops."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    obj = sheet(0.1, 10, location=(0, 0, 0.5))
    held = obj.vertex_groups.new(name="Held")
    held.add([v.index for v in obj.data.vertices if v.co.y > 0.039], 1.0, 'REPLACE')
    body = obj.modifiers.new("Simulation", 'TETRAHEDRAL_SOFT_BODY')
    body.use_floor = False
    body.pin_groups[0].vertex_group = "Held"
    body.cloth_bending_compliance = bending_compliance
    final = play(obj, 36)
    return 0.5 - final[:, 2].min()


def check_bending():
    """Stiffer bending holds the sheet up. Softer bending lets it hang."""
    stiff = cantilever_droop(1.0)
    soft = cantilever_droop(1000000.0)
    assert stiff < 0.5 * soft, (stiff, soft)


def wind_drift(flip):
    """Wind pushes a sheet the same way whichever way its faces point."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.context.scene.use_gravity = False
    obj = sheet(0.2, 6, rotation=(math.pi / 2, 0.0, 0.0))
    if flip:
        obj.data.flip_normals()
    body = obj.modifiers.new("Simulation", 'TETRAHEDRAL_SOFT_BODY')
    body.use_floor = False
    body.damping = 0.0
    bpy.ops.object.effector_add(type='WIND', rotation=(-math.pi / 2, 0.0, 0.0))
    field = bpy.context.object.field
    field.strength = 2.0
    field.flow = 0.0
    rest = coords(obj, 1)
    return (play(obj, 13) - rest)[:, 1], body.substeps


def check_wind():
    drift, substeps = wind_drift(False)
    np.testing.assert_allclose(wind_drift(True)[0], drift, atol=1e-9)
    # 2 m/s^2 of wind on a 0.2 kg/m^2 sheet facing it accelerates it at 10 m/s^2.
    dt = 1 / (60 * substeps)
    t = 12 / 24
    np.testing.assert_allclose(drift, 0.5 * 10.0 * t * (t + dt), rtol=1e-6)


check_floor()
check_hanging()
check_drape()
check_separate_pieces()
check_heavy_cloth()
check_bending()
check_wind()
print("Tetrahedral soft body cloth checks passed")
