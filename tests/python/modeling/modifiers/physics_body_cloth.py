# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Blender's Cloth modifier on the unified solver: it hangs from its pin group, drapes over
soft bodies, and holds on through attachments."""

import math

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
    obj.modifiers.new("Volume", 'TETRAHEDRALIZE').target_size = 0.02
    bpy.ops.object.modifier_apply(modifier="Volume")
    body = obj.modifiers.new("Simulation", 'TETRAHEDRAL_SOFT_BODY')
    body.edge_compliance = 0.002
    held = obj.vertex_groups.new(name="All")
    held.add(range(len(obj.data.vertices)), 1.0, 'REPLACE')
    body.pin_groups[0].vertex_group = "All"
    return obj, body


def edges(positions, obj):
    return np.array([np.linalg.norm(positions[e.vertices[0]] - positions[e.vertices[1]])
                     for e in obj.data.edges])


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
    """The Cloth tab shows the unified solver's settings: no pressure or internal springs."""
    assert hasattr(bpy.types, "PHYSICS_PT_cloth_attachments")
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


def check_bending():
    """Stiffer bending holds the sheet up. Softer bending lets it hang."""
    stiff = cantilever_droop(50000.0)
    soft = cantilever_droop(0.05)
    assert stiff < 0.5 * soft, (stiff, soft)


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


check_hanging()
check_floor_plane()
check_drape()
check_close_start()
check_heavy_cloth()
check_bending()
check_wind()
check_attachment()
check_classic_settings_hidden()
print("Cloth on the unified solver checks passed")
