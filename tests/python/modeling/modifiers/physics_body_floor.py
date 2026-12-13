# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""The built-in floor is opt-in, per modifier and independent of object collisions."""

import os
import tempfile

import bpy
import numpy as np


def positions(obj):
    evaluated = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
    if obj.type == 'CURVES':
        points = [p.position[:] for p in evaluated.data.points]
    else:
        points = [v.co[:] for v in evaluated.data.vertices]
    transform = np.array(evaluated.matrix_world)
    return np.array(points) @ transform[:3, :3].T + transform[:3, 3]


def play(frame):
    for i in range(1, frame + 1):
        bpy.context.scene.frame_set(i)


def make_body(kind, x=0.0):
    if kind == 'STRAND':
        mesh = bpy.data.meshes.new("Cord")
        mesh.from_pydata([(0, 0, 0), (0, 0.02, 0), (0, 0.04, 0)], [(0, 1), (1, 2)], [])
        obj = bpy.data.objects.new("Cord", mesh)
        bpy.context.collection.objects.link(obj)
    else:
        bpy.ops.mesh.primitive_plane_add(size=0.04)
        obj = bpy.context.object
    obj.location = (x, 0, 0.08)
    body = obj.modifiers.new("Physics", kind)
    assert not body.use_floor and not body.bl_rna.properties["use_floor"].default
    assert body.floor_height == 0.0 and abs(body.floor_friction - 0.3) < 1e-6
    if kind == 'CLOTH':
        body.collision_settings.use_collision = False
    elif kind == 'STRAND':
        body.use_collision = False
    else:
        body.settings.use_goal = False
    return obj, body


def drop(kind, friction):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.context.scene.gravity = (1, 0, -9.81)
    obj, body = make_body(kind)
    body.floor_height = 0.025
    if friction is not None:
        body.use_floor = True
        body.floor_friction = friction
    play(16)
    points = positions(obj)
    if friction is None:
        assert points[:, 2].max() < -0.01, (kind, points)
    else:
        np.testing.assert_allclose(points[:, 2], 0.025, atol=1e-5)
    return points[:, 0].mean()


def check_group():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.context.scene.unit_settings.scale_length = 0.1
    sheet, cloth = make_body('CLOTH')
    cord, strand = make_body('STRAND', x=0.5)
    cloth.use_floor = True
    cloth.floor_height = 0.03
    play(10)
    np.testing.assert_allclose(positions(sheet)[:, 2], 0.03, atol=1e-5)
    assert positions(cord)[:, 2].max() < 0
    # Change both floors at the current frame to exercise replay invalidation.
    strand.use_floor = True
    strand.floor_height = -0.04
    cloth.floor_height = 0.01
    np.testing.assert_allclose(positions(sheet)[:, 2], 0.01, atol=1e-5)
    np.testing.assert_allclose(positions(cord)[:, 2], -0.04, atol=1e-5)
    with tempfile.TemporaryDirectory() as directory:
        path = os.path.join(directory, "floors.blend")
        names = (sheet.name, cord.name)
        bpy.ops.wm.save_as_mainfile(filepath=path)
        bpy.ops.wm.open_mainfile(filepath=path)
        for name, height in zip(names, (0.01, -0.04)):
            body = bpy.data.objects[name].modifiers["Physics"]
            assert body.use_floor and abs(body.floor_height - height) < 1e-6


def check_hair():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    curves = bpy.data.hair_curves.new("Guide")
    curves.add_curves([12])
    curves.points.foreach_set("position", [v for i in range(12) for v in (0.015 * i, 0, 0.05)])
    obj = bpy.data.objects.new("Guide", curves)
    bpy.context.collection.objects.link(obj)
    body = obj.modifiers.new("Strand", 'STRAND')
    body.bending_compliance = 100000
    body.use_floor = True
    body.floor_height = 0.02
    play(30)
    points = positions(obj)
    np.testing.assert_allclose(points[:2, 2], 0.05, atol=1e-6)
    assert abs(points[:, 2].min() - 0.02) < 1e-5, points


def check_material_presets():
    """Changing material leaves the independent floor and rig settings alone."""
    for kind, folder, choices in (
        ('STRAND', 'strand', [('Hair', 5), ('Ribbon', 2), ('Cord', 0.5)]),
        ('SOFT_BODY', 'soft_body', [('Elastic', 4), ('Gel', 8), ('Springy', 1)]),
    ):
        bpy.ops.wm.read_factory_settings(use_empty=True)
        obj, md = make_body(kind)
        bpy.context.view_layer.objects.active = obj
        md.use_floor = True
        md.floor_height = 0.125
        for label, damping in choices:
            path = next(os.path.join(root, label + ".py") for root in bpy.utils.preset_paths(folder)
                        if os.path.isfile(os.path.join(root, label + ".py")))
            menu = "PHYSICS_PT_" + folder + "_presets"
            assert bpy.ops.script.execute_preset(filepath=path, menu_idname=menu) == {'FINISHED'}
            assert md.use_floor and md.floor_height == 0.125
            if kind == 'STRAND':
                assert md.damping == damping and md.use_rods == (label != 'Cord')
            else:
                assert md.settings.use_edges and md.settings.damping == damping


def diagnostic_drop(enabled):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    obj, body = make_body('STRAND')
    scene.gravity = (3, 0, -9.81)
    body.use_floor = True
    body.floor_friction = 0.3
    group = scene.physics_groups[0]
    assert not group.show_diagnostics
    group.show_diagnostics = enabled
    play(16)
    values = bpy.context.evaluated_depsgraph_get().scene_eval.physics_groups[0]
    if enabled:
        assert values.state_kib > 0
        if values.active_device == 'CPU':
            assert values.peak_penetration > 0 and values.peak_friction > 0
        else:
            assert values.active_device == 'CUDA'
            # Device projections do not export contact samples to the host.
            assert values.peak_penetration == values.peak_friction == 0
        assert values.inverted_cells == 0
    else:
        assert values.state_kib == values.peak_penetration == values.peak_friction == 0
    final = positions(obj)
    scene.frame_set(1)
    reset = bpy.context.evaluated_depsgraph_get().scene_eval.physics_groups[0]
    assert reset.peak_penetration == reset.peak_friction == 0
    return final


np.testing.assert_array_equal(diagnostic_drop(False), diagnostic_drop(True))
check_material_presets()
for panel in ("cloth", "strand", "softbody", "tetrahedral_soft_body"):
    assert hasattr(bpy.types, "PHYSICS_PT_" + panel + "_floor")
for kind in ('CLOTH', 'STRAND', 'SOFT_BODY'):
    drop(kind, None)
    sliding = drop(kind, 0.0)
    gripping = drop(kind, 0.8)
    assert sliding > gripping + 0.001, (kind, sliding, gripping)
check_hair()
check_group()
print("Built-in floor checks passed")
