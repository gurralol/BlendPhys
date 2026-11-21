# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Mesh disconnected solids and simulate applied volumes joined through Object > Join."""

from pathlib import Path
from tempfile import TemporaryDirectory

import bpy
import numpy as np


def reset():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.context.scene.frame_set(1)


def cube(x, size):
    bpy.ops.mesh.primitive_cube_add(size=size, location=(x, 0, 3))
    return bpy.context.object


def join(first, second):
    first.select_set(True)
    second.select_set(True)
    bpy.context.view_layer.objects.active = first
    assert bpy.ops.object.join() == {'FINISHED'}
    return first


def volume(obj, method, target_size):
    mod = obj.modifiers.new("Volume", 'TETRAHEDRALIZE')
    mod.method = method
    mod.target_size = target_size
    return mod


def evaluated(obj):
    return obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data


def positions(mesh):
    return np.array([v.co[:] for v in mesh.vertices])


def check_cells(mesh):
    points = positions(mesh)
    ab = mesh.attributes[".blendphys_tet_ab"].data
    cd = mesh.attributes[".blendphys_tet_cd"].data
    cells = []
    for a, c in zip(ab, cd):
        row = (*a.value, *c.value)
        if row != (-1, -1, -1, -1):
            cells.append(row)
    cells = np.array(cells)
    assert np.array_equal(np.unique(cells), np.arange(len(points)))
    left = points[:, 0] < 1.5
    assert np.all(np.all(left[cells], axis=1) | np.all(~left[cells], axis=1))
    a, b, c, d = points[cells].transpose(1, 0, 2)
    volumes = np.einsum("ij,ij->i", b - a, np.cross(c - a, d - a)) / 6
    assert np.all(volumes > 0)
    np.testing.assert_allclose([volumes[left[cells[:, 0]]].sum(), volumes[~left[cells[:, 0]]].sum()],
                               [1, 0.125], rtol=2e-5)


def simulate(obj):
    # Pin all vertices in one volume. The other must be in uniform free fall.
    rest = positions(obj.data)
    left = rest[:, 0] < 1.5
    pins = obj.vertex_groups.new(name="Fixed island")
    pins.add(np.flatnonzero(left).tolist(), 1, 'REPLACE')
    body = obj.modifiers.new("Body", 'TETRAHEDRAL_SOFT_BODY')
    body.pin_vertex_group = pins.name
    bpy.context.scene.frame_set(1)
    bpy.context.scene.frame_set(6)
    delta = positions(evaluated(obj)) - rest
    np.testing.assert_allclose(delta[left], 0, atol=1e-6)
    assert np.all(delta[~left, 2] < -0.1)
    np.testing.assert_allclose(delta[~left, :2], 0, atol=1e-5)
    assert np.ptp(delta[~left, 2]) < 1e-5


for method in ('CONFORM', 'RADIAL'):
    reset()
    a, b = cube(0, 1), cube(3, 0.5)
    material = bpy.data.materials.new("Right")
    b.data.materials.append(material)
    group = b.vertex_groups.new(name="Right surface")
    group.add(list(range(len(b.data.vertices))), 0.75, 'REPLACE')
    obj = join(a, b)
    mod = volume(obj, method, 0.75)
    mesh = evaluated(obj)
    check_cells(mesh)
    assert mesh.uv_layers.active is not None
    evaluated_material = material.evaluated_get(bpy.context.evaluated_depsgraph_get())
    assert all((mesh.materials[f.material_index] == evaluated_material) == (f.center.x > 1.5)
               for f in mesh.polygons)
    group_index = obj.vertex_groups["Right surface"].index
    for vertex_index in {i for f in mesh.polygons for i in f.vertices}:
        vertex = mesh.vertices[vertex_index]
        weight = next((g.weight for g in vertex.groups if g.group == group_index), 0)
        assert abs(weight - (0.75 if vertex.co.x > 1.5 else 0)) < 1e-6
    # The constructive and simulation modifiers must also work together before Apply.
    rest = positions(mesh)
    body = obj.modifiers.new("Live body", 'TETRAHEDRAL_SOFT_BODY')
    bpy.context.scene.frame_set(6)
    assert np.all(positions(evaluated(obj))[:, 2] < rest[:, 2] - 0.1)
    bpy.context.scene.frame_set(1)
    obj.modifiers.remove(body)
    assert bpy.ops.object.modifier_apply(modifier=mod.name) == {'FINISHED'}
    simulate(obj)


for first, second in [('CONFORM', 'CONFORM'), ('RADIAL', 'RADIAL'),
                      ('CONFORM', 'RADIAL'), ('RADIAL', 'CONFORM')]:
    reset()
    a, b = cube(0, 1), cube(3, 0.5)
    for obj, method, target in [(a, first, 0.6), (b, second, 1.0)]:
        bpy.context.view_layer.objects.active = obj
        mod = volume(obj, method, target)
        assert bpy.ops.object.modifier_apply(modifier=mod.name) == {'FINISHED'}
    b.scale.x = -1
    obj = join(a, b)
    check_cells(obj.data)
    with TemporaryDirectory() as directory:
        path = str(Path(directory) / "joined.blend")
        name = obj.name
        bpy.ops.wm.save_as_mainfile(filepath=path)
        bpy.ops.wm.open_mainfile(filepath=path)
        obj = bpy.data.objects[name]
        check_cells(obj.data)
        simulate(obj)


# Reproduce the serialized tables from an older Ctrl-J. Original cell rows and the unused
# rows were concatenated verbatim, while the wire edges received the correct vertex offsets.
reset()
a, b = cube(0, 1), cube(3, 0.5)
tables = {name: [] for name in (".blendphys_tet_ab", ".blendphys_tet_cd")}
for obj in (a, b):
    bpy.context.view_layer.objects.active = obj
    mod = volume(obj, 'CONFORM', 0.5)
    bpy.ops.object.modifier_apply(modifier=mod.name)
    for name, rows in tables.items():
        rows.extend(tuple(item.value) for item in obj.data.attributes[name].data)
b.scale.x = -1
obj = join(a, b)
for name, rows in tables.items():
    for item, row in zip(obj.data.attributes[name].data, rows, strict=True):
        item.value = row
simulate(obj)


# An open island must reject the whole input, preserving the valid island too.
reset()
a = cube(0, 1)
bpy.ops.mesh.primitive_plane_add(location=(3, 0, 3))
obj = join(a, bpy.context.object)
volume(obj, 'CONFORM', 0.75)
assert len(evaluated(obj).polygons) == 7
assert ".blendphys_tet_ab" not in evaluated(obj).attributes
print("Verified separate surface islands and joined tetrahedral volumes")
