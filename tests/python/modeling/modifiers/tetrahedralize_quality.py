# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""World-space cell quality, adaptive sizing, surface constraints and cage containment."""

from itertools import combinations
from pathlib import Path
from tempfile import TemporaryDirectory

import bpy
import numpy as np
from mathutils.bvhtree import BVHTree


def evaluated(obj):
    return obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data


def measure(mesh):
    ab = mesh.attributes[".blendphys_tet_ab"].data
    cd = mesh.attributes[".blendphys_tet_cd"].data
    cells = [(*a.value, *c.value) for a, c in zip(ab, cd) if a.value[0] >= 0]
    points = np.array([v.co[:] for v in mesh.vertices])[cells]
    volumes = np.linalg.det(points[:, 1:] - points[:, :1]) / 6
    assert np.all(volumes > 0), volumes.min()
    squared = sum(np.sum((points[:, i] - points[:, j]) ** 2, axis=1)
                  for i, j in combinations(range(4), 2))
    return volumes, 12 * (3 * volumes) ** (2 / 3) / squared


def check_uniform(obj):
    mod = obj.modifiers.new("Volume", 'TETRAHEDRALIZE')
    assert mod.allow_surface_modifications and mod.use_high_quality
    assert mod.sizing == 'UNIFORM' and not mod.use_remesh and not mod.use_repair
    mod.target_size = 0.25
    volumes, quality = measure(evaluated(obj))
    assert np.percentile(quality, 5) >= 0.60
    assert np.median(quality) >= 0.85
    assert np.mean(quality < 0.30) < 0.005
    assert np.percentile(volumes, 90) / np.percentile(volumes, 10) <= 2.5
    return mod, volumes.sum()


def tree(mesh):
    return BVHTree.FromPolygons([v.co for v in mesh.vertices], [p.vertices[:] for p in mesh.polygons])


bpy.ops.mesh.primitive_cube_add()
cube = bpy.context.object
cube.data.edges[0].use_edge_sharp = True
mod, volume = check_uniform(cube)
assert abs(volume - 8) < 1e-5
mesh = evaluated(cube)
sharp = [e for e in mesh.edges if e.use_edge_sharp]
assert len(sharp) > 1
assert abs(sum((mesh.vertices[e.vertices[0]].co - mesh.vertices[e.vertices[1]].co).length
               for e in sharp) - 2) < 1e-5
mod.allow_surface_modifications = False
assert len(evaluated(cube).polygons) == 12
mod.allow_surface_modifications = True

group = cube.vertex_groups.new(name="Left")
group.add([v.index for v in cube.data.vertices if v.co.x < 0], 1, 'REPLACE')
mod.target_size = 0.4
mod.min_tet_size = 0.5
mod.adaptivity = 0
mod.sizing = 'ADAPTIVE'
for mode in ('CONFORM', 'EMBED'):
    mod.method = mode
    mod.size_vertex_group = group.name
    mesh = evaluated(cube)
    left = sum(v.co.x < -0.5 for v in mesh.vertices)
    right = sum(v.co.x > 0.5 for v in mesh.vertices)
    assert left > 1.5 * right, (mode, left, right)

bpy.ops.mesh.primitive_ico_sphere_add(subdivisions=3)
sphere = bpy.context.object
cage, source_volume = check_uniform(sphere)
cage.method = 'EMBED'
assert not cage.use_voxel_cage
mesh = evaluated(sphere)
fitted_volume = measure(mesh)[0].sum()
boundary = tree(mesh)
assert not boundary.overlap(tree(sphere.data))
for v in sphere.data.vertices:
    hit, normal, _, _ = boundary.find_nearest(v.co)
    assert (v.co - hit).dot(normal) < 0
cage.use_voxel_cage = True
assert source_volume < fitted_volume < measure(evaluated(sphere))[0].sum()

bpy.ops.mesh.primitive_cube_add()
slab = bpy.context.object
for v in slab.data.vertices:
    v.co.z *= 0.2
detail = slab.modifiers.new("Thin", 'TETRAHEDRALIZE')
detail.target_size = 0.4
uniform_count = len(evaluated(slab).vertices)
detail.sizing = 'ADAPTIVE'
assert len(evaluated(slab).vertices) > uniform_count

# An open input is changed only when surface repair is requested.
open_mesh = bpy.data.meshes.new("Open")
open_mesh.from_pydata([v.co[:] for v in cube.data.vertices], [],
                      [p.vertices[:] for p in list(cube.data.polygons)[:-1]])
opened = bpy.data.objects.new("Open", open_mesh)
bpy.context.collection.objects.link(opened)
repair = opened.modifiers.new("Repair", 'TETRAHEDRALIZE')
repair.target_size = 0.4
assert ".blendphys_tet_ab" not in evaluated(opened).attributes
repair.use_repair = True
assert ".blendphys_tet_ab" in evaluated(opened).attributes
assert len(open_mesh.polygons) == 5

with TemporaryDirectory() as directory:
    path = str(Path(directory) / "sizing.blend")
    name = cube.name
    bpy.ops.wm.save_as_mainfile(filepath=path)
    bpy.ops.wm.open_mainfile(filepath=path)
    loaded = bpy.data.objects[name].modifiers["Volume"]
    assert loaded.sizing == 'ADAPTIVE' and loaded.min_tet_size == 0.5
    assert loaded.size_vertex_group == "Left" and loaded.adaptivity == 0
