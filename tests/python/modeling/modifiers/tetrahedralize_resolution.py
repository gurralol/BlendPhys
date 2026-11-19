# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Check the refined volume independently of the modifier's internal encoding."""

from collections import Counter
from itertools import combinations
from pathlib import Path
from tempfile import TemporaryDirectory

import bpy


def evaluated(obj):
    return obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data


def check_cube(mesh, divisions):
    positions = [vertex.co.copy() for vertex in mesh.vertices]
    surface = {tuple(sorted(face.vertices)) for face in mesh.polygons}
    assert len(surface) == 12 * divisions ** 2
    assert all(max(abs(x) for x in positions[i]) == 1 for face in surface for i in face)

    # Find tetrahedra directly in the wire mesh. Shared faces must occur twice inside,
    # and exactly once on the visible boundary.
    higher = [set() for _ in positions]
    for edge in mesh.edges:
        i, j = sorted(edge.vertices)
        assert j not in higher[i]
        higher[i].add(j)
    uses = Counter()
    volumes = []
    for i, neighbors in enumerate(higher):
        for j in neighbors:
            common = neighbors & higher[j]
            for k in common:
                for m in common & higher[k]:
                    a, b, c = (positions[n] - positions[i] for n in (j, k, m))
                    volume = abs(a.dot(b.cross(c))) / 6
                    if volume > 1e-12:
                        volumes.append(volume)
                        uses.update(combinations((i, j, k, m), 3))
    assert len(volumes) == len(surface) * (3 * divisions - 2)
    assert abs(sum(volumes) - 8) < 1e-5
    assert set(uses.values()) == {1, 2}
    assert {face for face, count in uses.items() if count == 1} == surface


bpy.ops.mesh.primitive_cube_add(location=(0, 0, 3))
cage = bpy.context.object
weight = cage.data.attributes.new("height", 'FLOAT', 'POINT')
for vertex in cage.data.vertices:
    weight.data[vertex.index].value = vertex.co.z
tet = cage.modifiers.new("Tetrahedralize", 'TETRAHEDRALIZE')
tet.method = 'RADIAL'
assert tet.target_size == 1.0
for size in (24, 333, 1024):
    tet.target_size = size
    assert tet.target_size == size
    assert len(evaluated(cage).vertices) == 9

# On a 240-unit cube the same typed sizes produce three distinct cages.
cage.scale = (120, 120, 120)
for size, divisions in ((1024, 1), (333, 2), (24, 15)):
    tet.target_size = size
    assert len(evaluated(cage).polygons) == 12 * divisions ** 2
cage.scale = (1, 1, 1)
assert len(evaluated(cage).vertices) == 9

first_layout = None
for divisions in (3, 5, 9, 3):
    # A triangulated face diagonal of the default cube is sqrt(8).
    tet.target_size = 8 ** 0.5 / (divisions - 0.5)
    mesh = evaluated(cage)
    check_cube(mesh, divisions)
    outer = {i for face in mesh.polygons for i in face.vertices}
    assert all(abs(mesh.attributes["height"].data[i].value - mesh.vertices[i].co.z) < 1e-5 for i in outer)
    assert mesh.uv_layers.active is not None
    if divisions == 3:
        layout = ([tuple(v.co) for v in mesh.vertices], [tuple(f.vertices) for f in mesh.polygons])
        if first_layout is not None:
            assert layout == first_layout
        first_layout = layout

# Sizes are world-space lengths. The face diagonal through axes X and Y is the longest.
cage.scale = (500, 300, 100)
tet.target_size = 333
assert len(evaluated(cage).polygons) == 12 * 4 ** 2
tet.target_size = 1024
assert len(evaluated(cage).polygons) == 12 * 2 ** 2
cage.scale = (1, 1, 1)
tet.target_size = 0.01
assert len(evaluated(cage).polygons) == 6
tet.target_size = 1.0
check_cube(evaluated(cage), 3)

with TemporaryDirectory() as directory:
    path = str(Path(directory) / "target_size.blend")
    cage_name = cage.name
    tet.target_size = 0.625
    bpy.ops.wm.save_as_mainfile(filepath=path)
    bpy.ops.wm.open_mainfile(filepath=path)
    cage = bpy.data.objects[cage_name]
    tet = cage.modifiers["Tetrahedralize"]
    assert tet.target_size == 0.625
    check_cube(evaluated(cage), 5)
    tet.target_size = 1.0

# Apply and consume the stored connectivity. The probe spans several radial layers.
bpy.ops.object.modifier_apply(modifier=tet.name)
check_cube(cage.data, 3)
cage.modifiers.new("Body", 'TETRAHEDRAL_SOFT_BODY')
probe_mesh = bpy.data.meshes.new("Probe")
probe_mesh.from_pydata([(0.12, 0.08, 0.03), (0.62, 0.51, 0.37), (0.96, 0.41, -0.22)], [], [])
probe = bpy.data.objects.new("Probe", probe_mesh)
bpy.context.collection.objects.link(probe)
probe.location = cage.location
bpy.context.view_layer.objects.active = probe
binding = probe.modifiers.new("Deform Points", 'DEFORM_POINTS')
binding.target = cage
bpy.ops.object.deform_points_bind(modifier=binding.name)
assert binding.is_bound


def probe_points():
    return [v.co.copy() for v in evaluated(probe).vertices]


rest = probe_points()
bpy.context.scene.frame_set(8)
falling = probe_points()
for a, b in zip(rest, falling):
    assert (b - a).z < -0.1
    assert abs((b - a).x) + abs((b - a).y) < 1e-5
bpy.context.scene.frame_set(1)
for a, b in zip(rest, probe_points()):
    assert (a - b).length < 1e-5

with TemporaryDirectory() as directory:
    path = str(Path(directory) / "refined.blend")
    cage_name, probe_name = cage.name, probe.name
    bpy.ops.wm.save_as_mainfile(filepath=path)
    bpy.ops.wm.open_mainfile(filepath=path)
    cage = bpy.data.objects[cage_name]
    probe = bpy.data.objects[probe_name]
    check_cube(cage.data, 3)
    bpy.context.scene.frame_set(8)
    for a, b in zip(falling, probe_points()):
        assert (a - b).length < 1e-5
