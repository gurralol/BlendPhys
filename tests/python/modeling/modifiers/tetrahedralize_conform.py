# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Constrained Delaunay volume, verified independently with exact integer predicates."""

from collections import defaultdict
from fractions import Fraction
from itertools import combinations
from math import isclose, sqrt
from pathlib import Path
import random
from tempfile import TemporaryDirectory

import bpy
from mathutils import Vector


def evaluated(obj):
    return obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data


def cells(mesh):
    ab = mesh.attributes[".blendphys_tet_ab"].data
    cd = mesh.attributes[".blendphys_tet_cd"].data
    return [(*a.value, *c.value) for a, c in zip(ab, cd) if a.value[0] >= 0]


def sub(a, b):
    return tuple(x - y for x, y in zip(a, b))


def det(a, b, c):
    return (a[0] * (b[1] * c[2] - b[2] * c[1]) +
            a[1] * (b[2] * c[0] - b[0] * c[2]) +
            a[2] * (b[0] * c[1] - b[1] * c[0]))


def in_sphere(a, b, c, d, p):
    rows = [sub(q, p) for q in (a, b, c, d)]
    lifts = [sum(x * x for x in row) for row in rows]
    return sum((-1 if i % 2 == 0 else 1) * lifts[i] * det(*(rows[:i] + rows[i + 1:]))
               for i in range(4))


def check_interior_faces(exact, face_opposites):
    for face, adj in face_opposites.items():
        assert len(adj) in (1, 2)
        if len(adj) == 2:
            a, b, c, d, p = (exact[i] for i in (*face, *adj))
            assert det(sub(a, d), sub(b, d), sub(c, d)) * in_sphere(a, b, c, d, p) <= 0


def check_volume(mesh, scale, target):
    points = [tuple(x * s for x, s in zip(v.co, scale)) for v in mesh.vertices]
    # Blender positions and the test transforms are dyadic. A common denominator makes
    # both orientation and the circumsphere determinant exact, including ties.
    denominator = max(x.as_integer_ratio()[1] for point in points for x in point)
    exact = [tuple(int(x * denominator) for x in p) for p in points]
    simplex = cells(mesh)
    assert {v for cell in simplex for v in cell} == set(range(len(points)))
    face_opposites = defaultdict(list)
    edges = {tuple(sorted(e.vertices)) for e in mesh.edges}
    # Project each tet edge into the U's cross section and clip it to the open
    # strip between the arms. The upper edge of any tet bridging the notch must
    # enter this strip above y=-1, even if its midpoint is still inside an arm.
    for i, j in edges:
        a, b = mesh.vertices[i].co, mesh.vertices[j].co
        if a.x > b.x:
            a, b = b, a
        if a.x >= 1 or b.x <= -1:
            continue
        if a.x == b.x:
            highest = max(a.y, b.y)
        else:
            lo = max(0.0, (-1 - a.x) / (b.x - a.x))
            hi = min(1.0, (1 - a.x) / (b.x - a.x))
            highest = max(a.y + t * (b.y - a.y) for t in (lo, hi))
        assert highest <= -1 + 1e-6, (i, j, highest)
    total = 0
    biggest = 0
    for cell in simplex:
        assert len(set(cell)) == 4 and all(0 <= i < len(points) for i in cell)
        assert all(tuple(sorted(pair)) in edges for pair in combinations(cell, 2))
        a, b, c, d = (exact[i] for i in cell)
        six_volume = det(sub(b, a), sub(c, a), sub(d, a))
        assert six_volume > 0
        total += six_volume
        biggest = max(biggest, six_volume)
        for i, vertex in enumerate(cell):
            face = tuple(sorted(cell[:i] + cell[i + 1:]))
            face_opposites[face].append(vertex)
    assert isclose(total / (6 * denominator**3), 10 * scale[0] * scale[1] * scale[2], rel_tol=1e-6)
    if target:
        assert biggest / denominator**3 <= target**3 / sqrt(2) * (1 + 1e-5)
    assert {f for f, adj in face_opposites.items() if len(adj) == 1} == {
        tuple(sorted(poly.vertices)) for poly in mesh.polygons}
    check_interior_faces(exact, face_opposites)
    return len(simplex)


bpy.ops.wm.read_factory_settings(use_empty=True)
outline = [(-2, -2), (2, -2), (2, 2), (1, 2), (1, -1), (-1, -1), (-1, 2), (-2, 2)]
verts = [(x, y, z) for z in (-0.5, 0.5) for x, y in outline]
n = len(outline)
faces = [list(reversed(range(n))), list(range(n, 2 * n))]
faces += [(i, (i + 1) % n, n + (i + 1) % n, n + i) for i in range(n)]
mesh = bpy.data.meshes.new("U block")
mesh.from_pydata(verts, [], faces)
mesh.update()
cage = bpy.data.objects.new("Cage", mesh)
bpy.context.collection.objects.link(cage)
bpy.context.view_layer.objects.active = cage
cage.select_set(True)
weight = mesh.attributes.new("height", 'FLOAT', 'POINT')
for vertex, item in zip(mesh.vertices, weight.data):
    item.value = vertex.co.z
uv = mesh.uv_layers.new()
for c in mesh.loops:
    uv.data[c.index].uv = mesh.vertices[c.vertex_index].co.xy
mod = cage.modifiers.new("Volume", 'TETRAHEDRALIZE')
mod.allow_surface_modifications = True
assert mod.method == 'CONFORM'
counts = []
for size in (0, 1.0, 0.7):
    mod.target_size = size
    result = evaluated(cage)
    counts.append(check_volume(result, (1, 1, 1), mod.target_size))
    for face in result.polygons:
        for i in face.loop_indices:
            v = result.vertices[result.loops[i].vertex_index]
            assert abs(result.attributes["height"].data[v.index].value - v.co.z) < 2e-5
            assert (result.uv_layers.active.data[i].uv - v.co.xy).length < 2e-5
assert counts[0] < counts[1] < counts[2], counts
cage.scale = (2, 1, 0.5)
check_volume(evaluated(cage), tuple(cage.scale), mod.target_size)
cage.scale = (1, 1, 1)
mod.target_size = 0.001
assert ".blendphys_tet_ab" not in evaluated(cage).attributes
mod.target_size = 1.0
bpy.ops.object.modifier_apply(modifier=mod.name)
check_volume(cage.data, (1, 1, 1), 1.0)

# Interior probes in each prong have known barycentric weights. Bend the prongs, reload
# the bound mesh, and verify the solver can consume the same explicit connectivity.
rest = [v.co.copy() for v in cage.data.vertices]
def mean(cell, points):
    return sum((points[i] for i in cell), Vector()) / 4


selected = [next(c for c in cells(cage.data) if sign * mean(c, rest).x > 1 and mean(c, rest).y > 0)
            for sign in (-1, 1)]
probe_mesh = bpy.data.meshes.new("Probes")
probe_mesh.from_pydata([mean(c, rest) for c in selected], [], [])
probe = bpy.data.objects.new("Probe", probe_mesh)
bpy.context.collection.objects.link(probe)
bpy.context.view_layer.objects.active = probe
binding = probe.modifiers.new("Bind", 'DEFORM_POINTS')
binding.target = cage
assert bpy.ops.object.deform_points_bind(modifier=binding.name) == {'FINISHED'} and binding.is_bound
for v in cage.data.vertices:
    v.co.z += 0.2 * max(v.co.y + 1.0, 0.0) ** 2
cage.data.update()
bent = [v.co.copy() for v in cage.data.vertices]
expected = [mean(cell, bent) for cell in selected]
assert all((v.co - p).length < 2e-5 for v, p in zip(evaluated(probe).vertices, expected))
with TemporaryDirectory() as directory:
    path = str(Path(directory) / "conform.blend")
    bpy.ops.wm.save_as_mainfile(filepath=path)
    bpy.ops.wm.open_mainfile(filepath=path)
    cage, probe = bpy.data.objects["Cage"], bpy.data.objects["Probe"]
    assert probe.modifiers[0].is_bound and len(cells(cage.data)) == counts[1]
    assert all((v.co - p).length < 2e-5 for v, p in zip(evaluated(probe).vertices, expected))
body = cage.modifiers.new("Body", 'TETRAHEDRAL_SOFT_BODY')
body.floor_height = -10
bpy.context.scene.frame_set(8)
assert all(v.co.z < p.z - 0.1 for v, p in zip(evaluated(probe).vertices, expected))
print("Conform U block verified, cell counts:", counts)

# Rounding a rotated, nonuniformly scaled cage can change a diagonal and the volumes
# on either side. The recovered mesh must still meet the world-space volume bound.
bpy.ops.mesh.primitive_cube_add()
cube = bpy.context.object
cube.scale = (-1.5, 0.9, 2.0)
mod = cube.modifiers.new("Volume", 'TETRAHEDRALIZE')
mod.allow_surface_modifications = True
mod.target_size = 0.7
reference = evaluated(cube)
reference_cells = cells(reference)
reference_positions = [tuple(vertex.co) for vertex in reference.vertices]
cube.rotation_euler = (0.4, 0.2, 0.1)
result = evaluated(cube)
assert cells(result) == reference_cells
assert [tuple(vertex.co) for vertex in result.vertices] == reference_positions
points = [tuple(cube.matrix_world @ vertex.co) for vertex in result.vertices]
for cell in cells(result):
    a, b, c, d = (reference_positions[i] for i in cell)
    assert det(sub(b, a), sub(c, a), sub(d, a)) > 0
    a, b, c, d = (points[i] for i in cell)
    assert abs(det(sub(b, a), sub(c, a), sub(d, a))) <= mod.target_size**3 / sqrt(2) * (1 + 1e-5)

# A closed surface can be self-intersecting. Failure must leave the input mesh intact.
cube.data.vertices[0].co = (0.1, 0.2, 1.5)
cube.data.update()
result = evaluated(cube)
assert len(result.vertices) == 8 and len(result.polygons) == 6
assert ".blendphys_tet_ab" not in result.attributes

# An inherited nonuniform scale can shear a rotated child. Apply the actual evaluated
# matrix in rational arithmetic so a rounding error in the test cannot decide a tie.
bpy.ops.object.empty_add()
parent = bpy.context.object
parent.rotation_euler = (0.4, 0.2, 0.1)
bpy.ops.mesh.primitive_cube_add()
child = bpy.context.object
child.parent = parent
child.scale = (-1.5, 0.9, 2.0)
child.rotation_euler = (0.15, 0.4, 0.2)
mod = child.modifiers.new("Volume", 'TETRAHEDRALIZE')
mod.allow_surface_modifications = True
mod.target_size = 0.7


def check_sheared_cube(child):
    result = evaluated(child)
    assert ".blendphys_tet_ab" in result.attributes, child.name
    local = [tuple(v.co) for v in result.vertices]
    matrix = [[Fraction(x) for x in row] for row in child.matrix_world.to_3x3()]
    world = [tuple(sum(a * Fraction(b) for a, b in zip(row, p)) for row in matrix) for p in local]
    denominator = max(x.denominator for point in world for x in point)
    exact = [tuple(int(x * denominator) for x in point) for point in world]
    simplex = cells(result)
    assert {v for cell in simplex for v in cell} == set(range(len(local)))
    face_opposites = defaultdict(list)
    total = 0.0
    for cell in simplex:
        a, b, c, d = (local[i] for i in cell)
        six_volume = det(sub(b, a), sub(c, a), sub(d, a))
        assert six_volume > 0.0
        total += six_volume
        for i, vertex in enumerate(cell):
            face_opposites[tuple(sorted(cell[:i] + cell[i + 1:]))].append(vertex)
    assert isclose(total / 6.0, 8.0, rel_tol=1e-6)
    check_interior_faces(exact, face_opposites)


for parent_scale in ((1, 1, 1), (1.2, 0.8, 1.4)):
    parent.scale = parent_scale
    check_sheared_cube(child)

# The same child with its points and faces renumbered. With these orders, rounding flattened
# cells against the surface, and their centers were added on a constrained facet. TetGen
# then crashed or never finished.
cube_verts = [tuple(v.co) for v in child.data.vertices]
cube_faces = [list(p.vertices) for p in child.data.polygons]
for seed in (2, 18, 28, 32):
    rng = random.Random(seed)
    order = list(range(len(cube_verts)))
    rng.shuffle(order)
    new_index = {old: new for new, old in enumerate(order)}
    renumbered = [[new_index[i] for i in face] for face in cube_faces]
    rng.shuffle(renumbered)
    mesh = bpy.data.meshes.new(f"Renumbered cube {seed}")
    mesh.from_pydata([cube_verts[i] for i in order], [], renumbered)
    obj = bpy.data.objects.new(mesh.name, mesh)
    bpy.context.collection.objects.link(obj)
    obj.parent = parent
    obj.scale = child.scale
    obj.rotation_euler = child.rotation_euler
    volume = obj.modifiers.new("Volume", 'TETRAHEDRALIZE')
    volume.allow_surface_modifications = True
    volume.target_size = 0.7
    check_sheared_cube(obj)

# The four equatorial vertices of this octahedron admit a Delaunay sliver.
# All eight surface triangles are well shaped. Preserve them and repair the volume.
ring = [(1, 0, 0), (0, 1, 1e-6), (-1, 0, 0), (0, -1, 1e-6)]
faces = [(i, (i + 1) % 4, 4) for i in range(4)] + [((i + 1) % 4, i, 5) for i in range(4)]
for scale in (1.0, 0.01):
    mesh = bpy.data.meshes.new("Sliver octahedron")
    mesh.from_pydata([tuple(s * scale for s in p) for p in [*ring, (0, 0, 3), (0, 0, -3)]], [], faces)
    mesh.update()
    obj = bpy.data.objects.new(mesh.name, mesh)
    bpy.context.collection.objects.link(obj)
    mod = obj.modifiers.new("Conform", 'TETRAHEDRALIZE')
    mod.target_size = 0.0
    result = evaluated(obj)
    assert [tuple(v.co) for v in result.vertices[:6]] == [tuple(v.co) for v in mesh.vertices]
    assert {tuple(sorted(p.vertices)) for p in result.polygons} == {tuple(sorted(f)) for f in faces}
    volume = 0.0
    for cell in cells(result):
        points = [result.vertices[i].co.copy() for i in cell]
        a, b, c, d = points
        six_volume = det(sub(b, a), sub(c, a), sub(d, a))
        width = max((b - a).length for a, b in combinations(points, 2))
        area = max((b - a).cross(c - a).length for a, b, c in combinations(points, 3))
        assert six_volume >= 1e-4 * width * area
        volume += six_volume / 6
    assert isclose(volume, 4 * scale**3, rel_tol=1e-6)

# A single nearly planar tetrahedron has no neighboring volume to borrow from.
mesh = bpy.data.meshes.new("Thin solid")
mesh.from_pydata(ring, [], [(0, 2, 1), (0, 1, 3), (0, 3, 2), (1, 2, 3)])
mesh.update()
obj = bpy.data.objects.new(mesh.name, mesh)
bpy.context.collection.objects.link(obj)
mod = obj.modifiers.new("Conform", 'TETRAHEDRALIZE')
mod.target_size = 0.0
assert ".blendphys_tet_ab" not in evaluated(obj).attributes
