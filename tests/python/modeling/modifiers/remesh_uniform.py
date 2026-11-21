# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Surface repair, isotropic sizing and Remesh -> Tetrahedralize integration."""

from collections import defaultdict
from math import isclose, pi, sqrt
from statistics import median

import bpy
from mathutils import Vector


def evaluated(obj):
    return obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data


def make_object(name, points, faces, edges=()):
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(points, edges, faces)
    mesh.update()
    obj = bpy.data.objects.new(name, mesh)
    bpy.context.collection.objects.link(obj)
    return obj


def remesh(obj, target):
    mod = obj.modifiers.new("Surface", 'REMESH')
    mod.mode = 'UNIFORM_TRIANGLES'
    mod.target_edge_length = target
    mod.use_smooth_shade = True
    return mod


def check_shell(mesh):
    # Every mesh vertex and edge must belong to the surface. The two incident faces
    # must use opposite edge directions, as required by both tetrahedralizers.
    uses = defaultdict(list)
    used = set()
    six_volume = 0.0
    origin = mesh.vertices[0].co.copy()
    for face in mesh.polygons:
        tri = tuple(face.vertices)
        assert len(tri) == len(set(tri)) == 3 and face.area > 0
        used.update(tri)
        a, b, c = (mesh.vertices[i].co - origin for i in tri)
        six_volume += a.dot(b.cross(c))
        for i, j in zip(tri, tri[1:] + tri[:1]):
            uses[tuple(sorted((i, j)))].append(i < j)
    assert used == set(range(len(mesh.vertices)))
    assert uses.keys() == {tuple(sorted(e.vertices)) for e in mesh.edges}
    assert all(sorted(pair) == [False, True] for pair in uses.values())
    assert six_volume > 0
    return six_volume / 6


def conform(obj, expected_volume, tolerance, target=0.0):
    tet = obj.modifiers.new("Volume", 'TETRAHEDRALIZE')
    tet.method = 'CONFORM'
    tet.target_size = target
    mesh = evaluated(obj)
    assert ".blendphys_tet_ab" in mesh.attributes, obj.name
    ab, cd = (mesh.attributes[name].data for name in (".blendphys_tet_ab", ".blendphys_tet_cd"))
    count = 0
    volume = 0.0
    for p, q in zip(ab, cd):
        if p.value[0] < 0:
            continue
        a, b, c, d = (mesh.vertices[i].co for i in (*p.value, *q.value))
        det = (b - a).dot((c - a).cross(d - a))
        assert det > 0
        if target:
            assert det <= target ** 3 / sqrt(2) * (1 + 2e-5)
        volume += det / 6
        count += 1
    assert count > 0 and isclose(volume, expected_volume, rel_tol=tolerance), (count, volume)
    obj.modifiers.remove(tet)
    return count


cube = [(-1, -1, -1), (1, -1, -1), (1, 1, -1), (-1, 1, -1),
        (-1, -1, 1), (1, -1, 1), (1, 1, 1), (-1, 1, 1)]
sides = [(0, 3, 2, 1), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)]
top = (4, 5, 6, 7)

bpy.ops.wm.read_factory_settings(use_empty=True)

# Missing lid, unwelded seam, reversed side, duplicate face, collinear triangle and a loose edge.
points = cube + [cube[0], cube[1], (3, 0, 0), (4, 0, 0), (5, 0, 0), (6, 0, 0)]
obj = make_object("Damaged box", points,
                  [sides[0], (8, 4, 5, 9), *sides[2:], sides[2][::-1], (10, 11, 12)], [(12, 13)])
mod = remesh(obj, 0.5)
counts = []
for size in (0.5, 0.25):
    mod.target_edge_length = size
    mesh = evaluated(obj)
    volume = check_shell(mesh)
    assert isclose(volume, 8.0, rel_tol=2e-5), volume
    coords = [v.co.copy() for v in mesh.vertices]
    assert all(min((v - Vector(corner)).length for v in coords) < 1e-6 for corner in cube)
    assert all(abs(max(abs(x) for x in v) - 1) < 1e-6 for v in coords)
    assert mesh.attributes.get("sharp_edge")
    cap_lengths, side_lengths = [], []
    for e in mesh.edges:
        a, b = (coords[i] for i in e.vertices)
        lengths = cap_lengths if a.z == b.z == 1 else side_lengths
        lengths.append((a - b).length)
    assert len(cap_lengths) > 12
    for lengths in (cap_lengths, side_lengths):
        assert 0.65 * size < median(lengths) < 1.35 * size, (size, median(lengths))
        assert sum(0.55 * size < length < 1.5 * size for length in lengths) > 0.9 * len(lengths)
    assert 0.8 < median(cap_lengths) / median(side_lengths) < 1.25
    counts.append(len(mesh.polygons))
assert 3.0 < counts[1] / counts[0] < 5.2, counts

mod.target_edge_length = 0.5
cell_count = conform(obj, 8.0, 1e-5)
radial = obj.modifiers.new("Radial volume", 'TETRAHEDRALIZE')
radial.method = 'RADIAL'
radial.target_size = 0.0
assert ".blendphys_tet_center" in evaluated(obj).attributes
obj.modifiers.remove(radial)
print("Damaged box: triangle counts", counts, "conforming tetrahedra", cell_count)

# A marked edge inside a planar face is also a constraint, independent of the angle setting.
marked = make_object("Marked diagonal", cube, [*sides, (4, 5, 6), (4, 6, 7)])
sharp = marked.data.attributes.new("sharp_edge", 'BOOLEAN', 'EDGE')
for item in sharp.data:
    item.value = True
remesh(marked, 0.4).feature_angle = pi
mesh = evaluated(marked)
diagonal = 0.0
for e, flag in zip(mesh.edges, mesh.attributes["sharp_edge"].data):
    a, b = (mesh.vertices[i].co for i in e.vertices)
    if flag.value and a.z == b.z == 1.0 and a.x == a.y and b.x == b.y:
        diagonal += (a - b).length
assert isclose(diagonal, sqrt(8), rel_tol=1e-6), diagonal

# The missing concave lid must follow the notch. Closing it with a convex hull changes the volume.
outline = [(0, 0), (2, 0), (2, 1), (1, 1), (1, 2), (0, 2)]
n = len(outline)
notch = make_object("Open L prism", [(x, y, z) for z in (0, 1) for x, y in outline],
                    [tuple(reversed(range(n)))] +
                    [(i, (i + 1) % n, (i + 1) % n + n, i + n) for i in range(n)])
remesh(notch, 0.4)
assert isclose(check_shell(evaluated(notch)), 3.0, rel_tol=2e-5)
conform(notch, 3.0, 2e-5)

# Dense curved input must coarsen while staying on the original sphere.
bpy.ops.mesh.primitive_ico_sphere_add(subdivisions=5)
sphere = bpy.context.object
before = len(sphere.data.polygons)
remesh(sphere, 0.22)
mesh = evaluated(sphere)
assert 3.95 < check_shell(mesh) < 4.2
assert len(mesh.polygons) < before // 3
assert all(0.99 < p.co.length < 1.001 for p in mesh.vertices)

# Crossing solids require an exterior repair. Their union has volume 16 - 1*1.5*1.75.
if bpy.app.build_options.openvdb:
    offset = Vector((1, 0.5, 0.25))
    box_faces = [*sides, top]
    crossing = make_object("Intersecting boxes", cube + [Vector(p) + offset for p in cube],
                           box_faces + [tuple(i + 8 for i in f) for f in box_faces])
    remesh(crossing, 0.35)
    volume = check_shell(evaluated(crossing))
    assert isclose(volume, 13.375, rel_tol=0.06), volume
    conform(crossing, volume, 2e-5)

    # Non-manifold eye sockets and nearby sheets can collide during relaxation.
    bpy.ops.mesh.primitive_monkey_add()
    suzanne = bpy.context.object
    remesh(suzanne, 0.14)
    volume = check_shell(evaluated(suzanne))
    assert 1.5 < volume < 2.6, volume
    conform(suzanne, volume, 5e-5, target=0.3)

# Centimeter-scale islands, with two missing faces on each, must stay separate.
small = [Vector(p) * 0.005 for p in cube]
islands = make_object("Two open centimeter boxes", small + [p + Vector((0.018, 0, 0)) for p in small],
                      sides[1:] + [tuple(i + 8 for i in face) for face in sides[1:]])
remesh(islands, 0.003)
assert isclose(check_shell(evaluated(islands)), 2e-6, rel_tol=1e-4)
conform(islands, 2e-6, 1e-4)

# Invalid sizing must leave the input usable and reevaluate when corrected.
for bad in (0, 1e-12):
    mod.target_edge_length = bad
    assert len(evaluated(obj).polygons) == len(obj.data.polygons)
mod.target_edge_length = 0.5
assert isclose(check_shell(evaluated(obj)), 8.0, rel_tol=1e-5)
print("Uniform triangle remeshing verified")
