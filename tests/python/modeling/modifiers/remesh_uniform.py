# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Surface repair, isotropic sizing and Remesh -> Tetrahedralize integration."""

import random
from collections import defaultdict
from math import cos, isclose, pi, sin, sqrt, tau
from statistics import median

import bpy
from mathutils import Quaternion, Vector


def evaluated(obj):
    return obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data


def make_object(name, points, faces, edges=()):
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(points, edges, faces)
    mesh.update()
    obj = bpy.data.objects.new(name, mesh)
    bpy.context.collection.objects.link(obj)
    return obj


def remesh(obj, target, *, fill=False):
    mod = obj.modifiers.new("Surface", 'REMESH')
    mod.mode = 'UNIFORM_TRIANGLES'
    if fill:
        mod.use_fill_holes = True
    mod.target_edge_length = target
    mod.use_smooth_shade = True
    return mod


def edge_lengths(mesh):
    return [(mesh.vertices[a].co - mesh.vertices[b].co).length for a, b in (e.vertices for e in mesh.edges)]


def triangle_sizes(mesh):
    """Measure the shortest side and the side of an equal-area equilateral triangle."""
    lengths = edge_lengths(mesh)
    return [min(sqrt(4 * face.area / sqrt(3)),
                *(lengths[mesh.loops[i].edge_index] for i in face.loop_indices))
            for face in mesh.polygons]


def triangle_quality(mesh, face, lengths):
    """Normalized area for the given edge lengths, one for an equilateral triangle."""
    return 4 * sqrt(3) * face.area / sum(lengths[mesh.loops[i].edge_index] ** 2 for i in face.loop_indices)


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
    tet.allow_surface_modifications = True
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

def check_uniform(mesh, target):
    lengths = edge_lengths(mesh)
    in_band = sum(0.8 * target <= length <= 1.2 * target for length in lengths) / len(lengths)
    quality = sum(triangle_quality(mesh, f, lengths) > 0.85 for f in mesh.polygons)
    quality /= len(mesh.polygons)
    print(mesh.name, "median", median(lengths), "in band", in_band, "quality", quality)
    assert 0.95 * target <= median(lengths) <= 1.05 * target
    assert in_band >= 0.9 and quality >= 0.9, (in_band, quality)


def boundary_edges(mesh):
    uses = defaultdict(int)
    for face in mesh.polygons:
        assert len(face.vertices) == 3 and face.area > 0
        for i in face.loop_indices:
            uses[mesh.loops[i].edge_index] += 1
    assert len(uses) == len(mesh.edges) and set(uses.values()) == {1, 2}
    return [edge for edge in mesh.edges if uses[edge.index] == 1]


# This edge starts with four unequal pieces. The new boundary must have five equal
# segments per side, preserve its clockwise winding and stay open.
sheet = make_object("Open sheet", [(-1, -1, 0), (-0.94, -1, 0), (-0.7, -1, 0), (0.12, -1, 0),
                                   (1, -1, 0), (1, 1, 0), (-1, 1, 0)], [tuple(reversed(range(7)))])
sheet_mod = remesh(sheet, 0.4)
assert not sheet_mod.use_fill_holes and sheet_mod.feature_priority == 'UNIFORM_SIZE'
mesh = evaluated(sheet)
assert all(f.normal.z < -0.99999 for f in mesh.polygons)
assert isclose(sum(f.area for f in mesh.polygons), 4, rel_tol=1e-5)
border = boundary_edges(mesh)
assert len(border) == 20
lengths = edge_lengths(mesh)
assert all(isclose(lengths[e.index], 0.4, rel_tol=1e-5) for e in border)

# The inner loop of a perforated sheet must remain a hole.
ring = make_object("Square ring", [(r * x, r * y, 0) for r in (1, 0.4) for x, y, z in cube[:4]],
                   [(i, (i + 1) % 4, (i + 1) % 4 + 4, i + 4) for i in range(4)])
remesh(ring, 0.2)
mesh = evaluated(ring)
assert len(boundary_edges(mesh)) == 56
assert isclose(sum(f.area for f in mesh.polygons), 3.36, rel_tol=1e-5)

# Two open sheets closer than the volume repair weld distance stay disconnected.
sheets = make_object("Near sheets", [(x, y, z) for z in (0, 1e-5) for x, y, _ in cube[:4]],
                     [(0, 1, 2, 3), (4, 5, 6, 7)])
remesh(sheets, 0.4)
mesh = evaluated(sheets)
assert len(boundary_edges(mesh)) == 40
for face in mesh.polygons:
    assert all(abs(mesh.vertices[i].co.z - face.center.z) < 1e-7 for i in face.vertices)
assert isclose(max(v.co.z for v in mesh.vertices), 1e-5, rel_tol=1e-5)

# The two circular borders of an open cylinder remain on their original planes.
n = 32
tube = make_object("Open tube", [(cos(i * tau / n), sin(i * tau / n), z)
                                 for z in (0, 1) for i in range(n)],
                   [(i, (i + 1) % n, n + (i + 1) % n, n + i) for i in range(n)])
tube_mod = remesh(tube, 0.2)
tube_mod.min_edge_length = 0.1
mesh = evaluated(tube)
border = boundary_edges(mesh)
assert len(border) == 2 * n
assert len(mesh.polygons) > 2 * n
for e in border:
    a, b = (mesh.vertices[i].co for i in e.vertices)
    assert a.z == b.z and a.z in (0, 1)
    assert isclose(a.xy.length, 1, rel_tol=1e-5) and isclose(b.xy.length, 1, rel_tol=1e-5)

# Check the actual topology of every ridge, including when an edge needs an odd
# number of segments. Smooth shading must not remove sharp attributes.
box = make_object("Sharp box", cube, [*sides, top])
box_surface = remesh(box, 0.4)
mesh = evaluated(box)
assert isclose(check_shell(mesh), 8, rel_tol=1e-5)
sharp_edges = [e for e in mesh.edges if e.use_edge_sharp]
assert len(sharp_edges) == 60
for e in sharp_edges:
    a, b = (mesh.vertices[i].co for i in e.vertices)
    assert sum(abs(a[i]) == 1 and a[i] == b[i] for i in range(3)) == 2
    assert isclose((a - b).length, 0.4, rel_tol=1e-5)
box_surface.target_edge_length = 0.1
check_uniform(evaluated(box), 0.1)

# A narrow V-shaped groove can be simplified only when size takes priority.
profile = [(-1, 0), (-0.03, 0), (0, 0.03), (0.03, 0), (1, 0), (1, 1), (-1, 1)]
n = len(profile)
groove = make_object("Groove", [(x, y, z) for z in (0, 1) for x, y in profile],
                     [tuple(reversed(range(n))), tuple(range(n, 2 * n))] +
                     [(i, (i + 1) % n, n + (i + 1) % n, n + i) for i in range(n)])
detail = remesh(groove, 0.2)
detail.feature_angle = 0.5
short_edges = sum(length < 0.1 for length in edge_lengths(evaluated(groove)))
detail.feature_priority = 'PRESERVE_FEATURES'
mesh = evaluated(groove)
assert isclose(check_shell(mesh), 1.9991, rel_tol=1e-5)
assert min(edge_lengths(mesh)) < 0.05
assert short_edges < 0.5 * sum(length < 0.1 for length in edge_lengths(mesh))
# Author the same creases explicitly. The size preference must now leave them intact.
for edge in groove.data.edges:
    edge.use_edge_sharp = True
groove.data.update()
detail.feature_priority = 'UNIFORM_SIZE'
assert isclose(check_shell(evaluated(groove)), 1.9991, rel_tol=1e-5)


# Missing lid, unwelded seam, reversed side, duplicate face, collinear triangle and a loose edge.
points = cube + [cube[0], cube[1], (3, 0, 0), (4, 0, 0), (5, 0, 0), (6, 0, 0)]
obj = make_object("Damaged box", points,
                  [sides[0], (8, 4, 5, 9), *sides[2:], sides[2][::-1], (10, 11, 12)], [(12, 13)])
mod = remesh(obj, 0.5, fill=True)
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

# With Base Size fixed, a minimum should remove the smallest elements on the repaired lid
# and sides while leaving the original corners and enclosed volume in place.
assert mod.min_edge_length == 0.0
floor = 0.2
assert min(triangle_sizes(evaluated(obj))) < floor
mod.min_edge_length = floor
mesh = evaluated(obj)
sizes = triangle_sizes(mesh)
assert min(sizes) >= floor * (1.0 - 1e-6), min(sizes)
assert max(edge_lengths(mesh)) < 1.55 * mod.target_edge_length
assert isclose(check_shell(mesh), 8.0, rel_tol=2e-5)
assert set(cube).issubset({tuple(v.co) for v in mesh.vertices})
conform(obj, 8.0, 2e-5)
radial = obj.modifiers.new("Radial volume", 'TETRAHEDRALIZE')
radial.method = 'RADIAL'
radial.target_size = 0.0
assert ".blendphys_tet_center" in evaluated(obj).attributes
obj.modifiers.remove(radial)
mod.min_edge_length = 0.0
assert len(evaluated(obj).polygons) == counts[-1]

mod.target_edge_length = 0.5
cell_count = conform(obj, 8.0, 1e-5)
print("Damaged box: triangle counts", counts, "conforming tetrahedra", cell_count)

# A hand-filled 40-sided hole and an automatically filled hole share a finely sampled wall.
# Check the center of each cap separately so a dense rim cannot hide a few long diagonals.
n = 40
rings = 7
rim = [(cos(tau * i / n), sin(tau * i / n)) for i in range(n)]
barrel = make_object("40-sided fill", [(x, y, j / (rings - 1)) for j in range(rings) for x, y in rim],
                     [(j * n + i, j * n + (i + 1) % n, (j + 1) * n + (i + 1) % n, (j + 1) * n + i)
                      for j in range(rings - 1) for i in range(n)] +
                     [tuple((rings - 1) * n + i for i in range(n))])
cap_surface = remesh(barrel, 0.6, fill=True)
cap_surface.feature_priority = 'PRESERVE_FEATURES'
for minimum in (0.0, 0.1):
    cap_surface.min_edge_length = minimum
    mesh = evaluated(barrel)
    volume = check_shell(mesh)
    assert isclose(volume, n * sin(tau / n) / 2, rel_tol=2e-5), volume
    assert ".remesh_cap_id" not in mesh.attributes
    if minimum:
        assert min(triangle_sizes(mesh)) >= minimum * (1.0 - 1e-6)
    wall = [f for f in mesh.polygons if abs(f.normal.z) < 0.5]
    lengths = edge_lengths(mesh)
    wall_edge = median(lengths[mesh.loops[i].edge_index] for f in wall for i in f.loop_indices)
    for z in (0.0, 1.0):
        center = [f for f in mesh.polygons if abs(f.center.z - z) < 1e-6 and f.center.xy.length < 0.75]
        cap_edges = [lengths[mesh.loops[i].edge_index] for f in center for i in f.loop_indices]
        assert center, z
        assert 0.75 < median(cap_edges) / wall_edge < 1.4, (z, median(cap_edges), wall_edge)
        assert max(cap_edges) < 1.8 * wall_edge, (z, max(cap_edges), wall_edge)
        quality = [triangle_quality(mesh, f, lengths) for f in center]
        assert sum(q > 0.8 for q in quality) >= 0.9 * len(center)
conform(barrel, volume, 2e-5)

# An uneven, concave rim tilted off the coordinate planes also needs movable interior samples.
tilt = Quaternion(Vector((1, 2, 3)).normalized(), 0.7)
for v in barrel.data.vertices:
    i = v.index % n
    radius = 1 + 0.26 * cos(3 * tau * i / n)
    v.co = tilt @ Vector((rim[i][0] * radius, rim[i][1] * radius,
                          v.co.z * (1 + 0.06 * sin(3 * tau * i / n))))
barrel.data.update()
cap_surface.target_edge_length = 0.52
cap_surface.min_edge_length = 0.0
mesh = evaluated(barrel)
untilt = tilt.inverted()
center = [f for f in mesh.polygons if (untilt @ f.center).z > 0.9 and (untilt @ f.center).xy.length < 0.65]
lengths = edge_lengths(mesh)
assert center
assert max(lengths[mesh.loops[i].edge_index] for f in center for i in f.loop_indices) < 0.32
assert median(triangle_quality(mesh, f, lengths) for f in center) > 0.9
conform(barrel, check_shell(mesh), 3e-5, target=0.32)

# A marked edge inside a planar face is also a constraint, independent of the angle setting.
marked = make_object("Marked diagonal", cube, [*sides, (4, 5, 6), (4, 6, 7)])
sharp = marked.data.attributes.new("sharp_edge", 'BOOLEAN', 'EDGE')
for item in sharp.data:
    item.value = True
marked_surface = remesh(marked, 0.4)
marked_surface.feature_angle = pi
for minimum in (0.0, 0.28):
    marked_surface.min_edge_length = minimum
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
remesh(notch, 0.4, fill=True)
assert isclose(check_shell(evaluated(notch)), 3.0, rel_tol=2e-5)
conform(notch, 3.0, 2e-5)

# Dense curved input must coarsen while staying on the original sphere.
bpy.ops.mesh.primitive_ico_sphere_add(subdivisions=5)
sphere = bpy.context.object
before = len(sphere.data.polygons)
remesh(sphere, 0.22)
mesh = evaluated(sphere)
check_uniform(mesh, 0.22)
assert 3.95 < check_shell(mesh) < 4.2
assert len(mesh.polygons) < before // 3
assert all(0.99 < p.co.length < 1.001 for p in mesh.vertices)

# Crossing solids require an exterior repair. Their union has volume 16 - 1*1.5*1.75.
if bpy.app.build_options.openvdb:
    offset = Vector((1, 0.5, 0.25))
    box_faces = [*sides, top]
    crossing = make_object("Intersecting boxes", cube + [Vector(p) + offset for p in cube],
                           box_faces + [tuple(i + 8 for i in f) for f in box_faces])
    repair = remesh(crossing, 0.35)
    # No implicit voxel reconstruction in open mode. Leave unsupported input intact.
    assert len(evaluated(crossing).polygons) == len(crossing.data.polygons)
    repair.use_fill_holes = True
    repair.min_edge_length = 0.15
    volume = check_shell(evaluated(crossing))
    assert isclose(volume, 13.375, rel_tol=0.06), volume
    conform(crossing, volume, 2e-5)

    # Non-manifold eye sockets and nearby sheets can collide during relaxation.
    bpy.ops.mesh.primitive_monkey_add()
    suzanne = bpy.context.object
    surface = remesh(suzanne, 0.14, fill=True)
    volume = check_shell(evaluated(suzanne))
    assert 1.5 < volume < 2.6, volume
    conform(suzanne, volume, 5e-5, target=0.3)
    floor = 0.07
    small_before = sum(size < floor for size in triangle_sizes(evaluated(suzanne)))
    surface.min_edge_length = floor
    mesh = evaluated(suzanne)
    sizes = triangle_sizes(mesh)
    small_after = sum(size < floor * (1.0 - 1e-6) for size in sizes)
    # The base pass can already remove most slivers. Bound the remaining count directly.
    assert small_after <= min(small_before, 30), (small_before, small_after)
    assert isclose(check_shell(mesh), volume, rel_tol=0.05)
    conform(suzanne, check_shell(mesh), 5e-5)
    print("Suzanne triangles below 0.07 at Base Size 0.14:", small_before, "->", small_after)

# Centimeter-scale islands, with two missing faces on each, must stay separate.
small = [Vector(p) * 0.005 for p in cube]
islands = make_object("Two open centimeter boxes", small + [p + Vector((0.018, 0, 0)) for p in small],
                      sides[1:] + [tuple(i + 8 for i in face) for face in sides[1:]])
small_surface = remesh(islands, 0.003, fill=True)
small_surface.min_edge_length = 0.0018
assert isclose(check_shell(evaluated(islands)), 2e-6, rel_tol=1e-4)
assert min(triangle_sizes(evaluated(islands))) >= 0.0018 * (1.0 - 1e-5)
conform(islands, 2e-6, 1e-4)

# An island smaller than the requested minimum still has to enclose a volume.
tet_points = [(0, 0, 0), (0.01, 0, 0), (0, 0.01, 0), (0, 0, 0.01)]
tiny = make_object("Tiny tetrahedron", tet_points, [(0, 2, 1), (0, 1, 3), (1, 2, 3), (2, 0, 3)])
small_mod = remesh(tiny, 0.025)
small_mod.min_edge_length = 0.03
mesh = evaluated(tiny)
assert len(mesh.polygons) == 4 and isclose(check_shell(mesh), 1e-6 / 6, rel_tol=1e-5)
assert isclose(small_mod.target_edge_length, 0.025, rel_tol=1e-6)

# The triangles must depend on the surface alone, not on how it is numbered. The UV sphere
# primitive numbers its faces differently each time it is added, so add it twice, and also
# renumber the points, faces and face corners of a copy. Tetrahedralize after Remesh, and
# with its own Remesh after the Symmetry cut, must then repeat too. Conform alone follows the
# numbering of its input. Also renumber the damaged box, which needs welding, a filled hole
# and Minimum Size.
def renumbered(name, source, seed):
    rng = random.Random(seed)
    order = list(range(len(source.vertices)))
    rng.shuffle(order)
    new_index = {old: new for new, old in enumerate(order)}
    faces = []
    for face in source.polygons:
        corners = [new_index[i] for i in face.vertices]
        start = rng.randrange(len(corners))
        faces.append(corners[start:] + corners[:start])
    rng.shuffle(faces)
    return make_object(name, [source.vertices[i].co for i in order], faces)


def sorted_points(obj, volume=False):
    mesh = evaluated(obj)
    assert (".blendphys_tet_ab" in mesh.attributes) == volume, obj.name
    return sorted(tuple(v.co) for v in mesh.vertices)


repeats = defaultdict(list)
for i in range(3):
    if i < 2:
        bpy.ops.mesh.primitive_uv_sphere_add(segments=16, ring_count=8)
        sphere_copy = bpy.context.object
    else:
        sphere_copy = renumbered("Renumbered sphere", sphere_copy.data, 1)
    surface = remesh(sphere_copy, 0.25)
    repeats["Remesh"].append(sorted_points(sphere_copy))
    tet = sphere_copy.modifiers.new("Volume", 'TETRAHEDRALIZE')
    tet.method = 'CONFORM'
    tet.target_size = 0.25
    repeats["Remesh, Conform"].append(sorted_points(sphere_copy, True))
    sphere_copy.modifiers.remove(surface)
    tet.use_remesh = True
    tet.use_symmetry_axis = (True, False, False)
    repeats["Conform with Remesh and Symmetry"].append(sorted_points(sphere_copy, True))
for name, results in repeats.items():
    assert results[0] == results[1] == results[2], (name, [len(points) for points in results])
mod.target_edge_length = 0.25
mod.min_edge_length = 0.2
box_copy = renumbered("Renumbered box", obj.data, 2)
box_mod = remesh(box_copy, 0.25, fill=True)
box_mod.min_edge_length = 0.2
assert sorted_points(obj) == sorted_points(box_copy)
mod.min_edge_length = 0.0

# The remeshed top keeps its source material even without vertex weights.
painted = make_object("Painted box", cube, sides + [(4, 5, 6, 7)])
for name in ("Sides", "Top"):
    painted.data.materials.append(bpy.data.materials.new(name))
painted.data.polygons[-1].material_index = 1
remesh(painted, 0.35)
painted_faces = evaluated(painted).polygons
assert {p.material_index for p in painted_faces} == {0, 1}
assert all(p.material_index == int(p.center.z > 0.99999) for p in painted_faces)

# Invalid sizing must leave the input usable and reevaluate when corrected.
for bad in (0, 1e-12):
    mod.target_edge_length = bad
    assert len(evaluated(obj).polygons) == len(obj.data.polygons)
mod.target_edge_length = 0.5
assert isclose(check_shell(evaluated(obj)), 8.0, rel_tol=1e-5)
print("Uniform triangle remeshing verified")
