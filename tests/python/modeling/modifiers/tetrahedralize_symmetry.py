# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Tetrahedralize with Symmetry builds exactly mirror-symmetric volumes for a soft body."""

import math
import tempfile
from collections import Counter
from itertools import combinations
from pathlib import Path
from statistics import median

import bpy
import numpy as np


def reset():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.context.scene.frame_set(1)


def evaluated(obj):
    return obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data


def positions(mesh):
    return np.array([v.co[:] for v in mesh.vertices])


def cells_of(mesh):
    ab = mesh.attributes[".blendphys_tet_ab"].data
    cd = mesh.attributes[".blendphys_tet_cd"].data
    cells = [(*a.value, *c.value) for a, c in zip(ab, cd)]
    return np.array([cell for cell in cells if cell != (-1, -1, -1, -1)])


def surface_volume(mesh):
    mesh.calc_loop_triangles()
    points = positions(mesh)
    tris = np.array([t.vertices[:] for t in mesh.loop_triangles])
    a, b, c = points[tris].transpose(1, 0, 2)
    return np.einsum("ij,ij->i", a, np.cross(b, c)).sum() / 6


def volume(obj, method, size, axes=(True, False, False)):
    mod = obj.modifiers.new("Volume", 'TETRAHEDRALIZE')
    mod.method = method
    mod.target_size = size
    mod.use_symmetry_axis = axes
    return mod


def check_volume(mesh, total, pieces):
    """Positive cells whose boundary is exactly the surface, in the given number of volumes.
    A total of None takes the volume the surface encloses."""
    if total is None:
        total = surface_volume(mesh)
    points = positions(mesh)
    cells = cells_of(mesh)
    assert np.array_equal(np.unique(cells), np.arange(len(points)))
    a, b, c, d = points[cells].transpose(1, 0, 2)
    volumes = np.einsum("ij,ij->i", b - a, np.cross(c - a, d - a)) / 6
    assert np.all(volumes > 0), "every cell must have a positive volume"
    np.testing.assert_allclose(volumes.sum(), total, rtol=1e-4)
    assert len({tuple(sorted(cell)) for cell in cells.tolist()}) == len(cells)
    faces_per_triangle = Counter(tuple(sorted(face)) for cell in cells.tolist()
                                 for face in combinations(cell, 3))
    assert max(faces_per_triangle.values()) <= 2
    boundary = {face for face, count in faces_per_triangle.items() if count == 1}
    surface = [tuple(sorted(p.vertices)) for p in mesh.polygons]
    assert all(len(face) == 3 for face in surface)
    assert len(surface) == len(set(surface))
    assert set(surface) == boundary, "the surface must be exactly the boundary of the cells"
    parent = list(range(len(points)))

    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i
    for cell in cells.tolist():
        for v in cell[1:]:
            parent[find(v)] = find(cell[0])
    assert pieces is None or len({find(i) for i in range(len(points))}) == pieces


def twins(points, axis):
    """The index of each point's exact mirror image. Fails if one is missing."""
    lookup = {tuple(p): i for i, p in enumerate(points.tolist())}
    assert len(lookup) == len(points), "points must be distinct"
    mirrored = points.copy()
    mirrored[:, axis] *= -1
    missing = [tuple(p) for p in mirrored.tolist() if tuple(p) not in lookup]
    assert not missing, f"{len(missing)} points have no exact mirror image, e.g. {missing[0]}"
    return np.array([lookup[tuple(p)] for p in mirrored.tolist()])


def check_symmetric(mesh, axes):
    """Every point, cell and surface face has an exact twin across each axis."""
    points = positions(mesh)
    cells = {frozenset(cell) for cell in cells_of(mesh).tolist()}
    faces = {frozenset(p.vertices) for p in mesh.polygons}
    edges = {frozenset(e.vertices) for e in mesh.edges}
    for axis in axes:
        twin = twins(points, axis)
        assert {frozenset(twin[list(cell)]) for cell in cells} == cells, "cells must be symmetric"
        assert {frozenset(twin[list(face)]) for face in faces} == faces, "faces must be symmetric"
        assert {frozenset(twin[list(edge)]) for edge in edges} == edges, "edges must be symmetric"


def falls(obj):
    rest = positions(evaluated(obj))
    obj.modifiers.new("Body", 'TETRAHEDRAL_SOFT_BODY')
    bpy.context.scene.frame_set(1)
    bpy.context.scene.frame_set(6)
    moved = positions(evaluated(obj))
    assert np.all(moved[:, 2] < rest[:, 2] - 0.1), "the soft body must simulate the whole volume"


def sphere(location=(0, 0, 3)):
    bpy.ops.mesh.primitive_uv_sphere_add(segments=16, ring_count=8, radius=1, location=location)
    return bpy.context.object


def remeshed(obj, size, axes=(True, False, False), minimum=0.0):
    mod = volume(obj, 'CONFORM', size, axes)
    mod.use_remesh = True
    mod.min_size = minimum
    return mod


def check_even(mesh, size, scale=1.0):
    """Surface edges of about the Target Size. Conform splits a few of them further."""
    surface = {frozenset(edge) for p in mesh.polygons for edge in p.edge_keys}
    lengths = [scale * (mesh.vertices[a].co - mesh.vertices[b].co).length for a, b in surface]
    assert 0.65 * size < median(lengths) < 1.35 * size, (size, median(lengths))
    assert sum(0.55 * size < length < 1.5 * size for length in lengths) > 0.75 * len(lengths)


def lidless_box(location=(0, 0, 3)):
    """A cube without its top face: not closed, so only Remesh can build a volume from it."""
    cube = [(x, y, z) for z in (-1, 1) for y in (-1, 1) for x in (-1, 1)]
    mesh = bpy.data.meshes.new("Box")
    mesh.from_pydata(cube, [], [(0, 2, 3, 1), (0, 1, 5, 4), (1, 3, 7, 5), (3, 2, 6, 7), (2, 0, 4, 6)])
    obj = bpy.data.objects.new("Box", mesh)
    obj.location = location
    bpy.context.collection.objects.link(obj)
    return obj


# The settings default to off, and are saved with the file.
reset()
obj = sphere()
name = obj.name
mod = obj.modifiers.new("Volume", 'TETRAHEDRALIZE')
assert tuple(mod.use_symmetry_axis) == (False, False, False)
assert not mod.use_remesh and mod.min_size == 0.0
mod.use_symmetry_axis = (True, False, True)
mod.use_remesh = True
mod.min_size = 0.25
with tempfile.TemporaryDirectory() as directory:
    path = str(Path(directory) / "symmetry.blend")
    bpy.ops.wm.save_as_mainfile(filepath=path)
    bpy.ops.wm.open_mainfile(filepath=path)
    mod = bpy.data.objects[name].modifiers["Volume"]
    assert tuple(mod.use_symmetry_axis) == (True, False, True)
    assert mod.use_remesh and math.isclose(mod.min_size, 0.25)

# A sphere across X, with both methods. Conform without symmetry isn't symmetric, which is why
# the option exists.
for method, size in (('CONFORM', 0.4), ('RADIAL', 0.5)):
    reset()
    obj = sphere()
    total = surface_volume(obj.data)
    volume(obj, method, size)
    mesh = evaluated(obj)
    check_volume(mesh, total, 1)
    check_symmetric(mesh, (0,))
    assert len(mesh.vertices) > len(obj.data.vertices), "the inside must have points"
    falls(obj)

# A cylinder across X and Y: four quarters around the Z axis.
reset()
bpy.ops.mesh.primitive_cylinder_add(vertices=16, radius=1, depth=2, location=(0, 0, 3))
obj = bpy.context.object
total = surface_volume(obj.data)
volume(obj, 'CONFORM', 0.5, axes=(True, True, False))
mesh = evaluated(obj)
check_volume(mesh, total, 1)
check_symmetric(mesh, (0, 1))
falls(obj)

# A torus around the X axis: the cut through its tube is a ring with a hole.
reset()
bpy.ops.mesh.primitive_torus_add(major_radius=1, minor_radius=0.35, major_segments=24,
                                 minor_segments=12, rotation=(0, math.pi / 2, 0),
                                 location=(0, 0, 3))
obj = bpy.context.object
bpy.ops.object.transform_apply(location=False, rotation=True, scale=False)
total = surface_volume(obj.data)
volume(obj, 'CONFORM', 0.3)
mesh = evaluated(obj)
check_volume(mesh, total, 1)
check_symmetric(mesh, (0,))
falls(obj)

# A body across the plane with an eye on each side: the body is cut, and the +X eye is mirrored
# as its own volume.
reset()
bpy.ops.mesh.primitive_cube_add(size=2, location=(0, 0, 3))
obj = bpy.context.object
for x in (1.75, -1.75):
    bpy.ops.mesh.primitive_cube_add(size=0.5, location=(x, 0, 3))
for o in bpy.data.objects:
    o.select_set(True)
bpy.context.view_layer.objects.active = obj
bpy.ops.object.join()
total = surface_volume(obj.data)
volume(obj, 'CONFORM', 0.5)
mesh = evaluated(obj)
check_volume(mesh, total, 3)
check_symmetric(mesh, (0,))

# Symmetry is in object space. Conform measures in world space, so scale and rotation change the
# cells, but not their symmetry.
reset()
bpy.ops.mesh.primitive_cube_add(size=2, location=(0, 0, 3))
obj = bpy.context.object
obj.scale = (1, 2, 0.5)
obj.rotation_euler = (0.3, 0.2, 0.1)
total = surface_volume(obj.data)
volume(obj, 'CONFORM', 0.5)
mesh = evaluated(obj)
check_volume(mesh, total, 1)
check_symmetric(mesh, (0,))

# A mesh that isn't symmetric: the -X side is rebuilt from the +X side.
reset()
bpy.ops.mesh.primitive_cube_add(size=2, location=(0, 0, 3))
obj = bpy.context.object
for v in obj.data.vertices:
    if v.co.x < 0:
        v.co.x = -1.5
volume(obj, 'CONFORM', 0.5)
mesh = evaluated(obj)
check_volume(mesh, 8, 1)
check_symmetric(mesh, (0,))
assert np.isclose(positions(mesh)[:, 0].min(), -1)

# Nothing on the positive side: the modifier leaves the mesh as it is.
reset()
bpy.ops.mesh.primitive_cube_add(size=1, location=(-2, 0, 3))
obj = bpy.context.object
for v in obj.data.vertices:
    v.co.x -= 2
volume(obj, 'CONFORM', 0.5)
mesh = evaluated(obj)
assert ".blendphys_tet_ab" not in mesh.attributes
assert len(mesh.vertices) == 8

# Vertex groups follow the Mirror modifier: .L and .R swap on the mirror image, and a group
# without a side in its name is mirrored as it is.
reset()
obj = sphere()
groups = {name: obj.vertex_groups.new(name=name) for name in ("hand.L", "hand.R", "belly")}
for v in obj.data.vertices:
    if v.co.x > 0.3:
        groups["hand.L"].add([v.index], 1.0, 'REPLACE')
        groups["belly"].add([v.index], 1.0, 'REPLACE')
    elif v.co.x < -0.3:
        groups["hand.R"].add([v.index], 1.0, 'REPLACE')
volume(obj, 'CONFORM', 0.4)
mesh = evaluated(obj)
points = positions(mesh)
twin = twins(points, 0)


def weight(vertex, name):
    index = groups[name].index
    return next((g.weight for g in vertex.groups if g.group == index), 0.0)


left = [i for i, p in enumerate(points) if p[0] > 0.6]
assert left
for i in left:
    v, mirror = mesh.vertices[i], mesh.vertices[twin[i]]
    assert math.isclose(weight(v, "hand.L"), weight(mirror, "hand.R"), abs_tol=1e-6)
    assert weight(mirror, "hand.L") == 0.0
    assert math.isclose(weight(v, "belly"), weight(mirror, "belly"), abs_tol=1e-6)
assert max(weight(mesh.vertices[i], "hand.L") for i in left) > 0.99

# Without symmetry, the mesh is built as before.
reset()
obj = sphere()
volume(obj, 'CONFORM', 0.4, axes=(False, False, False))
check_volume(evaluated(obj), surface_volume(obj.data), 1)

# Remesh: the surface is rebuilt from even triangles of about Target Size first, on the half
# with Symmetry. The remesher doesn't give exactly the same triangles in every session, so these
# checks measure rather than count.
reset()
obj = sphere()
total = surface_volume(obj.data)
remeshed(obj, 0.25)
mesh = evaluated(obj)
check_volume(mesh, None, 1)
assert math.isclose(surface_volume(mesh), total, rel_tol=0.03)
check_symmetric(mesh, (0,))
check_even(mesh, 0.25)
falls(obj)

# The torus's annulus cap, remeshed with the rest of the half.
reset()
bpy.ops.mesh.primitive_torus_add(major_radius=1, minor_radius=0.35, major_segments=24,
                                 minor_segments=12, rotation=(0, math.pi / 2, 0),
                                 location=(0, 0, 3))
obj = bpy.context.object
bpy.ops.object.transform_apply(location=False, rotation=True, scale=False)
remeshed(obj, 0.15)
mesh = evaluated(obj)
check_volume(mesh, None, 1)
check_symmetric(mesh, (0,))
check_even(mesh, 0.15)

# A cube across X and Y keeps its corners and creases. Where a face meets its mirror image the
# edge is smooth, unless the shape has a crease there.
reset()
bpy.ops.mesh.primitive_cube_add(size=2, location=(0, 0, 3))
obj = bpy.context.object
remeshed(obj, 0.3, axes=(True, True, False))
mesh = evaluated(obj)
check_volume(mesh, 8, 1)
check_symmetric(mesh, (0, 1))
points = positions(mesh)
for corner in [(x, y, z) for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)]:
    assert np.linalg.norm(points - corner, axis=1).min() < 1e-5, corner
sharp = mesh.attributes["sharp_edge"].data
edge_index = {frozenset(e.vertices): e.index for e in mesh.edges}
seams = creases = 0
for key in {frozenset(k) for p in mesh.polygons for k in p.edge_keys}:
    a, b = (points[i] for i in key)
    is_sharp = sharp[edge_index[key]].value
    if any(a[axis] == b[axis] == 0 for axis in (0, 1)):
        assert not is_sharp, "a flat side must stay smooth where it meets its mirror image"
        seams += 1
    if sum(abs(a[i] - b[i]) < 1e-5 and abs(abs(a[i]) - 1) < 1e-5 for i in range(3)) == 2:
        assert is_sharp, "the cube's own edges stay sharp"
        creases += 1
assert seams and creases

# A mesh with a hole is closed by the remesher, as with a Remesh modifier above. Without Remesh it
# can't be filled.
reset()
obj = lidless_box()
volume(obj, 'CONFORM', 0.3)
assert ".blendphys_tet_ab" not in evaluated(obj).attributes
obj.modifiers["Volume"].use_remesh = True
mesh = evaluated(obj)
check_volume(mesh, None, 1)
check_symmetric(mesh, (0,))
falls(obj)

# The sizes are in world space, like Target Size without Remesh.
reset()
obj = sphere()
obj.scale = (2, 2, 2)
remeshed(obj, 0.5)
mesh = evaluated(obj)
check_volume(mesh, None, 1)
check_symmetric(mesh, (0,))
check_even(mesh, 0.5, scale=2.0)

# Painted vertex groups and UVs are carried over to the remeshed surface. Inside points, including
# the ones that were on the cut, start unpainted.
reset()
obj = sphere()
groups = {name: obj.vertex_groups.new(name=name) for name in ("hand.L", "hand.R")}
for v in obj.data.vertices:
    groups["hand.L"].add([v.index], min(max(v.co.x, 0.0), 1.0), 'REPLACE')
remeshed(obj, 0.25)
mesh = evaluated(obj)
points = positions(mesh)
twin = twins(points, 0)
on_surface = {i for p in mesh.polygons for i in p.vertices}
for i in on_surface:
    v, mirror = mesh.vertices[i], mesh.vertices[twin[i]]
    if points[i][0] > 0:
        assert abs(weight(v, "hand.L") - min(points[i][0], 1.0)) < 0.05, points[i]
        assert math.isclose(weight(mirror, "hand.R"), weight(v, "hand.L"), abs_tol=1e-6)
inside = set(range(len(points))) - on_surface
assert inside
assert all(weight(mesh.vertices[i], name) == 0.0 for i in inside for name in groups)
uv = mesh.uv_layers.active
assert uv and np.ptp(np.array([d.uv[:] for d in uv.data]), axis=0).min() > 0.5

# Without symmetry, Remesh replaces a Remesh modifier above.
reset()
obj = sphere()
remeshed(obj, 0.25, axes=(False, False, False))
mesh = evaluated(obj)
check_volume(mesh, None, 1)
check_even(mesh, 0.25)

# Minimum Size keeps thin parts such as the ears from getting triangles too small to fill.
reset()
bpy.ops.mesh.primitive_monkey_add(location=(0, 0, 3))
obj = bpy.context.object
remeshed(obj, 0.1, minimum=0.04)
mesh = evaluated(obj)
check_volume(mesh, None, None)
check_symmetric(mesh, (0,))
falls(obj)

# A Target Size of zero can't be remeshed.
reset()
obj = sphere()
remeshed(obj, 0.0)
assert ".blendphys_tet_ab" not in evaluated(obj).attributes

print("Verified symmetric tetrahedral volumes")
