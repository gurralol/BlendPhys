# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Conform builds the material between nested walls, including after Solidify and Remesh."""

from collections import Counter
from itertools import combinations

import bmesh
import bpy
import numpy as np


def evaluated(obj):
    return obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data


def volume(obj, size=0.0):
    mod = obj.modifiers.new("Volume", 'TETRAHEDRALIZE')
    assert mod.method == 'CONFORM'
    mod.target_size = size
    return mod


def apply(obj, mod):
    bpy.context.view_layer.objects.active = obj
    assert bpy.ops.object.modifier_apply(modifier=mod.name) == {'FINISHED'}


def weights(mesh, group_index):
    return {v.index: entry.weight for v in mesh.vertices for entry in v.groups if entry.group == group_index}


def check_groups(obj, cavity_faces=None, outer_name="Outer Shell", inner_name="Inner Shell"):
    """Compare exact membership, including the absence of weights on interior vertices."""
    mesh = obj.data
    outer, inner = set(), set()
    inner_faces = set() if cavity_faces is None else set(cavity_faces)
    for face in mesh.polygons:
        vertices = inner if face.index in inner_faces else outer
        vertices.update(face.vertices)
    assert outer and outer.isdisjoint(inner)
    assert weights(mesh, obj.vertex_groups[outer_name].index) == dict.fromkeys(outer, 1.0)
    if cavity_faces is not None:
        assert inner
        assert weights(mesh, obj.vertex_groups[inner_name].index) == dict.fromkeys(inner, 1.0)
    else:
        assert inner_name not in obj.vertex_groups


def wall_volumes(mesh):
    """Signed volume per connected boundary, ignoring the loose interior wire edges."""
    points = np.array([v.co[:] for v in mesh.vertices])
    mesh.calc_loop_triangles()
    parents = list(range(len(points)))

    def root(i):
        while i != parents[i]:
            parents[i] = parents[parents[i]]
            i = parents[i]
        return i

    tris = np.array([tri.vertices[:] for tri in mesh.loop_triangles])
    for a, b, c in tris:
        parents[root(b)] = root(a)
        parents[root(c)] = root(a)
    a, b, c = points[tris].transpose(1, 0, 2)
    volumes = Counter()
    for tri, value in zip(tris, np.einsum("ij,ij->i", a, np.cross(b, c)) / 6):
        volumes[root(tri[0])] += value
    return sorted(volumes.values(), key=abs, reverse=True)


def check_shell(obj, expected_walls, probes):
    mesh = evaluated(obj)
    walls = wall_volumes(mesh)
    np.testing.assert_allclose(walls, expected_walls, rtol=2e-5)
    points = np.array([v.co[:] for v in mesh.vertices])
    ab = mesh.attributes[".blendphys_tet_ab"].data
    cd = mesh.attributes[".blendphys_tet_cd"].data
    cells = [(*a.value, *c.value) for a, c in zip(ab, cd) if a.value[0] != -1]
    a, b, c, d = points[cells].transpose(1, 0, 2)
    matrix = np.stack((b - a, c - a, d - a), axis=-1)
    volumes = np.linalg.det(matrix) / 6
    assert np.all(volumes > 0)
    np.testing.assert_allclose(volumes.sum(), sum(expected_walls), rtol=2e-5)
    for point, expected_inside in probes:
        bary = np.linalg.solve(matrix, (np.array(point) - a)[..., None])[..., 0]
        inside = np.all(bary >= -1e-8, axis=1) & (bary.sum(axis=1) <= 1 + 1e-8)
        assert np.any(inside) == expected_inside, (point, expected_inside)
    faces = Counter(tuple(sorted(face)) for cell in cells for face in combinations(cell, 3))
    assert max(faces.values()) <= 2
    assert {face for face, count in faces.items() if count == 1} == {
        tuple(sorted(p.vertices)) for p in mesh.polygons}


def nested(template, walls):
    """Build disconnected, consistently wound walls with independently identifiable face data."""
    base = np.array([v.co[:] for v in template.vertices])
    vertices, faces, labels = [], [], []
    for wall, (scale, offset, flip) in enumerate(walls):
        first = len(vertices)
        vertices.extend(base * scale + np.array(offset))
        for face in template.polygons:
            ids = [first + i for i in face.vertices]
            faces.append(ids[::-1] if flip else ids)
            labels.append(wall)
    mesh = bpy.data.meshes.new("Nested walls")
    mesh.from_pydata(vertices, [], faces)
    mesh.update()
    mesh.attributes.new("wall", 'INT', 'FACE').data.foreach_set("value", labels)
    obj = bpy.data.objects.new(mesh.name, mesh)
    bpy.context.collection.objects.link(obj)
    return obj


bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.mesh.primitive_ico_sphere_add(subdivisions=2)
sphere = bpy.context.object.data
sphere_volume, = wall_volumes(sphere)
origin = (0, 0, 0)
probes = [(origin, False), ((0.8, 0, 0), True), ((1.2, 0, 0), False)]
for flip in (False, True):
    obj = nested(sphere, [(1, origin, False), (0.6, origin, flip)])
    uv = obj.data.uv_layers.new(name="Wall coordinates")
    for face, label in zip(obj.data.polygons, obj.data.attributes["wall"].data):
        for loop, vert in zip(face.loop_indices, face.vertices):
            point = obj.data.vertices[vert].co
            uv.uv[loop].vector = (point.x + label.value, point.y)
    mod = volume(obj, 0.5)
    check_shell(obj, [sphere_volume, -0.6**3 * sphere_volume], probes)
    mesh = evaluated(obj)
    uv = mesh.uv_layers["Wall coordinates"]
    for face, label in zip(mesh.polygons, mesh.attributes["wall"].data):
        assert (face.normal.dot(face.center) < 0) == (label.value == 1)
        for loop, vert in zip(face.loop_indices, face.vertices):
            point = mesh.vertices[vert].co
            np.testing.assert_allclose(uv.uv[loop].vector, (point.x + label.value, point.y), atol=1e-6)
    assert not obj.vertex_groups
    apply(obj, mod)
    check_groups(obj, (i for i, wall in enumerate(obj.data.attributes["wall"].data) if wall.value == 1))

# Duplicating the default UV sphere preserves its nearly planar quads on both walls.
bpy.ops.mesh.primitive_uv_sphere_add()
uv_sphere = bpy.context.object.data
uv_volume, = wall_volumes(uv_sphere)
for radius in (0.75, 0.96):
    obj = nested(uv_sphere, [(1, origin, False), (radius, origin, False)])
    volume(obj, 0.5)
    check_shell(obj, [uv_volume, -uv_volume * radius**3],
                [(origin, False), (((1 + radius) / 2, 0, 0), True)])

# Multiple cavities, including a separate solid inside the first cavity. List the outer
# boundary last to exercise classification independently of mesh island numbering.
bpy.ops.mesh.primitive_cube_add(size=2)
cube = bpy.context.object.data
left, right = (-1, 0, 0), (1, 0, 0)
obj = nested(cube, [(0.8, left, False), (0.25, left, True), (0.5, right, True), (3, origin, False)])
for name, weight in [("Outer Shell", 0.25), ("Inner Shell", 0.75)]:
    group = obj.vertex_groups.new(name=name)
    group.add([0, 3, 10], weight, 'REPLACE')
mod = volume(obj)
check_shell(obj, [216, -1.6**3, -1, 0.5**3],
            [(origin, True), (left, True), ((-1.6, 0, 0), False), (right, False)])
existing = {g.name: weights(evaluated(obj), g.index) for g in obj.vertex_groups}
apply(obj, mod)
for name, expected in existing.items():
    assert expected and weights(obj.data, obj.vertex_groups[name].index) == expected
check_groups(obj, (i for i, wall in enumerate(obj.data.attributes["wall"].data) if wall.value in {0, 2}),
             "Outer Shell.001", "Inner Shell.001")

# A toroidal void excludes the ring but leaves material in its central passage.
# Its bounding-box center and its vertex mean would both carve the wrong region.
bpy.ops.mesh.primitive_cube_add(size=4)
obj = bpy.context.object
bpy.ops.mesh.primitive_torus_add(major_segments=16, minor_segments=8, major_radius=1, minor_radius=0.25)
torus_volume, = wall_volumes(bpy.context.object.data)
obj.select_set(True)
bpy.context.view_layer.objects.active = obj
bpy.ops.object.join()
volume(obj)
check_shell(obj, [64, -torus_volume], [(origin, True), (right, False), ((1.5, 0, 0), True)])

# Contact along a face, an edge, a single vertex, and a crossing must pass the input through.
for offset in [(0.5, 0, 0), (1.5, 1.5, 0), (1.5, 1.5, 1.5), (0.75, 0, 0)]:
    obj = nested(cube, [(1, origin, False), (0.5, offset, False)])
    mod = volume(obj)
    mesh = evaluated(obj)
    assert ".blendphys_tet_ab" not in mesh.attributes and len(mesh.polygons) == 12, offset
    apply(obj, mod)
    assert not obj.vertex_groups

# Solidify on a closed sphere produces two walls. On an open box its rim joins them into one.
for cup in (False, True):
    if cup:
        bpy.ops.mesh.primitive_cube_add()
        obj = bpy.context.object
        bm = bmesh.new()
        bm.from_mesh(obj.data)
        bm.faces.remove(max(bm.faces, key=lambda face: face.calc_center_median().z))
        bm.to_mesh(obj.data)
        bm.free()
    else:
        bpy.ops.mesh.primitive_ico_sphere_add(subdivisions=2)
        obj = bpy.context.object
    solid = obj.modifiers.new("Wall thickness", 'SOLIDIFY')
    solid.thickness = 0.3
    apply(obj, solid)
    apply(obj, volume(obj, 0.4))
    assert ".blendphys_tet_ab" in obj.data.attributes
    if cup:
        check_groups(obj)
    else:
        check_groups(obj, (f.index for f in obj.data.polygons if f.center.length < 0.85))

for method in ('CONFORM', 'RADIAL'):
    bpy.ops.mesh.primitive_cube_add()
    obj = bpy.context.object
    mod = volume(obj, 0.75)
    mod.allow_surface_modifications = True
    mod.method = method
    apply(obj, mod)
    boundary = {i for face in obj.data.polygons for i in face.vertices}
    assert 8 < len(boundary) < len(obj.data.vertices)
    check_groups(obj)

# Radial fills each convex island separately, even when one sits inside another.
obj = nested(cube, [(1, origin, False), (0.5, origin, False)])
mod = volume(obj)
mod.method = 'RADIAL'
apply(obj, mod)
assert {wall.value for wall in obj.data.attributes["wall"].data} == {0, 1}
check_groups(obj)

# Read the actual faceted wall volumes at the Remesh output before adding Tetrahedralize.
if bpy.app.build_options.mod_remesh:
    bpy.ops.mesh.primitive_ico_sphere_add(subdivisions=2)
    obj = bpy.context.object
    solid = obj.modifiers.new("Wall thickness", 'SOLIDIFY')
    solid.thickness = 0.3
    remesh = obj.modifiers.new("Uniform surface", 'REMESH')
    remesh.mode = 'UNIFORM_TRIANGLES'
    remesh.target_edge_length = 0.3
    outer, inner = map(abs, wall_volumes(evaluated(obj)))
    mod = volume(obj, 0.4)
    stack_probes = [(origin, False), ((0.82, 0.05, 0), True)]
    check_shell(obj, [outer, -inner], stack_probes)
    mod.use_symmetry_axis = (True, False, False)
    mesh = evaluated(obj)
    walls = wall_volumes(mesh)
    assert len(walls) == 2 and walls[0] > 0 > walls[1]
    # Symmetry mirrors the positive side of the remeshed input.
    np.testing.assert_allclose(walls, [outer, -inner], rtol=0.03)
    check_shell(obj, walls, stack_probes + [((-0.82, 0.05, 0), True)])
    points = {tuple(v.co) for v in mesh.vertices}
    assert all((-x, y, z) in points for x, y, z in points)
    apply(obj, solid)
    apply(obj, remesh)
    apply(obj, mod)
    check_groups(obj, (f.index for f in obj.data.polygons if f.center.length < 0.85))
print("Verified closed shell volumes and applied shell vertex groups")
