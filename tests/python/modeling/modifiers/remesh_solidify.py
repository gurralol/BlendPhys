# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Closed walls, painted thickness and local offset limiting in both modifier orders."""

from collections import defaultdict
from math import isclose

import bpy
from mathutils import Vector
from mathutils.bvhtree import BVHTree


def evaluated(obj):
    return obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data


def remesh(obj, size):
    mod = obj.modifiers.new("Uniform Triangles", 'REMESH')
    mod.mode = 'UNIFORM_TRIANGLES'
    mod.target_edge_length = size
    return mod


def solidify(obj, thickness):
    mod = obj.modifiers.new("Thickness", 'SOLIDIFY')
    mod.thickness = thickness
    assert mod.use_prevent_self_intersections
    return mod


def shell_geometry(mesh):
    mesh.calc_loop_triangles()
    verts = [v.co.copy() for v in mesh.vertices]
    tris = [tuple(t.vertices) for t in mesh.loop_triangles]
    roots = list(range(len(verts)))

    def root(i):
        while i != roots[i]:
            roots[i] = roots[roots[i]]
            i = roots[i]
        return i

    uses = defaultdict(list)
    for a, b, c in tris:
        roots[root(b)] = root(a)
        roots[root(c)] = root(a)
        for i, j in ((a, b), (b, c), (c, a)):
            uses[min(i, j), max(i, j)].append(i < j)
    assert all(sorted(pair) == [False, True] for pair in uses.values())
    volumes = defaultdict(float)
    for a, b, c in tris:
        origin = verts[root(a)]
        volumes[root(a)] += (verts[a] - origin).dot((verts[b] - origin).cross(verts[c] - origin)) / 6
    tree = BVHTree.FromPolygons(verts, tris, all_triangles=True)
    hits = [(i, j) for i, j in tree.overlap(tree) if i < j and set(tris[i]).isdisjoint(tris[j])]
    return sorted(volumes.values()), hits


bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.mesh.primitive_ico_sphere_add(subdivisions=3)
obj = bpy.context.object
solid = solidify(obj, 0.1)
mod = remesh(obj, 0.25)
for thickness in (0.01, 0.03, 0.1):
    solid.thickness = thickness
    for minimum in (0.0, 0.1):
        mod.min_edge_length = minimum
        mesh = evaluated(obj)
        volumes, hits = shell_geometry(mesh)
        inner, outer = volumes
        assert not hits and inner < 0 < outer and abs(inner) < outer
        assert ".remesh_source_wall" not in mesh.attributes
        # A ray from the center must exit the cavity before leaving the material.
        direction = Vector((0.71, 0.25, 0.39)).normalized()
        tree = BVHTree.FromPolygons([v.co for v in mesh.vertices], [p.vertices[:] for p in mesh.polygons])
        first, normal, _, _ = tree.ray_cast((0, 0, 0), direction)
        assert first is not None and normal.dot(direction) < 0
        second, normal, _, gap = tree.ray_cast(first + 1e-5 * direction, direction)
        assert second is not None and normal.dot(direction) > 0 and gap > 0

# These islands are closer than the normal seam-weld tolerance. Paint the facing walls
# differently to catch weight transfer across the gap, including on newly split vertices.
bpy.ops.mesh.primitive_cube_add()
obj = bpy.context.object
bpy.ops.mesh.primitive_cube_add(location=(2.00001, 0, 0))
other = bpy.context.object
bpy.ops.object.select_all(action='DESELECT')
obj.select_set(True)
other.select_set(True)
bpy.context.view_layer.objects.active = obj
bpy.ops.object.join()
group = obj.vertex_groups.new(name="Thickness")
for v in obj.data.vertices:
    group.add([v.index], 0.25 if v.co.x <= 1 else 0.875, 'REPLACE')
remesh(obj, 0.4)
mesh = evaluated(obj)
volumes, hits = shell_geometry(mesh)
assert not hits and len(volumes) == 2 and all(isclose(v, 8, rel_tol=1e-5) for v in volumes)
for v in mesh.vertices:
    assert isclose(v.groups[0].weight, 0.25 if v.co.x <= 1 else 0.875, abs_tol=1e-6)

# Two outward-moving walls share the available clearance, even when both layers move.
solid = solidify(obj, 0.1)
solid.offset = 0
volumes, hits = shell_geometry(evaluated(obj))
assert not hits and len(volumes) == 4 and volumes[1] < 0 < volumes[2]

# The third wall surrounds a separate solid inside the cavity.
bpy.ops.mesh.primitive_cube_add(size=3)
obj = bpy.context.object
for side in (2, 1):
    bpy.ops.mesh.primitive_cube_add(size=side)
    obj.select_set(True)
    bpy.context.view_layer.objects.active = obj
    bpy.ops.object.join()
remesh(obj, 0.5)
volumes, hits = shell_geometry(evaluated(obj))
assert not hits and len(volumes) == 3
assert all(isclose(v, expected, rel_tol=1e-5) for v, expected in zip(volumes, (-8, 1, 27)))

for wedge in (False, True):
    bpy.ops.mesh.primitive_cube_add()
    obj = bpy.context.object
    if wedge:
        for v in obj.data.vertices:
            v.co.z *= 0.04 + 0.22 * (1 + v.co.x)
        obj.data.update()
    remesh(obj, 0.2)
    before = len(evaluated(obj).vertices)
    solid = solidify(obj, 0.18)
    for mode in ('EXTRUDE', 'NON_MANIFOLD'):
        solid.solidify_mode = mode
        for thickness in (0.18, -0.18):
            solid.thickness = thickness
            solid.use_prevent_self_intersections = False
            raw = evaluated(obj)
            targets = [v.co.copy() for v in raw.vertices]
            if thickness > 0 and mode == 'EXTRUDE':
                assert shell_geometry(raw)[1], "Fixture must exercise an offset collision"
            solid.use_prevent_self_intersections = True
            mesh = evaluated(obj)
            assert len(mesh.vertices) == 2 * before
            (inner, outer), hits = shell_geometry(mesh)
            assert inner < 0 < outer and not hits, (wedge, mode, thickness, hits[:5])
            if mode == 'EXTRUDE' and thickness > 0:
                # The original wall is stationary. Check the moving wall itself retains full
                # displacement on well-separated triangles and reduces it near the collision.
                moved = [i for i in range(before) if (targets[i] - targets[i + before]).length > 0.1]
                exact = [all((mesh.vertices[j].co - targets[j]).length < 1e-6
                             for j in (i, i + before)) for i in moved]
                assert any(exact) and not all(exact)

# The evaluated and applied remesher must carry a continuous paint gradient, including
# zero influence. Solidify's inversion and factor operate on those interpolated weights.
for apply in (False, True):
    bpy.ops.mesh.primitive_cube_add()
    obj = bpy.context.object
    group = obj.vertex_groups.new(name="Thickness")
    for v in obj.data.vertices:
        group.add([v.index], (v.co.x + 1) / 2, 'REPLACE')
    mod = remesh(obj, 0.35)
    if apply:
        bpy.ops.object.modifier_apply(modifier=mod.name)
        group = obj.vertex_groups["Thickness"]
    mesh = evaluated(obj)
    points = [v.co.copy() for v in mesh.vertices]
    weights = [next((g.weight for g in v.groups if g.group == group.index), 0.0) for v in mesh.vertices]
    assert max(abs(w - (p.x + 1) / 2) for w, p in zip(weights, points)) < 1e-5
    solid = solidify(obj, 0.02)
    solid.vertex_group = group.name
    for invert, factor in ((False, 0), (True, 0.2)):
        solid.invert_vertex_group = invert
        solid.thickness_vertex_group = factor
        verts = evaluated(obj).vertices
        assert len(verts) == 2 * len(points)
        for i, w in enumerate(weights):
            expected = 0.02 * (factor + (1 - factor) * (1 - w if invert else w))
            assert abs((verts[i].co - verts[i + len(points)].co).length - expected) < 1e-5

print("Verified closed Remesh and Solidify stacks and painted thickness")
