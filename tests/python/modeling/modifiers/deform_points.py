# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Deform Points volume and surface bindings, including live vertex group influence."""

from pathlib import Path
from tempfile import TemporaryDirectory

import bpy
from mathutils import Matrix, Vector


def mesh_object(name, points, faces=(), edges=()):
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(points, edges, faces)
    obj = bpy.data.objects.new(name, mesh)
    bpy.context.collection.objects.link(obj)
    return obj


def world_points(obj):
    evaluated = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
    return [evaluated.matrix_world @ vertex.co for vertex in evaluated.data.vertices]


def check_points(obj, expected):
    actual = world_points(obj)
    assert len(actual) == len(expected)
    for index, (a, b) in enumerate(zip(actual, expected)):
        assert (a - b).length < 2e-6, (index, a, b)


# Two independently deformable tetrahedra, stored like an applied Conform target.
unit_tet = [Vector(p) for p in ((0, 0, 0), (1, 0, 0), (0, 1, 0), (0, 0, 1))]
second_origin = Vector((1.125, 1.125, 0))
cage_rest = unit_tet + [p + second_origin for p in unit_tet]
faces = [(base + a, base + b, base + c) for base in (0, 4)
         for a, b, c in ((0, 2, 1), (0, 1, 3), (0, 3, 2), (1, 2, 3))]
target = mesh_object("Target", cage_rest, faces)
for name, pairs in ((".blendphys_tet_ab", [(0, 1), (4, 5)]), (".blendphys_tet_cd", [(2, 3), (6, 7)])):
    attr = target.data.attributes.new(name, 'INT32_2D', 'EDGE')
    for i, row in enumerate(attr.data):
        row.value = pairs[i] if i < 2 else (-1, -1)
target.location = (1.2, -0.5, 0.3)
target.scale = (-0.04, 0.01, 0.02)

# In target coordinates. Point 1 is inside the first bounding box but closer to the second
# tetrahedron. Point 2 is closer to the second in local units and to the first in world units.
rest = [Vector(p) for p in ((0.25, 0.25, 0.25), (0.99, 0.99, 0.10), (0.80, 1.10, 0.05),
                            (-2, -1, -3), (3, 2.5, 1))]
owners = (0, 1, 0, 0, 1)
source = mesh_object("Follower", rest)
source.location = (1.3, -0.7, 0.6)
source.rotation_euler.z = 0.4
bpy.context.view_layer.update()
target_to_source = source.matrix_world.inverted() @ target.matrix_world
for vertex, p in zip(source.data.vertices, rest):
    vertex.co = target_to_source @ p
source.data.update()
bpy.context.view_layer.objects.active = source
mod = source.modifiers.new("Follow", 'DEFORM_POINTS')
assert mod.strength == 1.0
mod.target = target
group = source.vertex_groups.new(name="Influence")
mod.vertex_group = group.name
rest_world = world_points(source)
assert bpy.ops.object.deform_points_bind(modifier=mod.name) == {'FINISHED'} and mod.is_bound
mod.vertex_group = ""
check_points(source, rest_world)

# Apply a different affine deformation to each cell, including rotation, shear and translation.
transforms = (Matrix(((1, 0.3, 0, 0.5), (0, 1, 0, 0.2), (0, 0, 1.2, -0.2), (0, 0, 0, 1))),
              Matrix(((0, -1, 0, 2), (1, 0, 0, 0.7), (0, 0, 1, 1), (0, 0, 0, 1))))
for i, vertex in enumerate(target.data.vertices):
    vertex.co = transforms[i // 4] @ cage_rest[i]
target.data.update()
target.rotation_euler.y = 0.2
bpy.context.view_layer.update()
follow = [target.matrix_world @ transforms[cell] @ p for cell, p in zip(owners, rest)]
check_points(source, follow)

# The group was empty at bind time. Painting, selecting and clearing it must all work live.
mod.vertex_group = group.name
check_points(source, rest_world)
weights = [0, 1, 0.25, 0.5, 0]
for i in range(4):  # Last vertex stays unassigned.
    group.add([i], weights[i], 'REPLACE')

# The unweighted endpoint is the current upstream geometry, including shape keys.
source.shape_key_add(name="Basis")
key = source.shape_key_add(name="Upstream")
offset = Vector((0.01, 0.02, -0.03))
for vertex in key.data:
    vertex.co += offset
key.value = 1.0
incoming = [p + source.matrix_world.to_3x3() @ offset for p in rest_world]
expected = [a.lerp(b, w) for a, b, w in zip(incoming, follow, weights)]
check_points(source, expected)

# Strength multiplies the vertex group weight, or acts alone without a group.
mod.strength = 0.5
check_points(source, [a.lerp(b, w * 0.5) for a, b, w in zip(incoming, follow, weights)])
mod.vertex_group = ""
check_points(source, [a.lerp(b, 0.5) for a, b in zip(incoming, follow)])
mod.strength = 0.0
check_points(source, incoming)
mod.vertex_group = group.name
mod.strength = 0.8
saved = [a.lerp(b, w * 0.8) for a, b, w in zip(incoming, follow, weights)]
check_points(source, saved)

with TemporaryDirectory() as directory:
    path = str(Path(directory) / "weighted-exterior.blend")
    bpy.ops.wm.save_as_mainfile(filepath=path)
    bpy.ops.wm.open_mainfile(filepath=path)
    source = bpy.data.objects["Follower"]
    mod = source.modifiers["Follow"]
    assert mod.is_bound and mod.vertex_group == "Influence"
    assert abs(mod.strength - 0.8) < 1e-6
    check_points(source, saved)
    mod.strength = 1.0
    check_points(source, expected)
    mod.vertex_group = ""
    check_points(source, follow)
    assert bpy.ops.object.deform_points_bind(modifier=mod.name) == {'FINISHED'} and not mod.is_bound
    check_points(source, incoming)

    # Rebind with the entire follower clear of the target, then move the target as an object.
    source.location.z += 0.5
    detached = world_points(source)
    assert bpy.ops.object.deform_points_bind(modifier=mod.name) == {'FINISHED'} and mod.is_bound
    check_points(source, detached)
    shift = Vector((0.3, -0.1, 0.4))
    mod.target.location += shift
    check_points(source, [p + shift for p in detached])


# An open, two-quad hinge driven by a shape key. One panel stays flat while the other
# rotates 90 degrees. Include points above, below, on, and beyond the bending panel.
hinge = mesh_object("Hinge", [(-1, -1, 0), (0, -1, 0), (1, -1, 0),
                              (-1, 1, 0), (0, 1, 0), (1, 1, 0)],
                    [(0, 1, 4, 3), (1, 2, 5, 4)])
hinge.location = (0.7, 0.3, 0.5)
hinge.rotation_euler.z = 0.3
hinge.scale = (-1.0, 0.5, 0.75)
hinge.shape_key_add(name="Basis")
bend = hinge.shape_key_add(name="Bend")
for key_vert in bend.data:
    if key_vert.co.x < 0:
        key_vert.co = (0, key_vert.co.y, -key_vert.co.x)
bend.value = 0.0
local = [Vector(p) for p in ((-0.5, -0.2, 0.25), (-0.6, 0.3, -0.2), (-1.3, 0.4, 0.1),
                             (-0.3, 0.2, 0), (0.3, -0.5, 0.1))]
bpy.context.view_layer.update()
rest = [hinge.matrix_world @ p for p in local]
follower = mesh_object("Surface Follower", rest)
bpy.context.view_layer.objects.active = follower
surface = follower.modifiers.new("Surface Follow", 'DEFORM_POINTS')
surface.target = hinge
assert bpy.ops.object.deform_points_bind(modifier=surface.name) == {'FINISHED'} and surface.is_bound
check_points(follower, rest)
bend.value = 1.0
full = [hinge.matrix_world @ (Vector((p.z, p.y, -p.x)) if p.x < 0 else p) for p in local]
check_points(follower, full)
mask = follower.vertex_groups.new(name="Surface Influence")
weights = (1.0, 0.5, 0.25, 0.0, 0.0)
for i, weight in enumerate(weights[:3]):
    mask.add([i], weight, 'REPLACE')
surface.vertex_group = mask.name
expected = [p.lerp(q, w) for p, q, w in zip(rest, full, weights)]
check_points(follower, expected)

with TemporaryDirectory() as directory:
    path = str(Path(directory) / "surface-binding.blend")
    bpy.ops.wm.save_as_mainfile(filepath=path)
    bpy.ops.wm.open_mainfile(filepath=path)
    follower = bpy.data.objects["Surface Follower"]
    surface = follower.modifiers["Surface Follow"]
    assert surface.is_bound and surface.vertex_group == "Surface Influence"
    check_points(follower, expected)
    # Changing the evaluated topology invalidates the binding safely.
    triangulate = surface.target.modifiers.new("Triangulate", 'TRIANGULATE')
    check_points(follower, rest)
    surface.target.modifiers.remove(triangulate)
    check_points(follower, expected)

# Loose elements can be the nearest geometry, even on a mesh that also has faces.
mixed = mesh_object("Mixed", [(0, 0, 0), (1, 0, 0), (0, 1, 0),
                              (4, 0, 0), (6, 0, 0), (9, 0, 0)],
                    faces=[(0, 1, 2)], edges=[(3, 4)])
probe = mesh_object("Loose Probe", [(4.5, 0.1, 0), (9.2, 0.1, 0)])
bpy.context.view_layer.objects.active = probe
loose = probe.modifiers.new("Follow", 'DEFORM_POINTS')
loose.target = mixed
assert bpy.ops.object.deform_points_bind(modifier=loose.name) == {'FINISHED'} and loose.is_bound
mixed.data.vertices[4].co.y += 2.0
mixed.data.vertices[5].co.z += 1.0
mixed.data.update()
check_points(probe, [Vector((4.5, 0.6, 0)), Vector((9.2, 0.1, 1))])
