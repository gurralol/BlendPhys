# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Live and baked viewport evaluation of an editable tetrahedral body."""

import bpy
import numpy as np


def mesh_state(obj):
    mesh = obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data
    points = np.empty(len(mesh.vertices) * 3, dtype=np.float32)
    mesh.vertices.foreach_get("co", points)
    edges = np.empty(len(mesh.edges) * 2, dtype=np.int32)
    mesh.edges.foreach_get("vertices", edges)
    return points.reshape(-1, 3), edges


def check_reused(obj):
    mods = obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).modifiers
    assert all(mods[name].execution_time == 0.0 for name in ("Surface", "Volume")), [
        (m.name, m.execution_time) for m in mods]


bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
scene.physics_frame_end = 8
bpy.ops.mesh.primitive_cube_add(size=0.1)
live = bpy.context.object
surface = live.modifiers.new("Surface", 'REMESH')
surface.mode = 'UNIFORM_TRIANGLES'
surface.target_edge_length = 0.02
volume = live.modifiers.new("Volume", 'TETRAHEDRALIZE')
volume.target_size = 0.025
applied = live.copy()
applied.data = live.data.copy()
scene.collection.objects.link(applied)
for name in ("Surface", "Volume"):
    with bpy.context.temp_override(object=applied):
        bpy.ops.object.modifier_apply(modifier=name)
for obj in (live, applied):
    body = obj.modifiers.new("Soft body", 'TETRAHEDRAL_SOFT_BODY')
    body.use_floor = False
    body.use_collision = False

recorded = {}
for frame in range(1, 9):
    scene.frame_set(frame)
    coords, edges = mesh_state(live)
    reference, reference_edges = mesh_state(applied)
    np.testing.assert_array_equal(edges, reference_edges)
    np.testing.assert_allclose(coords, reference, rtol=0, atol=1e-6)
    recorded[frame] = coords
    if frame > 2:
        check_reused(live)
assert recorded[8][:, 2].mean() < recorded[1][:, 2].mean()

cache = scene.physics_groups[0].point_cache
with bpy.context.temp_override(point_cache=cache):
    bpy.ops.ptcache.bake(bake=True)
assert cache.is_baked
for frame in (1, 5, 3, 8):
    scene.frame_set(frame)
    np.testing.assert_array_equal(mesh_state(live)[0], recorded[frame])
    if frame != 1:
        check_reused(live)
# Changing topology must invalidate the input even when the point cache is locked.
volume.target_size = 0.012
scene.frame_set(5)
assert cache.is_baked and len(mesh_state(live)[0]) != len(recorded[5])
volume.target_size = 0.025
scene.frame_set(3)
np.testing.assert_array_equal(mesh_state(live)[0], recorded[3])
with bpy.context.temp_override(point_cache=cache):
    bpy.ops.ptcache.free_bake()

scene.frame_set(1)
volume.target_size = 0.012
bpy.context.view_layer.update()
points, _ = mesh_state(live)
assert len(points) > len(recorded[1])
for vert in live.data.vertices:
    vert.co.x += 0.2
live.data.update()
bpy.context.view_layer.update()
assert mesh_state(live)[0][:, 0].min() > 0.14
surface.show_viewport = False
bpy.context.view_layer.update()
without_surface, _ = mesh_state(live)
surface.show_viewport = True
bpy.context.view_layer.update()
restored, _ = mesh_state(live)
assert without_surface.shape != restored.shape or not np.array_equal(without_surface, restored)

# Before simulation starts, an ordinary object is an independent reference for the
# animated stack. Moving Smooth between the two generators must shorten the checkpoint.
scene.physics_frame_end = 22
scene.physics_frame_start = 20
smooth = live.modifiers.new("Animated smooth", 'SMOOTH')
with bpy.context.temp_override(object=live):
    bpy.ops.object.modifier_move_to_index(modifier=smooth.name, index=1)
for frame, factor in ((1, 0.0), (6, 0.9)):
    smooth.factor = factor
    smooth.keyframe_insert("factor", frame=frame)
control = live.copy()
control.data = live.data.copy()
scene.collection.objects.link(control)
control.modifiers.remove(control.modifiers["Soft body"])
for frame in (1, 2, 4, 6):
    scene.frame_set(frame)
    coords, edges = mesh_state(live)
    reference, reference_edges = mesh_state(control)
    np.testing.assert_array_equal(edges, reference_edges)
    np.testing.assert_array_equal(coords, reference)
    if frame > 1:
        mods = live.evaluated_get(bpy.context.evaluated_depsgraph_get()).modifiers
        assert mods["Surface"].execution_time == 0
        assert mods["Volume"].execution_time > 0

# A Cast driven by another object's transform stays live after the cached prefix.
target = bpy.data.objects.new("Cast center", None)
scene.collection.objects.link(target)
for frame, x in ((1, 0.15), (6, 0.35)):
    target.location.x = x
    target.keyframe_insert("location", frame=frame)
for obj in (live, control):
    cast = obj.modifiers.new("Follow target", 'CAST')
    cast.object = target
    cast.factor = 0.6
    with bpy.context.temp_override(object=obj):
        bpy.ops.object.modifier_move_to_index(modifier=cast.name, index=1)
for frame in (1, 3, 6):
    scene.frame_set(frame)
    coords, edges = mesh_state(live)
    reference, reference_edges = mesh_state(control)
    np.testing.assert_array_equal(coords, reference)
    np.testing.assert_array_equal(edges, reference_edges)
    if frame > 1:
        mods = live.evaluated_get(bpy.context.evaluated_depsgraph_get()).modifiers
        assert mods["Surface"].execution_time == 0

# A leading deform-only prefix must preserve weights and writable downstream positions.
bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.mesh.primitive_cube_add(size=0.1)
obj = bpy.context.object
volume = obj.modifiers.new("Volume", 'TETRAHEDRALIZE')
volume.target_size = 0.025
bpy.ops.object.modifier_apply(modifier=volume.name)
held = obj.vertex_groups.new(name="Held")
held.add(range(len(obj.data.vertices)), 1.0, 'REPLACE')
obj.modifiers.new("Relax", 'SMOOTH')
body = obj.modifiers.new("Body", 'TETRAHEDRAL_SOFT_BODY')
body.pin_groups.new().vertex_group = held.name
body.use_floor = False
body.use_collision = False
bpy.context.scene.frame_set(1)
rest, _ = mesh_state(obj)
for frame in (2, 3):
    bpy.context.scene.frame_set(frame)
    evaluated = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
    assert evaluated.modifiers["Relax"].execution_time == 0
    assert all(v.groups[0].weight == 1 for v in evaluated.data.vertices)
    np.testing.assert_allclose(mesh_state(obj)[0], rest, atol=1e-7)

# A Cast is outside the static tetrahedral checkpoint. A suffix change can
# reuse its graph input, but moving its target must refresh that input.
scene = bpy.context.scene
scene.physics_frame_end = 22
scene.physics_frame_start = 20
center = bpy.data.objects.new("Center", None)
scene.collection.objects.link(center)
center.location.x = 0.1
cast = obj.modifiers.new("Input", 'CAST')
cast.object = center
cast.factor = 0.8
obj.modifiers.move(len(obj.modifiers) - 1, 1)
suffix = obj.modifiers.new("Output", 'SMOOTH')
for frame, factor in ((1, 0), (2, 0.6)):
    suffix.factor = factor
    suffix.keyframe_insert("factor", frame=frame)
scene.frame_set(1)
base, _ = mesh_state(obj)
scene.frame_set(2)
smoothed, _ = mesh_state(obj)
assert not np.array_equal(smoothed, base)
evaluated = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
assert evaluated.modifiers["Input"].execution_time == 0
center.location.x = -0.1
bpy.context.view_layer.update()
moved, _ = mesh_state(obj)
assert not np.array_equal(moved, smoothed)
center.location.x = 0.1
scene.frame_set(1)
np.testing.assert_array_equal(mesh_state(obj)[0], base)
