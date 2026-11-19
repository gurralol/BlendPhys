# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Hang a 1 cm tet cube from a moving bone and compare it to the armature-only pose."""

import os
import tempfile

import bpy
import numpy as np


def points(obj):
    evaluated = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
    return np.array([tuple(evaluated.matrix_world @ v.co) for v in evaluated.data.vertices])


bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
scene.render.fps = 60
bpy.ops.mesh.primitive_cube_add(size=0.01, location=(0, 0, 0.04))
cube = bpy.context.object
volume = cube.modifiers.new("Conform", 'TETRAHEDRALIZE')
volume.target_size = 0.005
bpy.ops.object.modifier_apply(modifier=volume.name)
rest = points(cube)
top = np.isclose(rest[:, 2], rest[:, 2].max())
bottom = np.isclose(rest[:, 2], rest[:, 2].min())
pins = cube.vertex_groups.new(name="Attachments")
pins.add(np.flatnonzero(top).tolist(), 0.25, 'REPLACE')
pins.add(np.flatnonzero(bottom).tolist(), 0.0, 'REPLACE')

bpy.ops.object.armature_add()
rig = bpy.context.object
bone = rig.pose.bones[0]
weights = cube.vertex_groups.new(name=bone.name)
weights.add(list(range(len(rest))), 1.0, 'REPLACE')
armature = cube.modifiers.new("Rig", 'ARMATURE')
armature.object = rig
for frame, x in [(1, 0.0), (4, 0.0), (8, 0.004), (12, -0.002), (16, 0.0)]:
    bone.location.x = x
    bone.keyframe_insert(data_path="location", frame=frame)
    cube.location.y = x * 0.5
    cube.keyframe_insert(data_path="location", frame=frame)

reference = cube.copy()
scene.collection.objects.link(reference)
body = cube.modifiers.new("Simulation", 'TETRAHEDRAL_SOFT_BODY')
assert body.pin_vertex_group == ""
body.pin_vertex_group = pins.name
assert body.pin_vertex_group == pins.name
scene.frame_set(1)
np.testing.assert_allclose(points(cube), rest, atol=1e-8)

states = {}
for frame in range(2, 17):
    scene.frame_set(frame)
    simulated, target = points(cube), points(reference)
    assert np.isfinite(simulated).all()
    np.testing.assert_array_equal(simulated[top], target[top])
    states[frame] = simulated
    if frame == 4:
        assert (target[bottom, 2] - simulated[bottom, 2]).mean() > 1e-5
    if frame == 8:
        assert (target[top, 0] - rest[top, 0]).mean() > 0.0039
        # The bone pulls the free end through the tetrahedral material.
        assert (simulated[bottom, 0] - rest[bottom, 0]).mean() > 0.0005
        assert np.max(abs(simulated[bottom, 0] - target[bottom, 0])) > 1e-5

scene.frame_set(7)
np.testing.assert_allclose(points(cube), states[7], atol=1e-8)
scene.frame_set(7, subframe=0.5)
np.testing.assert_array_equal(points(cube)[top], points(reference)[top])
scene.frame_set(8)
np.testing.assert_allclose(points(cube), states[8], atol=1e-8)
scene.frame_set(13)
np.testing.assert_allclose(points(cube), states[13], atol=1e-8)
bone.location.x += 0.001
np.testing.assert_array_equal(points(cube)[top], points(reference)[top])
assert np.max(abs(points(cube)[bottom] - states[13][bottom])) > 1e-5

# Even when the floor is above the entire mesh, target positions take precedence.
scene.frame_set(1)
pins.add(list(range(len(rest))), 1.0, 'REPLACE')
body.floor_height = 0.06
scene.frame_set(8)
np.testing.assert_array_equal(points(cube), points(reference))

with tempfile.TemporaryDirectory() as temp:
    path = os.path.join(temp, "pins.blend")
    scene.frame_set(1)
    name = cube.name
    bpy.ops.wm.save_as_mainfile(filepath=path)
    bpy.ops.wm.open_mainfile(filepath=path)
    cube = bpy.data.objects[name]
    body = cube.modifiers["Simulation"]
    assert body.pin_vertex_group == "Attachments"
    bpy.context.scene.frame_set(6)
    assert points(cube)[:, 2].max() < body.floor_height
    body.pin_vertex_group = ""
    assert points(cube)[:, 2].min() >= body.floor_height - 1e-8

# With a live Tetrahedralize above the solver, use the group's evaluated weights, including
# newly generated boundary vertices. The pinned underside can extend through the floor.
bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
bpy.ops.mesh.primitive_cube_add(size=0.01, location=(0, 0, 0.04))
cube = bpy.context.object
pins = cube.vertex_groups.new(name="Underside")
pins.add([v.index for v in cube.data.vertices if v.co.z < 0.0], 1.0, 'REPLACE')
volume = cube.modifiers.new("Conform", 'TETRAHEDRALIZE')
volume.target_size = 0.005
rest = points(cube)
mesh = cube.evaluated_get(bpy.context.evaluated_depsgraph_get()).data
mask = np.array([any(g.group == pins.index and g.weight > 0.0 for g in v.groups) for v in mesh.vertices])
assert 4 < mask.sum() < len(rest)
body = cube.modifiers.new("Simulation", 'TETRAHEDRAL_SOFT_BODY')
body.pin_vertex_group = pins.name
body.floor_height = rest[~mask, 2].min() + 0.0005
scene.frame_set(1)
scene.frame_set(2)
simulated = points(cube)
np.testing.assert_array_equal(simulated[mask], rest[mask])
assert simulated[mask, 2].min() < body.floor_height
assert simulated[~mask, 2].min() >= body.floor_height - 1e-8
