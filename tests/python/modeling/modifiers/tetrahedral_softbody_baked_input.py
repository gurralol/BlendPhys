# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Bake a moving pad and use its recorded motion for cloth contact and an attachment."""

import bpy
import numpy as np
from bl_ui.properties_scene import physics_bake_warning


def points(obj, frame):
    bpy.context.scene.frame_set(frame)
    evaluated = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
    return np.array([tuple(evaluated.matrix_world @ v.co) for v in evaluated.data.vertices])


def cache_op(group, operator, **kwargs):
    with bpy.context.temp_override(point_cache=group.point_cache):
        return operator(**kwargs)


def bake(group):
    assert cache_op(group, bpy.ops.ptcache.bake, bake=True) == {'FINISHED'}
    assert group.point_cache.is_baked


def free(group):
    assert cache_op(group, bpy.ops.ptcache.free_bake) == {'FINISHED'}


bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
scene.physics_frame_end = 16
source = scene.physics_groups[0]
receiver = scene.physics_groups.new("Coat")
independent = scene.physics_groups.new("Separate")

bpy.ops.mesh.primitive_cube_add(size=0.1)
pad = bpy.context.object
pad.scale.z = 0.2
bpy.ops.object.transform_apply(location=False, scale=True)
pad.modifiers.new("Volume", 'TETRAHEDRALIZE').target_size = 0.02
bpy.ops.object.modifier_apply(modifier="Volume")
body = pad.modifiers.new("Pad", 'TETRAHEDRAL_SOFT_BODY')
pins = pad.vertex_groups.new(name="Held")
pins.add(range(len(pad.data.vertices)), 1.0, 'REPLACE')
body.pin_groups.new().vertex_group = pins.name
pad.shape_key_add(name="Basis")
lift = pad.shape_key_add(name="Lift")
for vertex in lift.data:
    vertex.co.z += 0.04
lift.value = 0.0
lift.keyframe_insert("value", frame=1)
lift.value = 1.0
lift.keyframe_insert("value", frame=12)
pad.keyframe_insert("location", frame=1)
pad.location.z = 0.015
pad.keyframe_insert("location", frame=12)

bpy.ops.mesh.primitive_grid_add(x_subdivisions=7, y_subdivisions=7, size=0.06,
                                location=(0, 0, 0.025))
coat = bpy.context.object
coat.modifiers.new("Coat", 'CLOTH')
receiver.assign(coat)
bpy.ops.mesh.primitive_grid_add(x_subdivisions=3, y_subdivisions=3, size=0.02,
                                location=(0, 0, -0.013))
tag = bpy.context.object
cloth = tag.modifiers.new("Tag", 'CLOTH')
receiver.assign(tag)
held = tag.vertex_groups.new(name="Seam")
held.add(range(len(tag.data.vertices)), 1.0, 'REPLACE')
attachment = cloth.attachments.new()
attachment.vertex_group = held.name
attachment.target = pad
attachment.max_distance = 0.01
cloth.collision_settings.use_collision = False

bake(source)
expected = {f: points(pad, f) for f in (1, 8, 16)}
assert expected[16][:, 2].max() > expected[1][:, 2].max() + 0.035
pad.data.shape_keys.animation_data_clear()
lift.value = 0.0
receiver.baked_source = source

try:
    source.baked_source = receiver
except RuntimeError as error:
    assert "Circular" in str(error)
assert source.baked_source is None

receiver.override_frame_range = True
receiver.point_cache.frame_end = 17
assert physics_bake_warning(receiver) and physics_bake_warning(independent) is None
try:
    bake(receiver)
except RuntimeError as error:
    assert "missing frame 17" in str(error)
else:
    raise AssertionError("A bake with a missing source frame was accepted")
receiver.point_cache.frame_end = 16
assert physics_bake_warning(receiver) is None
bake(receiver)
assert points(coat, 16)[:, 2].min() >= expected[16][:, 2].max() - 0.003
assert points(tag, 16)[:, 2].mean() > points(tag, 1)[:, 2].mean() + 0.03
recorded_coat = points(coat, 16)
source.enabled = False
assert physics_bake_warning(receiver)
assert points(pad, 16)[:, 2].max() < expected[16][:, 2].max() - 0.03
np.testing.assert_array_equal(points(coat, 16), recorded_coat)
free(receiver)
# Without the pad's recording the live coat falls through its former contact surface.
assert points(coat, 16)[:, 2].min() < recorded_coat[:, 2].min() - 0.01
assert source.point_cache.is_baked and receiver.baked_source == source
source.enabled = True
for frame in range(1, 17):
    scene.frame_set(frame)
assert points(coat, 16)[:, 2].min() >= expected[16][:, 2].max() - 0.003
for frame, recorded in expected.items():
    np.testing.assert_array_equal(points(pad, frame), recorded)
# Changing the object's transform after baking must not move its recorded collision surface.
pad.animation_data_clear()
pad.location.x = 2.0
bake(receiver)
assert points(coat, 16)[:, 2].min() >= expected[16][:, 2].max() - 0.003
free(source)
assert physics_bake_warning(receiver)
assert receiver.needs_rebake and not independent.needs_rebake
bake(source)
assert receiver.needs_rebake
free(receiver)
pad.location.x = 0.0
bake(receiver)
assert not receiver.needs_rebake

# A partial source update also invalidates dependent bakes, leaving other groups alone.
pad.location.x = 2.0  # Restore the transform used by the source bake.
scene.frame_set(9)
assert cache_op(source, bpy.ops.ptcache.bake, bake=True, from_current_frame=True) == {'FINISHED'}
assert source.point_cache.is_baked and receiver.point_cache.is_baked
assert receiver.needs_rebake and not independent.needs_rebake
assert receiver.invalidation_reason == "Input motion changed"
try:
    cache_op(receiver, bpy.ops.ptcache.bake, bake=True, from_current_frame=True)
except RuntimeError as error:
    assert "Input motion changed" in str(error)
else:
    raise AssertionError("A stale input was accepted for partial baking")
