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
pins.add(np.flatnonzero(top).tolist(), 1.0, 'REPLACE')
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
body.use_floor = True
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
# newly generated boundary vertices. The pinned underside can extend through the floor. The
# new points up the sides get weights between zero and one, and hold only partly.
bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
bpy.ops.mesh.primitive_cube_add(size=0.01, location=(0, 0, 0.04))
cube = bpy.context.object
pins = cube.vertex_groups.new(name="Underside")
pins.add([v.index for v in cube.data.vertices if v.co.z < 0.0], 1.0, 'REPLACE')
volume = cube.modifiers.new("Conform", 'TETRAHEDRALIZE')
volume.allow_surface_modifications = True
volume.target_size = 0.005
rest = points(cube)
mesh = cube.evaluated_get(bpy.context.evaluated_depsgraph_get()).data
weight = np.array([next((g.weight for g in v.groups if g.group == pins.index), 0.0)
                   for v in mesh.vertices])
mask = weight > 0.0
# Interpolation can land a rounding step below one, which still pins exactly.
full = weight > 1.0 - 1e-6
partial = mask & ~full
assert 4 < full.sum() and partial.sum() > 0 and mask.sum() < len(rest)
body = cube.modifiers.new("Simulation", 'TETRAHEDRAL_SOFT_BODY')
body.pin_vertex_group = pins.name
body.use_floor = True
body.floor_height = rest[~mask, 2].min() + 0.0005
scene.frame_set(1)
scene.frame_set(2)
simulated = points(cube)
assert np.isfinite(simulated).all()
np.testing.assert_array_equal(simulated[full], rest[full])
assert simulated[full, 2].min() < body.floor_height
assert simulated[~mask, 2].min() >= body.floor_height - 1e-8
assert np.any(simulated[partial] != rest[partial])


# Two disconnected islands distinguish permanent attachment from an independently
# animated attachment without their material constraints pulling on each other.
bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
scene.render.fps = 60
islands = []
for x in (-0.02, 0.02):
    bpy.ops.mesh.primitive_cube_add(size=0.01, location=(x, 0, 0.1))
    islands.append(bpy.context.object)
for obj in islands:
    obj.select_set(True)
bpy.context.view_layer.objects.active = islands[0]
bpy.ops.object.join()
cube = bpy.context.object
volume = cube.modifiers.new("Conform", 'TETRAHEDRALIZE')
volume.target_size = 0.005
bpy.ops.object.modifier_apply(modifier=volume.name)
rest = points(cube)
left = rest[:, 0] < 0
right = ~left
permanent = cube.vertex_groups.new(name="Permanent")
permanent.add(np.flatnonzero(left).tolist(), 1.0, 'REPLACE')
temporary = cube.vertex_groups.new(name="Temporary")
temporary.add(np.flatnonzero(right).tolist(), 1.0, 'REPLACE')
reference = cube.copy()
scene.collection.objects.link(reference)
body = cube.modifiers.new('Simulation "Pins"', 'TETRAHEDRAL_SOFT_BODY')
body.use_floor = False
body.use_collision = False
bpy.context.scene.physics_frame_end = 26
assert len(body.pin_groups) == 0
first = body.pin_groups.new()
assert first.strength == 1.0 and first.vertex_group == ""
first.vertex_group = permanent.name
assert body.pin_vertex_group == permanent.name
second = body.pin_groups.new(name='Fade "and" Release')
second.vertex_group = temporary.name
assert first.name != second.name
assert cube.path_resolve(second.path_from_id()) == second
assert second.bl_rna.properties['strength'].is_animatable

for frame in range(1, 27):
    second.strength = 0.0 if frame <= 5 or frame >= 17 else min((frame - 5) / 7, 1.0)
    second.keyframe_insert(data_path="strength", frame=frame)
    cube.location.x = -0.02 + (frame - 1) * 0.001
    cube.keyframe_insert(data_path="location", frame=frame)
# The reference shares the same object action, but has no simulation modifier.
reference.animation_data_create()
reference.animation_data.action = cube.animation_data.action
reference.animation_data.action_slot = cube.animation_data.action_slot

# An overlapping released group must never weaken the permanent attachment.
overlap = body.pin_groups.new()
overlap.vertex_group = permanent.name
overlap.strength = 0.0
states = {}
for frame in range(1, 27):
    scene.frame_set(frame)
    simulated, target = points(cube), points(reference)
    assert np.isfinite(simulated).all()
    np.testing.assert_array_equal(simulated[left], target[left])
    states[frame] = simulated
    if frame == 5:
        assert (target[right, 2] - simulated[right, 2]).mean() > 0.01
    if 12 <= frame <= 16:
        np.testing.assert_array_equal(simulated[right], target[right])
    if frame == 26:
        assert (target[right, 2] - simulated[right, 2]).mean() > 0.05
        # Releasing a moving attachment retains its velocity.
        assert (simulated[right, 0] - states[17][right, 0]).mean() > 0.003

for frame in (10, 4, 21, 16, 26):
    scene.frame_set(frame)
    np.testing.assert_allclose(points(cube), states[frame], atol=1e-8)
scene.frame_set(14, subframe=0.5)
np.testing.assert_array_equal(points(cube), points(reference))
scene.frame_set(26)
np.testing.assert_allclose(points(cube), states[26], atol=1e-8)

with bpy.context.temp_override(point_cache=bpy.context.scene.physics_groups[0].point_cache):
    assert bpy.ops.ptcache.bake(bake=True) == {'FINISHED'}
assert bpy.context.scene.physics_groups[0].point_cache.is_baked
for frame in (26, 5, 14, 19):
    scene.frame_set(frame)
    np.testing.assert_allclose(points(cube), states[frame], atol=1e-8)
with bpy.context.temp_override(point_cache=bpy.context.scene.physics_groups[0].point_cache):
    assert bpy.ops.ptcache.free_bake() == {'FINISHED'}

# Removing an earlier entry must leave the other entry's name-based animation intact.
path = second.path_from_id()
body.pin_groups.remove(first)
assert body.pin_groups[0].path_from_id() == path
scene.frame_set(8)
assert abs(body.pin_groups[0].strength - 3 / 7) < 1e-6
assert cube.path_resolve(path) == body.pin_groups[0]
duplicate = cube.copy()
scene.collection.objects.link(duplicate)
duplicate.modifiers[body.name].pin_groups[0].strength = 0.9
assert abs(body.pin_groups[0].strength - 3 / 7) < 1e-6
bpy.data.objects.remove(duplicate, do_unlink=True)

# Exercise the UI operators and persist the remaining group and its F-curves.
count = len(body.pin_groups)
assert bpy.ops.object.physics_pin_add() == {'FINISHED'}
assert len(body.pin_groups) == count + 1
assert bpy.ops.object.physics_pin_remove(index=count) == {'FINISHED'}
with tempfile.TemporaryDirectory() as temp:
    filename = os.path.join(temp, "animated_pins.blend")
    object_name, modifier_name = cube.name, body.name
    bpy.ops.wm.save_as_mainfile(filepath=filename)
    bpy.ops.wm.open_mainfile(filepath=filename)
    cube = bpy.data.objects[object_name]
    body = cube.modifiers[modifier_name]
    assert len(body.pin_groups) == count
    assert body.pin_groups[0].vertex_group == "Temporary"
    scene = bpy.context.scene
    scene.frame_set(8)
    assert abs(body.pin_groups[0].strength - 3 / 7) < 1e-6
    assert cube.path_resolve(path) == body.pin_groups[0]
    removed_name = body.pin_groups[0].name
    body.pin_groups.remove(body.pin_groups[0])
    replacement = body.pin_groups.new(name=removed_name)
    replacement.strength = 0.37
    scene.frame_set(12)
    assert abs(replacement.strength - 0.37) < 1e-6
    for pin in list(body.pin_groups):
        body.pin_groups.remove(pin)
    bpy.ops.wm.save_as_mainfile(filepath=filename)
    bpy.ops.wm.open_mainfile(filepath=filename)
    assert len(bpy.data.objects[object_name].modifiers[modifier_name].pin_groups) == 0

# Intermediate strengths must have a real, ordered effect, and changing a constant
# strength while paused must replay from the original rest state.
bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
scene.render.fps = 60
samples = []
for strength in (0.0, 0.2, 0.6, 1.0):
    bpy.ops.mesh.primitive_cube_add(size=0.01, location=(strength, 0, 0.1))
    obj = bpy.context.object
    volume = obj.modifiers.new("Conform", 'TETRAHEDRALIZE')
    volume.target_size = 0.005
    bpy.ops.object.modifier_apply(modifier=volume.name)
    group = obj.vertex_groups.new(name="All")
    group.add(list(range(len(obj.data.vertices))), 1.0, 'REPLACE')
    body = obj.modifiers.new("Simulation", 'TETRAHEDRAL_SOFT_BODY')
    body.use_floor = False
    body.use_collision = False
    body.pin_groups.new().vertex_group = group.name
    body.pin_groups[0].strength = strength
    samples.append((obj, body))
full_pin_rest = points(samples[-1][0])
for frame in range(1, 10):
    scene.frame_set(frame)
    heights = [points(obj)[:, 2].mean() for obj, _ in samples]
assert all(b - a > 1e-6 for a, b in zip(heights, heights[1:])), heights
np.testing.assert_array_equal(points(samples[-1][0]), full_pin_rest)
samples[1][1].pin_groups[0].strength = 0.0
np.testing.assert_allclose(points(samples[1][0])[:, 2], points(samples[0][0])[:, 2], atol=1e-8)
scene.frame_set(4)
np.testing.assert_allclose(points(samples[1][0])[:, 2], points(samples[0][0])[:, 2], atol=1e-8)

trajectories = []
for fps in (30, 60, 120):
    scene.render.fps = fps
    for frame in range(1, fps // 10 + 2):
        scene.frame_set(frame)
    trajectories.append(points(samples[2][0]))
for trajectory in trajectories[1:]:
    np.testing.assert_allclose(trajectory, trajectories[0], atol=1e-8)

# The painted weight scales the strength: weight w at Strength 1 holds like weight 1 at
# Strength w, and weight 0.5 at Strength 0.5 holds like weight 1 at Strength 0.25.
bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
scene.render.fps = 60
cases = ((0.2, 1.0), (1.0, 0.2), (0.6, 1.0), (1.0, 0.6), (0.5, 0.5), (1.0, 0.25))
samples = []
for x, (weight, strength) in enumerate(cases):
    bpy.ops.mesh.primitive_cube_add(size=0.01, location=(x * 0.1, 0, 0.1))
    obj = bpy.context.object
    volume = obj.modifiers.new("Conform", 'TETRAHEDRALIZE')
    volume.target_size = 0.005
    bpy.ops.object.modifier_apply(modifier=volume.name)
    group = obj.vertex_groups.new(name="All")
    group.add(list(range(len(obj.data.vertices))), weight, 'REPLACE')
    body = obj.modifiers.new("Simulation", 'TETRAHEDRAL_SOFT_BODY')
    body.use_floor = False
    body.use_collision = False
    body.pin_groups.new().vertex_group = group.name
    body.pin_groups[0].strength = strength
    samples.append((obj, points(obj)))
for frame in range(1, 10):
    scene.frame_set(frame)
    moved = [points(obj) - rest for obj, rest in samples]
    for painted, scaled in zip(moved[0::2], moved[1::2]):
        np.testing.assert_allclose(painted, scaled, atol=1e-8)
# A lighter weight sags further, and the points really move.
assert moved[0][:, 2].mean() < moved[2][:, 2].mean() < -1e-6, [m[:, 2].mean() for m in moved]


# A pin group's Damping calms the bounce of points it holds less than fully, without making
# them trail behind a moving target. Every point is pinned alike, so each cube moves as one and
# its material stays at rest: it hangs from its pins like a weight on a spring.
def pinned_cube(x, weight, strength, damping, body_damping=0.0):
    bpy.ops.mesh.primitive_cube_add(size=0.01, location=(x, 0, 0.1))
    obj = bpy.context.object
    volume = obj.modifiers.new("Conform", 'TETRAHEDRALIZE')
    volume.target_size = 0.005
    bpy.ops.object.modifier_apply(modifier=volume.name)
    group = obj.vertex_groups.new(name="All")
    group.add(list(range(len(obj.data.vertices))), weight, 'REPLACE')
    body = obj.modifiers.new("Simulation", 'TETRAHEDRAL_SOFT_BODY')
    body.use_floor = False
    body.use_collision = False
    body.damping = body_damping
    pin = body.pin_groups.new()
    pin.vertex_group = group.name
    pin.strength = strength
    pin.damping = damping
    return obj, points(obj)


bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
scene.render.fps = 60
strength = 0.05
# The spring's resting sag, g / omega^2 with omega^2 = 3600 * strength / (1 - strength).
sag = 9.81 * (1.0 - strength) / (3600.0 * strength)
ratios = (0.0, 0.3, 1.0)
hanging = [pinned_cube(i * 0.1, 1.0, strength, ratio) for i, ratio in enumerate(ratios)]
# Weight 0.2 at Strength 1 holds like weight 1 at Strength 0.2, damper included.
painted = pinned_cube(0.3, 0.2, 1.0, 0.5)
scaled = pinned_cube(0.4, 1.0, 0.2, 0.5)
# A released pin lets go of its damper too.
released = pinned_cube(0.5, 1.0, 0.0, 1.0)
falling = pinned_cube(0.6, 1.0, 0.0, 0.0)
# Carried sideways at 0.5 m/s, the damper doesn't hold the cube back. The body's own Damping
# slows all motion, so it does.
carried = []
for i, body_damping in enumerate((0.0, 2.0)):
    obj, rest = pinned_cube(0.7 + i * 0.1, 1.0, strength, 1.0, body_damping)
    start = obj.location.x
    obj.keyframe_insert(data_path="location", frame=1)
    obj.location.x += 0.75
    obj.keyframe_insert(data_path="location", frame=91)
    # At a steady speed, not eased in and out.
    for layer in obj.animation_data.action.layers:
        for strip in layer.strips:
            for channelbag in strip.channelbags:
                for fcurve in channelbag.fcurves:
                    for key in fcurve.keyframe_points:
                        key.interpolation = 'LINEAR'
    carried.append((obj, rest, start))

pin = hanging[0][0].modifiers["Simulation"].pin_groups[0]
assert pin.damping == 0.0
assert not pin.bl_rna.properties['damping'].is_animatable
heights = [[] for _ in ratios]
lags = [[] for _ in carried]
states = {}
for frame in range(1, 92):
    scene.frame_set(frame)
    for history, (obj, rest) in zip(heights, hanging):
        history.append((points(obj) - rest)[:, 2].mean())
    states[frame] = points(hanging[2][0])
    np.testing.assert_allclose(points(painted[0]) - painted[1],
                               points(scaled[0]) - scaled[1], atol=1e-8)
    np.testing.assert_allclose(points(released[0]) - released[1],
                               points(falling[0]) - falling[1], atol=1e-8)
    for history, (obj, rest, start) in zip(lags, carried):
        # How far the cube is behind its target, which the object's motion carries along.
        evaluated = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
        carry = evaluated.matrix_world.translation.x - start
        history.append(rest[:, 0].mean() + carry - points(obj)[:, 0].mean())


def rebound(history):
    """How far the cube springs back up after its lowest point."""
    lowest = int(np.argmin(history))
    return max(history[lowest:]) - history[lowest]


undamped, light, critical = (np.array(h) for h in heights)
# Undamped, the cube drops to about twice its resting sag and springs most of the way back.
assert -undamped.min() > 1.8 * sag and rebound(undamped) > sag, (undamped.min(), sag)
# Some damping lets it overshoot less and spring back less.
assert 0.1 * sag < rebound(light) < 0.5 * rebound(undamped), (rebound(light), sag)
assert light.min() > undamped.min()
# Damping 1 lowers it onto its resting sag without overshooting.
assert np.all(np.diff(critical) <= 1e-9), np.diff(critical).max()
assert abs(-critical[-1] - sag) < 0.01 * sag, (critical[-1], sag)
assert abs(critical[-1] - critical[-11]) < 1e-6
# Picked up from rest, the damped pin catches up and then keeps pace with its target...
assert max(abs(lag) for lag in lags[0][60:]) < 1e-4, lags[0][60:]
# ...while the body's own Damping makes it trail behind, by about 2 * 0.5 m/s / omega^2.
expected = 2.0 * 0.5 * sag / 9.81
assert all(abs(lag - expected) < 0.1 * expected for lag in lags[1][60:]), (lags[1][-1], expected)

# Damping is a setting, not an input: changing it while paused replays from the rest state.
critical_body = hanging[2][0].modifiers["Simulation"]
critical_body.pin_groups[0].damping = 0.0
np.testing.assert_allclose(points(hanging[2][0]) - hanging[2][1],
                           points(hanging[0][0]) - hanging[0][1], atol=1e-8)
critical_body.pin_groups[0].damping = 1.0
for frame in (45, 12, 91):
    scene.frame_set(frame)
    np.testing.assert_allclose(points(hanging[2][0]), states[frame], atol=1e-8)

with tempfile.TemporaryDirectory() as temp:
    path = os.path.join(temp, "pin_damping.blend")
    name = hanging[1][0].name
    bpy.ops.wm.save_as_mainfile(filepath=path)
    bpy.ops.wm.open_mainfile(filepath=path)
    assert abs(bpy.data.objects[name].modifiers["Simulation"].pin_groups[0].damping - 0.3) < 1e-6

print("Multiple animated pin groups: collection, fades, release, overlap, replay, persistence, "
      "weighted strength and damping passed")
