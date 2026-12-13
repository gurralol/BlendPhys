# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later
"""Contraction must reach the current solve without invalidating static input.

Run blender -b --factory-startup --python-exit-code 1 --python this_file.py.
"""
import bpy
import numpy as np


def mesh_state(obj):
    ev = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
    p = np.empty(3 * len(ev.data.vertices), dtype=np.float32)
    ev.data.vertices.foreach_get("co", p)
    return p.reshape(-1, 3)


def times(obj):
    mods = obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).modifiers
    return tuple(mods[name].execution_time for name in ("Surface", "Volume"))


bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
scene.physics_device = 'CPU'
scene.physics_substeps = 3
scene.physics_frame_end = 10
scene.use_gravity = False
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
passive = applied.copy()
passive.data = applied.data.copy()
scene.collection.objects.link(passive)
for obj in (live, applied, passive):
    body = obj.modifiers.new("Body", 'TETRAHEDRAL_SOFT_BODY')
    body.use_collision = False
    body.use_floor = False
    body.fiber_direction = (0, 0, 1)
    body.fiber_modulus = 80000
    if obj != passive:
        for frame, value in ((1, 0), (5, 0.18), (10, 0)):
            body.fiber_contraction = value
            body.keyframe_insert("fiber_contraction", frame=frame)

# Check against applied and passive controls; a stale contraction must not pass.
reused = []
for frame in range(1, 11):
    scene.frame_set(frame)
    state = mesh_state(live)
    np.testing.assert_allclose(state, mesh_state(applied), rtol=0, atol=1e-6)
    if frame == 5:
        assert np.ptp(state[:, 2]) < np.ptp(mesh_state(passive)[:, 2]) - 1e-4
    if frame >= 3:
        reused.append(times(live) == (0.0, 0.0))
print("Frames reusing the static prefix with keyed contraction:", sum(reused), "/", len(reused))

# Work before the simulation starts for independent checks of upstream input.
scene.physics_frame_end = 22
scene.physics_frame_start = 20
scene.frame_set(2)
old = mesh_state(live)
volume.target_size = 0.012
scene.frame_set(3)
assert len(mesh_state(live)) != len(old)
assert times(live)[1] > 0
volume.target_size = 0.025
scene.frame_set(4)
np.testing.assert_allclose(mesh_state(live), old, rtol=0, atol=1e-6)
for vertex in live.data.vertices:
    vertex.co.x += 0.2
live.data.update()
scene.frame_set(5)
assert mesh_state(live)[:, 0].min() > 0.14
assert all(t > 0 for t in times(live))

# With both upstream and downstream animation, only the part before Smooth
# remains static. Tetrahedralize must see the animated upstream positions.
smooth = live.modifiers.new("Upstream", 'SMOOTH')
with bpy.context.temp_override(object=live):
    bpy.ops.object.modifier_move_to_index(modifier=smooth.name, index=1)
for frame, factor in ((1, 0.0), (6, 0.9)):
    smooth.factor = factor
    smooth.keyframe_insert("factor", frame=frame)
control = live.copy()
control.data = live.data.copy()
scene.collection.objects.link(control)
control.modifiers.remove(control.modifiers["Body"])
partial = []
for frame in (1, 2, 4, 6):
    scene.frame_set(frame)
    np.testing.assert_allclose(mesh_state(live), mesh_state(control), rtol=0, atol=1e-6)
    if frame > 1:
        surface_time, volume_time = times(live)
        assert volume_time > 0
        partial.append(surface_time == 0.0)
print("Frames reusing only the static part with animated upstream:", sum(partial), "/", len(partial))
assert all(reused) and all(partial), (reused, partial)
