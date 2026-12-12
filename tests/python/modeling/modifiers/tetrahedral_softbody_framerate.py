# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Compare a soft body at equal elapsed times across scene frame rates."""

import math

import bpy
import numpy as np


def sample(obj, frame):
    whole = math.floor(frame)
    bpy.context.scene.frame_set(whole, subframe=frame - whole)
    mesh = obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data
    coords = np.empty((len(mesh.vertices), 3), dtype=np.float32)
    mesh.vertices.foreach_get("co", coords.ravel())
    return coords


def drop(fps, fps_base, substeps):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.render.fps = fps
    scene.render.fps_base = fps_base
    rate = fps / scene.render.fps_base
    bpy.ops.mesh.primitive_cube_add(size=0.04, location=(0, 0, 0.12))
    obj = bpy.context.object
    obj.modifiers.new("Volume", 'TETRAHEDRALIZE').target_size = 0.02
    bpy.ops.object.modifier_apply(modifier="Volume")
    body = obj.modifiers.new("Simulation", 'TETRAHEDRAL_SOFT_BODY')
    body.use_floor = True
    bpy.context.scene.physics_substeps = substeps
    start = 3
    bpy.context.scene.physics_frame_start = start
    rest = sample(obj, start)
    # Include samples between solver ticks as well as whole frames, during flight and contact.
    frames = [start + i * rate / 120 for i in range(61)]
    states = np.stack([sample(obj, frame) for frame in frames])
    assert -0.02 < (states[6] - rest)[:, 2].mean() < -0.01
    assert np.ptp(states[:, :, 2], axis=1).min() < 0.039
    assert abs(states[-1, :, 2].min() + obj.location.z) < 1e-6
    for i in (49, 9, 32, 16, 59):
        np.testing.assert_allclose(sample(obj, frames[i]), states[i], rtol=0, atol=1e-7)
    return states


def check_rate_edit():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.render.fps = 24
    bpy.ops.mesh.primitive_cube_add(size=0.04)
    obj = bpy.context.object
    obj.modifiers.new("Volume", 'TETRAHEDRALIZE').target_size = 0.02
    body = obj.modifiers.new("Simulation", 'TETRAHEDRAL_SOFT_BODY')
    body.use_floor = False
    body.damping = 0
    cache = bpy.context.scene.physics_groups[0].point_cache
    scene.physics_frame_end = 31
    rest = sample(obj, cache.frame_start)
    sample(obj, cache.frame_end)
    for fps, frame in ((60, 34), (30, 16), (24, 16)):
        scene.render.fps = fps
        displacement = sample(obj, frame) - rest
        elapsed = (min(frame, cache.frame_end) - cache.frame_start) / fps
        # Closed-form sum of the fixed semi-implicit Euler steps under constant gravity.
        dt = 1 / (60 * bpy.context.scene.physics_substeps)
        expected_z = 0.5 * scene.gravity.z * elapsed * (elapsed + dt)
        np.testing.assert_allclose(displacement[:, 2], expected_z, rtol=0, atol=5e-7)


def moving_contacts(fps):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.render.fps = fps
    bpy.ops.mesh.primitive_plane_add(size=1)
    plane = bpy.context.object
    plane.modifiers.new("Platform", 'COLLISION')
    plane.collision.thickness_outer = 0.001
    plane.driver_add("location", 2).driver.expression = f"-0.04 + (frame - 1) * 0.042 / {fps}"

    bpy.ops.mesh.primitive_cube_add(size=0.04)
    obj = bpy.context.object
    obj.modifiers.new("Volume", 'TETRAHEDRALIZE').target_size = 0.02
    bpy.ops.object.modifier_apply(modifier="Volume")
    pins = obj.vertex_groups.new(name="Top")
    pins.add([v.index for v in obj.data.vertices if v.co.z > 0.0199], 1, 'REPLACE')
    obj.driver_add("location", 0).driver.expression = f"(frame - 1) * 0.03 / {fps}"
    body = obj.modifiers.new("Simulation", 'TETRAHEDRAL_SOFT_BODY')
    body.pin_vertex_group = pins.name
    body.use_floor = False
    body.distance_min = 0.001
    bpy.context.scene.physics_substeps = 3  # A solver tick straddles every other frame at 24 fps.

    states = []
    for i in range(fps // 2 + 1):
        pose = sample(obj, 1 + i)
        if (i * 6) % fps == 0:
            states.append(pose)
    # The platform has lifted the free underside at half a second.
    assert states[-1][:, 2].min() > -0.0185
    if fps == 24:
        scene.render.fps = 60
        retimed = sample(obj, 1 + fps // 2)
        for frame in range(1, 2 + fps // 2):
            replayed = sample(obj, frame)
        np.testing.assert_allclose(retimed, replayed, rtol=0, atol=2e-6)
    return np.stack(states)


for substeps in (8, 3):
    reference = drop(60, 1.0, substeps)
    for fps, fps_base in ((24, 1.0), (30, 1.0), (30, 1.001), (240, 1.0)):
        trajectory = drop(fps, fps_base, substeps)
        error = np.abs(trajectory - reference).max()
        print(f"{fps / fps_base:g} fps, {substeps} substeps: max vertex coordinate difference {error:.3g} m",
              flush=True)
        np.testing.assert_allclose(trajectory, reference, rtol=0, atol=2e-7)

check_rate_edit()
reference = moving_contacts(60)
for fps in (24, 30):
    np.testing.assert_allclose(moving_contacts(fps), reference, rtol=0, atol=2e-6)
