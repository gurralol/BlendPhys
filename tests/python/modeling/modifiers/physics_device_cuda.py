# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Run on CUDA hardware with --factory-startup --python-exit-code 1."""

import os
import runpy
from pathlib import Path

import bpy
import numpy as np

dressed = runpy.run_path(str(Path(__file__).with_name("physics_body_hug.py")))["dressed"]


def drop(device):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.physics_device = device
    bpy.ops.mesh.primitive_cube_add(size=0.04, location=(0, 0, 0.12))
    obj = bpy.context.object
    obj.modifiers.new("Volume", 'TETRAHEDRALIZE').target_size = 0.012
    bpy.ops.object.modifier_apply(modifier="Volume")
    obj.modifiers.new("Physics", 'TETRAHEDRAL_SOFT_BODY').use_floor = True

    def sample(frame, subframe=0.0):
        scene.frame_set(frame, subframe=subframe)
        mesh = obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data
        positions = np.empty((len(mesh.vertices), 3), dtype=np.float32)
        mesh.vertices.foreach_get("co", positions.ravel())
        return positions

    history = []
    for frame in range(1, 16):
        history.append(sample(frame))
        sample(frame, 0.3)
    assert history[2][:, 2].mean() < history[0][:, 2].mean() - 0.01
    evaluated = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
    assert evaluated.modifiers["Physics"].active_physics_device == ('CPU' if device == 'AUTO' else device)
    for frame in (12, 4, 15):
        np.testing.assert_array_equal(sample(frame), history[frame - 1])
    return history


def hug(with_rigid=False):
    """Two dressed characters pressed together, with many contacts between their bodies found
    on the device. However the hits arrive, they are projected in one order, so a fresh run
    repeats every frame exactly."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.physics_device = 'CUDA'
    objects = []
    for name, x, direction in (("A", -0.05, 1.0), ("B", 0.05, -1.0)):
        flesh, _, vest = dressed(name, x, direction, 0.026)
        objects.extend((flesh, vest))
    if with_rigid:
        # A collidable rigid body selects immediate contact retry. Keep it clear of the hug.
        bpy.ops.mesh.primitive_cube_add(size=0.02, location=(1, 0, 0))
        bpy.ops.rigidbody.object_add(type='PASSIVE')
        bpy.context.object.rigid_body.use_collision = True
    history = []
    for frame in range(1, 26):
        scene.frame_set(frame)
        depsgraph = bpy.context.evaluated_depsgraph_get()
        frame_positions = []
        for obj in objects:
            mesh = obj.evaluated_get(depsgraph).data
            positions = np.empty((len(mesh.vertices), 3), dtype=np.float32)
            mesh.vertices.foreach_get("co", positions.ravel())
            frame_positions.append(positions)
        history.append(np.concatenate(frame_positions))
    hosts = {md.active_physics_device for obj in objects
             for md in obj.evaluated_get(depsgraph).modifiers
             if getattr(md, "active_physics_device", 'NONE') != 'NONE'}
    assert hosts == {'CUDA'}, hosts
    return np.array(history)


def cramped_hug(with_rigid=False):
    """Force buffer growth during the hug, then compare against the same world with room."""
    os.environ["XPBD_CUDA_CONTACT_ROOM"] = "16"
    try:
        return hug(with_rigid)
    finally:
        del os.environ["XPBD_CUDA_CONTACT_ROOM"]


cpu = drop('CPU')
np.testing.assert_array_equal(drop('AUTO'), cpu)
cuda = drop('CUDA')
np.testing.assert_allclose(cuda, cpu, rtol=0.0, atol=1e-6)
np.testing.assert_array_equal(drop('CUDA'), cuda)
hugged = hug()
np.testing.assert_array_equal(hug(), hugged)
np.testing.assert_array_equal(cramped_hug(), hugged)
mixed = hug(with_rigid=True)
np.testing.assert_array_equal(cramped_hug(with_rigid=True), mixed)
print("CUDA drop, subframe, replay, repeated contact and contact retry checks passed")
