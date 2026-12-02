# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Run on CUDA hardware with --factory-startup --python-exit-code 1."""

import bpy
import numpy as np


def drop(device):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.physics_device = device
    bpy.ops.mesh.primitive_cube_add(size=0.04, location=(0, 0, 0.12))
    obj = bpy.context.object
    obj.modifiers.new("Volume", 'TETRAHEDRALIZE').target_size = 0.012
    bpy.ops.object.modifier_apply(modifier="Volume")
    obj.modifiers.new("Physics", 'TETRAHEDRAL_SOFT_BODY')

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
    assert evaluated.modifiers["Physics"].active_physics_device == device
    for frame in (12, 4, 15):
        np.testing.assert_array_equal(sample(frame), history[frame - 1])
    return history


cpu = drop('CPU')
cuda = drop('CUDA')
np.testing.assert_allclose(cuda, cpu, rtol=0.0, atol=1e-6)
np.testing.assert_array_equal(drop('CUDA'), cuda)
print("CUDA drop, subframe and replay checks passed")
