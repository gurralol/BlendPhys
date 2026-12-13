# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Check automatic selection, including in a process with no visible GPU."""

import hashlib
from pathlib import Path
import runpy
import sys

import bpy
import numpy as np

layer = runpy.run_path(str(Path(__file__).with_name("physics_device_tissue.py")))["layer"]


def evaluate(device, expected):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.physics_device = device
    obj, _, cells, _ = layer("Arm", [0.01, 0.02], 0, 45000)
    assert len(cells) == 5760

    def sample(frame, subframe=0.0):
        scene.frame_set(frame, subframe=subframe)
        graph = bpy.context.evaluated_depsgraph_get()
        assert graph.mode == 'VIEWPORT'
        arm = obj.evaluated_get(graph)
        assert arm.modifiers["Simulation"].active_physics_device == expected
        group, = (g for g in graph.scene_eval.physics_groups if g.active_device != 'NONE')
        assert group.active_device == expected
        xyz = np.empty((len(arm.data.vertices), 3), dtype=np.float32)
        arm.data.vertices.foreach_get("co", xyz.ravel())
        return xyz

    history = np.array([sample(i) for i in range(1, 17)])
    assert history[0, :, 2].mean() - history[-1, :, 2].mean() > 0.1
    fractional = sample(13, 0.3)
    for frame in (2, 14, 16):
        np.testing.assert_array_equal(sample(frame), history[frame - 1])
    np.testing.assert_array_equal(sample(13, 0.3), fractional)
    return np.concatenate((history, fractional[None]))


expected_device = sys.argv[sys.argv.index("--") + 1]
automatic = evaluate('AUTO', expected_device)
np.testing.assert_array_equal(automatic, evaluate(expected_device, expected_device))
print("Automatic replay", expected_device, hashlib.sha256(automatic.tobytes()).hexdigest(), flush=True)
