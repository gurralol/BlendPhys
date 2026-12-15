# SPDX-License-Identifier: GPL-2.0-or-later
"""Foreground CPU/compute comparison on an image with partial work groups."""
import bpy
import traceback
import numpy as np
from bl_operators import paint_gpu
from bl_operators.paint_style import finish, stamp_rows


def check():
    try:
        rng = np.random.default_rng(42)
        shape = (197, 259)
        color = rng.random((*shape, 3), dtype=np.float32)
        alpha = (rng.random((*shape, 1)) > .2).astype(np.float32)
        angles = rng.random(shape, dtype=np.float32)
        args = (color, alpha, angles, 7, 42)
        cpu = finish(stamp_rows(*args))
        shader = paint_gpu.render_marks
        called = []

        def observed(*params):
            data = shader(*params)
            called.append(True)
            return data

        paint_gpu.render_marks = observed
        gpu = finish(stamp_rows(*args, use_gpu=True))
        assert called, "Compute path not executed"
        delta = np.abs(cpu-gpu)
        print("GPU error", delta.max(), delta.mean(), flush=True)
        assert delta.mean() < .0001

        def unavailable(*params):
            raise RuntimeError("Simulated unavailable device")

        paint_gpu.render_marks = unavailable
        np.testing.assert_array_equal(cpu, finish(stamp_rows(*args, use_gpu=True)))
        print("PASS compute", flush=True)
    except Exception:
        traceback.print_exc()
    finally:
        bpy.ops.wm.quit_blender()


bpy.app.timers.register(check, first_interval=1)
