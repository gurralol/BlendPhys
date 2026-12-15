# SPDX-License-Identifier: GPL-2.0-or-later
"""Profile a material canvas and stylization with factory startup in background mode."""
import resource
import statistics
import sys
import time
from pathlib import Path

import bpy
import numpy as np
from bl_operators.paint_stack import CompositeCache
from bl_operators.paint_style import filter_steps, finish, source_pixels

sys.path.insert(0, str(Path(__file__).parent))
from strokes import paint, samples, set_view3d_context_override
from assets_test import activate


def time_call(label, fn, repeat=3):
    results = []
    for _ in range(repeat+1):
        start = time.perf_counter()
        fn()
        results.append((time.perf_counter()-start)*1000)
    print("PROFILE %s %.2f ms" % (label, statistics.median(results[1:])), flush=True)


def profile():
    mat = bpy.context.object.active_material
    stack = mat.paint_stack
    stack.resolution = 2048
    bpy.ops.material.paint_stack_setup()
    stack.active.fill = True
    stack.active.color = (.13, .36, .51)
    bpy.ops.material.paint_layer_add()
    layer = stack.active
    rgba = np.zeros((2048, 2048, 4), dtype=np.float32)
    y, x = np.ogrid[:2048, :2048]
    rgba[:, :, 3] = .5+.5*np.sin(x*.04)*np.cos(y*.02)
    layer.coverage.pixels.foreach_set(rgba.ravel())
    layer.coverage.update()
    cache = CompositeCache()
    time_call("2K cold color", lambda: CompositeCache().update(stack, 'color'))
    time_call("2K unchanged color", lambda: cache.update(stack, 'color'))
    time_call("512 source", lambda: source_pixels(stack, 2, 4))
    rgb, alpha = source_pixels(stack, 2, 4)
    time_call("512 filter", lambda: finish(filter_steps(rgb, alpha, layer.style, 4)))
    layer.style.strokes = 0
    time_call("512 without stamps", lambda: finish(filter_steps(rgb, alpha, layer.style, 4)))
    ctx = bpy.context.copy()
    set_view3d_context_override(ctx)
    with bpy.context.temp_override(**ctx):
        bpy.ops.view3d.view_axis(type='FRONT')
        bpy.ops.view3d.view_selected()
    bpy.ops.paint.texture_paint_toggle()
    bpy.ops.material.paint_stack_select()
    ctx = bpy.context.copy()
    set_view3d_context_override(ctx)
    activate(ctx, 'Gouache')
    region = ctx['region']
    events = samples(lambda x, y: (region.width*x, region.height*y), 'curve', 128)
    bpy.ops.ed.undo_push(message="Baseline")
    time_call("2K four channels 65 events", lambda: paint(ctx, events))
    print("PROFILE high water %.1f MiB" % (resource.getrusage(resource.RUSAGE_SELF).ru_maxrss/1024))


if __name__ == '__main__':
    profile()
