# SPDX-License-Identifier: GPL-2.0-or-later
"""Run with blender -b --factory-startup -P benchmark.py. Linux RSS is process high-water."""
from pathlib import Path
import resource
import statistics
import sys
import time

import bpy

sys.path.insert(0, str(Path(__file__).parent))
from strokes import setup, paint, samples
from modules.test_helpers import set_view3d_context_override


def measure():
    print("resolution,diameter,median_stroke_ms,median_undo_ms,peak_process_mib")
    for size in (1024, 2048, 4096):
        for diameter in (16, 128, 512):
            ctx, image, transform = setup(size, False, True, diameter)
            events = samples(transform, 'curve', diameter)
            _ = image.pixels[0]
            times, undos = [], []
            for i in range(4):
                ctx = bpy.context.copy()
                set_view3d_context_override(ctx)
                t = time.perf_counter()
                paint(ctx, events)
                end = time.perf_counter()
                assert bpy.ops.ed.undo() == {'FINISHED'}
                undos.append(1000*(time.perf_counter()-end))
                times.append(1000*(end-t))
            print('%d,%d,%.2f,%.2f,%.1f' % (size, diameter, statistics.median(times[1:]),
                  statistics.median(undos[1:]), resource.getrusage(resource.RUSAGE_SELF).ru_maxrss/1024))


def display():
    """Run separately in a fresh foreground process. Include synchronization in GPU timings."""
    import gpu
    print("resolution,median_redraw_ms,median_upload_with_sync_ms", flush=True)
    for size in (1024, 2048, 4096):
        image = bpy.data.images.new("Transfer", size, size)
        area = next(a for a in bpy.context.screen.areas if a.type == 'VIEW_3D')
        area.type = 'IMAGE_EDITOR'
        area.spaces.active.image = image
        image.generated_color = (.2, .4, .6, 1)
        redraw, transfer = [], []
        for i in range(4):
            image.gl_free()
            t = time.perf_counter()
            tex = gpu.texture.from_image(image)
            with gpu.types.GPUFrameBuffer(color_slots=(tex,)).bind():
                gpu.state.active_framebuffer_get().read_color(0, 0, 1, 1, 4, 0, 'FLOAT')
            transfer.append(1000*(time.perf_counter()-t))
            del tex
            t = time.perf_counter()
            bpy.ops.wm.redraw_timer(type='DRAW_WIN_SWAP', iterations=1)
            redraw.append(1000*(time.perf_counter()-t))
        print('%d,%.2f,%.2f' % (size, statistics.median(redraw[1:]), statistics.median(transfer[1:])), flush=True)
        area.type = 'VIEW_3D'
    bpy.ops.wm.quit_blender()


if __name__ == '__main__':
    if bpy.app.background:
        measure()
    else:
        display()
