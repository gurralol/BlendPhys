# SPDX-License-Identifier: GPL-2.0-or-later
"""Foreground brush preview test with --factory-startup --enable-event-simulate."""
from pathlib import Path
import sys
import traceback

import bpy
import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from strokes import pixels, set_view3d_context_override
from assets_test import activate


def test():
    bpy.ops.paint.texture_paint_toggle()
    bpy.ops.paint.add_texture_paint_slot(type='BASE_COLOR', slot_type='IMAGE', name="Canvas",
                                         width=256, height=256)
    yield 1
    ctx = bpy.context.copy()
    set_view3d_context_override(ctx)
    image = bpy.data.images["Canvas"]
    brush = activate(ctx, 'Flat Bristle')
    before = pixels(image)
    ids = set(bpy.data.images.keys())
    window = ctx['window']
    region = ctx['region']

    def event(key, value='PRESS', x=100, y=85):
        window.event_simulate(type=key, value=value, x=region.x+x, y=region.y+y)

    with bpy.context.temp_override(**ctx):
        assert bpy.ops.paint.texture_brush_preview('INVOKE_DEFAULT') == {'RUNNING_MODAL'}
    yield .4
    event('ESC')
    yield .4
    assert np.array_equal(before, pixels(image))
    assert ids == set(bpy.data.images.keys())
    assert brush == bpy.context.tool_settings.image_paint.brush
    print("PASS preview isolation", flush=True)


steps = test()


def advance():
    try:
        return float(next(steps))
    except StopIteration:
        pass
    except Exception:
        traceback.print_exc()
    bpy.ops.wm.quit_blender()


bpy.app.timers.register(advance, first_interval=1)
