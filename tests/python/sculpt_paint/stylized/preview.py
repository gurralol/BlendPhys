# SPDX-License-Identifier: GPL-2.0-or-later
"""Foreground brush preview test with --factory-startup --enable-event-simulate."""
from pathlib import Path
import sys
import traceback
import tempfile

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
    brush.use_secondary_overlay = True
    brush.mask_overlay_alpha = 55
    brush.texture_paint_settings.tip_flattening = .35
    before = pixels(image)
    ids = set(bpy.data.images.keys())
    window = ctx['window']
    region = ctx['region']

    def event(key, value='PRESS', x=100, y=85):
        window.event_simulate(type=key, value=value, x=region.x+x, y=region.y+y)

    with bpy.context.temp_override(**ctx):
        assert bpy.ops.paint.texture_brush_preview('INVOKE_DEFAULT') == {'RUNNING_MODAL'}
    yield .4
    def capture():
        with tempfile.TemporaryDirectory() as folder:
            filename = str(Path(folder) / "preview.png")
            bpy.ops.screen.screenshot(filepath=filename)
            screen = bpy.data.images.load(filename)
            try:
                x, y = region.x + 16, region.y + 16
                return pixels(screen).reshape(screen.size[1], -1, 4)[y:y+144, x:x+320].copy()
            finally:
                bpy.data.images.remove(screen)

    stroke = capture()
    brush.texture_paint_settings.flow = 0.0
    yield .4
    blank = capture()
    assert np.abs(blank-stroke).max() > .05, "preview failed to update"
    with bpy.context.temp_override(**ctx):
        assert bpy.ops.paint.texture_brush_preview('INVOKE_DEFAULT') == {'CANCELLED'}
    brush.texture_paint_settings.flow = 1.0
    event('MOUSEMOVE', 'NOTHING')
    event('LEFTMOUSE')
    event('MOUSEMOVE', 'NOTHING', 250)
    event('LEFTMOUSE', 'RELEASE', 250)
    yield .4
    line = capture()
    assert np.abs(blank-line).max() > .05
    event('C')
    yield .4
    assert np.allclose(capture(), blank)
    event('R')
    yield .4
    restored = capture()
    assert np.abs(restored-line).max() > .05
    assert np.abs(restored-blank).max() > .05
    event('ESC')
    yield .4
    event('MOUSEMOVE', 'NOTHING', 410, 340)
    yield .25
    brush.use_secondary_overlay = False
    event('MOUSEMOVE', 'NOTHING', 412, 344)
    yield .25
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
