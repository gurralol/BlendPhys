# SPDX-License-Identifier: GPL-2.0-or-later
"""Synthetic mouse and pen traces. No hardware or driver latency measurement."""
from pathlib import Path
import math
import sys

import bpy
import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from strokes import pixels, samples, setup
from assets_test import activate


def trace(projected, device, count=37):
    ctx, image, transform = setup(512, False, projected, 96)
    brush = activate(ctx, 'Filbert')
    brush.texture_paint_settings.tilt_influence = .72
    brush.texture_paint_settings.use_flow_pressure = True
    events = samples(transform, 'turn', 96, count=count)
    for i, event in enumerate(events):
        t = i/max(count-1, 1)
        if device != 'mouse':
            event['pressure'] = .08+.9*math.sin(math.pi*t)
        if device == 'tilt':
            event['x_tilt'] = .64*math.cos(2*math.pi*t)
            event['y_tilt'] = .64*math.sin(2*math.pi*t)
    before = pixels(image)
    with bpy.context.temp_override(**ctx):
        assert bpy.ops.paint.image_paint(stroke=events, stroke_seed=135) == {'FINISHED'}
    after = pixels(image)
    assert np.count_nonzero(after != before) > 20
    assert bpy.ops.ed.undo() == {'FINISHED'}
    np.testing.assert_array_equal(before, pixels(bpy.data.images['Canvas']))
    return after


for projected in (False, True):
    mouse = trace(projected, 'mouse')
    pressure = trace(projected, 'pressure')
    tilt = trace(projected, 'tilt')
    assert np.count_nonzero(mouse != pressure) > 100
    assert np.count_nonzero(tilt != pressure) > 100
    np.testing.assert_array_equal(tilt, trace(projected, 'tilt'))
