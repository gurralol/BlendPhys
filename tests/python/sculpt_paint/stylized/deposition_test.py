# SPDX-License-Identifier: GPL-2.0-or-later
"""Check bounded deposition in native texture draw brushes."""
from pathlib import Path
import sys

import bpy
import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from strokes import setup, paint, pixels, samples


def measure(projected, floating, passes, build_up=True, flow=.25, opacity=.6, pressure=1, **options):
    ctx, image, transform = setup(512, floating, projected, 96)
    paint_settings = bpy.context.tool_settings.image_paint
    brush = paint_settings.brush
    paint_settings.unified_paint_settings.color = (0, 0, 0)
    settings = brush.texture_paint_settings
    settings.use_deposition = True
    settings.use_build_up = build_up
    settings.flow = flow
    settings.opacity = opacity
    for key, value in options.items():
        setattr(settings, key, value)
    events = samples(transform, 'line', 96)
    if not projected:
        events = [events[32]]
    for event in events:
        event['pressure'] = pressure
    original = pixels(image)
    paint(ctx, events * passes)
    result = pixels(image)
    assert np.array_equal(result[3::4], original[3::4])
    amount = (original[::4]-result[::4]).max()
    if amount == 0:
        return amount
    assert bpy.ops.ed.undo() == {'FINISHED'}
    np.testing.assert_array_equal(pixels(bpy.data.images['Canvas']), original)
    return amount


def check(projected):
    for floating in (True, False):
        # Float images use linear RGB. For byte images check bounds in stored sRGB.
        def coverage(*args, **kwargs):
            return measure(projected, floating, *args, **kwargs)

        assert coverage(1, flow=0) == 0
        assert coverage(1, opacity=0) == 0
        fixed = coverage(3, build_up=False)
        built = coverage(3)
        saturated = coverage(12, flow=1)
        assert 0 < fixed < built <= saturated, (fixed, built, saturated)
        np.testing.assert_allclose(fixed, .15, atol=.01)
        np.testing.assert_allclose(saturated, .6, atol=.01)
        if not projected:
            np.testing.assert_allclose(built, .6*(1-.75**3), atol=.01)


if __name__ == '__main__':
    check(True)
    check(False)
