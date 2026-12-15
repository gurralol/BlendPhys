# SPDX-License-Identifier: GPL-2.0-or-later
"""Check that each smear dab reads a stable source independent of worker order."""
from pathlib import Path
import sys

import bpy
import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from assets_test import activate
from strokes import setup, paint, pixels, samples


def smear(projected, floating, workers, textured=True, grain=None, pickup=None, persistence=0, dry=0):
    ctx, image, transform = setup(512, floating, projected, 144)
    scene = bpy.context.scene
    scene.render.threads_mode = 'FIXED'
    scene.render.threads = workers
    y, x = np.indices((512, 512))
    rgba = np.stack(((x // 19) % 2, (y // 21) % 2, (x + y) % 64 / 64, np.ones_like(x)), axis=2)
    image.pixels.foreach_set(rgba.astype(np.float32).ravel())
    image.update()
    before = pixels(image)
    brush = activate(ctx, 'Textured Smudge')
    settings = brush.texture_paint_settings
    settings.use_deposition = pickup is not None
    brush.flow = dry
    brush.wet_mix = pickup or 0
    brush.wet_persistence = persistence
    settings.grain_strength = 0.9 if grain else 0
    if grain:
        settings.grain_mapping = grain
        settings.grain_scale = .1
    if not textured:
        brush.mask_texture = None
    paint(ctx, samples(transform, 'curve', 144, count=24))
    result = pixels(image)
    assert np.count_nonzero(before != result) > 100
    np.testing.assert_array_equal(result[3::4], before[3::4])
    return result


if __name__ == '__main__':
    for floating in (False, True):
        for projected in (False, True):
            expected = smear(projected, floating, 1)
            for _ in range(2):
                np.testing.assert_array_equal(expected, smear(projected, floating, 4))
            plain = smear(projected, floating, 4, textured=False)
            assert np.count_nonzero(expected != plain) > 100
            canvas = smear(projected, floating, 4, grain='CANVAS')
            assert np.count_nonzero(expected != canvas) > 100
            tip = smear(projected, floating, 4, grain='TIP')
            assert np.count_nonzero(tip != canvas) > 100
            surface = smear(projected, floating, 4, grain='OBJECT')
            if projected:
                assert np.count_nonzero(surface != canvas) > 100
            else:
                np.testing.assert_array_equal(surface, canvas)
            np.testing.assert_array_equal(expected, smear(projected, floating, 4, pickup=0))
            wet = smear(projected, floating, 1, pickup=.8)
            assert np.count_nonzero(expected != wet) > 100
            carried = smear(projected, floating, 1, pickup=.8, persistence=.95)
            assert np.count_nonzero(wet != carried) > 100
            np.testing.assert_array_equal(carried, smear(projected, floating, 4, pickup=.8, persistence=.95))
            pigment = smear(projected, floating, 4, pickup=0, dry=1)
            assert np.count_nonzero(pigment != wet) > 100
            np.testing.assert_array_equal(pigment, smear(projected, floating, 1, pickup=1, dry=1))
            mixed = smear(projected, floating, 4, pickup=.8, dry=.5)
            assert np.count_nonzero(mixed != wet) > 100
            assert np.count_nonzero(mixed != pigment) > 100
            print("PASS smear", projected, floating, flush=True)
