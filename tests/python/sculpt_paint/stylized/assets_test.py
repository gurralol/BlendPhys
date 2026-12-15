# SPDX-License-Identifier: GPL-2.0-or-later
"""Paint with every installed Stylized Painting asset."""
from pathlib import Path
import sys

import bpy
import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from strokes import setup, paint, pixels, samples

LIBRARY = 'brushes/blendphys_stylized.blend'


def activate(ctx, name):
    with bpy.context.temp_override(**ctx):
        result = bpy.ops.brush.asset_activate(asset_library_type='ESSENTIALS',
                                              relative_asset_identifier=LIBRARY + '/Brush/' + name)
        assert result == {'FINISHED'}
        brush = bpy.context.tool_settings.image_paint.brush
        assert brush.name == name and brush.mask_texture.image.packed_file, name
        return brush


def scatter(seed):
    ctx, image, transform = setup(512, False, True, 128)
    activate(ctx, 'Speckle')
    with bpy.context.temp_override(**ctx):
        result = bpy.ops.paint.image_paint(stroke=samples(transform, 'line', 128), stroke_seed=seed)
        assert result == {'FINISHED'}
    return pixels(image)


def masked(path='turn', tilt=0.0, **options):
    ctx, image, transform = setup(512, False, True, 128)
    brush = activate(ctx, 'Flat Bristle')
    for key, value in options.items():
        setattr(brush.texture_paint_settings, key, value)
    before = pixels(image)
    events = samples(transform, path, 128)
    for event in events:
        event['x_tilt'] = tilt
    with bpy.context.temp_override(**ctx):
        result = bpy.ops.paint.image_paint(stroke=events, stroke_seed=34)
        assert result == {'FINISHED'}
    return pixels(image) - before


def main():
    source_file = Path(__file__).resolve().parents[4] / 'assets' / LIBRARY
    with bpy.data.libraries.load(str(source_file), assets_only=True) as (source, target):
        names = list(source.brushes)
    assert len(names) == 20
    for name in names:
        ctx, image, transform = setup(512, False, True, 128)
        if name in {'Textured Smudge', 'Wet Filbert', 'Loaded Bristle', 'Soft Blender', 'Dry Scumble'}:
            paint(ctx, samples(transform, 'line', 96))
        brush = activate(ctx, name)
        assert brush.preview.image_size[:] == (256, 256)
        before = pixels(image)
        paint(ctx, samples(transform, 'curve', 128))
        changed = np.count_nonzero(before != pixels(image))
        print(name, changed, flush=True)
        assert changed > 100, name


if __name__ == '__main__':
    main()
    reference = scatter(107)
    np.testing.assert_array_equal(reference, scatter(107))
    assert np.count_nonzero(reference != scatter(108)) > 100
    smooth = masked(direction_smoothing=.75)
    assert np.count_nonzero(smooth) > 100
    assert np.count_nonzero(smooth != masked(direction_smoothing=0)) > 100
    np.testing.assert_array_equal(smooth, masked(direction_smoothing=.75))
    original = masked(tip_flattening=0, tilt_influence=0)
    assert np.count_nonzero(masked(tip_flattening=.7)) < np.count_nonzero(original)
    np.testing.assert_array_equal(original, masked(tip_flattening=.7, use_tip_pressure=True))
    np.testing.assert_array_equal(original, masked(tilt_influence=1))
    assert np.count_nonzero(original != masked(tilt=.65, tilt_influence=1)) > 100
    single = masked(scatter_across=.75, extra_stamps=0)
    multi = masked(scatter_across=.75, extra_stamps=4)
    assert np.count_nonzero(single) < np.count_nonzero(multi)
    np.testing.assert_array_equal(multi, masked(scatter_across=.75, extra_stamps=4))
    assert np.count_nonzero(single != masked(scatter_along=.75)) > 100
    tip = masked(grain_strength=.9, grain_scale=.1, grain_mapping='TIP')
    canvas = masked(grain_strength=.9, grain_scale=.1, grain_mapping='CANVAS')
    obj = masked(grain_strength=.9, grain_scale=.1, grain_mapping='OBJECT')
    assert np.count_nonzero(tip != canvas) > 100
    assert np.count_nonzero(obj != canvas) > 100
    np.testing.assert_array_equal(obj, masked(grain_strength=.9, grain_scale=.1, grain_mapping='OBJECT'))
