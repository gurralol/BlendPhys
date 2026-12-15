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


def main():
    source_file = Path(__file__).resolve().parents[4] / 'assets' / LIBRARY
    with bpy.data.libraries.load(str(source_file), assets_only=True) as (source, target):
        names = list(source.brushes)
    assert len(names) == 16
    for name in names:
        ctx, image, transform = setup(512, False, True, 128)
        if name == 'Textured Smudge':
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
