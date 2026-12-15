# SPDX-License-Identifier: GPL-2.0-or-later
"""Deterministic Texture Paint input fixtures. Run with blender -b --factory-startup -P."""

import math
from pathlib import Path
import sys

import bpy
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from modules.test_helpers import set_image_editor_context_override, set_view3d_context_override, generate_monkey, BackendType


def paths(t):
    angle = t * math.tau
    return {
        "line": (.2 + .6*t, .5),
        "curve": (.2 + .6*t, .5 + .18*math.sin(angle)),
        "spiral": (.5 + .3*t*math.cos(3*angle), .5 + .3*t*math.sin(3*angle)),
        "cross": (.5 + .25*math.sin(angle), .5 + .2*math.sin(2*angle)),
        "ramp": (.2 + .6*t, .5),
        "turn": (.2 + .6*t, .35 + .3*abs(2*t-1)),
        "repeat": (.5 - .3*math.cos(2*angle), .5),
    }


def samples(transform, path, diameter=32, count=65):
    result = []
    for i in range(count):
        t = i/(count-1)
        point = transform(*paths(t)[path])
        result.append(dict(name=path, mouse=point, mouse_event=point, is_start=i == 0,
                           location=(0, 0, 0), pressure=t if path == 'ramp' else 1.0,
                           size=diameter / 2, time=t, x_tilt=0, y_tilt=0))
    return result


def setup(size, floating, projected, diameter=32, brush="Paint Hard"):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.context.preferences.experimental.use_3d_texture_paint = False
    bpy.ops.ed.undo_push(message="Initial")
    ctx = bpy.context.copy()
    if projected:
        generate_monkey(BackendType.MESH)
        bpy.ops.paint.texture_paint_toggle()
        bpy.ops.paint.add_texture_paint_slot(type='BASE_COLOR', slot_type='IMAGE', name="Canvas",
                                             width=size, height=size, float=floating, alpha=True,
                                             color=(1, 1, 1, 1), generated_type='BLANK')
        image = bpy.data.images["Canvas"]
        ctx = bpy.context.copy()
        set_view3d_context_override(ctx)
        region = ctx['region']
        def transform(x, y):
            return (region.width*x, region.height*y)
    else:
        ctx = bpy.context.copy()
        ctx['screen'] = bpy.data.screens["Texture Paint"]
        set_image_editor_context_override(ctx)
        image = bpy.data.images.new("Canvas", size, size, float_buffer=floating)
        image.generated_color = (1, 1, 1, 1)
        space = ctx['area'].spaces.active
        space.image = image
        space.mode = 'PAINT'
        def transform(x, y):
            return ctx['region'].view2d.view_to_region(x, y, clip=False)
    bpy.ops.ed.undo_push(message="Canvas")
    with bpy.context.temp_override(**ctx):
        identifier = 'brushes/essentials_brushes-mesh_texture.blend/Brush/' + brush
        result = bpy.ops.brush.asset_activate(asset_library_type='ESSENTIALS', relative_asset_identifier=identifier)
        assert result == {'FINISHED'}
        assert bpy.context.tool_settings.image_paint.brush.name == brush, projected
        settings = bpy.context.tool_settings.image_paint.unified_paint_settings
        settings.size = diameter//2
        settings.color = (.08, .15, .31)
    return ctx, image, transform


def paint(ctx, events):
    with bpy.context.temp_override(**ctx):
        result = bpy.ops.paint.image_paint(stroke=events)
        assert result == {'FINISHED'}, result


def pixels(image):
    data = np.empty(len(image.pixels), dtype=np.float32)
    image.pixels.foreach_get(data)
    assert np.isfinite(data).all()
    return data


def check():
    for projected in (False, True):
        for floating in (False, True):
            for repeat in range(2):
                ctx, image, transform = setup(256, floating, projected)
                blank = pixels(image)
                for name in paths(0):
                    paint(ctx, samples(transform, name))
                data = pixels(image)
                assert np.count_nonzero(data != blank) > 250, (projected, floating)
                if repeat:
                    np.testing.assert_allclose(data, reference, atol=1e-5)
                else:
                    reference = data


if __name__ == "__main__":
    check()
