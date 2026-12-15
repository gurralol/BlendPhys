# SPDX-License-Identifier: GPL-2.0-or-later
"""blender -b --factory-startup --python-exit-code 1 -P tools/painting/brushes.py -- OUTPUT.blend"""
from pathlib import Path
import sys

import bpy
import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from tips import masks
from preview import thumbnail


CATALOGS = {
    "Shape": ("c3607201-bd4e-5c05-94d5-7e79e00da504",
              ['Gouache', 'Palette Knife', 'Filbert', 'Oil Paint']),
    "Texture": ("5c8552c8-b41b-5de1-bdbd-5018ec5d19ea",
              ['Flat Bristle', 'Dry Brush', 'Chalk', 'Crosshatch', 'Stipple', 'Speckle']),
    "Detail": ("5b77541b-0ddd-5bcb-b492-8556a7fa1556",
              ['Chisel', 'Tapered Ink', 'Edge Highlight']),
    "Blend": ("ac7182e0-150f-5a46-88e3-39d2828aeb09",
              ['Soft Glaze', 'Watercolor', 'Textured Smudge', 'Soft Blender',
               'Wet Filbert', 'Loaded Bristle', 'Dry Scumble']),
}
CATEGORY = {name: key for key, (_, names) in CATALOGS.items() for name in names}

# Diameter, spacing, strength, pressure size, pressure strength, rake, buildup, description.
PRESETS = {
    'Gouache': (48, 12, .94, False, True, False, False, "Block in opaque color with a broken edge"),
    'Flat Bristle': (55, 9, .88, True, True, True, False, "Turn a broad bristle tip along the stroke"),
    'Dry Brush': (58, 18, .78, False, True, True, False, "Drag separated fibers over underlying color"),
    'Filbert': (42, 7, .82, True, True, True, False, "Model soft forms with a rounded flat tip"),
    'Palette Knife': (64, 15, 1, True, False, False, False, "Cut angular planes with an asymmetric blade"),
    'Soft Glaze': (77, 9, .12, False, True, False, True, "Build translucent gradients with repeated passes"),
    'Chalk': (39, 21, .71, False, True, False, False, "Shade with a grainy powder edge"),
    'Oil Paint': (52, 11, .83, True, True, True, False, "Leave uneven streaks along forms"),
    'Watercolor': (74, 16, .29, False, True, False, False, "Layer translucent broken washes"),
    'Chisel': (35, 7, 1, True, False, False, False, "Draw crisp angled calligraphic strokes"),
    'Tapered Ink': (11, 5, 1, True, False, False, False, "Use pen pressure to taper an opaque line"),
    'Edge Highlight': (24, 6, .86, True, True, True, False, "Pick out a narrow broken highlight"),
    'Crosshatch': (46, 85, .83, True, True, False, False, "Stamp diagonal groups of lines"),
    'Stipple': (48, 47, .86, False, True, False, True, "Build tonal patches from scattered dots"),
    'Speckle': (82, 62, .94, False, True, False, True, "Scatter fine flecks of wear"),
    'Soft Blender': (62, 7, .38, False, True, False, False, "Feather boundaries with a soft round footprint"),
    'Wet Filbert': (52, 9, .65, True, True, True, False, "Pull a long ribbon of wet paint around a form"),
    'Loaded Bristle': (55, 11, .77, True, True, True, False, "Work fresh color into a wet edge with visible fibers"),
    'Dry Scumble': (48, 19, .68, False, True, False, False, "Break a dry layer of color over underlying paint"),
    'Textured Smudge': (44, 8, .63, True, True, True, False, "Drag color through separated fibers"),
}


# Surface pickup, persistence, sample radius, dry pigment, grain strength, scale.
MIXERS = {
    'Soft Blender': (.48, .12, .38, 0, 0, .1),
    'Wet Filbert': (.82, .89, .43, .06, .06, .25),
    'Loaded Bristle': (.56, .64, .5, .42, .16, .08),
    'Dry Scumble': (.24, .26, .33, .77, .68, .035),
}


# Flow, stroke opacity, pressure flow, buildup. Discrete and smear tips retain legacy behavior.
DEPOSITION = {
    'Gouache': (.82, .96, True, True),
    'Flat Bristle': (.76, .93, True, False),
    'Dry Brush': (.93, .78, True, False),
    'Filbert': (.34, .87, True, True),
    'Palette Knife': (1.0, 1.0, False, False),
    'Soft Glaze': (.075, .32, True, True),
    'Chalk': (.74, .78, True, False),
    'Oil Paint': (.65, .92, True, True),
    'Watercolor': (.16, .37, True, True),
    'Chisel': (1.0, 1.0, False, False),
    'Tapered Ink': (1.0, 1.0, False, False),
    'Edge Highlight': (.57, .90, True, True),
}


# Restrained variation preserves the distinct silhouette of each hand-authored tip.
DYNAMICS = {
    'Gouache': dict(size_jitter=.06, flow_jitter=.08, grain_strength=.17, grain_scale=.04),
    'Flat Bristle': dict(direction_smoothing=.11),
    'Dry Brush': dict(direction_smoothing=.07, flow_jitter=.16, grain_strength=.22,
                      grain_scale=.025, grain_mapping='CANVAS'),
    'Filbert': dict(direction_smoothing=.16, tilt_influence=.18, use_tip_pressure=True,
                    tip_flattening=.12),
    'Palette Knife': dict(size_jitter=.045, tip_jitter=.045),
    'Soft Glaze': dict(use_flow_jitter_pressure=True, flow_jitter=.025),
    'Chalk': dict(grain_mapping='CANVAS', grain_strength=.45, grain_scale=.05, size_jitter=.09),
    'Oil Paint': dict(direction_smoothing=.13, flow_jitter=.11, use_flow_jitter_pressure=True),
    'Watercolor': dict(flow_jitter=.16, grain_strength=.19, grain_scale=.21),
    'Chisel': dict(tilt_influence=.32),
    'Tapered Ink': dict(start_taper=.07, end_taper=.09, speed_size=.09),
    'Edge Highlight': dict(direction_smoothing=.09, flow_jitter=.06),
}


def make_brush(name, tip):
    diameter, spacing, strength, size_pressure, alpha_pressure, rake, buildup, description = PRESETS[name]
    brush = bpy.data.brushes.new(name, mode='TEXTURE_PAINT')
    brush.image_brush_type = 'SMEAR' if name in MIXERS or name == 'Textured Smudge' else 'DRAW'
    brush.size = diameter
    brush.spacing = spacing
    brush.strength = strength
    brush.use_pressure_size = size_pressure
    brush.use_pressure_strength = alpha_pressure
    brush.curve_distance_falloff_preset = 'CONSTANT'
    brush.use_accumulate = buildup
    if name in DEPOSITION:
        dep = brush.texture_paint_settings
        dep.use_deposition = True
        dep.flow, dep.opacity, dep.use_flow_pressure, dep.use_build_up = DEPOSITION[name]
        dep.use_spacing_compensation = dep.use_build_up
        for key, value in DYNAMICS[name].items():
            setattr(dep, key, value)
    if name in MIXERS:
        dep = brush.texture_paint_settings
        dep.use_deposition = True
        (brush.wet_mix, brush.wet_persistence, brush.wet_paint_radius_factor,
         brush.flow, dep.grain_strength, dep.grain_scale) = MIXERS[name]
        dep.grain_mapping = 'CANVAS'
    brush.stroke_method = 'SPACE'

    image = bpy.data.images.new(name + " Tip", tip.shape[1], tip.shape[0], alpha=False)
    image.colorspace_settings.name = 'Non-Color'
    rgba = np.ones((*tip.shape, 4), dtype=np.float32)
    rgba[:, :, :3] = tip[:, :, None]
    image.pixels.foreach_set(rgba.ravel())
    image.update()
    image.pack()
    image.filepath_raw = "//" + name + " Tip.png"
    texture = bpy.data.textures.new(name + " Mask", type='IMAGE')
    texture.image = image
    texture.extension = 'CLIP'
    texture.use_alpha = False
    brush.mask_texture = texture
    slot = brush.mask_texture_slot
    slot.mask_map_mode = 'VIEW_PLANE'
    slot.use_rake = rake
    if rake:
        # Blender rake adds a quarter turn. These masks run along local X.
        slot.angle = 1.5 * np.pi
    if name in {'Stipple', 'Speckle'}:
        slot.use_random = True
        slot.random_angle = np.pi
        brush.jitter = .23 if name == 'Speckle' else .08
    brush.asset_mark()
    brush.asset_data.description = description
    category = CATEGORY[name]
    brush.asset_data.catalog_id = CATALOGS[category][0]
    rotation = "Rake" if rake else "Random" if slot.use_random else "Fixed"
    for tag in ("Stylized Painting", category, rotation):
        brush.asset_data.tags.new(tag)
    preview = brush.preview_ensure()
    preview.image_size = (256, 256)
    preview.image_pixels_float[:] = thumbnail(brush, tip).ravel()
    return brush


def write(path):
    brushes = {make_brush(name, tip) for name, tip in masks() if name in PRESETS}
    assert len(brushes) == len(PRESETS)
    bpy.data.libraries.write(str(path), brushes, fake_user=True, compress=True)
    bpy.ops.wm.read_factory_settings(use_empty=True)
    with bpy.data.libraries.load(str(path), assets_only=True) as (source, target):
        assert set(source.brushes) == PRESETS.keys(), source.brushes
        target.brushes = source.brushes
    for brush in target.brushes:
        category = CATEGORY[brush.name]
        assert brush.use_paint_image and brush.asset_data.catalog_id == CATALOGS[category][0]
        assert category in brush.asset_data.tags
        assert brush.texture_paint_settings.use_deposition == (brush.name in DEPOSITION or brush.name in MIXERS)
        if brush.name in MIXERS:
            assert brush.image_brush_type == 'SMEAR'
            dep = brush.texture_paint_settings
            np.testing.assert_allclose((brush.wet_mix, brush.wet_persistence, brush.wet_paint_radius_factor,
                                        brush.flow, dep.grain_strength, dep.grain_scale), MIXERS[brush.name])
        for key, value in DYNAMICS.get(brush.name, {}).items():
            actual = getattr(brush.texture_paint_settings, key)
            assert actual == value if isinstance(value, str) else np.isclose(actual, value)
        assert brush.preview.image_size[:] == (256, 256)
        if brush.mask_texture_slot.use_rake:
            assert np.isclose(brush.mask_texture_slot.angle, 1.5 * np.pi)
        image = brush.mask_texture.image
        assert image.packed_file and image.size[:] == (256, 256)
        values = np.empty(len(image.pixels), dtype=np.float32)
        image.pixels.foreach_get(values)
        assert np.ptp(values[::4]) > .7, brush.name


if __name__ == '__main__':
    write(Path(sys.argv[sys.argv.index('--')+1]).resolve())
