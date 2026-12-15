# SPDX-License-Identifier: GPL-2.0-or-later
"""Smoke-test all dynamics controls with the installed Blender RNA definitions."""
from pathlib import Path
import sys

import bpy
from bl_ui.properties_paint_common import draw_paint_deposition, draw_texture_dynamics, uses_paint_deposition

sys.path.insert(0, str(Path(__file__).parent))
from assets_test import activate
from strokes import setup


class Layout:
    def __init__(self):
        self.controls = set()
        self.sections = set()

    def operator(self, name, **kwargs):
        assert self.operator_context == 'INVOKE_REGION_WIN'
        self.controls.add(name)

    def panel(self, identifier, **kwargs):
        self.sections.add(identifier)
        return self, self

    def label(self, *args, **kwargs):
        pass

    def row(self, **kwargs):
        return self

    def prop(self, owner, key, **kwargs):
        assert key in owner.bl_rna.properties, key
        self.controls.add(key)


if __name__ == '__main__':
    ctx, image, transform = setup(512, False, True)
    brush = activate(ctx, 'Flat Bristle')
    assert uses_paint_deposition(brush)
    brush.use_secondary_overlay = True
    props = brush.texture_paint_settings
    props.size_jitter = props.flow_jitter = .4
    props.use_build_up = True
    props.end_taper = .2
    props.grain_mapping = 'OBJECT'
    for mode in ('PAINT_TEXTURE', 'PAINT_2D'):
        layout = Layout()
        draw_paint_deposition(layout, brush)
        draw_texture_dynamics(layout, brush, mode)
        assert len(layout.sections) == 6
        assert {'use_build_up', 'use_spacing_compensation', 'paint.texture_brush_preview'} <= layout.controls
        assert {'opacity', 'flow', 'grain_mapping', 'extra_stamps', 'direction_smoothing',
                'mask_overlay_alpha', 'use_secondary_overlay', 'minimum_flow', 'tilt_influence', 'speed_size', 'end_taper'} <= layout.controls
    brush.color_type = 'GRADIENT'
    assert not uses_paint_deposition(brush)
