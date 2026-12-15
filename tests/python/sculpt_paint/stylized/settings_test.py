# SPDX-License-Identifier: GPL-2.0-or-later
"""Advanced texture settings must be opt-in, per brush, and persistent."""
from pathlib import Path
import tempfile

import bpy


def check():
    brush = bpy.data.brushes.new("Deposition", mode='TEXTURE_PAINT')
    settings = brush.texture_paint_settings
    assert settings.use_build_up and not settings.use_deposition
    assert settings.flow == settings.opacity == 1
    sculpt_flow = brush.flow
    settings.flow = .125
    settings.opacity = .625
    settings.use_deposition = True
    settings.use_flow_pressure = True
    settings.use_opacity_pressure = True
    settings.use_spacing_compensation = True
    settings.use_build_up = False
    assert brush.flow == sculpt_flow
    other = brush.copy()
    other.texture_paint_settings.flow = 2
    assert other.texture_paint_settings.flow == 1 and settings.flow == .125
    with tempfile.TemporaryDirectory() as folder:
        path = str(Path(folder) / "roundtrip.blend")
        bpy.data.libraries.write(path, {brush}, fake_user=True)
        bpy.ops.wm.read_factory_settings(use_empty=True)
        with bpy.data.libraries.load(path) as (source, target):
            target.brushes = ["Deposition"]
        data = target.brushes[0].texture_paint_settings
        assert data.flow == .125 and data.opacity == .625
        assert data.use_deposition and not data.use_build_up
        assert data.use_flow_pressure and data.use_opacity_pressure and data.use_spacing_compensation
    path = Path(__file__).resolve().parents[4] / "assets/brushes/essentials_brushes-mesh_texture.blend"
    with bpy.data.libraries.load(str(path)) as (source, target):
        target.brushes = ["Paint Hard", "Smear"]
    for brush in target.brushes:
        settings = brush.texture_paint_settings
        assert not settings.use_deposition and settings.use_build_up
        assert settings.flow == settings.opacity == 1


if __name__ == '__main__':
    check()
