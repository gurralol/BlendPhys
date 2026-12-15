# SPDX-License-Identifier: GPL-2.0-or-later
"""Reopen a standalone material asset after clearing the source file."""
import tempfile
from pathlib import Path

import bpy

mat = bpy.context.object.active_material
mat.paint_stack.resolution = 64
bpy.ops.material.paint_stack_setup()
mat.paint_stack.active.fill = True
bpy.ops.material.paint_layer_add()
bpy.ops.material.paint_layer_mask()
bpy.ops.material.paint_stack_pack()
with tempfile.TemporaryDirectory() as folder:
    assert bpy.ops.material.paint_write_asset(directory=folder) == {'FINISHED'}
    assert not mat.asset_data
    path, = list(Path(folder).glob("*/*.blend"))
    bpy.ops.wm.read_factory_settings(use_empty=True)
    with bpy.data.libraries.load(str(path), assets_only=True) as (source, dest):
        assert len(source.materials) == 1
        dest.materials = source.materials
    loaded = dest.materials[0]
    assert loaded.asset_data and len(loaded.paint_stack.layers) == 2
    assert loaded.paint_stack.active.mask.packed_file
    assert all(layer.coverage.packed_file for layer in loaded.paint_stack.layers)
