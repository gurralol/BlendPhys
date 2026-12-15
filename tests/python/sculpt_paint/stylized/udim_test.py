# SPDX-License-Identifier: GPL-2.0-or-later
"""Read independent UDIM buffers through stack compositing, packing and export."""
import tempfile
from pathlib import Path

import bpy
import numpy as np
from bl_operators.paint_stack import composite, tile_buffer
from bl_operators.paint_export import export_maps


mat = bpy.context.object.active_material
stack = mat.paint_stack
stack.tile_count = 2
stack.resolution = 64
assert bpy.ops.material.paint_stack_setup() == {'FINISHED'}
image = stack.active.coverage
assert len(image.packed_files) == 2
for i, tile in enumerate(image.tiles):
    assert tile.number == 1001+i and tile.size[:] == (64, 64)
    values = np.zeros(64*64*4, dtype=np.float32)
    values[3::4] = i
    tile.pixels.foreach_set(values)
image.update()
assert image.pixels[3] == 0 and image.tiles[1].pixels[3] == 1
assert bpy.ops.material.paint_layer_edit(action='COPY') == {'FINISHED'}
assert stack.active.coverage.tiles[1].pixels[3] == 1
assert bpy.ops.material.paint_layer_mask() == {'FINISHED'}
assert np.all(composite(stack, 'color', tile=1001)[1] == 0)
assert np.all(composite(stack, 'color', tile=1002)[1] == 1)
assert bpy.ops.material.paint_stack_merge() == {'FINISHED'}
assert stack.results[-1].color.tiles[1].pixels[3] == 1
assert bpy.ops.material.paint_stack_pack() == {'FINISHED'}
with tempfile.TemporaryDirectory() as folder:
    file = str(Path(folder) / "paint.blend")
    bpy.ops.wm.save_as_mainfile(filepath=file)
    bpy.ops.wm.open_mainfile(filepath=file)
    mat = bpy.context.object.active_material
    stack = mat.paint_stack
    assert stack.tile_count == 2
    for layer in stack.layers:
        assert tile_buffer(layer.coverage, 1001).pixels[3] == 0
        assert tile_buffer(layer.coverage, 1002).pixels[3] == 1
    stack.export_preset = 'UNLIT'
    path = export_maps(mat, folder)
    for i in range(2):
        output = bpy.data.images.load(str(path / ("color.%d.exr" % (1001+i))))
        assert output.pixels[3] == i
