# SPDX-License-Identifier: GPL-2.0-or-later
"""Move red pigment across a geometric edge between separated UV islands."""
from pathlib import Path
import sys

import bpy
import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from assets_test import activate
from strokes import paint, pixels, samples, set_view3d_context_override


def run(floating):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    mesh = bpy.data.meshes.new("Split UV")
    mesh.from_pydata([(x, 0, z) for z in (-1, 1) for x in (-1, 0, 1)], [],
                     [(0, 1, 4, 3), (1, 2, 5, 4)])
    uv = mesh.uv_layers.new()
    for i, loop in enumerate(mesh.loops):
        x, _, z = mesh.vertices[loop.vertex_index].co
        uv.uv[i].vector = ((x+1)*.25 + (.5 if i >= 4 else 0), .5 + .375*z)
    obj = bpy.data.objects.new("Split UV", mesh)
    bpy.context.collection.objects.link(obj)
    bpy.context.view_layer.objects.active = obj
    obj.select_set(True)
    bpy.context.view_layer.update()
    ctx = bpy.context.copy()
    set_view3d_context_override(ctx)
    with bpy.context.temp_override(**ctx):
        bpy.ops.view3d.view_axis(type='FRONT')
        bpy.ops.view3d.view_selected()
    bpy.ops.paint.texture_paint_toggle()
    bpy.ops.paint.add_texture_paint_slot(type='BASE_COLOR', slot_type='IMAGE', name="Canvas",
                                         width=128, height=128, float=floating)
    image = bpy.data.images["Canvas"]
    data = np.ones((128, 128, 4), dtype=np.float32)
    data[:, :, :3] = (0, 1, 0)
    data[:, :32, :3] = (1, 0, 0)
    data[:, 96:, :3] = (0, 0, 1)
    image.pixels.foreach_set(data.ravel())
    image.update()
    bpy.context.tool_settings.image_paint.seam_bleed = 0
    ctx = bpy.context.copy()
    set_view3d_context_override(ctx)
    brush = activate(ctx, 'Textured Smudge')
    brush.texture_paint_settings.use_deposition = True
    brush.wet_mix = .65
    brush.wet_persistence = .8
    brush.flow = 0
    region = ctx['region']
    bpy.context.tool_settings.image_paint.unified_paint_settings.size = 128
    bpy.ops.ed.undo_push(message="Canvas")
    paint(ctx, samples(lambda x, y: (region.width*(.5+.35*(x-.5)), region.height*y), 'line', 128))
    result = pixels(image).reshape(128, 128, 4)
    print("Red transfer and green contamination", result[:, 96:, 0].max(), result[:, 96:, 1].max())
    assert result[:, 96:, 0].max() > .03
    assert result[:, 96:, 1].max() < 1e-5
    np.testing.assert_array_equal(result[:, 32:96], data[:, 32:96])


for floating in (False, True):
    run(floating)
