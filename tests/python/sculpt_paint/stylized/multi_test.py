# SPDX-License-Identifier: GPL-2.0-or-later
"""One projected stroke across adjacent faces with independent material stacks."""
from pathlib import Path
import sys
import bpy
import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from assets_test import activate
from strokes import paint, pixels, samples, set_view3d_context_override

bpy.ops.wm.read_factory_settings(use_empty=True)
mesh = bpy.data.meshes.new("Two panels")
mesh.from_pydata([(x, 0, z) for z in (-1, 1) for x in (-1, 0, 1)], [],
                 [(0, 1, 4, 3), (1, 2, 5, 4)])
uv = mesh.uv_layers.new()
for i, loop in enumerate(mesh.loops):
    x, _, z = mesh.vertices[loop.vertex_index].co
    uv.uv[i].vector = (x + (1 if i < 4 else 0), .5 + .375*z)
obj = bpy.data.objects.new("Two panels", mesh)
bpy.context.collection.objects.link(obj)
bpy.context.view_layer.objects.active = obj
obj.select_set(True)
for i in range(2):
    mat = bpy.data.materials.new("Panel")
    mesh.materials.append(mat)
    mesh.polygons[i].material_index = i
    obj.active_material_index = i
    mat.paint_stack.resolution = 128
    bpy.context.view_layer.update()
    assert bpy.ops.material.paint_stack_setup() == {'FINISHED'}
    mat.paint_stack.active.color = (i, 1-i, 0)
ctx = bpy.context.copy()
set_view3d_context_override(ctx)
with bpy.context.temp_override(**ctx):
    bpy.ops.view3d.view_axis(type='FRONT')
    bpy.ops.view3d.view_selected()
bpy.ops.paint.texture_paint_toggle()
assert bpy.ops.material.paint_all_slots() == {"FINISHED"}
ctx = bpy.context.copy()
set_view3d_context_override(ctx)
brush = activate(ctx, 'Gouache')
brush.use_alpha = True
region = ctx['region']


def read():
    return [pixels(mat.paint_stack.active.coverage) for mat in bpy.context.object.data.materials]


bpy.ops.ed.undo_push(message="Panels")
before = read()
paint(ctx, samples(lambda x, y: (region.width*x, region.height*y), 'line', 96))
after = read()
for orig, result in zip(before, after):
    assert np.count_nonzero(result[3::4] != orig[3::4]) > 50
bpy.ops.ed.undo()
np.testing.assert_array_equal(before, read())
bpy.ops.ed.redo()
np.testing.assert_array_equal(after, read())
