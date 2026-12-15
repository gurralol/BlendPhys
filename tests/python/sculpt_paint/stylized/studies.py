# SPDX-License-Identifier: GPL-2.0-or-later
"""Run in a disposable foreground Blender process with -- <new folder> for painted, packed model studies."""
from pathlib import Path
import math
import sys

import bpy
import numpy as np
from mathutils import Vector
from bpy_extras.view3d_utils import location_3d_to_region_2d

sys.path.insert(0, str(Path(__file__).parent))
from scenes import generate, bust, chest, satchel
from strokes import pixels, paint, samples, set_view3d_context_override
from assets_test import activate


def decorate(obj, strokes):
    bpy.ops.object.select_all(action='DESELECT')
    bpy.context.view_layer.objects.active = obj
    obj.select_set(True)
    ctx = bpy.context.copy()
    set_view3d_context_override(ctx)
    region = ctx['region']
    view = ctx['area'].spaces.active.region_3d
    with bpy.context.temp_override(**ctx):
        bpy.ops.view3d.view_axis(type='FRONT')
    view.view_location = (0, 0, 0)
    view.view_distance = 5
    view.view_perspective = 'ORTHO'
    view.view_rotation = (0.70710678, 0.70710678, 0, 0)
    with bpy.context.temp_override(**ctx):
        bpy.ops.wm.redraw_timer(type="DRAW_WIN_SWAP", iterations=2)
    mat = obj.active_material
    tree = mat.node_tree
    size = 2048 if obj.name == "Flap" else 1024
    image = bpy.data.images.new(obj.name + " Paint", size, size, float_buffer=True)
    image.pixels.foreach_set(np.tile(np.array(mat.diffuse_color, dtype=np.float32), size*size))
    image.update()
    node = tree.nodes.new("ShaderNodeTexImage")
    node.image = image
    tree.nodes.active = node
    tree.links.new(node.outputs['Color'], tree.nodes['Principled BSDF'].inputs['Base Color'])
    bpy.context.view_layer.update()
    bpy.ops.paint.texture_paint_toggle()
    ctx = bpy.context.copy()
    set_view3d_context_override(ctx)

    def xy(x, z):
        return location_3d_to_region_2d(region, view, Vector((x, 0, z)))

    scale = (xy(1, 0) - xy(0, 0)).length
    bpy.ops.ed.undo_push(message="Paint study")
    before = pixels(image)
    for name, color, radius, curve in strokes:
        brush = activate(ctx, name)
        settings = bpy.context.tool_settings.image_paint.unified_paint_settings
        owner = settings if brush.use_unified_color else brush
        owner.color = color
        settings.size = round(2*radius*scale)
        events = samples(lambda x, y: xy(*curve((x-.2)/.6)), 'line', 2*radius*scale)
        for i, event in enumerate(events):
            event['pressure'] = .28 + .72*math.sin(math.pi*i/(len(events)-1))
            if brush.use_pressure_size:
                event["size"] *= event["pressure"]
        paint(ctx, events)
    changed = np.count_nonzero(before != pixels(image))
    print(obj.name, changed, flush=True)
    assert changed > 100, obj.name
    bpy.ops.paint.texture_paint_toggle()
    image.pack()
    view.view_perspective = "CAMERA"


def study(model):
    if model is bust:
        decorate(bpy.data.objects['Face'], [
            ('Soft Glaze', (.91, .21, .19), .2, lambda t, k=k: (k*(.29+.35*t), .065+.08*t))
            for k in (-1, 1)])
        decorate(bpy.data.objects['Cape'], [
            ('Flat Bristle', (.21, .71, .65), .07, lambda t, k=k: (k*(.23+.82*t), -.8-.41*t*t))
            for k in (-1, 1)])
    elif model is chest:
        for i, ob in enumerate(o for o in bpy.context.scene.objects if o.name.startswith('Plank')):
            decorate(ob, [
                ('Dry Brush', (.77, .39, .14), .045,
                 lambda t, j=j: (ob.location.x+j*.14+.035*math.sin(7*t+i+j), -.89+.99*t))
                for j in (-1, 0, 1)])
    else:
        decorate(bpy.data.objects['Flap'], [
            ('Tapered Ink', (1, .77, .35), .021,
             lambda t, k=k: (k*(.04+.59*t), .37+.23*math.sin(math.pi*t)))
            for k in (-1, 1)] + [
            ('Edge Highlight', (.44, .85, .75), .038, lambda t: (-1.24+2.48*t, .79))])


def main(folder):
    folder.mkdir(parents=True)
    for model, width in [(bust, 5), (chest, 4.5), (satchel, 4.3)]:
        generate(folder, model, width)
        study(model)
        bpy.ops.object.select_all(action="DESELECT")
        for area in bpy.context.screen.areas:
            if area.type == "VIEW_3D":
                area.spaces.active.shading.color_type = "TEXTURE"
                area.spaces.active.overlay.show_overlays = False
        scene = bpy.context.scene
        scene.render.filepath = str(folder / (model.__name__ + '.png'))
        scene.cycles.samples = 12
        bpy.ops.wm.save_as_mainfile(filepath=str(folder / (model.__name__ + '-painted.blend')))
        bpy.ops.render.render(write_still=True)


def run():
    try:
        bpy.ops.paint.texture_paint_toggle()
        main(Path(sys.argv[sys.argv.index('--')+1]).resolve())
    finally:
        bpy.ops.wm.quit_blender()


if __name__ == '__main__':
    assert not bpy.app.background and '--factory-startup' in sys.argv and not bpy.data.filepath
    bpy.ops.paint.texture_paint_toggle()
    bpy.app.timers.register(run, first_interval=2)
