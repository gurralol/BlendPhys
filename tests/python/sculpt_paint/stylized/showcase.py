# SPDX-License-Identifier: GPL-2.0-or-later
"""Finish the three painted studies. Pass the studies directory and a new output directory."""
from pathlib import Path
import math
import sys

import bpy
import numpy as np
from mathutils import Vector

sys.path.insert(0, str(Path(__file__).parent))
from scenes import part, TEAL

GOLD = (.89, .46, .14)
MINT = (.16, .64, .52)
DARK = (.018, .059, .074)


def line(name, coords, radius, color):
    curve = bpy.data.curves.new(name, 'CURVE')
    curve.dimensions = '3D'
    curve.bevel_depth = radius
    curve.bevel_resolution = 2
    spline = curve.splines.new('POLY')
    spline.points.add(len(coords)-1)
    for p, xyz in zip(spline.points, coords):
        p.co = (*xyz, 1)
    ob = bpy.data.objects.new(name, curve)
    bpy.context.collection.objects.link(ob)
    mat = bpy.data.materials.get(name) or bpy.data.materials.new(name)
    mat.node_tree.nodes.get("Principled BSDF").inputs["Base Color"].default_value = (*color, 1)
    curve.materials.append(mat)


def ornament(x, y, z, scale):
    for i in range(8):
        angle = math.pi*i/4
        radius = scale if i % 2 == 0 else scale*.57
        part("Sun ray", "cube", (x+math.sin(angle)*radius*.58, y, z+math.cos(angle)*radius*.58),
             (.021*scale/.26, .012, radius*.34), GOLD, .009, angle)
    part("Jade", "uv_sphere", (x, y-.02, z), (.3*scale, .045, .3*scale), MINT)


def detail(model):
    if model == 'bust':
        ornament(0, -.67, -1, .21)
        for k in (-1, 1):
            for i in range(3):
                x, z = k*(.35+.073*i), .13+.034*(i % 2)
                y = -.12 - .79*math.sqrt(1-(x/.87)**2-(z-.32)**2)
                part("Freckle", "uv_sphere", (x, y-.005, z), (.015, .012, .012), (.48, .12, .065))
            for n in range(2):
                coords = []
                for t in np.linspace(.08, .95, 32):
                    x = k*(.17+.85*t)
                    z = -1.02-.20*t-.09*n
                    y = -.58*math.sqrt(max(.01, 1-(x/1.22)**2-((z+1.12)/.54)**2))
                    coords.append((x, y-.01, z))
                line("Collar gold", coords, .01, GOLD)
        ornament(.69, -.91, 1, .2)
        part("Pedestal", "cylinder", (0, 0, -1.59), (.88, .58, .12), DARK, .05)
        part("Pedestal rim", "cylinder", (0, 0, -1.53), (.9, .6, .025), GOLD, .012)
    elif model == 'chest':
        for z in (-.95, .19, .98):
            part("Binding", "cube", (0, 0, z), (1.57, .86, .052), DARK, .036)
            part("Gilt edge", "cube", (0, -.86, z+.035), (1.51, .013, .011), GOLD, .009)
        for k in (-1, 1):
            ornament(k*.68, -.857, .61, .26)
            for x in (1.065, 1.275):
                line("Band piping", [(k*x, -.88, -.89), (k*x, -.88, .93)], .009, GOLD)
            for z in (-.78, -.55, -.32, -.09):
                part("Inlaid tack", "cube", (k*.52, -.818, z), (.032, .01, .032), GOLD, .009, .785)
    else:
        ornament(0, -.502, -.64, .3)
        for k in (-1, 1):
            for i in range(12):
                z = -.63+i*.13
                for offset in (-.094, .094):
                    line("Waxed thread", [(k*.87+offset, -.66, z), (k*.87+offset, -.66, z+.057)], .007, GOLD)
            part("Buckle", "cube", (.87*k, -.706, -.28), (.108, .012, .052), DARK, .02)
            for z in (.09, .27, .45):
                part("Eyelet", "uv_sphere", (.87*k, -.66, z), (.025, .014, .025), GOLD)


def finish_layer(name, preset, color, strength):
    obj = bpy.data.objects[name]
    bpy.ops.object.select_all(action='DESELECT')
    bpy.context.view_layer.objects.active = obj
    obj.select_set(True)
    mat = obj.active_material
    stack = mat.paint_stack
    stack.resolution = 512
    assert bpy.ops.material.paint_stack_setup() == {'FINISHED'}
    layer = stack.active
    layer.name = "Pigment"
    layer.fill = True
    layer.color = color
    layer.opacity = .78
    assert bpy.ops.material.paint_style(create=True) == {'FINISHED'}
    assert bpy.ops.material.paint_style_preset(preset=preset) == {'FINISHED'}
    stack.active.name = "Surface marks"
    stack.active.style.finish = .46
    assert bpy.ops.material.paint_style() == {'FINISHED'}
    stack.active.opacity = strength
    layer = stack.layers[0]
    layer.opacity = .08
    assert bpy.ops.material.paint_stack_pack() == {'FINISHED'}


def scene_setup(model):
    scene = bpy.context.scene
    detail(model)
    if model == 'bust':
        finish_layer("Cape", 'GOUACHE', TEAL, .21)
        finish_layer("Bob", 'OIL', (.27, .063, .061), .44)
    elif model == 'chest':
        finish_layer("Plank", 'PARCHMENT', (.44, .156, .045), .18)
        finish_layer("Lid", 'OIL', (.54, .17, .058), .46)
    else:
        finish_layer("Body", 'PASTEL', (.28, .075, .032), .32)
        finish_layer("Flap", 'GOUACHE', TEAL, .19)
    for obj in scene.objects:
        if obj.type == 'LIGHT':
            obj.data.energy *= .61
        if obj.name.split('.')[0] in {'Stud', 'Gilt edge', 'Clasp', 'Brooch', 'Sun ray', 'Escutcheon'}:
            shader = obj.active_material.node_tree.nodes.get("Principled BSDF")
            shader.inputs["Metallic"].default_value = .66
            shader.inputs["Roughness"].default_value = .31
    bottom = {'bust': -1.715, 'chest': -1.05, 'satchel': -1.12}[model]
    part("Backdrop", "plane", (0, 0, bottom), (50, 50, 1), (.075, .108, .136))
    scene.camera.location = (1.75 if model == 'bust' else 4, -14, 3.15 if model == 'bust' else 4.25)
    scene.camera.rotation_euler = (-scene.camera.location).to_track_quat('-Z', 'Y').to_euler()
    scene.camera.data.ortho_scale = dict(bust=4.95, chest=4.7, satchel=4.45)[model]
    scene.render.resolution_x = 1120
    scene.render.resolution_y = 896
    scene.cycles.samples = 12
    scene.cycles.use_denoising = True
    scene.view_settings.view_transform = 'AgX'
    scene.view_settings.look = 'AgX - Medium High Contrast'
    bpy.ops.object.select_all(action='DESELECT')
    hero = next(ob for ob in scene.objects if ob.active_material and ob.active_material.paint_stack.layers)
    bpy.context.view_layer.objects.active = hero
    hero.select_set(True)
    for area in bpy.context.screen.areas:
        if area.type == 'VIEW_3D':
            area.spaces.active.region_3d.view_perspective = 'CAMERA'
            area.spaces.active.overlay.show_overlays = False
            area.spaces.active.shading.type = 'MATERIAL'


if __name__ == '__main__':
    source, output = map(Path, sys.argv[sys.argv.index('--')+1:])
    output.mkdir(parents=True)
    for model in ('satchel', 'chest', 'bust'):
        bpy.ops.wm.open_mainfile(filepath=str(source/(model+'-painted.blend')))
        scene_setup(model)
        bpy.context.scene.render.filepath = "//"+model+".png"
        bpy.ops.wm.save_as_mainfile(filepath=str(output/(model+'.blend')))
        bpy.ops.render.render(write_still=True)

    from bl_operators.paint_library import audit
    for model in output.glob("*.blend"):
        bpy.ops.wm.open_mainfile(filepath=str(model))
        stacks = [mat for mat in bpy.data.materials if mat.paint_stack.version]
        assert len(stacks) == 2 and bpy.context.object.active_material in stacks
        for mat in stacks:
            assert not audit(mat)
            assert mat.paint_stack.active.is_filter and mat.paint_stack.active.pigment.packed_file
