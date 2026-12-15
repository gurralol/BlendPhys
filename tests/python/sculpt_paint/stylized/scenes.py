# SPDX-License-Identifier: GPL-2.0-or-later
"""Run in background Blender with -- <new output directory>. Generate lit and unlit fixtures."""

import math
from pathlib import Path
import sys

import bpy
from mathutils import Vector


def part(name, shape, center, radii, color=(0.46, 0.39, 0.32), bevel=0, angle=0):
    bpy.ops.object.select_all(action='DESELECT')
    getattr(bpy.ops.mesh, 'primitive_' + shape + '_add')(location=center)
    ob = bpy.context.object
    ob.name = name
    ob.scale = radii
    bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
    ob.rotation_euler.y = angle
    if bevel:
        mod = ob.modifiers.new("Round edges", 'BEVEL')
        mod.width = bevel
        mod.segments = 4
        bpy.ops.object.modifier_apply(modifier=mod.name)
    if shape in {'uv_sphere', 'torus'}:
        for poly in ob.data.polygons:
            poly.use_smooth = True
    mat = bpy.data.materials.new(name)
    mat.diffuse_color = (*color, 1)
    bsdf = mat.node_tree.nodes.get('Principled BSDF')
    bsdf.inputs['Base Color'].default_value = mat.diffuse_color
    ob.data.materials.append(mat)
    return ob


def geometry():
    panel = part("Canvas", "plane", (-2.5, 0, 1.25), (1, 1, 1))
    panel.rotation_euler.x = math.pi / 2
    part("Sphere", "uv_sphere", (0, 0, 1.25), (1, 1, 1))
    part("Cylinder", "cylinder", (2.5, 0, 1.25), (.85, .85, 1))
    part("Bevel", "cube", (-2.5, 0, -1.25), (.9, .9, .9), bevel=.2)
    ring = part("Curvature", "torus", (0, 0, -1.25), (.8, .8, .8))
    ring.rotation_euler.x = 1.15
    seam = part("UV seam", "cube", (2.5, 0, -1.25), (.7, .7, .85))
    seam.rotation_euler.z = math.pi / 4
    for edge in seam.data.edges:
        edge.use_seam = True
    bpy.ops.object.mode_set(mode='EDIT')
    bpy.ops.mesh.select_all(action='SELECT')
    bpy.ops.uv.smart_project(island_margin=.04)
    bpy.ops.object.mode_set(mode='OBJECT')


BRASS = (.82, .43, .11)
INK = (.035, .022, .057)
TEAL = (.025, .24, .24)
LEATHER = (.32, .092, .04)


def bust():
    skin = (.86, .43, .28)
    hair = (.15, .043, .055)
    ball = "uv_sphere"
    part("Cape", ball, (0, 0, -1.12), (1.22, .58, .54), TEAL)
    part("Neck", ball, (0, 0, -.62), (.36, .34, .6), skin)
    part("Brooch", "cube", (0, -.56, -1), (.18, .07, .18), BRASS, .05, .785)
    part("Bob", ball, (0, .24, .34), (1.04, .85, 1.22), hair)
    part("Face", ball, (0, -.12, .32), (.87, .79, 1), skin)
    part("Nose", ball, (0, -.89, .14), (.09, .09, .08), skin)
    part("Smile", ball, (0, -.82, -.11), (.13, .025, .022), hair)
    for k in (-1, 1):
        part("Ear", ball, (.86*k, -.1, .14), (.19, .13, .26), skin)
        part("Earring", ball, (.94*k, -.2, -.12), (.065, .065, .15), BRASS)
        part("Temple", ball, (.79*k, -.36, .63), (.15, .24, .64), hair, angle=-.23*k)
        part("Bangs", ball, (.39*k, -.62, 1.05), (.56, .27, .33), hair, angle=.48*k)
        part("Brow", ball, (.34*k, -.815, .63), (.17, .03, .038), hair, angle=.12*k)
        part("Eye", ball, (.34*k, -.85, .36), (.15, .075, .19), INK)
        part("Glint", ball, (.34*k-.04, -.92, .425), (.046, .022, .046), (1, .92, .75))


def chest():
    for i in range(5):
        part("Plank", "cube", ((i-2)*.61, 0, -.38), (.302, .81, .61),
             (.46-.032*i, .16-.01*i, .056), .035)
    part("Lid", "cube", (0, 0, .62), (1.55, .84, .37), LEATHER, .19)
    for k in (-1, 1):
        part("Band", "cube", (k*1.17, 0, 0), (.115, .875, 1.04), TEAL, .075)
        for z in (-.77, .05, .66):
            part("Stud", "uv_sphere", (k*1.17, -.88, z), (.065, .04, .065), BRASS)
    part("Escutcheon", "cube", (0, -.88, .21), (.26, .07, .32), BRASS, .065)
    part("Lock", "uv_sphere", (0, -.95, .25), (.09, .025, .09), INK)
    part("Slot", "cube", (0, -.95, .15), (.035, .02, .09), INK, .01)


def satchel():
    part("Body", "cube", (0, 0, -.13), (1.42, .48, .98), LEATHER, .25)
    part("Handle", "cube", (0, 0, 1.12), (.67, .1, .085), LEATHER, .08)
    part("Flap", "cube", (0, -.44, .36), (1.39, .16, .55), TEAL, .15)
    for k in (-1, 1):
        part("Loop", "cube", (.59*k, 0, .94), (.08, .1, .21), LEATHER, .06)
        part("Strap", "cube", (.87*k, -.6, .08), (.145, .055, .8), LEATHER, .05)
        part("Clasp", "cube", (.87*k, -.66, -.28), (.18, .04, .12), BRASS, .04)
        for i in range(10):
            part("Stitch", "cube", (k*(.06+i*.12), -.598, -.06), (.035, .01, .01),
                 (.94, .64, .29), .007)
    for i in range(3):
        part("Inlay", "cube", ((i-1)*.32, -.603, .37), (.1, .015, .1), BRASS, .01, .785)


def generate(folder, build, width):
    if bpy.app.background:
        bpy.ops.wm.read_factory_settings(use_empty=True)
    else:
        for ob in list(bpy.context.scene.objects):
            bpy.data.objects.remove(ob, do_unlink=True)
    scene = bpy.context.scene
    scene.render.film_transparent = False
    scene.render.engine = 'CYCLES'
    scene.cycles.samples = 8
    scene.render.resolution_x = 960
    scene.render.resolution_y = 720
    scene.render.resolution_percentage = 100
    scene.view_settings.view_transform = 'Standard'
    scene.world = bpy.data.worlds.new("Studio")
    scene.world.color = (.18, .18, .18)
    build()
    meshes = [ob for ob in scene.objects if ob.type == 'MESH']
    assert meshes and all(ob.data.uv_layers.active for ob in meshes)
    bpy.ops.object.camera_add(location=(0, -12, 2))
    camera = scene.camera = bpy.context.object
    camera.rotation_euler = (-camera.location).to_track_quat('-Z', 'Y').to_euler()
    camera.data.type = 'ORTHO'
    camera.data.ortho_scale = width
    for pos, power in [((-4, -5, 6), 800), ((4, -3, 1), 250)]:
        bpy.ops.object.light_add(type='AREA', location=pos)
        light = bpy.context.object
        light.rotation_euler = (-Vector(pos)).to_track_quat('-Z', 'Y').to_euler()
        light.data.energy = power
        light.data.size = 5
    bpy.context.view_layer.update()
    from bpy_extras.object_utils import world_to_camera_view
    for ob in meshes:
        for v in ob.data.vertices:
            p = world_to_camera_view(scene, camera, ob.matrix_world @ v.co)
            assert 0 < p.x < 1 and 0 < p.y < 1, ob.name
    bpy.ops.object.select_all(action='DESELECT')
    meshes[0].select_set(True)
    bpy.context.view_layer.objects.active = meshes[0]
    for screen in bpy.data.screens:
        for area in screen.areas:
            if area.type == 'VIEW_3D':
                space = area.spaces.active
                space.region_3d.view_perspective = 'CAMERA'
                space.shading.light = 'FLAT'
                space.shading.color_type = 'MATERIAL'
                space.shading.show_specular_highlight = False
    bpy.ops.wm.save_as_mainfile(filepath=str(folder / (build.__name__ + '.blend')))


if __name__ == "__main__":
    output = Path(sys.argv[sys.argv.index('--') + 1]).resolve()
    output.mkdir(parents=True)
    generate(output, geometry, 8)
    generate(output, bust, 5)
    generate(output, chest, 4.5)
    generate(output, satchel, 4.3)
