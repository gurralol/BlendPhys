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
    mat.use_nodes = True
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


def generate(folder, build, width):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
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
