# SPDX-License-Identifier: GPL-2.0-or-later
"""Generate two editable portrait studies with -- OUTPUT_DIRECTORY."""
from pathlib import Path
import math
import sys

import bpy
import numpy as np
from mathutils import Vector
from bl_operators import character_form as form

sys.path.insert(0, str(Path(__file__).parent / "stylized"))
from scenes import bust, part
from showcase import detail

folder = Path(sys.argv[-1])
folder.mkdir(exist_ok=True, parents=True)


def studio():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.render.engine = 'CYCLES'
    scene.cycles.samples = 12
    scene.cycles.use_denoising = True
    scene.render.resolution_x = 640
    scene.render.resolution_y = 760
    scene.render.resolution_percentage = 100
    scene.world = bpy.data.worlds.new("Slate")
    scene.world.color = (.034, .051, .067)
    for pos, power, color, size in [
        ((-3, -4, 4), 550, (1., .83, .67), 3),
        ((4, -4, 1), 250, (.62, .8, 1.), 4),
        ((2, 2, 3), 730, (1., .76, .52), 2),
    ]:
        bpy.ops.object.light_add(type='AREA', location=pos)
        light = bpy.context.object
        light.rotation_euler = (-Vector(pos)).to_track_quat('-Z', 'Y').to_euler()
        light.data.energy = power
        light.data.color = color
        light.data.size = size


def finish(name, obj, angle, scale, center):
    scene = bpy.context.scene
    bpy.ops.object.camera_add(location=(angle, -11, 1.1))
    camera = scene.camera = bpy.context.object
    camera.rotation_euler = (Vector((0, 0, center)) - camera.location).to_track_quat('-Z', 'Y').to_euler()
    camera.data.type = 'ORTHO'
    camera.data.ortho_scale = scale
    bpy.ops.object.select_all(action='DESELECT')
    bpy.context.view_layer.objects.active = obj
    obj.select_set(True)
    for area in bpy.context.screen.areas:
        if area.type == 'VIEW_3D':
            area.spaces.active.region_3d.view_perspective = 'CAMERA'
            area.spaces.active.shading.color_type = 'MATERIAL'
    scene.render.filepath = "//" + name + ".png"
    bpy.ops.wm.save_as_mainfile(filepath=str(folder / (name + ".blend")), compress=True)
    bpy.ops.render.render(write_still=True)
    names = [key.name for key in obj.data.shape_keys.key_blocks]
    coords = form.read(obj.active_shape_key.points, 'co')
    bpy.ops.wm.open_mainfile(filepath=str(folder / (name + ".blend")))
    restored = bpy.context.object
    assert [key.name for key in restored.data.shape_keys.key_blocks] == names
    np.testing.assert_array_equal(form.read(restored.active_shape_key.points, 'co'), coords)
    assert form.editable_layer(restored)
    print("Reopened", name, names, flush=True)


def layer(obj, name, tool, marks):
    bpy.ops.object.select_all(action='DESELECT')
    bpy.context.view_layer.objects.active = obj
    obj.select_set(True)
    bpy.ops.sculpt.character_layer()
    obj.active_shape_key.name = name
    mesh = obj.data
    evaluated = obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data
    xyz = form.read(evaluated.vertices, 'co')
    normals = form.read(evaluated.vertices, 'normal')
    patch = form.engine.Surface(xyz, normals, form.read(mesh.edges, 'vertices', 2, np.int32),
                                form.protection(mesh))
    for x, z, radius, strength in marks:
        ok, center, normal, _ = obj.ray_cast((x, -3, z), (0, 1, 0))
        assert ok
        ids = np.flatnonzero(form.engine.length(xyz - np.array(center)) < radius)
        patch.dab(ids, np.array(center), np.array(normal), np.array([1., 0., 0.]),
                  radius, 1., strength, tool)
    data = obj.active_shape_key.data
    assert np.any(patch.xyz != xyz)
    data.foreach_set('co', (form.read(data, 'co') + (patch.xyz - xyz)).ravel())
    mesh.shape_keys.update_tag()
    bpy.context.view_layer.update()


def stylized():
    studio()
    bust()
    detail("bust")
    fabric = bpy.data.objects["Cape"].active_material.node_tree
    weave = fabric.nodes.new("ShaderNodeTexNoise")
    weave.inputs["Scale"].default_value = 110
    bump = fabric.nodes.new("ShaderNodeBump")
    bump.inputs["Strength"].default_value = .25
    bump.inputs["Distance"].default_value = .018
    fabric.links.new(weave.outputs["Fac"], bump.inputs["Height"])
    fabric.links.new(bump.outputs[0], next(n for n in fabric.nodes if n.type == 'BSDF_PRINCIPLED').inputs["Normal"])
    for ob in bpy.context.scene.objects:
        if ob.type == 'MESH' and ob.name != 'Face' and not ob.name.startswith(('Brooch', 'Sun ray')):
            mod = ob.modifiers.new("Finish", 'SUBSURF')
            mod.levels = mod.render_levels = 2
    obj = bpy.data.objects["Face"]
    bpy.context.view_layer.objects.active = obj
    modifier = obj.modifiers.new("Surface", 'SUBSURF')
    modifier.levels = 4
    bpy.ops.object.modifier_apply(modifier=modifier.name)
    layer(obj, "Cheek pads", "Fat Pad", [(s * .46, -.2, .28, .8) for s in (-1, 1)])
    layer(obj, "Dimples", "Tissue", [(s * .21, -.4, .096, .51) for s in (-1, 1)])
    finish("Sunstone", obj, 1.3, 3.92, -.04)


def anatomy():
    studio()
    clay = (.38, .225, .142)
    # Elliptical sections from chin to crown with independently shaped front and back depths.
    n, m = 384, 300
    z, t = np.meshgrid(np.linspace(-.9, 1.48, m), np.arange(n) * (2 * math.pi / n), indexing='ij')
    levels = [-.9, -.875, -.81, -.68, -.52, -.33, -.1, .2, .5, .82, 1.06, 1.25, 1.4, 1.47, 1.48]

    def curve(values):
        result = np.interp(z, levels, values)
        for _ in range(110):
            result[1:-1] = .25 * result[:-2] + .5 * result[1:-1] + .25 * result[2:]
        return result

    width = curve([.01, .16, .29, .45, .57, .64, .68, .74, .745, .76, .7, .56, .34, .12, .01])
    front = curve([.68, .8, .86, .88, .85, .86, .865, .86, .88, .84, .75, .59, .34, .08, .02])
    back = curve([-.66, -.52, -.34, -.08, .14, .44, .75, .95, 1., .99, .89, .68, .44, .2, .02])
    x = width * np.sin(t)
    y = (back - front) / 2 - (back + front) / 2 * np.cos(t)
    a = abs(x)

    def g(cx, cz, sx, sz):
        return np.exp(-((a-cx)/sx)**2 - ((z-cz)/sz)**2)

    relief = .08 * g(.43, .04, .22, .21) + .065 * g(.36, .44, .26, .09)
    relief -= .145 * g(.3, .263, .192, .13) + .045 * g(.46, -.32, .13, .22)
    relief += .146 * g(0, .13, .099, .32) + .212 * g(0, -.057, .12, .119)
    relief += .123 * g(.119, -.105, .062, .069) - .07 * g(.09, -.144, .036, .026)
    relief += .024 * g(.045, -.23, .025, .097)
    line = z + .37 - .011 * np.exp(-((a-.08)/.06)**2) - .03 * (a/.28)**2
    lips = np.exp(-(a/.255)**4)
    relief += lips * (.073*np.exp(-((line-.041)/.04)**2) + .085*np.exp(-((line+.05)/.05)**2)
                      - .035*np.exp(-(line/.014)**2))
    relief -= .025 * g(.25, -.34, .029, .04) + .04 * g(0, -.54, .17, .05)
    relief += .04 * g(0, -.68, .2, .11)
    u = (a - .31) / .191
    eye = z - .25 - .024*u
    rim = np.maximum(0., 1-u**2)
    relief += np.exp(-u**6) * (.05*np.exp(-((eye-.073*rim)/.034)**2)
                               + .043*np.exp(-((eye+.054*rim)/.032)**2))
    y -= relief * np.clip(np.cos(t) * 3, 0, 1)
    verts = np.stack((x, y, z), axis=-1).reshape(-1, 3)
    faces = [(j*n+i, j*n+(i+1)%n, (j+1)*n+(i+1)%n, (j+1)*n+i)
             for j in range(m-1) for i in range(n)]
    faces.extend([tuple(reversed(range(n))), tuple(range((m-1)*n, m*n))])
    mesh = bpy.data.meshes.new("Portrait")
    mesh.from_pydata(verts.tolist(), [], faces)
    obj = bpy.data.objects.new("Anatomy", mesh)
    bpy.context.collection.objects.link(obj)
    mesh.polygons.foreach_set('use_smooth', np.ones(len(faces), dtype=bool))
    neck = part("Neck", "uv_sphere", (0, .09, -.92), (.44, .49, .92), clay)
    mesh.materials.append(neck.active_material)
    shoulders = part("Shoulders", "uv_sphere", (0, .1, -1.74), (1.38, .68, .54), clay)
    pieces = [neck, shoulders]
    for sign in (-1, 1):
        pieces.append(part("Trapezius", "uv_sphere", (sign * .51, .19, -1.29),
                           (.66, .39, .24), clay, angle=sign*.53))
        pieces.append(part("Sternomastoid", "uv_sphere", (sign * .266, -.148, -.99),
                           (.119, .163, .63), clay, angle=sign*.36))
    bpy.ops.object.select_all(action='DESELECT')
    for piece in pieces:
        piece.select_set(True)
    bpy.context.view_layer.objects.active = neck
    bpy.ops.object.join()
    neck.data.remesh_voxel_size = .029
    bpy.ops.object.voxel_remesh()
    smooth = neck.modifiers.new("Blend", 'SMOOTH')
    smooth.factor = .9
    smooth.iterations = 18
    bpy.ops.object.modifier_apply(modifier=smooth.name)
    bpy.ops.object.shade_smooth()
    part("Plinth", "cylinder", (0, .1, -2.13), (1.13, .66, .16), (.065, .058, .047), .03)
    for s in (-1, 1):
        part("Ear", "uv_sphere", (s*.728, -.01, .055), (.111, .155, .273), clay, angle=s*.18)
        part("Concha", "uv_sphere", (s*.74, -.14, .055), (.063, .035, .15), (.24, .12, .073))
        part("Eye", "uv_sphere", (s*.31, -.698, .25), (.177, .082, .074), clay, angle=-s*.12)
        part("Iris", "uv_sphere", (s*.30, -.777, .25), (.061, .009, .061), (.25, .143, .095))
        part("Pupil", "uv_sphere", (s*.30, -.785, .25), (.024, .006, .024), (.073, .045, .032))
    layer(obj, "Malar volume", "Fat Pad", [(s*.42, .02, .26, .52) for s in (-1, 1)])
    layer(obj, "Brow ridge", "Muscle", [(s*.3, .455, .26, .59) for s in (-1, 1)])
    layer(obj, "Forehead", "Wrinkle", [(0, z, .39, .17) for z in (.65, .71, .77)])
    layer(obj, "Surface grain", "Pores", [(s*.36, .02, .28, .28) for s in (-1, 1)])
    # A procedural fine clay grain remains editable in the shader.
    tree = neck.active_material.node_tree
    noise = tree.nodes.new("ShaderNodeTexNoise")
    noise.inputs['Scale'].default_value = 145
    bump = tree.nodes.new("ShaderNodeBump")
    bump.inputs['Strength'].default_value = .18
    bump.inputs['Distance'].default_value = .01
    tree.links.new(noise.outputs['Fac'], bump.inputs['Height'])
    shader = next(node for node in tree.nodes if node.type == 'BSDF_PRINCIPLED')
    tree.links.new(bump.outputs[0], shader.inputs['Normal'])
    finish("Sienna", obj, 4.8, 4.23, -.41)


if __name__ == "__main__":
    stylized()
    anatomy()
