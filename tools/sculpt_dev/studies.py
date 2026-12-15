# SPDX-License-Identifier: GPL-2.0-or-later
"""Run with -b -P tools/sculpt_dev/studies.py -- INPUT_DIRECTORY OUTPUT_DIRECTORY."""
from pathlib import Path
import math
import sys

import bpy
import numpy as np
from mathutils import Quaternion, Vector
from bpy_extras.view3d_utils import location_3d_to_region_2d

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tests/python/sculpt_paint"))
from native_sculpt import positions, set_view3d_context_override
from sculpt_families import choose


def paint(obj, style):
    mesh = obj.data
    obj.active_material = obj.active_material.copy()
    mat = obj.active_material
    mat.name = "Porcelain" if style else "Burnished terracotta"
    # Separate front and back charts. Keep existing UV layers.
    uv = mesh.uv_layers.new(name="Portrait")
    mesh.uv_layers.active = uv
    uv.active_render = True
    xyz = positions(mesh)
    corners = np.empty(len(mesh.loops), np.int32)
    mesh.loops.foreach_get("vertex_index", corners)
    x, y, z = xyz[corners].T
    sizes = np.empty(len(mesh.polygons), np.int32)
    mesh.polygons.foreach_get("loop_total", sizes)
    back = np.repeat(np.add.reduceat(y, np.cumsum(sizes)-sizes) > 0, sizes)
    coords = np.stack((.25 + .245*x + .5*back, .5 + .37*z), axis=1)
    uv.uv.foreach_set("vector", coords.astype(np.float32).ravel())
    stack = mat.paint_stack
    stack.resolution = n = 1024
    bpy.ops.material.paint_stack_setup()
    v, u = np.mgrid[:n, :n]
    x = ((u+.5)/n-.25)/.245
    z = ((v+.5)/n-.5)/.37

    def spot(cx, cz, width, height):
        return np.exp(-((np.abs(x)-cx)/width)**2-((z-cz)/height)**2)

    def layer(label, color, coverage, opacity):
        if stack.active.name != "Paint 1":
            bpy.ops.material.paint_layer_add()
        item = stack.active
        item.name, item.opacity = label, opacity
        item.color = color
        item.lock_roughness = item.lock_height = item.lock_metallic = True
        rgba = np.ones((n, n, 4), dtype=np.float32)
        rgba[:, :, 3] = np.clip(coverage, 0, 1)
        item.coverage.pixels.foreach_set(rgba.ravel())
        item.coverage.update()
        item.coverage.pack()

    layer("Cheek warmth", (.87, .115, .072) if style else (.405, .093, .05),
          spot(.435, -.18 if style else .045, .195, .118), .65 if style else .42)
    if style:
        layer("Lid shadow", (.33, .064, .06), spot(.34, .15, .175, .104), .35)
        layer("Peach highlights", (1., .64, .29), spot(.48, -.153, .082, .026), .6)
    else:
        layer("Orbital shadows", (.13, .052, .034), spot(.30, .30, .257, .113), .44)
        layer("Lip patina", (.31, .088, .052), spot(0, -.33, .28, .064), .52)
        arch = .485 - .15*((np.abs(x)-.32)/.35)**2
        layer("Brows", (.07, .024, .012), np.exp(-((z-arch)/.038)**2) *
              np.exp(-((np.abs(x)-.325)/.202)**6), .8)
    bpy.ops.material.paint_stack_pack()


def stroke(obj, brush_name, path, radius, strength):
    ctx = bpy.context.copy()
    set_view3d_context_override(ctx)
    brush = choose(brush_name)
    brush.use_unified_strength = False
    brush.use_unified_size = False
    brush.strength = strength
    with bpy.context.temp_override(**ctx):
        def project(p):
            return location_3d_to_region_2d(ctx['region'], bpy.context.region_data, obj.matrix_world @ Vector(p))

        first = path[0]
        brush.size = max(3, round(2*(project((radius, -.75, 0))-project((0, -.75, 0))).length))
        samples = []
        for a, b in zip(path, path[1:]):
            n = max(3, round((Vector(b)-Vector(a)).length / (.12*radius)))
            samples.extend(np.linspace(a, b, n, endpoint=False))
        samples.append(path[-1])
        dabs = []
        for i, (x, z) in enumerate(samples):
            p = (x, -.75, z)
            mouse = project(p)
            dabs.append(dict(name="dab", mouse=mouse, mouse_event=mouse, location=p,
                             pressure=.25+.75*math.sin(math.pi*i/(len(samples)-1)), size=brush.size,
                             time=i/120, x_tilt=.0, y_tilt=.0, is_start=i == 0))
        assert bpy.ops.sculpt.brush_stroke(stroke=dabs, override_location=True) == {'FINISHED'}


def make(source, output, name):
    style = name == "Sunstone"
    bpy.ops.wm.open_mainfile(filepath=str(source / (name + ".blend")))
    bpy.ops.ed.undo_push(message="Study source")
    obj = bpy.context.object
    mesh = obj.data
    scene = bpy.context.scene
    bpy.context.preferences.filepaths.save_version = 0
    keys = mesh.shape_keys.key_blocks
    basis = positions(mesh)
    original = []
    for key in list(keys)[1:]:
        data = np.empty_like(basis)
        key.data.foreach_get("co", data.ravel())
        original.append((key.name, (data-basis)*key.value))
    obj.shape_key_clear()
    paint(obj, style)
    ctx = bpy.context.copy()
    set_view3d_context_override(ctx)
    transform = obj.matrix_world.copy()
    obj.rotation_mode = 'QUATERNION'
    obj.rotation_quaternion = ctx['area'].spaces.active.region_3d.view_rotation @ Quaternion((1, 0, 0), -math.pi/2)
    obj.use_mesh_mirror_x = True
    bpy.context.view_layer.update()
    bpy.ops.sculpt.sculptmode_toggle()
    edit = bpy.ops.sculpt.layer_edit
    for label, delta in original:
        edit(action='ADD', name=label)
        coords = positions(mesh) + delta
        mesh.vertices.foreach_set('co', coords.ravel())
        mesh.update()
        edit(action='EDIT', group="Original forms")
    jobs = [
        ("Cheek transition", "Fat Pad", [(.31, -.175), (.42, -.14), (.50, -.12)], .15, .27),
        ("Smile crease", "Sculpt Crease", [(.168, -.416), (.19, -.409), (.22, -.39)], .056, .22),
        ("Brow plane", "Soft Clay", [(.14, .23), (.305, .285), (.48, .25)], .105, .17),
    ] if style else [
        ("Malar transition", "Soft Tissue", [(.32, .127), (.42, .158), (.495, .195)], .106, .27),
        ("Lower lid", "Wrinkle", [(.183, .175), (.29, .137), (.42, .17)], .063, .28),
        ("Brow arc", "Muscle", [(.119, .412), (.31, .475), (.53, .416)], .126, .26),
        ("Temporal grain", "Skin Pores", [(.39, .648), (.446, .528), (.533, .388)], .155, .16),
    ]
    for label, brush, path, radius, strength in jobs:
        edit(action='ADD', name=label)
        before = positions(mesh)
        stroke(obj, brush, path, radius, strength)
        delta = np.linalg.norm(positions(mesh)-before, axis=1)
        print(name, brush, np.count_nonzero(delta), delta.max(), flush=True)
        assert delta.max() > 0 and np.isfinite(delta).all()
        edit(action='EDIT', group="Native strokes")
    bpy.ops.sculpt.sculptmode_toggle()
    obj.matrix_world = transform
    bpy.context.view_layer.update()
    expected = positions(mesh)
    scene.render.image_settings.file_format = 'PNG'
    scene.render.filepath = str(output / (name + ".png"))
    path = str(output / (name + ".blend"))
    bpy.ops.wm.save_as_mainfile(filepath=path, compress=True)
    bpy.ops.wm.open_mainfile(filepath=path)
    obj = bpy.context.object
    assert len(obj.data["_bp_sculpt_layers"]["order"]) == len(original)+len(jobs)
    assert len(obj.active_material.paint_stack.layers) >= 3
    np.testing.assert_array_equal(positions(obj.data), expected)
    bpy.ops.render.render(write_still=True)
    scene = bpy.context.scene
    clay = bpy.data.materials.new("Clay inspection")
    clay.diffuse_color = (.55, .46, .38, 1.)
    bpy.context.view_layer.material_override = clay
    scene.render.filepath = str(output / (name + " Clay.png"))
    bpy.ops.render.render(write_still=True)


if __name__ == '__main__':
    source, output = (Path(arg).resolve() for arg in sys.argv[-2:])
    assert source != output
    output.mkdir(exist_ok=True, parents=True)
    for title in ("Sunstone", "Sienna"):
        make(source, output, title)
