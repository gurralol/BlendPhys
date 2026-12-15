# SPDX-License-Identifier: GPL-2.0-or-later
"""Native BlendPhys sculpting. Run with factory startup on the isolated installation."""
from pathlib import Path
import sys
import tempfile

import bpy
import numpy as np
from bpy_extras.view3d_utils import location_3d_to_region_2d
from mathutils import Vector

sys.path.insert(0, str(Path(__file__).parent))
import clay_compare
from modules.test_helpers import (AttributeType, BackendType, generate_monkey,
                                  get_attribute_data, set_view3d_context_override)


def activate(name):
    result = bpy.ops.brush.asset_activate(asset_library_type='ESSENTIALS',
                                         relative_asset_identifier='brushes/blendphys_sculpt.blend/Brush/' + name)
    assert result == {'FINISHED'}
    brush = bpy.context.tool_settings.sculpt.brush
    assert brush.name == name and brush.preview.image_size[:] == (256, 256), name
    return brush


def positions(mesh):
    result = np.empty((len(mesh.vertices), 3), dtype=np.float32)
    mesh.vertices.foreach_get("co", result.ravel())
    return result


def line(brush, ctx, scale=.38, spacing=.1, pen=False, y=0., invert=False, start=-.8, smooth=False):
    with bpy.context.temp_override(**ctx):
        view = bpy.context.region_data
        matrix = bpy.context.object.matrix_world

        def project(p):
            return location_3d_to_region_2d(ctx["region"], view, matrix @ Vector(p))

        brush.use_unified_size = False
        brush.size = round(2 * (project((scale, 0, 0)) - project((0, 0, 0))).length)
        count = round(1.6 / (scale * spacing)) + 1
        points = [(x, y, 0.) for x in np.linspace(start, .8, count)]
        stroke = [dict(name="dab", mouse_event=project(p), mouse=project(p), location=p,
                       is_start=i == 0, pressure=.12+.88*i/(count-1) if pen else 1.,
                       size=brush.size, time=i/120, x_tilt=.35 if pen else 0., y_tilt=.05)
                  for i, p in enumerate(points)]
        assert bpy.ops.sculpt.brush_stroke('EXEC_DEFAULT', True, stroke=stroke, override_location=True,
                                           mode='INVERT' if invert else 'NORMAL',
                                           brush_toggle='SMOOTH' if smooth else 'None') == {'FINISHED'}


def stroke(name, surface='flat', **options):
    mesh, basis, _, ctx = clay_compare.setup("Clay", surface, 129)
    brush = activate(name)
    line(brush, ctx, **options)
    delta = positions(mesh) - basis.reshape(-1, 3)
    assert np.all(np.isfinite(delta)) and np.any(delta), name
    if surface == 'masked':
        assert not delta[basis.reshape(-1, 3)[:, 0] < 0].any(), name
    print(name, surface, np.min(delta[:, 2]), np.max(delta[:, 2]), flush=True)
    return delta


def test_library():
    path = Path(bpy.utils.system_resource('DATAFILES')) / 'assets/brushes/blendphys_sculpt.blend'
    with bpy.data.libraries.load(str(path), assets_only=True) as (source, target):
        names = list(source.brushes)
    from bl_ui.sculpt_families import PRIMARY
    assert len(names) == 10 and set(names) == set(PRIMARY), names
    _, _, legacy, _ = clay_compare.setup("Clay", "flat", 33)
    assert legacy.sculpt_settings.profile == 'STANDARD'
    previews = set()
    for name in names:
        brush = activate(name)
        assert brush.asset_data.catalog_id == "5bdb5b9e-37d1-5a66-b0bd-f176574f1f1b"
        previews.add(np.array(brush.preview.image_pixels_float[:], dtype=np.float32).tobytes())
    assert len(previews) == 10
    print("Activated all", len(names), flush=True)


def test_forms():
    for name in ("Soft Clay", "Sculpt Crease", "Hair Clump", "Wrinkle", "Skin Pores", "Soft Tissue",
                 "Flesh Grab", "Fold", "Compress", "Gather", "Stretch", "Settle", "Ribbon"):
        delta = stroke(name, 'masked')
        if name == 'Soft Tissue':
            assert delta[:, 2].min() < 0 < delta[:, 2].max()
    for name in ("Volume Smooth", "Directional Smooth", "Edge Aware", "Planar Polish"):
        stroke(name, 'relief')
    coarse = stroke("Ribbon", spacing=.12)
    fine = stroke("Ribbon", spacing=.06)
    assert abs(np.sum(coarse[:, 2]) / np.sum(fine[:, 2]) - 1.) < .1
    pen = stroke("Ribbon", pen=True)
    assert not np.allclose(pen, stroke("Ribbon"))
    np.testing.assert_allclose(pen, stroke("Ribbon", pen=True), atol=1e-5)
    assert stroke("Chisel Cut", invert=True)[:, 2].max() > .001


def test_stack():
    mesh, _, _, ctx = clay_compare.setup('Clay', 'flat', 97)
    original = positions(mesh)
    edit = bpy.ops.sculpt.layer_edit
    assert edit(action='ADD', name="Jaw") == {'FINISHED'}
    brush = activate("Soft Clay")
    line(brush, ctx)
    first = positions(mesh)
    assert np.max(first[:, 2]) > .01
    edit(action='EDIT', influence=.5)
    np.testing.assert_allclose(positions(mesh), (first + original) * .5, atol=1e-6)
    edit(action='ADD', name="Lips")
    line(brush, ctx, y=.55)
    both = positions(mesh)
    edit(action='VISIBILITY')
    np.testing.assert_allclose(positions(mesh), (first + original) * .5, atol=1e-6)
    edit(action='VISIBILITY', layer=1)
    np.testing.assert_array_equal(positions(mesh), original)
    edit(action='VISIBILITY', layer=1)
    edit(action='VISIBILITY', layer=2)
    np.testing.assert_allclose(positions(mesh), both, atol=1e-6)
    assert mesh.shape_keys is None
    with tempfile.TemporaryDirectory() as folder:
        path = str(Path(folder) / "sculpt.blend")
        bpy.ops.wm.save_as_mainfile(filepath=path)
        bpy.ops.wm.open_mainfile(filepath=path)
        obj = bpy.context.object
        if obj.mode != 'SCULPT':
            bpy.ops.sculpt.sculptmode_toggle()
        mesh = obj.data
        np.testing.assert_allclose(positions(mesh), both, atol=1e-6)
        edit(action='MERGE')
        np.testing.assert_allclose(positions(mesh), both, atol=1e-6)
        edit(action='VISIBILITY')
        np.testing.assert_array_equal(positions(mesh), original)
        edit(action='VISIBILITY')
        edit(action='BAKE')
        np.testing.assert_allclose(positions(mesh), both, atol=1e-6)
        assert "_bp_sculpt_layers" not in mesh
    print("Sculpt layer composition, merge and reload passed", flush=True)


def test_backends():
    for backend in BackendType:
        for name in ('Sculpt Crease', 'Soft Tissue'):
            bpy.ops.wm.read_factory_settings(use_empty=True)
            bpy.ops.ed.undo_push()
            generate_monkey(backend)
            bpy.ops.sculpt.sculptmode_toggle()
            before = get_attribute_data(backend, AttributeType.POSITION)
            ctx = bpy.context.copy()
            set_view3d_context_override(ctx)
            line(activate(name), ctx, scale=.6)
            after = get_attribute_data(backend, AttributeType.POSITION)
            assert np.isfinite(after).all() and np.any(before != after), (backend, name)
            print(backend, name, flush=True)


def test_masks_and_paint():
    mesh, basis, _, ctx = clay_compare.setup('Clay', 'relief', 33)
    op = bpy.ops.sculpt.surface_mask

    def mask():
        values = np.empty(len(mesh.vertices), np.float32)
        mesh.attributes[".sculpt_mask"].data.foreach_get("value", values)
        return values

    op(source='RIDGE')
    ridges = mask()
    assert ridges.max() > .1 and np.any(ridges == 0)
    op(source='STORE', name="Upper")
    op(source='CAVITY')
    assert not np.any(mask() * ridges)
    op(source='RESTORE', name="Upper", combine='UNION')
    assert np.all(mask() >= ridges)
    op(source='RESTORE', name="Upper")
    np.testing.assert_array_equal(mask(), ridges)
    op(source='DELETE', name="Upper")
    assert "Sculpt Mask Upper" not in mesh.attributes
    mesh, basis, _, ctx = clay_compare.setup('Clay', 'flat', 17)
    mat = bpy.data.materials.new("Transfer Test")
    mat.use_nodes = True
    mesh.materials.append(mat)
    stack = mat.paint_stack
    stack.resolution = 64
    assert bpy.ops.material.paint_stack_setup() == {'FINISHED'}
    layer = stack.active
    layer.height = .5
    layer.fill = True
    transfer = bpy.ops.material.paint_sculpt_transfer
    assert transfer(mode='HEIGHT', scale=.2) == {'FINISHED'}
    np.testing.assert_allclose(positions(mesh)[:, 2], .1, atol=1e-5)
    assert transfer(mode='COVERAGE') == {'FINISHED'}
    np.testing.assert_allclose(mask(), 1)
    assert transfer(mode='MASK') == {'FINISHED'}
    assert layer.mask and layer.mask.pixels[3] > .99
    assert transfer(mode='RELIEF') == {'FINISHED'}
    image = bpy.data.images[mat.name + " Sculpt Relief"]
    assert abs(image.pixels[0] - .1) < 1e-5 and image.packed_file
    bpy.ops.sculpt.layer_edit(action='VISIBILITY')
    np.testing.assert_allclose(positions(mesh), basis.reshape(-1, 3), atol=1e-6)
    print("Surface masks and paint round trip passed", flush=True)


def test_copies():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.ed.undo_push()
    bpy.ops.mesh.primitive_uv_sphere_add(segments=48, ring_count=24)
    bpy.ops.sculpt.sculptmode_toggle()
    mesh = bpy.context.object.data
    original = positions(mesh)
    edit = bpy.ops.sculpt.layer_edit
    height = mesh.attributes.new("Sample", 'FLOAT', 'POINT')
    height.data.foreach_set("value", np.maximum(original[:, 0], 0))
    edit(action='HEIGHT', name="Relief", attribute="Sample", height_scale=.1)
    first = positions(mesh)
    assert np.any(first != original)
    edit(action='EDIT', group="Face")
    edit(action='GROUP')
    np.testing.assert_allclose(positions(mesh), original)
    edit(action='GROUP')
    edit(action='MIRROR')
    assert positions(mesh)[:, 0].min() < original[:, 0].min()
    edit(action='MIRROR')
    assert not bpy.ops.object.voxel_remesh.poll()
    mesh.remesh_voxel_size = .12
    for action, name in [('COPY', 'Baked Sculpt'), ('KEYS', 'Sculpt Keys'), ('VOXEL', 'Remeshed Layers')]:
        assert edit(action=action) == {'FINISHED'}
        dest = bpy.data.objects[name].data
        assert dest != mesh and len(dest.vertices)
        if action == 'KEYS':
            assert len(dest.shape_keys.key_blocks) == 2
            assert dest.shape_keys.key_blocks[1].value == 1
        if action == 'COPY':
            np.testing.assert_allclose(positions(dest), first, atol=1e-6)
        assert ('_bp_sculpt_layers' in dest) == (action == 'VOXEL')
        np.testing.assert_allclose(positions(mesh), first, atol=1e-6)
    print("Layer groups, mirror, remesh, shape keys and baked copy passed", flush=True)


def test_grids():
    backend = BackendType.MULTIRES
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.ed.undo_push()
    generate_monkey(backend)
    bpy.ops.sculpt.sculptmode_toggle()
    before = get_attribute_data(backend, AttributeType.POSITION)
    edit = bpy.ops.sculpt.layer_edit
    assert edit(action='ADD') == {'FINISHED'}
    assert bpy.context.object.data["_bp_sculpt_layers"]["grid_area"]
    ctx = bpy.context.copy()
    set_view3d_context_override(ctx)
    line(activate("Soft Clay"), ctx, scale=.6)
    after = get_attribute_data(backend, AttributeType.POSITION)
    assert np.any(abs(after-before) > 1e-5)
    edit(action='VISIBILITY')
    np.testing.assert_allclose(get_attribute_data(backend, AttributeType.POSITION), before, atol=2e-5)
    edit(action='VISIBILITY')
    np.testing.assert_allclose(get_attribute_data(backend, AttributeType.POSITION), after, atol=2e-5)
    print("Grid layer visibility passed", flush=True)


def test_dyntopo():
    mesh, basis, _, ctx = clay_compare.setup('Clay', 'flat', 65)
    bpy.ops.sculpt.dynamic_topology_toggle()
    assert bpy.context.object.use_dynamic_topology_sculpting
    assert not bpy.ops.sculpt.layer_edit.poll()
    for name in ("Ribbon", "Soft Tissue"):
        line(activate(name), ctx, spacing=.25)
    bpy.ops.sculpt.dynamic_topology_toggle()
    assert np.isfinite(positions(mesh)).all() and np.max(positions(mesh)[:, 2]) > .01
    print("BMesh strokes passed", flush=True)


def test_protection():
    mesh, basis, _, ctx = clay_compare.setup("Clay", "flat", 65)
    original = positions(mesh)
    edit = bpy.ops.sculpt.layer_edit
    edit(action='ADD', name="Upper")
    brush = activate("Ribbon")
    line(brush, ctx)
    shaped = positions(mesh)
    edit(action='LOCK')
    try:
        line(brush, ctx)
        raise AssertionError("Locked layer accepted a stroke")
    except RuntimeError as error:
        assert "unlocked" in str(error)
    np.testing.assert_array_equal(shaped, positions(mesh))
    edit(action='LOCK')
    edit(action='DUPLICATE')
    edit(action='EDIT', replace=True)
    np.testing.assert_allclose(positions(mesh), shaped, atol=1e-6)
    edit(action='EDIT', replace=False, influence=-1.)
    np.testing.assert_allclose(positions(mesh), original, atol=1e-6)
    edit(action='REMOVE')
    np.testing.assert_allclose(positions(mesh), shaped, atol=1e-6)
    coverage = mesh.attributes.new(".sculpt_mask", 'FLOAT', 'POINT')
    right = original[:, 0] > 0
    coverage.data.foreach_set("value", right.astype(np.float32))
    edit(action='MASK')
    np.testing.assert_allclose(positions(mesh)[~right], original[~right], atol=1e-6)
    np.testing.assert_allclose(positions(mesh)[right], shaped[right], atol=1e-6)
    edit(action='UNMASK')
    edit(action='ERASE')
    np.testing.assert_allclose(positions(mesh)[right], original[right], atol=1e-6)
    np.testing.assert_allclose(positions(mesh)[~right], shaped[~right], atol=1e-6)
    try:
        bpy.ops.sculpt.dynamic_topology_toggle()
        raise AssertionError("Dyntopo accepted a layered source")
    except RuntimeError as error:
        assert "copy" in str(error)
    assert not bpy.context.object.use_dynamic_topology_sculpting
    print("Layer protection, replace, signed blend, erase and Dyntopo guard passed", flush=True)


def test_contact():
    mesh, basis, _, ctx = clay_compare.setup("Clay", "flat", 65)
    obj = bpy.context.object
    other = obj.copy()
    other.data = mesh.copy()
    bpy.context.collection.objects.link(other)
    other.location = obj.matrix_world.to_3x3() @ Vector((0, 0, -.09))
    other.select_set(False)
    bpy.context.view_layer.update()
    brush = activate("Contact")
    line(brush, ctx)
    np.testing.assert_allclose(positions(mesh), basis.reshape(-1, 3), atol=1e-6)
    other.select_set(True)
    bpy.context.view_layer.update()
    line(brush, ctx)
    assert positions(mesh)[:, 2].min() < -.001
    np.testing.assert_array_equal(positions(other.data), basis.reshape(-1, 3))
    print("Selected contact target passed", flush=True)


def test_isolation():
    for name in ('Ribbon', 'Soft Tissue'):
        mesh, basis, _, ctx = clay_compare.setup("Clay", "flat", 65)
        obj = bpy.context.object
        bpy.ops.sculpt.sculptmode_toggle()
        rear = obj.copy()
        rear.data = mesh.copy()
        bpy.context.collection.objects.link(rear)
        rear.location = obj.matrix_world.to_3x3() @ Vector((0, 0, -.06))
        rear.select_set(True)
        bpy.context.view_layer.update()
        bpy.ops.object.join()
        bpy.ops.sculpt.sculptmode_toggle()
        mesh = obj.data
        before = positions(mesh)
        back = before[:, 2] < -.04
        assert np.count_nonzero(back) == 65*65
        ctx = bpy.context.copy()
        set_view3d_context_override(ctx)
        brush = activate(name)
        line(brush, ctx, scale=.22)
        after = positions(mesh)
        assert np.any(after[~back] != before[~back])
        np.testing.assert_array_equal(after[back], before[back])
    print("Disconnected sheets protected", flush=True)


def test_symmetry():
    mesh, basis, _, ctx = clay_compare.setup("Clay", "flat", 129)
    bpy.context.object.use_mesh_mirror_y = True
    line(activate("Ribbon"), ctx, scale=.24, y=.55)
    relief = positions(mesh).reshape(129, 129, 3)[:, :, 2]
    assert relief.max() > .001
    np.testing.assert_allclose(relief, relief[::-1], atol=2e-5)
    print("Mirrored ribbon passed", flush=True)


if __name__ == '__main__':
    test_library()
    test_forms()
    test_backends()
    test_stack()
    test_masks_and_paint()
    test_copies()
    test_grids()
    test_dyntopo()
    test_protection()
    test_contact()
    test_isolation()
    test_symmetry()
