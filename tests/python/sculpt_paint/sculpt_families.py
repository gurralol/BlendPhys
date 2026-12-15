# SPDX-License-Identifier: GPL-2.0-or-later
"""Capture or compare installed sculpt assets with -- capture|compare FILE.npz."""
from hashlib import sha256
from pathlib import Path
import sys

import bpy
import numpy as np
from mathutils import Vector

sys.path.insert(0, str(Path(__file__).parent))
from native_sculpt import activate, clay_compare, line, positions


def sample(name, select):
    surface = 'flat' if name == 'Contact' else 'relief'
    if name in {'Form Grab', 'Silhouette Grab', 'Elastic Move', 'Surface Move'}:
        surface = 'sphere'
    mesh, basis, _, ctx = clay_compare.setup("Clay", surface, 97)
    if name == 'Contact':
        obj = bpy.context.object
        target = obj.copy()
        target.data = mesh.copy()
        bpy.context.collection.objects.link(target)
        target.location = obj.matrix_world.to_3x3() @ Vector((0, 0, -.09))
        target.select_set(True)
        bpy.context.view_layer.update()
    brush = select(name)
    from bl_ui.sculpt_families import active
    assert active(bpy.context) == name and brush.preview.image_size[:] == (256, 256)
    frame = bpy.context.scene.frame_current
    line(brush, ctx, scale=.69, pen=True, start=.15 if name == "Silhouette Grab" else -.8)
    assert bpy.context.scene.frame_current == frame
    if name == 'Soft Mask':
        result = np.empty(len(mesh.vertices), np.float32)
        mesh.attributes[".sculpt_mask"].data.foreach_get("value", result)
    else:
        result = positions(mesh) - basis.reshape(-1, 3)
    assert np.isfinite(result).all() and abs(result).max() > 1e-7, name
    return result


def baseline(select=activate):
    path = Path(bpy.utils.system_resource('DATAFILES')) / 'assets/brushes/blendphys_sculpt.blend'
    from bl_ui.sculpt_families import BY_NAME, PRIMARY
    with bpy.data.libraries.load(str(path), assets_only=True) as (source, _):
        assert set(source.brushes) == set(PRIMARY)
    names = sorted(BY_NAME)
    assert len(names) == 50
    # Fingerprint the entire asset file, including inherited data, textures and previews.
    data = {'library': sha256(path.read_bytes()).hexdigest()}
    for name in names:
        data[name] = sample(name, select)
        print(name, float(abs(data[name]).max()), flush=True)
    return data


def compare(reference, actual):
    assert set(reference) == set(actual)
    assert reference['library'] == actual['library']
    for name in actual.keys() - {'library'}:
        np.testing.assert_allclose(actual[name], reference[name], atol=1e-6, rtol=1e-5, err_msg=name)
    print("PASS 50 sculpt variant stroke results", flush=True)


def choose(name):
    from bl_ui import sculpt_families as shelf
    assert bpy.ops.sculpt.choose_variant(variant=name) == {'FINISHED'}
    assert shelf.active(bpy.context) == name
    return bpy.context.tool_settings.sculpt.brush


def test_families():
    from bl_ui import sculpt_families as shelf
    assert len(shelf.PRIMARY) == 10
    assert sum(map(len, shelf.PRIMARY.values())) == 43
    assert sum(map(len, shelf.FAMILIES.values())) == len(shelf.BY_NAME) == 50
    clay_compare.setup("Clay", "flat", 33)
    ctx = bpy.context
    for family, variants in shelf.FAMILIES.items():
        assert bpy.ops.sculpt.choose_variant(family=family) == {'FINISHED'}
        assert shelf.active(ctx) == variants[0]
        for name in variants:
            choose(name)
        choose("Form Grab" if family == "Clay" else "Soft Clay")
        assert bpy.ops.sculpt.choose_variant(family=family) == {'FINISHED'}
        assert shelf.active(ctx) == variants[-1]
        choose(variants[0])
    original = choose("Ribbon")
    original.strength = .37
    original.use_unified_size = False
    original.size = 82
    choose("Surface Move")
    restored = choose("Ribbon")
    assert original == restored and abs(restored.strength - .37) < 1e-5 and restored.size == 82
    assert not restored.use_unified_size
    print("PASS family defaults, switching and edited brush settings", flush=True)


def test_temporary_tools():
    from bl_ui import sculpt_families as shelf
    mesh, _, _, ctx = clay_compare.setup("Clay", "relief", 65)
    original = choose("Flesh Grab")
    original.use_unified_size = False
    original.size = 49
    toggle = bpy.ops.sculpt.toggle_shelf_mask
    assert toggle() == {'FINISHED'}
    mask = bpy.context.tool_settings.sculpt.brush
    assert shelf.active(bpy.context) == "Soft Mask"
    line(mask, ctx)
    tool = mask.mask_tool
    size = mask.size
    line(mask, ctx, smooth=True)
    assert mask.mask_tool == tool and mask.size == size
    assert shelf.active(bpy.context) == "Soft Mask"
    assert toggle() == {'FINISHED'}
    assert bpy.context.tool_settings.sculpt.brush == original and original.size == 49
    assert shelf.active(bpy.context) == "Flesh Grab"
    bpy.ops.brush.asset_activate(asset_library_type='ESSENTIALS',
                                 relative_asset_identifier="brushes/essentials_brushes-mesh_sculpt.blend/Brush/Draw")
    assert toggle() == {'FINISHED'} and bpy.context.tool_settings.sculpt.brush.name == "Mask"
    assert toggle() == {'FINISHED'} and bpy.context.tool_settings.sculpt.brush.name == "Draw"
    print("PASS mask smoothing and toggle restoration", flush=True)


def main():
    if '--' not in sys.argv or sys.argv[-1] == 'suite':
        test_families()
        test_temporary_tools()
        compare(baseline(), baseline(choose))
        return
    action, path = sys.argv[sys.argv.index('--') + 1:]
    if action == 'capture':
        np.savez_compressed(path, **baseline())
    else:
        assert action in {'compare', 'picker'}
        with np.load(path) as reference:
            compare(reference, baseline(choose if action == "picker" else activate))


if __name__ == '__main__':
    main()
