# SPDX-License-Identifier: GPL-2.0-or-later
"""Foreground regression with --factory-startup --enable-event-simulate."""
from pathlib import Path
import sys
import traceback

import bpy
import numpy as np


sys.path.insert(0, str(Path(__file__).parent))
from native_sculpt import activate, positions, set_view3d_context_override


def test():
    ctx = bpy.context.copy()
    set_view3d_context_override(ctx)
    window = ctx['window']
    region = ctx['region']
    keymap=bpy.context.window_manager.keyconfigs.default.keymaps["Sculpt"]
    assert any(k.idname=="sculpt.replay_form" and k.type=="R" and k.alt and k.shift for k in keymap.keymap_items)
    assert any(k.idname=="wm.call_panel" and k.type=="L" and k.ctrl and k.shift and
               k.properties.name=="VIEW3D_PT_sculpt_layers" for k in keymap.keymap_items)
    print("Sculpt shortcuts installed",bpy.context.preferences.view.ui_scale,flush=True)
    with bpy.context.temp_override(window=window, area=ctx["area"], region=region):
        bpy.ops.object.delete()
        bpy.ops.mesh.primitive_uv_sphere_add(segments=128, ring_count=64, radius=2)
        obj = bpy.context.object
        obj.use_mesh_mirror_x = False
        bpy.ops.object.mode_set(mode='SCULPT')
        assert bpy.context.tool_settings.sculpt.brush.name == "Soft Clay"
        activate("Hair Clump").sculpt_settings.guide = 1.
        bpy.ops.sculpt.layer_edit(action='ADD', name="Strand")
        material = bpy.data.materials.new("Combined")
        obj.data.materials.append(material)
        material.paint_stack.resolution = 128
        assert bpy.ops.material.paint_stack_setup() == {'FINISHED'}
        material.paint_stack.active.sculpt_flow = .85

        def coverage():
            image = bpy.data.materials["Combined"].paint_stack.active.coverage
            pixels = np.empty(128*128*4,np.float32)
            image.pixels.foreach_get(pixels)
            return pixels[3::4].copy()

        blank = coverage()
        bpy.ops.ed.undo_push(message="Before stroke")
        bpy.ops.view3d.view_selected()
    yield .6

    def send(key, value='PRESS', dx=0):
        window.event_simulate(type=key, value=value, x=region.x+region.width//2+dx,
                              y=region.y+region.height//2)

    send('ESC')
    yield .3
    with bpy.context.temp_override(window=window, area=ctx['area'], region=region):
        print("Active", bpy.context.workspace.tools.from_space_view3d_mode('SCULPT').idname,
              bpy.context.tool_settings.sculpt.brush.name, region.width, region.height, flush=True)
    original = positions(obj.data)
    send('MOUSEMOVE', 'NOTHING', -45)
    yield .2
    send('LEFTMOUSE', 'PRESS', -45)
    yield .2
    send('MOUSEMOVE', 'NOTHING', 30)
    yield .3
    assert np.any(original != positions(obj.data))
    send('ESC')
    yield .2
    send('LEFTMOUSE', 'RELEASE', 30)
    yield .2
    np.testing.assert_array_equal(original, positions(obj.data))
    np.testing.assert_array_equal(blank,coverage())
    print("Stroke cancellation passed", flush=True)
    send('MOUSEMOVE', 'NOTHING', -45)
    yield .2
    send('LEFTMOUSE', 'PRESS', -45)
    yield .2
    for i in range(-40, 50, 5):
        send('MOUSEMOVE', 'NOTHING', i)
        yield .025
    send('LEFTMOUSE', 'RELEASE', 45)
    yield .4
    painted = coverage()
    assert np.any(painted != blank), "Missing sculpt coverage"
    saved = positions(obj.data)
    assert np.any(original != saved)
    with bpy.context.temp_override(window=window, area=ctx['area'], region=region):
        assert bpy.ops.sculpt.replay_form('EXEC_DEFAULT', True, width=.6, strength=.4) == {'FINISHED'}
    yield .3
    assert np.any(saved != positions(obj.data))
    with bpy.context.temp_override(window=window, area=ctx['area'], region=region):
        assert bpy.ops.ed.undo() == {'FINISHED'}
    yield .3
    np.testing.assert_array_equal(saved, positions(obj.data))
    np.testing.assert_array_equal(painted,coverage())
    print("Replay undo passed",flush=True)
    name = obj.name
    with bpy.context.temp_override(window=window, area=ctx['area'], region=region):
        assert bpy.ops.ed.undo() == {'FINISHED'}
    yield .4
    np.testing.assert_array_equal(blank,coverage())
    obj = bpy.data.objects[name]
    np.testing.assert_array_equal(original, positions(obj.data))
    with bpy.context.temp_override(window=window, area=ctx['area'], region=region):
        assert bpy.ops.ed.redo() == {'FINISHED'}
    yield .4
    np.testing.assert_array_equal(painted,coverage())
    print("PASS coordinated coverage and geometry undo/redo",flush=True)
    np.testing.assert_array_equal(saved, positions(bpy.data.objects[name].data))
    with bpy.context.temp_override(window=window, area=ctx['area'], region=region):
        bpy.ops.sculpt.layer_edit('EXEC_DEFAULT', True, action='VISIBILITY')
    yield .3
    np.testing.assert_array_equal(original, positions(bpy.data.objects[name].data))
    with bpy.context.temp_override(window=window, area=ctx['area'], region=region):
        assert bpy.ops.ed.undo() == {'FINISHED'}
    yield .4
    np.testing.assert_array_equal(saved, positions(bpy.data.objects[name].data))
    assert not bpy.data.objects[name].data["_bp_sculpt_layers"]["layer_1"].get("hidden")
    with bpy.context.temp_override(window=window, area=ctx['area'], region=region):
        assert bpy.ops.ed.redo() == {'FINISHED'}
    yield .4
    np.testing.assert_array_equal(original, positions(bpy.data.objects[name].data))
    assert bpy.data.objects[name].data["_bp_sculpt_layers"]["layer_1"].get("hidden")
    with bpy.context.temp_override(window=window, area=ctx['area'], region=region):
        bpy.ops.sculpt.surface_mask('EXEC_DEFAULT', True, source='UP')
        bpy.ops.sculpt.surface_mask('EXEC_DEFAULT', True, source='STORE', name="Crown")
    yield .3
    assert "Sculpt Mask Crown" in bpy.data.objects[name].data.attributes
    with bpy.context.temp_override(window=window, area=ctx['area'], region=region):
        assert bpy.ops.ed.undo() == {'FINISHED'}
    yield .3
    assert "Sculpt Mask Crown" not in bpy.data.objects[name].data.attributes
    with bpy.context.temp_override(window=window, area=ctx['area'], region=region):
        assert bpy.ops.ed.redo() == {'FINISHED'}
    yield .3
    assert "Sculpt Mask Crown" in bpy.data.objects[name].data.attributes
    print("PASS native stroke, visibility and mask undo/redo", flush=True)
    with bpy.context.temp_override(window=window, area=ctx['area'], region=region):
        bpy.ops.object.mode_set(mode='OBJECT')
        bpy.ops.mesh.primitive_uv_sphere_add(segments=24,ring_count=12,radius=2.2)
        grid = bpy.context.object
        grid_name = grid.name
        grid.modifiers.new("Multires","MULTIRES")
        for _ in range(2):
            bpy.ops.object.multires_subdivide(modifier="Multires")
        bpy.ops.object.mode_set(mode='SCULPT')
        activate("Hair Clump").sculpt_settings.guide = 1.
        bpy.ops.sculpt.layer_edit(action='ADD', name="Grid")
        bpy.ops.ed.undo_push(message="Grid test")
        bpy.ops.view3d.view_selected()
    yield .6
    send('MOUSEMOVE','NOTHING',-40)
    yield .1
    send('LEFTMOUSE','PRESS',-40)
    yield .2
    for x in range(-30,41,10):
        send('MOUSEMOVE','NOTHING',x)
        yield .04
    send('LEFTMOUSE','RELEASE',40)
    yield .4

    def state():
        item = bpy.data.objects[grid_name].data["_bp_sculpt_layers"]["layer_1"]
        return item.get("hidden",0), np.array(item["offsets"])

    with bpy.context.temp_override(window=window, area=ctx['area'], region=region):
        bpy.ops.sculpt.layer_edit('EXEC_DEFAULT',True,action='VISIBILITY')
    yield .3
    hidden, data = state()
    assert hidden and np.any(data)
    for operation, expected in [(bpy.ops.ed.undo,False),(bpy.ops.ed.redo,True),(bpy.ops.ed.undo,False)]:
        with bpy.context.temp_override(window=window, area=ctx['area'], region=region):
            assert operation() == {'FINISHED'}
        yield .3
        assert state()[0] == expected
        np.testing.assert_array_equal(state()[1], data)
    print("PASS Multires channel undo/redo",flush=True)


steps = test()


def advance():
    try:
        return float(next(steps))
    except StopIteration:
        pass
    except Exception:
        traceback.print_exc()
    bpy.ops.wm.quit_blender()


bpy.app.timers.register(advance, first_interval=1)
