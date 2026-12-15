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
    with bpy.context.temp_override(window=window, area=ctx["area"], region=region):
        bpy.ops.object.delete()
        bpy.ops.mesh.primitive_uv_sphere_add(segments=128, ring_count=64, radius=2)
        obj = bpy.context.object
        obj.use_mesh_mirror_x = False
        bpy.ops.object.mode_set(mode='SCULPT')
        assert bpy.context.tool_settings.sculpt.brush.name == "Soft Clay"
        activate("Hair Clump")
        bpy.ops.sculpt.layer_edit(action='ADD', name="Strand")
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
    print("Replay undo passed",flush=True)
    name = obj.name
    with bpy.context.temp_override(window=window, area=ctx['area'], region=region):
        assert bpy.ops.ed.undo() == {'FINISHED'}
    yield .4
    obj = bpy.data.objects[name]
    np.testing.assert_array_equal(original, positions(obj.data))
    with bpy.context.temp_override(window=window, area=ctx['area'], region=region):
        assert bpy.ops.ed.redo() == {'FINISHED'}
    yield .4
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
