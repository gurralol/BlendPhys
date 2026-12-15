# SPDX-License-Identifier: GPL-2.0-or-later
"""Foreground regression with --factory-startup --enable-event-simulate."""
from pathlib import Path
import sys
import traceback

import bpy
import numpy as np
from bl_operators.character_form import read

sys.path.insert(0, str(Path(__file__).parent))
from modules.test_helpers import set_view3d_context_override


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
        bpy.context.scene.character_form.radius = .55
        bpy.context.scene.character_form.tool = 'Tissue'
        bpy.ops.object.mode_set(mode='SCULPT')
        bpy.ops.sculpt.character_layer()
        bpy.ops.ed.undo_push(message="Character before sculpt")
        bpy.context.space_data.show_region_ui = True
    yield .6

    def send(key, value='PRESS', dx=0):
        window.event_simulate(type=key, value=value, x=region.x+region.width//2+dx,
                              y=region.y+region.height//2)

    original = read(obj.active_shape_key.data, 'co')
    for key in ('ESC', 'RET'):
        with bpy.context.temp_override(window=window, area=ctx['area'], region=region):
            assert bpy.ops.sculpt.character_form('INVOKE_DEFAULT') == {'RUNNING_MODAL'}
        yield .2
        send('MOUSEMOVE', 'NOTHING')
        send('LEFTMOUSE')
        yield .2
        send('MOUSEMOVE', 'NOTHING', 30)
        send('LEFTMOUSE', 'RELEASE', 30)
        yield .3
        assert np.any(original != read(obj.active_shape_key.data, 'co'))
        send('WHEELDOWNMOUSE')
        send(key)
        yield .4
        assert obj.mode == 'SCULPT'
        assert np.array_equal(original, read(obj.active_shape_key.data, 'co')) == (key == 'ESC')
    saved = read(obj.active_shape_key.data, 'co')
    name = obj.name
    with bpy.context.temp_override(window=window, area=ctx['area'], region=region):
        assert bpy.ops.ed.undo() == {'FINISHED'}
    yield .4
    obj = bpy.data.objects[name]
    np.testing.assert_array_equal(original, read(obj.active_shape_key.data, 'co'))
    with bpy.context.temp_override(window=window, area=ctx['area'], region=region):
        assert bpy.ops.ed.redo() == {'FINISHED'}
    yield .4
    np.testing.assert_array_equal(saved, read(bpy.data.objects[name].active_shape_key.data, 'co'))
    print("PASS character form modal", flush=True)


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
