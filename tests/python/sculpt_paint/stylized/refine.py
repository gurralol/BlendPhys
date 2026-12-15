# SPDX-License-Identifier: GPL-2.0-or-later
"""Foreground style cancellation smoke test. Use --enable-event-simulate."""
import traceback
import bpy


def check():
    stack = bpy.context.object.active_material.paint_stack
    stack.resolution = 256
    bpy.ops.material.paint_stack_setup()
    stack.active.fill = True
    assert bpy.ops.material.paint_style(create=True) == {'FINISHED'}
    layer = stack.active
    old = layer.pigment.pixels[:]
    layer.style.contrast = .1
    assert bpy.ops.material.paint_refine('INVOKE_DEFAULT') == {'RUNNING_MODAL'}
    bpy.context.window.event_simulate(type='ESC', value='PRESS')
    yield .45
    assert old == layer.pigment.pixels[:]
    assert bpy.ops.material.paint_refine('INVOKE_DEFAULT') == {'RUNNING_MODAL'}
    for _ in range(50):
        yield .1
        if old != layer.pigment.pixels[:]:
            print("PASS refinement", flush=True)
            return
    raise AssertionError("Full image was not updated")


steps = check()


def advance():
    try:
        return next(steps)
    except StopIteration:
        pass
    except Exception:
        traceback.print_exc()
    bpy.ops.wm.quit_blender()


bpy.app.timers.register(advance, first_interval=1)
