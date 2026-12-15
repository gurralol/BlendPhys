# SPDX-License-Identifier: GPL-2.0-or-later
"""Foreground test. Expand Material Painting in a disposable Properties area."""
import bpy
import traceback
from bl_ui.properties_material import MATERIAL_PT_paint_stack

seen = []


class MATERIAL_PT_test_stack(bpy.types.Panel):
    bl_label = "Test Material Painting"
    bl_space_type = 'PROPERTIES'
    bl_region_type = 'WINDOW'
    bl_context = 'material'

    def draw(self, context):
        MATERIAL_PT_paint_stack.draw(self, context)
        seen.append(True)


def run():
    try:
        mat = bpy.context.object.active_material
        mat.paint_stack.resolution = 64
        bpy.ops.material.paint_stack_setup()
        mat.paint_stack.active.fill = True
        bpy.ops.material.paint_style(create=True)
        bpy.ops.material.paint_style_preset(preset='GOUACHE')
        bpy.utils.register_class(MATERIAL_PT_test_stack)
        area = next(a for a in bpy.context.screen.areas if a.type == 'VIEW_3D')
        area.type = 'PROPERTIES'
        area.spaces.active.context = 'MATERIAL'
        bpy.ops.wm.redraw_timer(type='DRAW_WIN_SWAP', iterations=3)
        assert seen
        print("PASS panel", flush=True)
    except Exception:
        traceback.print_exc()
    bpy.ops.wm.quit_blender()


bpy.app.timers.register(run, first_interval=1)
