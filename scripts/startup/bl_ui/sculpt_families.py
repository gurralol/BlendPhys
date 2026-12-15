# SPDX-License-Identifier: GPL-2.0-or-later
"""Variant controls for the BlendPhys catalog in the regular mesh sculpt shelf."""

import bpy
from bpy.props import EnumProperty, StringProperty
from bpy.types import Menu, Operator

PREFIX = "brushes/blendphys_sculpt.blend/Brush/"
PRIMARY = {
    "Clay": ("Soft Clay", "Thumb Smear", "Fat Pad", "Muscle", "Hand Tendon"),
    "Clay Buildup": ("Clay Buildup", "Crisp Strips"),
    "Draw": ("Round Draw", "Fine Incision", "Skin Pores", "Fine Grain"),
    "Crease": ("Sculpt Crease", "Wrinkle", "Lid Fold", "Palm Crease", "Hair Groove", "Stylized Fold", "Fold"),
    "Pinch": ("Pinch Edge", "Edge Define"),
    "Grab": ("Form Grab", "Elastic Move", "Silhouette Grab", "Surface Move", "Flesh Grab", "Stretch", "Skin Tension"),
    "Inflate": ("Form Inflate",),
    "Polish": ("Planar Polish", "Surface Flatten", "Plane Scrape", "Hollow Fill", "Cheek Plane"),
    "Chisel": ("Chisel Cut", "Soft Bevel", "Hair Clump", "Hair Rake", "Ribbon"),
    "Soft Tissue": ("Soft Tissue", "Compress", "Gather", "Settle", "Contact"),
}
FAMILIES = {
    **PRIMARY,
    "Smooth": ("Edge Aware", "Gentle Smooth", "Volume Smooth", "Directional Smooth", "Surface Relax", "Micro Polish"),
    "Mask": ("Soft Mask",),
}
BY_NAME = {name: family for family, variants in FAMILIES.items() for name in variants}
SIMULATION = {"Soft Tissue", "Compress", "Gather", "Settle", "Contact", "Flesh Grab", "Stretch", "Fold"}
DEFAULTS = {variants[0]: family for family, variants in PRIMARY.items()}
CHOICES = "_bp_sculpt_variants"


def active(context):
    ref = context.tool_settings.sculpt.brush_asset_reference
    if ref and ref.asset_library_type == 'ESSENTIALS':
        path = ref.relative_asset_identifier.replace("\\", "/")
        if path.startswith(PREFIX):
            name = path[len(PREFIX):]
            return PRIMARY[name][0] if name in PRIMARY else name
    return None


def remembered(workspace, family):
    name = workspace.get(CHOICES, {}).get(family)
    return name if name in FAMILIES[family] else FAMILIES[family][0]


def remember(workspace, name):
    if name in BY_NAME:
        if CHOICES not in workspace:
            workspace[CHOICES] = {}
        workspace[CHOICES][BY_NAME[name]] = name


def redraw(context):
    for area in context.screen.areas:
        if area.type == 'VIEW_3D':
            area.tag_redraw()


class SCULPT_OT_toggle_shelf_mask(Operator):
    """Toggle the shelf's mask and return to the previous brush"""
    bl_idname = "sculpt.toggle_shelf_mask"
    bl_label = "Toggle Sculpt Mask"

    @classmethod
    def poll(cls, context):
        return context.mode == 'SCULPT' and not stroke_running(context.window)

    def execute(self, context):
        path = (PREFIX + "Soft Mask" if active(context) else
                "brushes/essentials_brushes-mesh_sculpt.blend/Brush/Mask")
        return bpy.ops.brush.asset_activate(asset_library_type='ESSENTIALS',
                                            relative_asset_identifier=path, use_toggle=True)


def stroke_running(window):
    return any(op.bl_idname == "SCULPT_OT_brush_stroke" for op in window.modal_operators)


class SCULPT_OT_choose_variant(Operator):
    """Select a sculpt variant or return to the last variant used in a family"""
    bl_idname = "sculpt.choose_variant"
    bl_label = "Select Sculpt Brush"
    bl_property = "variant"

    family: StringProperty(options={'SKIP_SAVE'})
    variant: EnumProperty(items=[(name, name, family) for name, family in BY_NAME.items()], options={'SKIP_SAVE'})

    @classmethod
    def poll(cls, context):
        return context.mode == 'SCULPT'

    @classmethod
    def description(cls, context, properties):
        if properties.family in FAMILIES:
            return "Select " + remembered(context.workspace, properties.family)
        if properties.is_property_set("variant"):
            return "Use " + properties.variant
        return "Search all 50 BlendPhys sculpt variants"

    def invoke(self, context, event):
        if self.family or self.properties.is_property_set("variant"):
            return self.execute(context)
        context.window_manager.invoke_search_popup(self)
        return {'INTERFACE'}

    def execute(self, context):
        workspace = context.workspace
        if self.family and self.family not in FAMILIES:
            return {'CANCELLED'}
        name = remembered(workspace, self.family) if self.family else self.variant
        if stroke_running(context.window):
            # Never change the brush under the stroke cache. Drop the request on a context switch.
            window, area = context.window, context.area
            obj = context.object

            def after_stroke():
                ctx = bpy.context
                if window not in ctx.window_manager.windows[:] or window.workspace != workspace:
                    return None
                if area and area not in window.screen.areas[:]:
                    return None
                if stroke_running(window):
                    return 0.05
                with ctx.temp_override(window=window, area=area):
                    if ctx.object == obj and ctx.mode == 'SCULPT':
                        bpy.ops.sculpt.choose_variant(variant=name)
                return None

            bpy.app.timers.register(after_stroke, first_interval=0.05)
            return {'FINISHED'}

        result = bpy.ops.brush.asset_activate(asset_library_type='ESSENTIALS',
                                              relative_asset_identifier=PREFIX + DEFAULTS.get(name, name))
        if result != {'FINISHED'} or active(context) != name:
            return {'CANCELLED'}
        remember(workspace, name)
        redraw(context)
        return {'FINISHED'}


class VIEW3D_MT_sculpt_variants(Menu):
    bl_label = "Sculpt Variants"

    def draw(self, context):
        name = active(context)
        family = BY_NAME.get(name)
        if family and name in DEFAULTS:
            last = remembered(context.workspace, family)
            if last != name:
                self.layout.operator("sculpt.choose_variant", text="Recall " + last, icon='RECOVER_LAST').family = family
                self.layout.separator()
        for variant in FAMILIES.get(family, ()):
            label = variant + (" (Physics)" if variant in SIMULATION else "")
            self.layout.operator("sculpt.choose_variant", text=label,
                                 icon='CHECKMARK' if name == variant else 'NONE').variant = variant
        if family == "Soft Tissue":
            self.layout.label(text="Contact needs a second selected mesh", icon='INFO')

        self.layout.separator()
        self.layout.operator("sculpt.choose_variant", text="Smooth", icon='MOD_SMOOTH').family = "Smooth"
        self.layout.operator("sculpt.toggle_shelf_mask", text="Mask", icon='MOD_MASK')
        self.layout.operator_context = 'INVOKE_DEFAULT'
        self.layout.operator("sculpt.choose_variant", text="Search Variants", icon='VIEWZOOM')


def draw_selector(layout, context):
    name = active(context)
    family = BY_NAME.get(name)
    if family:
        row = layout.row(align=True)
        menu = row.row(align=True)
        menu.ui_units_x = 4.5
        menu.menu("VIEW3D_MT_sculpt_variants", text="Variants", icon='DOWNARROW_HLT')
        if name != FAMILIES[family][0]:
            row.operator("sculpt.choose_variant", text="", icon='LOOP_BACK').variant = FAMILIES[family][0]


classes = (
    SCULPT_OT_toggle_shelf_mask,
    SCULPT_OT_choose_variant,
    VIEW3D_MT_sculpt_variants,
)
