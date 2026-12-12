# SPDX-FileCopyrightText: 2009-2023 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

from bpy.types import (
    Panel,
)
from bl_ui.utils import PresetPanel

from bl_ui.properties_physics_common import (
    BuiltInFloorPanel,
    attachments_ui,
    body_collision_filter_ui,
    body_friction_ui,
    physics_group,
    physics_group_ui,
)


def cloth_panel_enabled(context):
    return not physics_group(context.scene, context.object).point_cache.is_baked


class CLOTH_PT_presets(PresetPanel, Panel):
    bl_label = "Cloth Presets"
    preset_subdir = "cloth"
    preset_operator = "script.execute_preset"
    preset_add_operator = "cloth.preset_add"


class PhysicButtonsPanel:
    bl_space_type = 'PROPERTIES'
    bl_region_type = 'WINDOW'
    bl_context = "physics"

    @classmethod
    def poll(cls, context):
        ob = context.object
        return (ob and ob.type == 'MESH') and (context.engine in cls.COMPAT_ENGINES) and (context.cloth)


class PHYSICS_PT_cloth(PhysicButtonsPanel, Panel):
    bl_label = "Cloth"
    COMPAT_ENGINES = {
        'BLENDER_RENDER',
        'BLENDER_EEVEE',
        'BLENDER_WORKBENCH',
    }

    def draw_header_preset(self, _context):
        CLOTH_PT_presets.draw_panel_header(self.layout)

    def draw(self, context):
        layout = self.layout
        layout.use_property_split = True

        physics_group_ui(layout, context)


class PHYSICS_PT_cloth_physical_properties(PhysicButtonsPanel, Panel):
    bl_label = "Physical Properties"
    bl_parent_id = "PHYSICS_PT_cloth"
    COMPAT_ENGINES = {
        'BLENDER_RENDER',
        'BLENDER_EEVEE',
        'BLENDER_WORKBENCH',
    }

    def draw(self, context):
        layout = self.layout
        layout.use_property_split = True

        md = context.cloth
        cloth = md.settings

        layout.active = cloth_panel_enabled(context)

        flow = layout.grid_flow(row_major=False, columns=0, even_columns=True, even_rows=False, align=True)

        col = flow.column()
        col.prop(cloth, "density", text="Density (kg/m²)")
        col = flow.column()
        col.prop(cloth, "air_damping", text="Air Viscosity")


class PHYSICS_PT_cloth_stiffness(PhysicButtonsPanel, Panel):
    bl_label = "Stiffness"
    bl_parent_id = "PHYSICS_PT_cloth_physical_properties"
    COMPAT_ENGINES = {
        'BLENDER_RENDER',
        'BLENDER_EEVEE',
        'BLENDER_WORKBENCH',
    }

    def draw(self, context):
        layout = self.layout
        layout.use_property_split = True

        md = context.cloth
        cloth = md.settings

        layout.active = cloth_panel_enabled(context)

        flow = layout.grid_flow(row_major=False, columns=0, even_columns=True, even_rows=False, align=True)

        col = flow.column()
        col.prop(cloth, "use_directional_fabric")
        directional = cloth.use_directional_fabric
        if directional:
            col.prop_search(cloth, "fit_uv_map", context.object.data, "uv_layers", text="Fabric UV")
        col.prop(cloth, "tension_stiffness", text="Warp" if directional else "Stretch")
        if directional:
            col.prop(cloth, "weft_stiffness")
            col.prop(cloth, "compression_stiffness", text="Compression")
            col.prop(cloth, "shear_stiffness", text="Shear")
        col = flow.column()
        col.prop(cloth, "bending_stiffness", text="Warp Bending" if directional else "Bending")
        if directional:
            col.prop(cloth, "weft_bending")
            col.prop(cloth, "tension_damping", text="Stretch Damping (ms)")
            col.prop(cloth, "compression_damping", text="Compression Damping (ms)")
            col.prop(cloth, "shear_damping", text="Shear Damping (ms)")
        col.prop(cloth, "bending_damping", text="Bend Damping (ms)")
        header, weights = layout.panel("cloth_material_weights", default_closed=True)
        header.label(text="Property Weights")
        if weights:
            for group, value, name in (
                    ("vertex_group_structural_stiffness", "tension_stiffness_max", "Stretch"),
                    ("vertex_group_shear_stiffness", "shear_stiffness_max", "Shear"),
                    ("vertex_group_bending", "bending_stiffness_max", "Bending"),
            ):
                weights.prop_search(cloth, group, context.object, "vertex_groups", text=name)
                column = weights.column()
                column.active = bool(getattr(cloth, group))
                column.prop(cloth, value, text="At Weight 1")
                if group == "vertex_group_structural_stiffness" and directional:
                    column.prop(cloth, "compression_stiffness_max", text="Compression at 1")


class PHYSICS_PT_cloth_shape(PhysicButtonsPanel, Panel):
    bl_label = "Shape"
    bl_parent_id = "PHYSICS_PT_cloth"
    bl_options = {'DEFAULT_CLOSED'}
    COMPAT_ENGINES = {
        'BLENDER_RENDER',
        'BLENDER_EEVEE',
        'BLENDER_WORKBENCH',
    }

    def draw(self, context):
        layout = self.layout
        layout.use_property_split = True

        md = context.cloth
        ob = context.object
        cloth = md.settings

        layout.active = cloth_panel_enabled(context)

        flow = layout.grid_flow(row_major=False, columns=0, even_columns=True, even_rows=False, align=True)

        col = flow.column(align=True)
        col.prop_search(cloth, "vertex_group_mass", ob, "vertex_groups", text="Pin Group")
        col = layout.column()
        col.prop(cloth, "fabric_layer")
        col.prop(cloth, "use_sewing_springs", text="Sew Loose Edges")
        if cloth.use_sewing_springs:
            col.prop(cloth, "sewing_tightness")
            col.prop(cloth, "sewing_force_max", text="Force Limit (N)")
        col.prop(cloth, "use_pressure")
        if cloth.use_pressure:
            col.prop(cloth, "uniform_pressure_force")
            col.prop(cloth, "pressure_factor", text="Pressure Scale (kPa)")
            col.prop(cloth, "use_pressure_volume")
            if cloth.use_pressure_volume:
                col.prop(cloth, "target_volume")


class PHYSICS_PT_cloth_fit(PhysicButtonsPanel, Panel):
    bl_label = "Fit"
    bl_parent_id = "PHYSICS_PT_cloth_shape"
    COMPAT_ENGINES = PHYSICS_PT_cloth_shape.COMPAT_ENGINES

    def draw(self, context):
        layout = self.layout
        layout.use_property_split = True
        layout.active = cloth_panel_enabled(context)
        cloth = context.cloth.settings
        ob = context.object
        layout.prop(cloth, "fit_mode", text="Mode")
        if cloth.fit_mode == 'UV':
            layout.prop_search(cloth, "fit_uv_map", ob.data, "uv_layers", text="UV Map")
            layout.prop(cloth, "fit_u", text="U")
            layout.prop(cloth, "fit_v", text="V")
        else:
            layout.prop(cloth, "fit_amount", text="Amount")
        layout.prop_search(cloth, "vertex_group_shrink", ob, "vertex_groups", text="Strength Group")


class PHYSICS_PT_cloth_collision(PhysicButtonsPanel, Panel):
    bl_label = "Collisions"
    bl_parent_id = "PHYSICS_PT_cloth"
    bl_options = {'DEFAULT_CLOSED'}
    COMPAT_ENGINES = {
        'BLENDER_RENDER',
        'BLENDER_EEVEE',
        'BLENDER_WORKBENCH',
    }

    def draw(self, context):
        layout = self.layout
        layout.use_property_split = True

        cloth = context.cloth.collision_settings
        md = context.cloth

        layout.active = (cloth.use_collision or cloth.use_self_collision) and cloth_panel_enabled(context)

        flow = layout.grid_flow(row_major=False, columns=0, even_columns=True, even_rows=False, align=True)

        col = flow.column()
        col.prop(cloth, "collision_quality", text="Quality")
        body_friction_ui(layout, md)


class PHYSICS_PT_cloth_object_collision(PhysicButtonsPanel, Panel):
    bl_label = "Object Collisions"
    bl_parent_id = "PHYSICS_PT_cloth_collision"
    COMPAT_ENGINES = {
        'BLENDER_RENDER',
        'BLENDER_EEVEE',
        'BLENDER_WORKBENCH',
    }

    def draw_header(self, context):
        cloth = context.cloth.collision_settings

        self.layout.active = cloth_panel_enabled(context)
        self.layout.prop(cloth, "use_collision", text="")

    def draw(self, context):
        layout = self.layout
        layout.use_property_split = True

        cloth = context.cloth.collision_settings
        md = context.cloth
        ob = context.object

        layout.active = cloth.use_collision and cloth_panel_enabled(context)

        flow = layout.grid_flow(row_major=False, columns=0, even_columns=True, even_rows=False, align=True)

        col = flow.column()
        col.prop(cloth, "distance_min", slider=True, text="Distance")

        col = flow.column()
        col.prop(cloth, "impulse_clamp")

        col = flow.column()
        col.prop_search(cloth, "vertex_group_object_collisions", ob, "vertex_groups", text="Vertex Group")
        body_collision_filter_ui(layout, md)



class PHYSICS_PT_cloth_self_collision(PhysicButtonsPanel, Panel):
    bl_label = "Self Collisions"
    bl_parent_id = "PHYSICS_PT_cloth_collision"
    COMPAT_ENGINES = {
        'BLENDER_RENDER',
        'BLENDER_EEVEE',
        'BLENDER_WORKBENCH',
    }

    def draw_header(self, context):
        cloth = context.cloth.collision_settings

        self.layout.active = cloth_panel_enabled(context)
        self.layout.prop(cloth, "use_self_collision", text="")

    def draw(self, context):
        layout = self.layout
        layout.use_property_split = True

        cloth = context.cloth.collision_settings
        md = context.cloth
        ob = context.object

        layout.active = cloth.use_self_collision and cloth_panel_enabled(context)

        flow = layout.grid_flow(row_major=False, columns=0, even_columns=True, even_rows=False, align=True)

        col = flow.column()
        col.prop(cloth, "self_distance_min", slider=True, text="Distance")

        col = flow.column()
        col.prop(cloth, "self_impulse_clamp")

        col = flow.column()
        col.prop_search(cloth, "vertex_group_self_collisions", ob, "vertex_groups", text="Vertex Group")


class PHYSICS_PT_cloth_attachments(PhysicButtonsPanel, Panel):
    """Vertex groups held to the surface of another physics body or of this cloth's other pieces."""
    bl_label = "Attachments"
    bl_parent_id = "PHYSICS_PT_cloth"
    bl_options = {'DEFAULT_CLOSED'}
    COMPAT_ENGINES = {
        'BLENDER_RENDER',
        'BLENDER_EEVEE',
        'BLENDER_WORKBENCH',
    }

    def draw(self, context):
        attachments_ui(self.layout, context, context.cloth)


class PHYSICS_PT_cloth_floor(BuiltInFloorPanel, PhysicButtonsPanel, Panel):
    bl_parent_id = "PHYSICS_PT_cloth_collision"
    COMPAT_ENGINES = PHYSICS_PT_cloth.COMPAT_ENGINES

    def floor_modifier(self, context):
        return context.cloth


classes = (
    CLOTH_PT_presets,
    PHYSICS_PT_cloth,
    PHYSICS_PT_cloth_physical_properties,
    PHYSICS_PT_cloth_stiffness,
    PHYSICS_PT_cloth_shape,
    PHYSICS_PT_cloth_fit,
    PHYSICS_PT_cloth_collision,
    PHYSICS_PT_cloth_object_collision,
    PHYSICS_PT_cloth_self_collision,
    PHYSICS_PT_cloth_floor,
    PHYSICS_PT_cloth_attachments,
)

if __name__ == "__main__":  # only for live edit.
    from bpy.utils import register_class
    for cls in classes:
        register_class(cls)
