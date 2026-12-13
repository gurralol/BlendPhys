# SPDX-FileCopyrightText: 2009-2023 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

import bpy
from bpy.types import (
    Operator,
    Panel,
    UIList,
)

from rna_prop_ui import PropertyPanel
from bl_ui.space_properties import PropertiesAnimationMixin

from bl_ui.properties_physics_common import (
    point_cache_ui,
    effector_weights_ui,
)

from bpy.app.translations import pgettext_iface as iface_


class SCENE_UL_keying_set_paths(UIList):
    def draw_item(self, _context, layout, _data, item, icon, _active_data, _active_propname, _index):
        # assert(isinstance(item, bpy.types.KeyingSetPath)
        kspath = item
        icon = layout.enum_item_icon(kspath, "id_type", kspath.id_type)
        # Do not make this one editable in uiList for now...
        layout.label(text=kspath.data_path, translate=False, icon_value=icon)


class SceneButtonsPanel:
    bl_space_type = 'PROPERTIES'
    bl_region_type = 'WINDOW'
    bl_context = "scene"


class SCENE_PT_context_scene(SceneButtonsPanel, Panel):
    bl_label = ""
    bl_options = {'HIDE_HEADER'}

    def draw(self, context):
        layout = self.layout

        window = context.window

        layout.template_ID(window, "scene", new="scene.new", unlink="scene.delete")


class SCENE_PT_scene(SceneButtonsPanel, Panel):
    bl_label = "Scene"

    def draw(self, context):
        layout = self.layout
        layout.use_property_split = True
        layout.use_property_decorate = False

        scene = context.scene

        layout.prop(scene, "camera")
        layout.prop(scene, "background_set")
        layout.prop(scene, "active_clip", text="Active Clip")


class SCENE_PT_unit(SceneButtonsPanel, Panel):
    bl_label = "Units"
    bl_options = {'DEFAULT_CLOSED'}

    def draw(self, context):
        layout = self.layout

        unit = context.scene.unit_settings

        layout.use_property_split = True
        layout.use_property_decorate = False

        layout.prop(unit, "system")

        col = layout.column()
        col.enabled = unit.system != 'NONE'
        col.prop(unit, "scale_length")
        col.prop(unit, "use_separate")

        col = layout.column()
        col.prop(unit, "system_rotation", text="Rotation")
        subcol = col.column()
        subcol.enabled = unit.system != 'NONE'
        subcol.prop(unit, "length_unit", text="Length")
        subcol.prop(unit, "mass_unit", text="Mass")
        subcol.prop(unit, "time_unit", text="Time")
        subcol.prop(unit, "temperature_unit", text="Temperature")


class SceneKeyingSetsPanel:

    @staticmethod
    def draw_keyframing_settings(context, layout, ks, ksp):
        SceneKeyingSetsPanel._draw_keyframing_setting(
            context, layout, ks, ksp, iface_("Needed"),
            "use_insertkey_override_needed", "use_insertkey_needed",
            userpref_fallback="use_auto_keyframe_insert_needed",
        )
        SceneKeyingSetsPanel._draw_keyframing_setting(
            context, layout, ks, ksp, iface_("Visual"),
            "use_insertkey_override_visual", "use_insertkey_visual",
            userpref_fallback="use_visual_keying",
        )

    @staticmethod
    def _draw_keyframing_setting(context, layout, ks, ksp, label, toggle_prop, prop, userpref_fallback=None):
        if ksp:
            item = ksp

            if getattr(ks, toggle_prop):
                owner = ks
                propname = prop
            else:
                owner = context.preferences.edit
                if userpref_fallback:
                    propname = userpref_fallback
                else:
                    propname = prop
        else:
            item = ks

            owner = context.preferences.edit
            if userpref_fallback:
                propname = userpref_fallback
            else:
                propname = prop

        row = layout.row(align=True)

        subrow = row.row(align=True)
        subrow.active = getattr(item, toggle_prop)

        if subrow.active:
            subrow.prop(item, prop, text=label)
        else:
            subrow.prop(owner, propname, text=label)

        row.prop(item, toggle_prop, text="", icon='STYLUS_PRESSURE', toggle=True)  # XXX: needs dedicated icon


class SCENE_PT_keying_sets(SceneButtonsPanel, SceneKeyingSetsPanel, Panel):
    bl_label = "Keying Sets"
    bl_options = {'DEFAULT_CLOSED'}

    def draw(self, context):
        layout = self.layout

        scene = context.scene

        row = layout.row()

        col = row.column()
        col.template_list("UI_UL_list", "keying_sets", scene, "keying_sets", scene.keying_sets, "active_index", rows=1)

        col = row.column(align=True)
        col.operator("anim.keying_set_add", icon='ADD', text="")
        col.operator("anim.keying_set_remove", icon='REMOVE', text="")

        layout.use_property_split = True
        layout.use_property_decorate = False  # No animation.

        flow = layout.grid_flow(row_major=False, columns=0, even_columns=False, even_rows=False, align=False)

        ks = scene.keying_sets.active
        if ks and ks.is_path_absolute:
            col = flow.column()
            col.prop(ks, "bl_description")

            subcol = flow.column()
            subcol.operator_context = 'INVOKE_DEFAULT'
            subcol.operator("anim.keying_set_export", text="Export to File").filepath = "keyingset.py"


class SCENE_PT_keyframing_settings(SceneButtonsPanel, SceneKeyingSetsPanel, Panel):
    bl_label = "Keyframing Settings"
    bl_parent_id = "SCENE_PT_keying_sets"

    @classmethod
    def poll(cls, context):
        ks = context.scene.keying_sets.active
        return (ks and ks.is_path_absolute)

    def draw(self, context):
        layout = self.layout
        layout.use_property_split = True
        layout.use_property_decorate = False  # No animation.

        scene = context.scene
        ks = scene.keying_sets.active

        flow = layout.grid_flow(row_major=True, columns=0, even_columns=False, even_rows=False, align=True)

        col = flow.column(align=True)
        col.alignment = 'RIGHT'
        col.label(text="General Override")

        self.draw_keyframing_settings(context, col, ks, None)

        ksp = ks.paths.active
        if ksp:
            col.separator()

            col = flow.column(align=True)
            col.alignment = 'RIGHT'
            col.label(text="Active Set Override")

            self.draw_keyframing_settings(context, col, ks, ksp)


class SCENE_PT_keying_set_paths(SceneButtonsPanel, SceneKeyingSetsPanel, Panel):
    bl_label = "Active Keying Set"
    bl_parent_id = "SCENE_PT_keying_sets"

    @classmethod
    def poll(cls, context):
        ks = context.scene.keying_sets.active
        return (ks and ks.is_path_absolute)

    def draw(self, context):
        layout = self.layout

        scene = context.scene
        ks = scene.keying_sets.active

        row = layout.row()
        row.label(text="Paths:")

        row = layout.row()

        col = row.column()
        col.template_list("SCENE_UL_keying_set_paths", "", ks, "paths", ks.paths, "active_index", rows=1)

        col = row.column(align=True)
        col.operator("anim.keying_set_path_add", icon='ADD', text="")
        col.operator("anim.keying_set_path_remove", icon='REMOVE', text="")

        # TODO: 1) the template_any_ID needs to be fixed for the text alignment.
        #       2) use_property_decorate has to properly skip the non animatable properties.
        #          Properties affected with needless draw:
        #          group_method, template_any_ID drop-down, use_entire_array.

        layout.use_property_split = True
        layout.use_property_decorate = False  # No animation (remove this later on).

        flow = layout.grid_flow(row_major=False, columns=0, even_columns=False, even_rows=False, align=True)

        ksp = ks.paths.active
        if ksp:
            col = flow.column(align=True)
            col.alignment = 'RIGHT'

            col.template_any_ID(ksp, "id", "id_type", text="Target ID-Block")

            col.separator()

            col.template_path_builder(ksp, "data_path", ksp.id, text="Data Path")

            col = flow.column()

            col.prop(ksp, "use_entire_array", text="Array All Items")

            if not ksp.use_entire_array:
                col.prop(ksp, "array_index", text="Index")

            col.separator()

            col.prop(ksp, "group_method", text="F-Curve Grouping")
            if ksp.group_method == 'NAMED':
                col.prop(ksp, "group")


class SCENE_PT_audio(SceneButtonsPanel, Panel):
    bl_label = "Audio"
    bl_options = {'DEFAULT_CLOSED'}

    def draw(self, context):
        layout = self.layout
        layout.use_property_split = True

        scene = context.scene

        flow = layout.grid_flow(row_major=True, columns=0, even_columns=True, even_rows=False, align=True)

        col = flow.column()
        col.prop(scene, "audio_volume")

        col.separator()

        col = col.column(align=True)
        col.prop(scene, "audio_distance_model")
        col.prop(scene, "audio_doppler_speed", text="Doppler Speed")
        col.prop(scene, "audio_doppler_factor", text="Doppler Factor")

        col.separator()

        layout.operator("sound.bake_animation")


class SCENE_PT_physics(SceneButtonsPanel, Panel):
    bl_label = "Gravity"
    bl_options = {'DEFAULT_CLOSED'}

    def draw_header(self, context):
        self.layout.prop(context.scene, "use_gravity", text="")

    def draw(self, context):
        layout = self.layout
        layout.use_property_split = True

        scene = context.scene

        layout.active = scene.use_gravity

        layout.prop(scene, "gravity")


def physics_frame_range_ui(layout, owner, start, end):
    flow = layout.grid_flow(row_major=True, columns=0, even_columns=True, align=True)
    flow.use_property_split = False
    flow.prop(owner, start, text="Start")
    flow.prop(owner, end, text="End")


class SCENE_PT_simulation(SceneButtonsPanel, Panel):
    bl_label = "Simulation"
    bl_options = {'DEFAULT_CLOSED'}

    def draw(self, context):
        layout = self.layout
        layout.use_property_split = True

        scene = context.scene
        layout.label(text="Scene Settings")
        layout.prop(scene, "physics_enabled")
        layout.prop(scene, "physics_device")
        layout.prop(scene, "physics_quality", text="Quality", expand=True)
        layout.prop(scene, "physics_substeps", text="Base Substeps")
        if scene.physics_quality == 'PREVIEW':
            layout.label(text="Half the steps during live playback", icon='INFO')
            layout.label(text="Bakes and renders use Standard")
        elif scene.physics_quality == 'HIGH':
            layout.label(text="Twice the steps for playback and output", icon='INFO')
        split = layout.split(factor=0.4)
        split.label(text="Frame Range")
        frames = split.row(align=True)
        frames.use_property_split = False
        frames.prop(scene, "physics_frame_start", text="Start")
        frames.prop(scene, "physics_frame_end", text="End")


class SCENE_OT_physics_group_add(Operator):
    bl_idname = "scene.physics_group_add"
    bl_label = "Add Physics Group"
    bl_options = {'UNDO'}

    def execute(self, context):
        context.scene.physics_groups.new("Group")
        return {'FINISHED'}


class SCENE_OT_physics_group_remove(Operator):
    bl_idname = "scene.physics_group_remove"
    bl_label = "Remove Physics Group"
    bl_options = {'UNDO'}

    @classmethod
    def poll(cls, context):
        return 0 < context.scene.active_physics_group_index < len(context.scene.physics_groups)

    def invoke(self, context, event):
        scene = context.scene
        group = scene.physics_groups[scene.active_physics_group_index]
        count = sum(member.object is not None for member in group.members)
        if count:
            return context.window_manager.invoke_confirm(
                self, event, title=iface_("Remove %s?") % group.name,
                message=iface_("Move assigned objects (%d) to %s?") % (count, scene.physics_groups[0].name),
                confirm_text="Move and Remove",
            )
        return self.execute(context)

    def execute(self, context):
        scene = context.scene
        try:
            scene.physics_groups.remove(scene.physics_groups[scene.active_physics_group_index])
        except RuntimeError as error:
            self.report({'ERROR'}, str(error))
            return {'CANCELLED'}
        return {'FINISHED'}


class SCENE_OT_physics_group_assign(Operator):
    bl_idname = "scene.physics_group_assign"
    bl_label = "Assign Selected Objects"
    bl_options = {'UNDO'}

    def execute(self, context):
        scene = context.scene
        group = scene.physics_groups[scene.active_physics_group_index]
        for obj in context.selected_objects:
            group.assign(obj)
        return {'FINISHED'}


class SCENE_UL_physics_groups(UIList):
    def draw_item(self, _context, layout, scene, group, _icon, _active_data, _active_propname):
        layout.prop(group, "name", text="", emboss=False, icon='PHYSICS')
        toggle = layout.row()
        toggle.active = scene.physics_enabled
        toggle.prop(group, "enabled", text="")


def physics_bake_warning(group):
    source = group.baked_source
    if source is None:
        return None
    if source.needs_rebake:
        return iface_("Rebake %s first") % source.name
    cache = source.point_cache
    if not cache.is_baked:
        return iface_("Bake %s first") % source.name
    if cache.frame_start > group.effective_frame_start or cache.frame_end < group.effective_frame_end:
        return iface_("%s only covers frames %d – %d") % (source.name, cache.frame_start, cache.frame_end)
    if not source.enabled:
        return iface_("Enable %s for live playback") % source.name
    return None


def physics_group_members(scene, group):
    """Include unassigned bodies in the first group, preserving explicit assignments."""
    explicit = [member.object for member in group.members if member.object is not None]
    if group != scene.physics_groups[0]:
        return explicit, []
    assigned = {member.object for other in scene.physics_groups for member in other.members}
    implicit = []
    for obj in scene.objects:
        if obj in assigned:
            continue
        if (obj.rigid_body and scene.rigidbody_world) or any(m.type in {'TETRAHEDRAL_SOFT_BODY', 'STRAND', 'CLOTH'}
                                 for m in obj.modifiers):
            implicit.append(obj)
        elif obj.pose and any(con.type == 'JIGGLE' and con.use_world and con.is_valid and not con.mute
                              for bone in obj.pose.bones for con in bone.constraints):
            implicit.append(obj)
    return explicit, implicit


class SCENE_PT_physics_groups(SceneButtonsPanel, Panel):
    bl_label = "Physics Groups"
    bl_parent_id = "SCENE_PT_simulation"

    @classmethod
    def register(cls):
        bpy.types.WindowManager.show_physics_group_settings = bpy.props.BoolProperty(
            name="Group Settings", options={'SKIP_SAVE'},
        )
        bpy.types.WindowManager.show_physics_group_members = bpy.props.BoolProperty(
            name="Assigned Objects", options={'SKIP_SAVE'},
        )

    @classmethod
    def unregister(cls):
        del bpy.types.WindowManager.show_physics_group_settings
        del bpy.types.WindowManager.show_physics_group_members

    @staticmethod
    def draw_group_settings(layout, context, group, index):
        wm = context.window_manager
        expanded = wm.show_physics_group_settings
        row = layout.row()
        row.alignment = 'LEFT'
        row.prop(wm, "show_physics_group_settings", emboss=False,
                 icon='TRIA_DOWN' if expanded else 'TRIA_RIGHT')
        if not expanded:
            return

        def setting_row(parent, override):
            row = parent.grid_flow(row_major=True, columns=0, even_columns=False)
            field = row.column()
            if getattr(group, override):
                row.context_pointer_set("physics_group", group)
                op = row.operator("wm.context_set_boolean", text="Use Scene Default", icon='LOOP_BACK')
                op.data_path = "physics_group." + override
                op.value = False
            return field

        setting_row(layout, "override_substeps").prop(group, "effective_substeps", text="Base Substeps")
        if group.effective_substeps == 0:
            layout.label(text="Frame-rate draft (minimum 23.976 Hz)", icon='INFO')
            layout.label(text="Check fast motion and contact before final use")
        col = layout.column()
        col.enabled = not (group.point_cache.is_baked or group.point_cache.is_baking)
        physics_frame_range_ui(setting_row(col, "override_frame_range"), group,
                               "effective_frame_start", "effective_frame_end")
        layout.label(text="Collider Collection")
        setting_row(layout, "override_colliders").prop(group, "effective_colliders", text="")
        layout.label(text="Use Baked Motion From")
        layout.prop_search(group, "baked_source", context.scene, "physics_groups", text="")
        evaluated = context.scene.evaluated_get(context.evaluated_depsgraph_get()).physics_groups[index]
        if evaluated.active_device != 'NONE':
            layout.prop(evaluated, "active_device")

    def draw(self, context):
        layout = self.layout
        scene = context.scene
        row = layout.row()
        row.template_list("SCENE_UL_physics_groups", "physics_groups", scene, "physics_groups",
                          scene, "active_physics_group_index", rows=2)
        buttons = row.column(align=True)
        buttons.operator("scene.physics_group_add", text="", icon='ADD')
        buttons.operator("scene.physics_group_remove", text="", icon='REMOVE')
        index = scene.active_physics_group_index
        if not 0 <= index < len(scene.physics_groups):
            return
        group = scene.physics_groups[index]
        layout.label(text=iface_("Group · %s") % group.name, translate=False)
        layout.operator("scene.physics_group_assign")
        members = layout.box()
        objects, implicit = physics_group_members(scene, group)
        expanded = context.window_manager.show_physics_group_members
        heading = iface_("Group Members (%d)") % (len(objects) + len(implicit))
        members.prop(context.window_manager, "show_physics_group_members", text=heading,
                     translate=False, emboss=False, icon='TRIA_DOWN' if expanded else 'TRIA_RIGHT')
        if expanded:
            for obj in objects:
                members.label(text=obj.name, translate=False, icon='OBJECT_DATA')
            if implicit:
                members.label(text="Included by Default")
                for obj in implicit:
                    members.label(text=obj.name, translate=False, icon='OBJECT_DATA')
        self.draw_group_settings(layout, context, group, index)

        layout.prop(group, "show_diagnostics")
        if group.show_diagnostics:
            values = scene.evaluated_get(context.evaluated_depsgraph_get()).physics_groups[index]
            info = layout.box()
            if values.active_device == 'NONE':
                info.label(text="Advance a live simulation to sample", icon='INFO')
            else:
                info.use_property_split = True
                info.use_property_decorate = False
                for field in ("state_kib", "peak_strain", "inverted_cells", "sleeping_bodies"):
                    info.prop(values, field)
                info.label(text="Orange: >10% strain   Red: inversion   Blue: asleep")
                if values.active_device == 'CPU':
                    for field in ("unsettled_points", "peak_penetration", "peak_friction", "attachment_force"):
                        info.prop(values, field)
                    info.label(text="Pink: unsettled   Cyan: normal   Yellow: friction")
                else:
                    info.label(text="Use CPU for contact, force and pass diagnostics", icon='INFO')

        header, stats = layout.panel("physics_group_stats", default_closed=True)
        header.label(text="Simulation Statistics")
        if stats:
            evaluated = scene.evaluated_get(context.evaluated_depsgraph_get()).physics_groups[index]
            if evaluated.active_device == 'NONE':
                stats.label(text="No live simulation")
            else:
                stats.use_property_split = True
                stats.use_property_decorate = False
                stats.prop(evaluated, "active_device")
                stats.prop(evaluated, "solve_ms")
                stats.prop(evaluated, "checkpoint_count")
                if evaluated.restored_frame:
                    stats.prop(evaluated, "restored_frame")
                if evaluated.invalidation_reason:
                    stats.label(text=iface_("Last reset · %s") % evaluated.invalidation_reason, translate=False)
                for name in ("particles", "tetrahedra", "cloth_faces", "strand_edges",
                             "rigid_bodies", "embedded_points"):
                    if getattr(evaluated, name):
                        stats.prop(evaluated, name)

        source = group.baked_source
        receivers = [(i, g) for i, g in enumerate(scene.physics_groups) if g.baked_source == group]
        if source or receivers:
            header, links = layout.panel("physics_bake_links", default_closed=False)
            header.label(text="Bake Dependencies")
            if links:
                def link(index, other):
                    row = links.row(align=True)
                    icon = 'ERROR' if other.needs_rebake else 'CHECKMARK' if other.point_cache.is_baked else 'TIME'
                    op = row.operator("wm.context_set_int", text=other.name, icon=icon, translate=False)
                    op.data_path = "scene.active_physics_group_index"
                    op.value = index

                if source:
                    links.label(text="Uses Motion From")
                    link(scene.physics_groups.find(source.name), source)
                if receivers:
                    links.label(text="Provides Motion To")
                    for i, receiver in receivers:
                        link(i, receiver)

        layout.separator()
        layout.label(text="Bake")
        warning = physics_bake_warning(group)
        if warning:
            layout.label(text=warning, translate=False, icon='ERROR')
        if group.needs_rebake:
            layout.label(text="Input motion changed. Rebake this group.", icon='ERROR')
        cache = group.point_cache
        if cache.is_baked:
            layout.label(text=iface_("Baked Frames: %d – %d") % (cache.frame_start, cache.frame_end), translate=False)
            layout.label(text=iface_("Cache version %d") % group.cache_version, translate=False)
            if group.cache_version == 0:
                layout.label(text="Legacy cache. Bake again to enable partial updates.", icon='INFO')
            elif group.invalidation_reason and not group.needs_rebake:
                layout.label(text=group.invalidation_reason, icon='ERROR')
            elif not warning and not group.needs_rebake:
                row = layout.row()
                row.context_pointer_set("point_cache", cache)
                row.enabled = (scene.physics_enabled and group.enabled and not cache.is_baking and
                               cache.frame_start < scene.frame_current <= cache.frame_end)
                op = row.operator("ptcache.bake", text="Rebake from Current Frame", icon='RECOVER_LAST')
                op.bake = True
                op.from_current_frame = True
        can_simulate = scene.physics_enabled and group.enabled
        point_cache_ui(self, cache, can_simulate and not (cache.is_baked or cache.is_baking),
                       'PHYSICS_GROUP', show_frame_range=False)


class SCENE_PT_rigid_body_world(SceneButtonsPanel, Panel):
    bl_label = "Rigid Body World"
    bl_options = {'DEFAULT_CLOSED'}

    def draw_header(self, context):
        scene = context.scene
        rbw = scene.rigidbody_world
        if rbw is not None:
            self.layout.prop(rbw, "enabled", text="")

    def draw(self, context):
        layout = self.layout
        layout.use_property_split = True

        scene = context.scene
        rbw = scene.rigidbody_world

        if rbw is None:
            layout.operator("rigidbody.world_add")
        else:
            layout.operator("rigidbody.world_remove")


class RigidBodySubPanel(SceneButtonsPanel):
    bl_parent_id = "SCENE_PT_rigid_body_world"

    @classmethod
    def poll(cls, context):
        scene = context.scene
        return scene and scene.rigidbody_world


class SCENE_PT_rigid_body_world_settings(RigidBodySubPanel, Panel):
    bl_label = "Settings"

    def draw(self, context):
        layout = self.layout
        layout.use_property_split = True

        scene = context.scene
        rbw = scene.rigidbody_world

        if rbw:
            flow = layout.grid_flow(row_major=True, columns=0, even_columns=True, even_rows=False, align=True)

            col = flow.column()
            col.active = rbw.enabled

            col = col.column()
            col.prop(rbw, "collection")
            col.prop(rbw, "constraints")

            col = col.column()
            col.prop(rbw, "time_scale", text="Speed")

            col = flow.column()
            col.active = rbw.enabled
            col.prop(rbw, "use_split_impulse")

            col = col.column()
            col.prop(rbw, "substeps_per_frame")
            col.prop(rbw, "solver_iterations")


class SCENE_PT_rigid_body_cache(RigidBodySubPanel, Panel):
    bl_label = "Cache"
    bl_options = {'DEFAULT_CLOSED'}

    def draw(self, context):
        scene = context.scene
        rbw = scene.rigidbody_world

        point_cache_ui(self, rbw.point_cache, rbw.point_cache.is_baked is False and rbw.enabled, 'RIGID_BODY')


class SCENE_PT_rigid_body_field_weights(RigidBodySubPanel, Panel):
    bl_label = "Field Weights"
    bl_parent_id = "SCENE_PT_rigid_body_world"
    bl_options = {'DEFAULT_CLOSED'}

    def draw(self, context):
        scene = context.scene
        rbw = scene.rigidbody_world

        effector_weights_ui(self, rbw.effector_weights, 'RIGID_BODY')


class SCENE_PT_eevee_light_probes(SceneButtonsPanel, Panel):
    bl_label = "Light Probes"
    bl_options = {'DEFAULT_CLOSED'}
    COMPAT_ENGINES = {'BLENDER_EEVEE'}

    @classmethod
    def poll(cls, context):
        return (context.engine in cls.COMPAT_ENGINES)

    def draw(self, context):
        layout = self.layout
        layout.use_property_split = True
        layout.use_property_decorate = False  # No animation.

        scene = context.scene
        props = scene.eevee

        col = layout.column()

        # TODO(fclem): Move to probe
        col.prop(props, "gi_cubemap_resolution", text="Spheres Resolution")

        row = col.row(align=True)
        row.operator("object.lightprobe_cache_bake", text="Bake All Light Probe Volumes").subset = 'ALL'
        row.operator("object.lightprobe_cache_free", text="", icon='TRASH').subset = 'ALL'


class SCENE_PT_animation(SceneButtonsPanel, PropertiesAnimationMixin, PropertyPanel, Panel):
    _animated_id_context_property = "scene"

    def draw(self, context):
        layout = self.layout
        layout.use_property_split = True
        layout.use_property_decorate = False

        scene = context.scene

        col = layout.column(align=True)
        col.label(text="Scene")
        self.draw_action_and_slot_selector(context, col, scene)


class SCENE_PT_custom_props(SceneButtonsPanel, PropertyPanel, Panel):
    _context_path = "scene"
    _property_type = bpy.types.Scene


classes = (
    SCENE_UL_keying_set_paths,
    SCENE_PT_context_scene,
    SCENE_PT_scene,
    SCENE_PT_unit,
    SCENE_PT_physics,
    SCENE_PT_simulation,
    SCENE_OT_physics_group_add,
    SCENE_OT_physics_group_remove,
    SCENE_OT_physics_group_assign,
    SCENE_UL_physics_groups,
    SCENE_PT_physics_groups,
    SCENE_PT_keying_sets,
    SCENE_PT_keying_set_paths,
    SCENE_PT_keyframing_settings,
    SCENE_PT_audio,
    SCENE_PT_rigid_body_world,
    SCENE_PT_rigid_body_world_settings,
    SCENE_PT_rigid_body_cache,
    SCENE_PT_rigid_body_field_weights,
    SCENE_PT_eevee_light_probes,
    SCENE_PT_animation,
    SCENE_PT_custom_props,
)

if __name__ == "__main__":  # only for live edit.
    from bpy.utils import register_class
    for cls in classes:
        register_class(cls)
