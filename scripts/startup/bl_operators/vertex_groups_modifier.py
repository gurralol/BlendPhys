# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

from array import array
from collections import defaultdict

import bpy
from bpy.props import BoolProperty, StringProperty
from bpy.types import Operator


_OWNER = "_vertex_groups_owner"
_UID = "_vertex_groups_modifier_uid"
_SNAPSHOT = "_vertex_groups_snapshot"
_INDEX = ".vertex_groups_editor_index"


def _values(collection, prop, width=1):
    values = array('i', [0]) * (len(collection) * width)
    collection.foreach_get(prop, values)
    return values


def _same_topology(a, b):
    return (len(a.vertices) == len(b.vertices) and
            _values(a.edges, "vertices", 2) == _values(b.edges, "vertices", 2) and
            _values(a.polygons, "loop_start") == _values(b.polygons, "loop_start") and
            _values(a.loops, "vertex_index") == _values(b.loops, "vertex_index"))


def _snapshot(context, obj, modifier):
    # Evaluate the real owner so upstream modifiers retain their object dependencies.
    tail = list(obj.modifiers)[obj.modifiers.find(modifier.name):]
    enabled = [md for md in tail if md.show_viewport]
    try:
        for md in enabled:
            md.show_viewport = False
        depsgraph = context.evaluated_depsgraph_get()
        return bpy.data.meshes.new_from_object(obj.evaluated_get(depsgraph),
                                               preserve_all_data_layers=True, depsgraph=depsgraph)
    finally:
        for md in enabled:
            md.show_viewport = True


def _valid_indices(indices, count):
    if len(indices) != count:
        return False
    seen = bytearray(count)
    for index in indices:
        if index < 1 or index > count or seen[index - 1]:
            return False
        seen[index - 1] = 1
    return True


def _copy_groups(source, target, indices=None):
    # Batch equal weights, including explicit zero weights, into a single RNA call.
    groups = [target.vertex_groups.new(name=group.name) for group in source.vertex_groups]
    weights = [defaultdict(list) for group in groups]
    for v in source.data.vertices:
        index = v.index if indices is None else indices[v.index] - 1
        for assignment in v.groups:
            weights[assignment.group][assignment.weight].append(index)
    for group, entries in zip(groups, weights):
        for weight, vertices in entries.items():
            group.add(vertices, weight, 'REPLACE')
    if groups:
        target.vertex_groups.active_index = source.vertex_groups.active_index


def _remove_object_and_mesh(obj):
    mesh = obj.data
    bpy.data.objects.remove(obj)
    if mesh.users == 0:
        bpy.data.meshes.remove(mesh)


class OBJECT_OT_evaluated_groups_edit(Operator):
    """Select vertices at this point in the stack and edit their group weights"""
    bl_idname = "object.evaluated_groups_edit"
    bl_label = "Edit Groups"
    bl_options = {'REGISTER', 'UNDO'}

    modifier: StringProperty(options={'HIDDEN'})

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return obj and obj.type == 'MESH' and obj.mode == 'OBJECT' and obj.is_editable and _OWNER not in obj

    def execute(self, context):
        owner = context.active_object
        md = owner.modifiers.get(self.modifier)
        if md is None or md.type != 'VERTEX_GROUPS':
            return {'CANCELLED'}

        mesh = _snapshot(context, owner, md)
        snapshot = bpy.data.objects.new(owner.name + " Group Binding", mesh)
        snapshot["_vertex_groups_binding"] = True
        snapshot.vertex_groups.clear()
        editor = bpy.data.objects.new(owner.name + " Group Editor", mesh.copy())
        editor[_OWNER] = owner
        editor[_UID] = md.persistent_uid
        editor[_SNAPSHOT] = snapshot
        editor.hide_render = True
        editor.matrix_world = owner.matrix_world
        if md.binding:
            if _same_topology(md.binding.data, mesh):
                _copy_groups(md.binding, editor)
            else:
                self.report({'WARNING'}, "Topology changed. Assign new groups, or cancel to keep the saved binding")

        # Edit Mode may renumber vertices. Map weights back onto the untouched snapshot.
        index = editor.data.attributes.new(_INDEX, 'INT', 'POINT')
        editor["_vertex_groups_index_name"] = index.name
        index.data.foreach_set("value", array('i', range(1, len(mesh.vertices) + 1)))
        context.collection.objects.link(editor)
        for area in context.screen.areas if context.screen else ():
            if area.type == 'VIEW_3D' and area.spaces.active.local_view:
                editor.local_view_set(area.spaces.active, True)
        for obj in context.selected_objects:
            obj.select_set(False)
        owner.hide_set(True)
        editor.select_set(True)
        context.view_layer.objects.active = editor
        editor["_vertex_groups_select_mode"] = list(context.tool_settings.mesh_select_mode)
        bpy.ops.object.mode_set(mode='EDIT')
        bpy.ops.mesh.select_mode(type='VERT')
        bpy.ops.mesh.select_all(action='DESELECT')
        if context.area and context.area.type == 'PROPERTIES':
            context.space_data.context = 'DATA'
        return {'FINISHED'}


class OBJECT_OT_evaluated_groups_finish(Operator):
    """Return to the modifier stack after editing vertex groups"""
    bl_idname = "object.evaluated_groups_finish"
    bl_label = "Save Groups"
    bl_options = {'REGISTER', 'UNDO'}

    cancel: BoolProperty(options={'HIDDEN', 'SKIP_SAVE'})

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return obj and _SNAPSHOT in obj and obj.mode in {'OBJECT', 'EDIT'}

    def execute(self, context):
        editor = context.active_object
        owner = editor.get(_OWNER)
        md = next((md for md in owner.modifiers if md.type == 'VERTEX_GROUPS' and
                   md.persistent_uid == editor[_UID]), None) if owner else None
        snapshot = editor[_SNAPSHOT]
        if not self.cancel:
            if not md:
                self.report({'ERROR'}, "Original modifier was removed. Cancel to leave the editor")
                return {'CANCELLED'}
            was_editing = editor.mode == 'EDIT'
            if was_editing:
                bpy.ops.object.mode_set(mode='OBJECT')
            attr = editor.data.attributes.get(editor["_vertex_groups_index_name"])
            indices = _values(attr.data, "value") if attr else ()
            count = len(snapshot.data.vertices)
            if not _valid_indices(indices, count):
                if was_editing:
                    bpy.ops.object.mode_set(mode='EDIT')
                self.report({'ERROR'}, "Editor vertex topology changed. Undo the mesh edit or cancel")
                return {'CANCELLED'}
            _copy_groups(editor, snapshot, indices)
            old_binding = md.binding
            md.binding = snapshot
            if old_binding and old_binding.users == 0 and old_binding.get("_vertex_groups_binding"):
                _remove_object_and_mesh(old_binding)

        if editor.mode == 'EDIT':
            bpy.ops.object.mode_set(mode='OBJECT')
        context.tool_settings.mesh_select_mode = tuple(bool(v) for v in editor["_vertex_groups_select_mode"])
        _remove_object_and_mesh(editor)
        if snapshot.users == 0:
            _remove_object_and_mesh(snapshot)
        if owner and owner.name in context.view_layer.objects:
            owner.hide_set(False)
            owner.select_set(True)
            context.view_layer.objects.active = owner
            if context.area and context.area.type == 'PROPERTIES':
                context.space_data.context = 'MODIFIER'
        return {'FINISHED'}


classes = (
    OBJECT_OT_evaluated_groups_edit,
    OBJECT_OT_evaluated_groups_finish,
)
