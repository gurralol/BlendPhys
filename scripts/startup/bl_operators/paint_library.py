# SPDX-License-Identifier: GPL-2.0-or-later
"""Write a standalone material asset without mutating the source file's catalog."""
from pathlib import Path
import tempfile

import bpy


def check_dependencies(material):
    seen = set()
    todo = [material]
    while todo:
        datablock = todo.pop()
        if datablock in seen:
            continue
        seen.add(datablock)
        if datablock.library:
            raise ValueError("Make linked dependencies local before exporting")
        if isinstance(datablock, bpy.types.Image):
            if datablock.is_dirty or not datablock.packed_files:
                raise ValueError("Pack and save the image first: " + datablock.name)
        if isinstance(datablock, bpy.types.NodeTree):
            for node in datablock.nodes:
                if node.type in {'SCRIPT', 'TEX_IES'} and getattr(node, 'mode', None) == 'EXTERNAL':
                    raise ValueError("External shader files must be embedded first")
                for attr in ('image', 'node_tree', 'object'):
                    target = getattr(node, attr, None)
                    if isinstance(target, bpy.types.Object):
                        raise ValueError("Object-dependent shaders cannot be made standalone")
                    if target:
                        todo.append(target)
        elif isinstance(datablock, bpy.types.Material):
            todo.append(datablock.node_tree)
            stack = datablock.paint_stack
            for layer in stack.layers:
                todo.extend(image for image in (layer.mask, layer.coverage, layer.pigment, layer.preview) if image)
            todo.extend(entry.image for entry in stack.maps if entry.image)
            for result in stack.results:
                todo.extend(image for image in (result.color, result.roughness, result.metallic, result.height) if image)


def write_asset(material, parent):
    check_dependencies(material)
    folder = Path(tempfile.mkdtemp(prefix="paint_asset_", dir=parent))
    path = folder / (bpy.path.clean_name(material.name) + ".blend")
    copy = material.copy()
    try:
        if not copy.asset_data:
            copy.asset_mark()
        copy.asset_data.description = "Editable material paint stack from " + material.name
        copy.asset_data.tags.new("Stylized Painting")
        bpy.data.libraries.write(str(path), {copy}, fake_user=True, compress=True)
    finally:
        bpy.data.materials.remove(copy)
    return path


class MATERIAL_OT_paint_write_asset(bpy.types.Operator):
    bl_idname = "material.paint_write_asset"
    bl_label = "Save Material Asset"
    bl_description = "Write an editable material and packed images to a new asset blend file"

    directory: bpy.props.StringProperty(subtype='DIR_PATH')

    @classmethod
    def poll(cls, context):
        mat = getattr(context.object, "active_material", None)
        return bool(mat and mat.paint_stack.version == 1 and mat.paint_stack.inspection == 'MATERIAL')

    def invoke(self, context, _event):
        context.window_manager.fileselect_add(self)
        return {'RUNNING_MODAL'}

    def execute(self, context):
        if not self.directory:
            return {'CANCELLED'}
        try:
            path = write_asset(context.object.active_material, bpy.path.abspath(self.directory))
        except (ValueError, RuntimeError, OSError) as error:
            self.report({'WARNING'}, str(error))
            return {'CANCELLED'}
        self.report({'INFO'}, "Saved material asset in " + str(path))
        return {'FINISHED'}


def audit(material):
    from .paint_stack import tile_numbers
    stack = material.paint_stack
    problems = []
    nodes = {(n.get("paint_uid"), n.get("paint_role")): n for n in material.node_tree.nodes if n.get("paint_uid")}
    for layer in stack.layers:
        for role, image in (("canvas", layer.coverage), ("mask", layer.mask), ("pigment", layer.pigment)):
            node = nodes.get((layer.uid, role))
            if role != "canvas" and not image and not node:
                continue
            prefix = layer.name + " " + role + " "
            if not image or not node:
                problems.append(prefix + "missing")
                continue
            if node.image != image and not (role == "pigment" and node.image == layer.preview):
                problems.append(prefix + "source mismatch")
            if image.size[:] != (stack.resolution,)*2:
                problems.append(prefix + "resolution mismatch")
            if image.source == 'TILED' and {t.number for t in image.tiles} != set(tile_numbers(stack)):
                problems.append(prefix + "tile mismatch")
            if image.is_dirty or not image.packed_files:
                problems.append(prefix + "needs packing")
    return problems


class MATERIAL_OT_paint_audit(bpy.types.Operator):
    bl_idname = "material.paint_audit"
    bl_label = "Check Paint Sources"

    @classmethod
    def poll(cls, context):
        return MATERIAL_OT_paint_write_asset.poll(context)

    def execute(self, context):
        mat = context.object.active_material
        issues = audit(mat)
        if issues:
            for issue in issues:
                self.report({'WARNING'}, issue)
        else:
            self.report({'INFO'}, "All layer images are connected and packed")
        return {'FINISHED'}


class MATERIAL_OT_paint_refresh(bpy.types.Operator):
    bl_idname = "material.paint_refresh"
    bl_label = "Refresh Paint Nodes"
    bl_description = "Sync node labels, values, clip connections and the active canvas"
    bl_options = {'UNDO'}

    @classmethod
    def poll(cls, context):
        return MATERIAL_OT_paint_write_asset.poll(context) and context.object.active_material.is_editable

    def execute(self, context):
        from .paint_stack import sync_layer, sync_clips, select_canvas
        mat = context.object.active_material
        stack = mat.paint_stack
        names = {layer.uid: layer.name for layer in stack.layers}
        for node in mat.node_tree.nodes:
            if node.get("paint_uid") in names:
                node.label = names[node["paint_uid"]] + " · " + node.get("paint_role", "Paint").title()
        for layer in stack.layers:
            sync_layer(layer, context)
        sync_clips(stack)
        if stack.active:
            select_canvas(mat)
        return {'FINISHED'}
