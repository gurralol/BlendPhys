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
