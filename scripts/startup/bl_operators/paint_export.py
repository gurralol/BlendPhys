# SPDX-License-Identifier: GPL-2.0-or-later
"""Export the paint contribution into a new directory without replacing source images."""

from pathlib import Path
import tempfile

import bpy


def save_exr(path, values, alpha):
    import numpy as np
    h, w = values.shape[:2]
    image = bpy.data.images.new("Paint Export", w, h, alpha=True, float_buffer=True)
    scene = bpy.data.scenes.new("Paint Export")
    try:
        image.colorspace_settings.name = 'Non-Color'
        image.alpha_mode = 'CHANNEL_PACKED'
        scene.render.image_settings.file_format = 'OPEN_EXR'
        scene.render.image_settings.color_mode = 'RGBA'
        scene.render.image_settings.color_depth = '32'
        rgba = np.empty((h, w, 4), dtype=np.float32)
        rgba[:, :, :3] = values
        rgba[:, :, 3:] = alpha
        image.pixels.foreach_set(rgba.ravel())
        image.update()
        image.save_render(filepath=str(path), scene=scene)
        if not path.is_file():
            raise OSError("Could not save " + str(path))
    finally:
        bpy.data.images.remove(image)
        bpy.data.scenes.remove(scene)


def tangent_normal(height, convention, strength):
    """UV height derivatives in Blender bottom-up image order. Encode unit vectors."""
    import numpy as np
    dy, dx = np.gradient(height[:, :, 0])
    normal = np.stack((-dx*strength, dy*strength if convention == 'DIRECTX' else -dy*strength,
                       np.ones_like(dx)), axis=2)
    normal /= np.linalg.norm(normal, axis=2, keepdims=True)
    return normal*.5 + .5


def export_maps(material, parent):
    from .paint_stack import CHANNELS, composite
    stack = material.paint_stack
    prefix = bpy.path.clean_name(material.name) + "_paint_"
    directory = Path(tempfile.mkdtemp(prefix=prefix, dir=parent))
    if stack.export_preset == 'ORM':
        import numpy as np
        from .paint_maps import map_values
        orm = np.ones((stack.resolution, stack.resolution, 3), dtype=np.float32)
        if stack.maps.get('AO'):
            ao = map_values(stack, 'AO')
            orm[:, :, 0] = 1 - ao[:, :, 3]*(1-ao[:, :, 0])
        orm[:, :, 1:2] = composite(stack, 'roughness', base=.5)[0]
        orm[:, :, 2:] = composite(stack, 'metallic', base=0)[0]
        save_exr(directory / "orm.exr", orm, np.ones_like(orm[:, :, :1]))
    for channel in CHANNELS:
        if stack.export_preset == 'UNLIT' and channel != 'color':
            continue
        if stack.export_preset == 'ORM' and channel in {'roughness', 'metallic'}:
            continue
        values, alpha = composite(stack, channel)
        save_exr(directory / (channel + ".exr"), values, alpha)
        if channel == "height":
            normal = tangent_normal(values, stack.normal_convention, stack.normal_strength)
            save_exr(directory / "normal.exr", normal, alpha*0 + 1)
    return directory


class MATERIAL_OT_paint_export(bpy.types.Operator):
    bl_idname = "material.paint_export"
    bl_label = "Export Paint Maps"
    bl_description = "Write the composited paint contribution into a new subdirectory"

    directory: bpy.props.StringProperty(subtype='DIR_PATH')

    @classmethod
    def poll(cls, context):
        mat = getattr(context.object, "active_material", None)
        return bool(mat and mat.paint_stack.version == 1 and mat.paint_stack.layers)

    def invoke(self, context, _event):
        context.window_manager.fileselect_add(self)
        return {'RUNNING_MODAL'}

    def execute(self, context):
        if not self.directory:
            return {'CANCELLED'}
        try:
            mat = context.object.active_material
            if mat.paint_stack.export_preset == 'ORM' and mat.paint_stack.maps.get('AO'):
                from .paint_maps import validate_maps
                validate_maps(context)
            path = export_maps(mat, bpy.path.abspath(self.directory))
        except (ValueError, RuntimeError, OSError, MemoryError) as error:
            self.report({'ERROR'}, str(error))
            return {'CANCELLED'}
        self.report({'INFO'}, "Saved paint maps in " + str(path))
        return {'FINISHED'}
