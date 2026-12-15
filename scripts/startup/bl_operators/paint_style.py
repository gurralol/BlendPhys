# SPDX-License-Identifier: GPL-2.0-or-later
"""Non-destructive color filters for a material's existing paint layers."""

import bpy


def apply_filter(rgb, alpha, settings):
    import numpy as np
    # Contrast around linear middle gray.
    return np.maximum(0, .18 + (rgb - .18)*settings.contrast)


def source_pixels(stack, index):
    import numpy as np
    from .paint_stack import composite
    color, alpha = composite(stack, 'color', layers=list(stack.layers)[:index])
    if not alpha.any():
        raise ValueError("Paint or fill a layer below the filter first")
    return np.divide(color, alpha, out=np.zeros_like(color), where=alpha > 0), alpha


def store_color(layer, rgb):
    import numpy as np
    from .paint_stack import layer_node
    size = rgb.shape[0]
    tree = layer.id_data.node_tree
    if not layer.pigment:
        layer.pigment = bpy.data.images.new("Filtered Color", size, size, float_buffer=True, alpha=False)
        mix = next(n for n in tree.nodes if n.get("paint_uid") == layer.uid and n.get("paint_role") == "color")
        node = layer_node(tree, layer, "ShaderNodeTexImage", "pigment", (mix.location.x-620, mix.location.y+400))
        node.image = layer.pigment
        tree.links.new(node.outputs["Color"], mix.inputs[7])
    image = layer.pigment
    rgba = np.ones((size, size, 4), dtype=np.float32)
    rgba[:, :, :3] = rgb
    image.pixels.foreach_set(rgba.ravel())
    image.update()
    image.pack()


class MATERIAL_OT_paint_style(bpy.types.Operator):
    bl_idname = "material.paint_style"
    bl_label = "Update Style"
    bl_options = {'UNDO'}

    create: bpy.props.BoolProperty()

    @classmethod
    def poll(cls, context):
        from .paint_stack import MATERIAL_OT_paint_layer_edit
        return MATERIAL_OT_paint_layer_edit.poll(context)

    def execute(self, context):
        from .paint_stack import append_layer, principled, select_canvas
        import numpy as np
        mat = context.object.active_material
        stack = mat.paint_stack
        if not self.create and not stack.active.is_filter:
            return {'CANCELLED'}
        try:
            color, alpha = source_pixels(stack, len(stack.layers) if self.create else stack.active_index)
        except ValueError as error:
            self.report({'WARNING'}, str(error))
            return {'CANCELLED'}
        if self.create:
            append_layer(mat, principled(mat))
            layer = stack.active
            layer.name = "Stylization"
            layer.is_filter = True
            layer.lock_roughness = layer.lock_metallic = layer.lock_height = True
            data = np.zeros((*alpha.shape[:2], 4), dtype=np.float32)
            data[:, :, 3:] = alpha
            layer.coverage.pixels.foreach_set(data.ravel())
            layer.coverage.update()
            layer.coverage.pack()
        layer = stack.active
        store_color(layer, apply_filter(color, alpha, layer.style))
        context.view_layer.update()
        select_canvas(mat)
        return {'FINISHED'}
