# SPDX-License-Identifier: GPL-2.0-or-later
"""Material paint data. Images belong to the blend file and remain directly paintable."""

from uuid import uuid4

import bpy
from bpy.props import (
    BoolProperty, CollectionProperty, FloatProperty, FloatVectorProperty, IntProperty,
    PointerProperty, StringProperty,
)
from bpy.types import PropertyGroup


CHANNELS = {"color": "Base Color", "roughness": "Roughness", "metallic": "Metallic", "height": "Height"}


def sync_layer(layer, _context):
    tree = layer.id_data.node_tree
    if not tree or not layer.uid:
        return
    owned = [node for node in tree.nodes if node.get("paint_uid") == layer.uid]
    coverage = next((node for node in owned if node.get("paint_role") == "coverage"), None)
    for node in owned:
        role = node.get("paint_role")
        if role == "coverage":
            node.inputs[1].default_value = layer.opacity if layer.visible else 0
        elif role in CHANNELS:
            factor = node.inputs[0]
            if getattr(layer, "lock_" + role):
                if factor.is_linked and factor.links[0].from_node == coverage:
                    tree.links.remove(factor.links[0])
                factor.default_value = 0
            elif not factor.is_linked and coverage:
                tree.links.new(coverage.outputs[0], factor)
            value = getattr(layer, role)
            node.inputs[7 if role == "color" else 3].default_value = (*value, 1) if role == "color" else value


def layer_node(tree, layer, kind, role, location):
    node = tree.nodes.new(kind)
    node["paint_uid"] = layer.uid
    node["paint_role"] = role
    node.label = layer.name + " · " + CHANNELS.get(role, role.title())
    node.location = location
    return node


def connect_channels(tree, shader, layer, canvas):
    x, y = shader.location
    coverage = layer_node(tree, layer, "ShaderNodeMath", "coverage", (x-680, y-400))
    coverage.operation = 'MULTIPLY'
    tree.links.new(canvas.outputs["Alpha"], coverage.inputs[0])
    for i, (role, channel) in enumerate(CHANNELS.items()):
        mix = layer_node(tree, layer, "ShaderNodeMix", role, (x-360, y-260*i))
        mix.data_type = 'RGBA' if role == "color" else 'FLOAT'
        if role == "height":
            bump = layer_node(tree, layer, "ShaderNodeBump", "bump", (x-160, y-790))
            bump.inputs["Distance"].default_value = .02
            normal = shader.inputs["Normal"]
            if normal.is_linked:
                tree.links.new(normal.links[0].from_socket, bump.inputs["Normal"])
            tree.links.new(bump.outputs["Normal"], normal)
            target = bump.inputs["Height"]
            target.default_value = 0
        else:
            target = shader.inputs[channel]
        base = mix.inputs[6 if role == "color" else 2]
        if target.is_linked:
            tree.links.new(target.links[0].from_socket, base)
        else:
            base.default_value = target.default_value
        tree.links.new(coverage.outputs[0], mix.inputs[0])
        tree.links.new(mix.outputs[2 if role == "color" else 0], target)
    sync_layer(layer, None)


class MaterialPaintLayer(PropertyGroup):
    uid: StringProperty(options={'HIDDEN'})
    coverage: PointerProperty(type=bpy.types.Image)
    color: FloatVectorProperty(name="Base Color", subtype='COLOR', size=3, min=0, max=1,
                               default=(.32, .12, .04), update=sync_layer)
    roughness: FloatProperty(name="Roughness", min=0, max=1, default=.6, update=sync_layer)
    metallic: FloatProperty(name="Metallic", min=0, max=1, update=sync_layer)
    lock_color: BoolProperty(name="Lock Base Color", update=sync_layer)
    lock_roughness: BoolProperty(name="Lock Roughness", update=sync_layer)
    lock_metallic: BoolProperty(name="Lock Metallic", update=sync_layer)
    lock_height: BoolProperty(name="Lock Height", update=sync_layer)
    height: FloatProperty(name="Height", min=-1, max=1, update=sync_layer)
    opacity: FloatProperty(name="Opacity", min=0, max=1, default=1, update=sync_layer)
    visible: BoolProperty(name="Visible", default=True, update=sync_layer)


class MaterialPaintStack(PropertyGroup):
    version: IntProperty(default=0, options={'HIDDEN'})
    resolution: IntProperty(name="Resolution", default=2048, min=32, max=8192)
    layers: CollectionProperty(type=MaterialPaintLayer)
    active_index: IntProperty(default=0, min=0)

    @property
    def active(self):
        return self.layers[self.active_index] if self.active_index < len(self.layers) else None


def principled(material):
    tree = material.node_tree
    if tree:
        output = tree.get_output_node('ALL')
        if output and output.inputs["Surface"].is_linked:
            shader = output.inputs["Surface"].links[0].from_node
            if shader.type == 'BSDF_PRINCIPLED':
                return shader
    return None


def select_canvas(material):
    tree = material.node_tree
    layer = material.paint_stack.active
    node = next((node for node in tree.nodes if node.get("paint_uid") == layer.uid and
                 node.type == 'TEX_IMAGE' and node.image == layer.coverage), None)
    if not node:
        return False
    tree.nodes.active = node
    node.select = True
    for i, image in enumerate(material.texture_paint_images or ()):
        if image == layer.coverage:
            material.paint_active_slot = i
            break
    return True


class MATERIAL_OT_paint_stack_setup(bpy.types.Operator):
    bl_idname = "material.paint_stack_setup"
    bl_label = "Set Up Material Painting"
    bl_options = {'REGISTER', 'UNDO'}

    @classmethod
    def poll(cls, context):
        mat = getattr(context.object, "active_material", None)
        return bool(mat and mat.is_editable and not mat.paint_stack.version and
                    not mat.paint_stack.layers and principled(mat))

    def execute(self, context):
        mat = context.object.active_material
        stack = mat.paint_stack
        tree = mat.node_tree
        shader = principled(mat)
        image = bpy.data.images.new(mat.name + " Coverage", stack.resolution, stack.resolution,
                                    alpha=True)
        image.colorspace_settings.name = 'Non-Color'
        image.generated_color = (0, 0, 0, 0)
        image.pixels[0] = 0
        image.update()
        image.pack()
        layer = stack.layers.add()
        layer.name = "Paint"
        layer.uid = uuid4().hex
        layer.coverage = image
        node = tree.nodes.new("ShaderNodeTexImage")
        node["paint_uid"] = layer.uid
        node.label = "Paint Coverage"
        node.image = image
        node.location = shader.location.x - 1000, shader.location.y - 400
        connect_channels(tree, shader, layer, node)
        stack.version = 1
        context.view_layer.update()
        select_canvas(mat)
        return {'FINISHED'}


class MATERIAL_OT_paint_stack_select(bpy.types.Operator):
    bl_idname = "material.paint_stack_select"
    bl_label = "Select Paint Canvas"
    bl_options = {'UNDO'}

    @classmethod
    def poll(cls, context):
        mat = getattr(context.object, "active_material", None)
        return bool(mat and mat.is_editable and mat.paint_stack.version == 1 and mat.paint_stack.active)

    def execute(self, context):
        if not select_canvas(context.object.active_material):
            self.report({'WARNING'}, "The paint image node is missing")
            return {'CANCELLED'}
        return {'FINISHED'}


classes = (
    MaterialPaintLayer,
    MaterialPaintStack,
    MATERIAL_OT_paint_stack_setup,
    MATERIAL_OT_paint_stack_select,
)


def register():
    bpy.types.Material.paint_stack = PointerProperty(type=MaterialPaintStack)


def unregister():
    del bpy.types.Material.paint_stack
