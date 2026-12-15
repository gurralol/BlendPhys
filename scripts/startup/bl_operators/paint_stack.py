# SPDX-License-Identifier: GPL-2.0-or-later
"""Material paint data. Images belong to the blend file and remain directly paintable."""

from uuid import uuid4

import bpy
from bpy.props import (
    BoolProperty, CollectionProperty, EnumProperty, FloatProperty, FloatVectorProperty, IntProperty,
    PointerProperty, StringProperty,
)
from bpy.types import PropertyGroup
from .paint_style import MATERIAL_OT_paint_style, MATERIAL_OT_paint_refine, MATERIAL_OT_paint_style_preset
from .paint_export import MATERIAL_OT_paint_export
from .paint_library import MATERIAL_OT_paint_write_asset, MATERIAL_OT_paint_audit, MATERIAL_OT_paint_refresh


CHANNELS = {"color": "Base Color", "roughness": "Roughness", "metallic": "Metallic", "height": "Height"}


def tile_buffer(image, number):
    if image.source != 'TILED':
        if number != 1001:
            raise ValueError("Missing tile %d" % number)
        return image
    for tile in image.tiles:
        if tile.number == number:
            return tile
    raise ValueError("Missing tile %d" % number)


def tile_numbers(stack):
    return range(1001, 1001 + stack.tile_count)


def new_canvas(stack, name, white=False, floating=False, color=False):
    size = stack.resolution
    tiled = stack.tile_count > 1
    image = bpy.data.images.new(name, size, size, alpha=True, float_buffer=floating, tiled=tiled)
    background = (float(white),)*4
    if not color:
        image.colorspace_settings.name = 'Non-Color'
    image.generated_color = background
    if tiled:
        image.filepath_raw = "//" + bpy.path.clean_name(image.name) + ".<UDIM>." + ("exr" if floating else "png")
        with bpy.context.temp_override(edit_image=image):
            bpy.ops.image.tile_add(number=1002, count=stack.tile_count-1, width=size, height=size,
                                   fill=True, alpha=True, float=floating, color=background)
    image.pixels[0] = float(white)
    image.update()
    return image


def copy_pixels(stack, source, target):
    import numpy as np
    data = np.empty(stack.resolution**2 * 4, dtype=np.float32)
    for number in tile_numbers(stack):
        tile_buffer(source, number).pixels.foreach_get(data)
        tile_buffer(target, number).pixels.foreach_set(data)
    target.update()


def coverage_alpha(image, resolution, tile=1001, stride=1):
    if image:
        image = tile_buffer(image, tile)
    import numpy as np
    if not image or image.size[:] != (resolution, resolution) or image.channels != 4:
        raise ValueError("Missing or incompatible coverage image")
    values = np.empty(resolution * resolution * 4, dtype=np.float32)
    image.pixels.foreach_get(values)
    return values.reshape(resolution, resolution, 4)[::stride, ::stride, 3].copy()


def adjusted_value(layer, channel):
    if channel == "color":
        luminance = sum(c*w for c, w in zip(layer.color, (.2126, .7152, .0722)))
        scale = 2 ** layer.exposure
        return tuple(max(0, luminance + layer.saturation*(c - luminance))*scale for c in layer.color)
    if channel == "roughness":
        return min(1, max(0, layer.roughness + layer.roughness_offset))
    return getattr(layer, channel)


def effective_opacity(layer):
    group = layer.id_data.paint_stack.groups.get(layer.group) if layer.group else None
    if not layer.visible or (group and not group.visible):
        return 0
    return layer.opacity * (group.opacity if group else 1)


class CompositeCache:
    """Caller-owned CPU cache for previews. Retain arrays only, never RNA or image references.

    Blender handles live GPU image updates. Python image reads are whole-image transfers.
    Compare alpha in tiles so one brush edit only recomposites the affected tiles.
    """

    def __init__(self, track_changes=True):
        self.track_changes = track_changes
        self.signature = None
        self.tiles = {}
        self.dirty = set()

    def clear(self):
        self.signature = None
        self.tiles.clear()
        self.dirty.clear()
        self.values = self.alpha = None

    def update(self, stack, channel, base=None, layers=None, stride=1, tile=1001):
        import numpy as np
        from hashlib import blake2b
        if channel not in CHANNELS:
            raise ValueError("Unknown paint channel")
        full = stack.resolution
        n = (full+stride-1)//stride
        layers = list(stack.layers if layers is None else layers)
        # Color plus alpha, or one scalar plus alpha. Reserve space for tile bookkeeping.
        estimate = n*n*(16 if channel == "color" else 8) + ((n+127)//128)**2*512
        retain = self.track_changes and estimate <= stack.cache_mib*1024*1024
        if not retain:
            self.clear()
        signature = (n, channel, tuple(
            (layer.uid, layer.fill, layer.clip, effective_opacity(layer), layer.invert_mask,
             bool(layer.mask and layer.use_mask), getattr(layer, "lock_" + channel),
             tuple(np.atleast_1d(adjusted_value(layer, channel)))) for layer in layers))
        if signature != self.signature:
            self.tiles.clear()
            self.values = np.empty((n, n, 3 if channel == "color" else 1), dtype=np.float32)
            self.alpha = np.empty((n, n, 1), dtype=np.float32)
            self.signature = signature
        sources = {}
        for layer in layers:
            if channel == "color" and layer.pigment:
                data = np.empty(full*full*4, dtype=np.float32)
                tile_buffer(layer.pigment, tile).pixels.foreach_get(data)
                sources[layer.uid, "pigment"] = data.reshape(full, full, 4)[::stride, ::stride, :3].copy()
            if not layer.fill:
                sources[layer.uid, "paint"] = coverage_alpha(layer.coverage, full, tile, stride)
            if layer.mask and layer.use_mask:
                sources[layer.uid, "mask"] = coverage_alpha(layer.mask, full, tile, stride)
        background = None if base is None else np.broadcast_to(np.asarray(base, np.float32), self.values.shape)
        self.dirty.clear()
        for y in range(0, n, 128):
            for x in range(0, n, 128):
                region = np.s_[y:y+128, x:x+128]
                key = None
                if retain:
                    digest = blake2b(digest_size=16)
                    for data in sources.values():
                        digest.update(data[region].tobytes())
                    if background is not None:
                        digest.update(background[region].tobytes())
                    key = digest.digest()
                    if self.tiles.get((x, y)) == key:
                        continue
                values = self.values[region]
                alpha = self.alpha[region]
                values[:] = 0 if background is None else background[region]
                alpha.fill(float(background is not None))
                previous = None
                for layer in layers:
                    weight = np.ones_like(alpha) if layer.fill else sources[layer.uid, "paint"][region][:, :, None].copy()
                    if layer.mask and layer.use_mask:
                        mask = sources[layer.uid, "mask"][region][:, :, None]
                        weight *= 1 - mask if layer.invert_mask else mask
                    weight *= effective_opacity(layer)
                    if layer.clip and previous is not None:
                        weight *= previous
                    np.clip(weight, 0, 1, out=weight)
                    previous = weight
                    if getattr(layer, "lock_" + channel):
                        continue
                    value = (sources[layer.uid, "pigment"][region] if channel == "color" and layer.pigment
                             else np.asarray(adjusted_value(layer, channel), dtype=np.float32))
                    values *= 1 - weight
                    values += value * weight
                    alpha += (1 - alpha) * weight
                self.dirty.add((x, y))
                self.tiles[x, y] = key
        result = self.values, self.alpha
        if not retain:
            self.clear()
        return result


def composite(stack, channel, base=None, layers=None, stride=1, tile=1001):
    """Premultiplied linear paint over an optional sampled base. Preserve signed scalars."""
    return CompositeCache(track_changes=False).update(stack, channel, base, layers, stride, tile)


def sync_layer(layer, _context):
    tree = layer.id_data.node_tree
    if not tree or not layer.uid:
        return
    owned = [node for node in tree.nodes if node.get("paint_uid") == layer.uid]
    coverage = next((node for node in owned if node.get("paint_role") == "coverage"), None)
    for node in owned:
        role = node.get("paint_role")
        if role == "coverage":
            node.inputs[1].default_value = effective_opacity(layer)
        elif role == "fill":
            node.inputs[1].default_value = float(layer.fill)
        elif role == "invert":
            node.inputs[1].default_value = (-1 if layer.invert_mask else 1) if layer.use_mask else 0
            node.inputs[2].default_value = 1 if layer.invert_mask or not layer.use_mask else 0
        elif role in CHANNELS:
            factor = node.inputs[0]
            if getattr(layer, "lock_" + role):
                if factor.is_linked and factor.links[0].from_node == coverage:
                    tree.links.remove(factor.links[0])
                factor.default_value = 0
            elif not factor.is_linked and coverage:
                tree.links.new(coverage.outputs[0], factor)
            value = adjusted_value(layer, role)
            node.inputs[7 if role == "color" else 3].default_value = (*value, 1) if role == "color" else value


def sync_clips(stack):
    tree = stack.id_data.node_tree
    nodes = {(n.get("paint_uid"), n.get("paint_role")): n for n in tree.nodes if n.get("paint_uid")}
    previous = None
    for layer in stack.layers:
        node = nodes.get((layer.uid, "clip"))
        if node:
            socket = node.inputs[1]
            if socket.is_linked:
                tree.links.remove(socket.links[0])
            socket.default_value = 1
            if layer.clip and previous:
                tree.links.new(previous.outputs[0], socket)
        previous = nodes.get((layer.uid, "coverage"))


def sync_group(group, context):
    for layer in group.id_data.paint_stack.layers:
        if layer.group == group.name:
            sync_layer(layer, context)


def assign_group(layer, context):
    groups = layer.id_data.paint_stack.groups
    if layer.group and layer.group not in groups:
        groups.add().name = layer.group
    sync_layer(layer, context)


class MaterialPaintGroup(PropertyGroup):
    visible: BoolProperty(name="Show Group", default=True, update=sync_group)
    opacity: FloatProperty(name="Group Opacity", min=0, max=1, default=1, update=sync_group)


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
    fill = layer_node(tree, layer, "ShaderNodeMath", "fill", (x-680, y-180))
    fill.operation = 'MAXIMUM'
    tree.links.new(canvas.outputs["Alpha"], fill.inputs[0])
    clip = layer_node(tree, layer, "ShaderNodeMath", "clip", (x-680, y+20))
    clip.operation = 'MULTIPLY'
    clip.inputs[1].default_value = 1
    tree.links.new(fill.outputs[0], clip.inputs[0])
    tree.links.new(clip.outputs[0], coverage.inputs[0])
    for i, (role, channel) in enumerate(CHANNELS.items()):
        mix = layer_node(tree, layer, "ShaderNodeMix", role, (x-360, y-260*i))
        mix.data_type = 'RGBA' if role == "color" else 'FLOAT'
        if role == "height":
            normal = shader.inputs["Normal"]
            bump = normal.links[0].from_node if normal.is_linked else None
            if not bump or bump.get("paint_role") != "bump":
                bump = layer_node(tree, layer, "ShaderNodeBump", "bump", (x-160, y-790))
                del bump["paint_uid"]
                bump.inputs["Distance"].default_value = .02
                if normal.is_linked:
                    tree.links.new(normal.links[0].from_socket, bump.inputs["Normal"])
                tree.links.new(bump.outputs["Normal"], normal)
                bump.inputs["Height"].default_value = 0
            target = bump.inputs["Height"]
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


def select_layer_target(layer, _context):
    if layer == layer.id_data.paint_stack.active:
        select_canvas(layer.id_data)


def add_mask(layer, source=None):
    import numpy as np
    mat = layer.id_data
    tree = mat.node_tree
    size = mat.paint_stack.resolution
    owned = {n.get("paint_role"): n for n in tree.nodes if n.get("paint_uid") == layer.uid}
    coverage = owned["coverage"]
    x, y = coverage.location
    image = new_canvas(mat.paint_stack, mat.name + " Layer Mask", white=True)
    if source:
        copy_pixels(mat.paint_stack, source, image)
    image.pack()
    layer.mask = image
    node = layer_node(tree, layer, "ShaderNodeTexImage", "mask", (x-320, y-430))
    node.image = image
    invert = layer_node(tree, layer, "ShaderNodeMath", "invert", (x, y-460))
    invert.operation = 'MULTIPLY_ADD'
    tree.links.new(node.outputs["Alpha"], invert.inputs[0])
    product = layer_node(tree, layer, "ShaderNodeMath", "masked", (x, y-210))
    product.operation = 'MULTIPLY'
    tree.links.new(coverage.inputs[0].links[0].from_socket, product.inputs[0])
    tree.links.new(invert.outputs[0], product.inputs[1])
    tree.links.new(product.outputs[0], coverage.inputs[0])
    sync_layer(layer, None)


class MATERIAL_OT_paint_layer_mask(bpy.types.Operator):
    bl_idname = "material.paint_layer_mask"
    bl_label = "Add Layer Mask"
    bl_options = {'UNDO'}

    @classmethod
    def poll(cls, context):
        if not MATERIAL_OT_paint_layer_edit.poll(context):
            return False
        return not context.object.active_material.paint_stack.active.mask

    def execute(self, context):
        layer = context.object.active_material.paint_stack.active
        add_mask(layer)
        context.view_layer.update()
        layer.edit_mask = True
        return {'FINISHED'}


class PaintStyle(PropertyGroup):
    use_gpu: BoolProperty(name="GPU Brushwork", description="Use a compute shader with a CPU fallback")
    finish: FloatProperty(name="Surface Grain", min=0, max=1)
    weave: FloatProperty(name="Canvas Weave", min=0, max=1)
    lighting: FloatProperty(name="Baked Light", min=0, max=1)
    shade_tint: FloatVectorProperty(name="Shadow Tint", size=3, subtype='COLOR', min=0, max=1, default=(.3, .37, .6))
    edge: FloatProperty(name="Edge Light", min=0, max=1)
    cavity: FloatProperty(name="Cavity Shadow", min=0, max=1)
    palette: FloatProperty(name="Palette Influence", min=0, max=1)
    shadow: FloatVectorProperty(name="Shadows", size=3, subtype='COLOR', min=0, max=1, default=(.02, .03, .08))
    middle: FloatVectorProperty(name="Midtones", size=3, subtype='COLOR', min=0, max=1, default=(.42, .18, .09))
    light: FloatVectorProperty(name="Highlights", size=3, subtype='COLOR', min=0, max=1, default=(1, .84, .5))
    protect: FloatProperty(name="Protect Detail", min=0, max=1, default=.7)
    strokes: FloatProperty(name="Brushwork", min=0, max=1, default=.65)
    size: IntProperty(name="Stroke Width", min=2, max=96, default=9)
    seed: IntProperty(name="Seed", min=0, default=17)
    direction: FloatProperty(name="Flat Area Direction", subtype='ANGLE', default=.45)
    simplify: FloatProperty(name="Simplify", min=0, max=1, default=.35)
    levels: IntProperty(name="Tone Bands", min=2, max=64, default=12)
    contrast: FloatProperty(name="Contrast", min=0, max=3, default=1.1)


class MaterialPaintLayer(PropertyGroup):
    sculpt_flow: FloatProperty(name="Sculpt Paint", min=0, max=1, subtype='FACTOR',
                               description="Add paint coverage where a mesh sculpt stroke moves the surface")
    style: PointerProperty(type=PaintStyle)
    preview: PointerProperty(type=bpy.types.Image)
    pigment: PointerProperty(type=bpy.types.Image)
    is_filter: BoolProperty()
    edit_color: BoolProperty(name="Paint Color Image", update=select_layer_target)
    group: StringProperty(name="Group", description="Enter a shared group name or clear to ungroup", update=assign_group)
    clip: BoolProperty(name="Clip to Layer Below", update=lambda layer, ctx: sync_clips(layer.id_data.paint_stack))
    exposure: FloatProperty(name="Exposure", min=-8, max=8, update=sync_layer)
    saturation: FloatProperty(name="Saturation", min=0, max=2, default=1, update=sync_layer)
    roughness_offset: FloatProperty(name="Roughness Offset", min=-1, max=1, update=sync_layer)
    fill: BoolProperty(name="Fill Layer", description="Cover the whole surface while retaining painted alpha", update=sync_layer)
    mask: PointerProperty(type=bpy.types.Image)
    use_mask: BoolProperty(name="Enable Mask", default=True, update=sync_layer)
    edit_mask: BoolProperty(name="Paint Mask", update=select_layer_target)
    invert_mask: BoolProperty(name="Invert Mask", update=sync_layer)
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


def inspect_channel(stack, _context):
    tree = stack.id_data.node_tree
    if not tree or not stack.active:
        return
    # Keep the original material output and all of its connections intact.
    previous = next((node for node in tree.nodes if node.get("paint_original_output")), None)
    if previous:
        previous.is_active_output = True
        del previous["paint_original_output"]
    for node in list(tree.nodes):
        if node.get("paint_inspection"):
            tree.nodes.remove(node)
    if stack.inspection == 'MATERIAL':
        return

    shader = principled(stack.id_data)
    if not shader:
        return
    original = tree.get_output_node('ALL')
    if stack.inspection == 'coverage':
        source = next((node.outputs[0] for node in tree.nodes if node.get("paint_uid") == stack.active.uid
                       and node.get("paint_role") == "coverage"), None)
    else:
        socket = shader.inputs["Normal" if stack.inspection in {'normal', 'height'}
                               else CHANNELS[stack.inspection]]
        if stack.inspection == 'height' and socket.is_linked and socket.links[0].from_node.type == 'BUMP':
            socket = socket.links[0].from_node.inputs["Height"]
        source = socket.links[0].from_socket if socket.is_linked else None
    if not source:
        return

    def add(kind, dx):
        node = tree.nodes.new(kind)
        node["paint_inspection"] = True
        node.location = original.location.x + dx, original.location.y - 750
        return node

    original["paint_original_output"] = True
    if stack.inspection in {'normal', 'height'}:
        remap = add("ShaderNodeVectorMath", -220)
        remap.operation = 'MULTIPLY_ADD'
        tree.links.new(source, remap.inputs[0])
        remap.inputs[1].default_value = (.5, .5, .5)
        remap.inputs[2].default_value = (.5, .5, .5)
        source = remap.outputs[0]
    emission = add("ShaderNodeEmission", 0)
    output = add("ShaderNodeOutputMaterial", 220)
    tree.links.new(source, emission.inputs["Color"])
    tree.links.new(emission.outputs[0], output.inputs["Surface"])
    output.is_active_output = True
    select_canvas(stack.id_data)


def activate_layer(stack, context):
    if stack.active and stack.active.coverage:
        select_canvas(stack.id_data)
        if stack.inspection != 'MATERIAL':
            inspect_channel(stack, context)


class MATERIAL_OT_paint_stack_pack(bpy.types.Operator):
    bl_idname = "material.paint_stack_pack"
    bl_label = "Pack Paint Images"
    bl_description = "Refresh packed paint images and restore missing canvas nodes from the material"
    bl_options = {'UNDO'}

    @classmethod
    def poll(cls, context):
        return MATERIAL_OT_paint_layer_edit.poll(context)

    def execute(self, context):
        mat = context.object.active_material
        stack = mat.paint_stack
        tree = mat.node_tree
        nodes = {(n.get("paint_uid"), n.get("paint_role")): n for n in tree.nodes if n.get("paint_uid")}
        jobs = []
        for layer in stack.layers:
            for role, target, image in (("canvas", "fill", layer.coverage), ("mask", "invert", layer.mask)):
                dest = nodes.get((layer.uid, target))
                if role == "mask" and not dest and not image:
                    continue
                node = nodes.get((layer.uid, role))
                if not image or not dest or not image.has_data and not image.packed_file:
                    self.report({'WARNING'}, "Missing paint source or processing node on " + layer.name)
                    return {'CANCELLED'}
                socket = dest.inputs[0]
                if (socket.is_linked and socket.links[0].from_node != node) or (node and node.image and node.image != image):
                    self.report({'WARNING'}, "Conflicting image connection on " + layer.name)
                    return {'CANCELLED'}
                jobs.append((layer, role, image, dest, node))
        for layer in stack.layers:
            if layer.pigment and layer.pigment.is_dirty:
                layer.pigment.pack()
        for layer, role, image, dest, node in jobs:
            if image.is_dirty or not image.packed_file:
                image.pack()
            if not node:
                node = layer_node(tree, layer, "ShaderNodeTexImage", role,
                                  (dest.location.x - 320, dest.location.y))
            node.image = image
            if not dest.inputs[0].is_linked:
                tree.links.new(node.outputs["Alpha"], dest.inputs[0])
        context.view_layer.update()
        select_canvas(mat)
        self.report({'INFO'}, "Packed %d paint images" % len(jobs))
        return {'FINISHED'}


class MATERIAL_OT_paint_style_convert(bpy.types.Operator):
    bl_idname = "material.paint_style_convert"
    bl_label = "Convert Full Size to Paint"
    bl_description = "Use the last full-size result as editable color. Duplicate the layer to keep a filter copy"
    bl_options = {'UNDO'}

    @classmethod
    def poll(cls, context):
        return MATERIAL_OT_paint_refine.poll(context)

    def execute(self, context):
        mat = context.object.active_material
        layer = mat.paint_stack.active
        node = next((node for node in mat.node_tree.nodes if node.get("paint_uid") == layer.uid
                     and node.get("paint_role") == "pigment"), None)
        if not node or not layer.pigment:
            return {'CANCELLED'}
        node.image = layer.pigment
        layer.preview = None
        layer.is_filter = False
        layer.edit_mask = False
        context.view_layer.update()
        layer.edit_color = True
        return {'FINISHED'}


class MaterialPaintResult(PropertyGroup):
    color: PointerProperty(type=bpy.types.Image)
    metallic: PointerProperty(type=bpy.types.Image)
    roughness: PointerProperty(type=bpy.types.Image)
    height: PointerProperty(type=bpy.types.Image)


class MATERIAL_OT_paint_stack_merge(bpy.types.Operator):
    bl_idname = "material.paint_stack_merge"
    bl_label = "Merge Paint to New Images"
    bl_description = "Create four packed maps of the paint contribution, preserving the editable source layers"
    bl_options = {'UNDO'}

    pair: BoolProperty(name="Active Layer and Layer Below")

    @classmethod
    def poll(cls, context):
        return MATERIAL_OT_paint_layer_edit.poll(context)

    def execute(self, context):
        import numpy as np
        mat = context.object.active_material
        stack = mat.paint_stack
        selected = list(stack.layers)
        if self.pair:
            i = stack.active_index
            if i == 0 or selected[i-1].clip:
                self.report({'WARNING'}, "Select a pair independent of lower clipping")
                return {'CANCELLED'}
            selected = selected[i-1:i+1]
        images = {}
        try:
            for channel, label in CHANNELS.items():
                size = stack.resolution
                name = mat.name + (" Merge " if self.pair else " Flat ") + label
                image = new_canvas(stack, name, floating=True, color=channel == "color")
                images[channel] = image
                image.alpha_mode = 'PREMUL'
                rgba = np.empty((size, size, 4), dtype=np.float32)
                for tile in tile_numbers(stack):
                    values, alpha = composite(stack, channel, layers=selected, tile=tile)
                    rgba[:, :, :3] = values
                    rgba[:, :, 3:] = alpha
                    tile_buffer(image, tile).pixels.foreach_set(rgba.ravel())
                image.update()
                image.pack()
                del values, alpha, rgba
        except (RuntimeError, ValueError, MemoryError) as error:
            for image in images.values():
                bpy.data.images.remove(image)
            self.report({'ERROR'}, str(error))
            return {'CANCELLED'}
        result = stack.results.add()
        result.name = images['color'].name
        for channel, image in images.items():
            setattr(result, channel, image)
        self.report({'INFO'}, "Created four packed images in the Image Editor")
        return {'FINISHED'}


MAPS = [('LIGHT', "Lighting", "Directional light and ambient occlusion"),
        ('POSITION', "Position", "Object coordinates normalized to the bounding box"),
        ('NORMAL', "Object Normal", "Object-space shading normal encoded as RGB"),
        ('AO', "Ambient Occlusion", "Vertex visibility against this object, white is open"),
        ('CURVATURE', "Curvature", "Convex surfaces above gray, concave surfaces below"),
        ('CAVITY', "Cavity", "Strength of concave bends"),
        ('COVERAGE', "UV Coverage", "Occupied texels of the selected material")]


class MaterialPaintMap(PropertyGroup):
    signature: StringProperty()
    stale: BoolProperty(default=True)
    image: PointerProperty(type=bpy.types.Image)


class MATERIAL_OT_paint_map_check(bpy.types.Operator):
    bl_idname = "material.paint_map_check"
    bl_label = "Check Mesh Maps"
    bl_options = {'UNDO'}

    @classmethod
    def poll(cls, context):
        return MATERIAL_OT_paint_map_bake.poll(context)

    def execute(self, context):
        from .paint_maps import validate_maps
        validate_maps(context)
        count = sum(item.stale for item in context.object.active_material.paint_stack.maps)
        self.report({'INFO'}, "%d maps need rebaking" % count)
        return {'FINISHED'}


class MATERIAL_OT_paint_map_bake(bpy.types.Operator):
    bl_idname = "material.paint_map_bake"
    bl_label = "Bake Mesh Map"
    bl_options = {'UNDO'}

    @classmethod
    def poll(cls, context):
        return (MATERIAL_OT_paint_layer_edit.poll(context) and context.object.type == 'MESH' and
                context.object.active_material.paint_stack.tile_count == 1)

    def execute(self, context):
        from .paint_maps import fingerprint, lighting, packed_map, rasterize, validate_maps
        mat = context.object.active_material
        stack = mat.paint_stack
        if stack.map_type == 'LIGHT':
            validate_maps(context)
        obj = context.object.evaluated_get(context.evaluated_depsgraph_get())
        slots = {i for i, slot in enumerate(obj.material_slots) if slot.material and slot.material.original == mat}
        mesh = obj.to_mesh()
        try:
            rgba = (lighting(stack) if stack.map_type == 'LIGHT' else
                    rasterize(mesh, slots, stack.resolution, stack.map_type))
            signature = fingerprint(mesh, slots, stack.resolution)
        except ValueError as error:
            self.report({'WARNING'}, str(error))
            return {'CANCELLED'}
        finally:
            obj.to_mesh_clear()
        image = packed_map(mat.name + " " + stack.map_type.title(), rgba)
        entry = stack.maps.get(stack.map_type) or stack.maps.add()
        entry.name = stack.map_type
        entry.image = image
        entry.signature = signature
        entry.stale = False
        return {'FINISHED'}


class PaintStencilState(PropertyGroup):
    previous: PointerProperty(type=bpy.types.Image)
    generated: PointerProperty(type=bpy.types.Image)
    enabled: BoolProperty()
    inverted: BoolProperty()


class MATERIAL_OT_paint_map_restrict(bpy.types.Operator):
    bl_idname = "material.paint_map_restrict"
    bl_label = "Restrict Projected Painting"
    bl_description = "Apply the mesh selection as the scene's Texture Paint stencil"
    bl_options = {'UNDO'}

    @classmethod
    def poll(cls, context):
        return bool(context.scene.paint_stencil.generated or MATERIAL_OT_paint_map_bake.poll(context))

    def execute(self, context):
        from .paint_maps import mask_values, packed_map, validate_maps
        import numpy as np
        state = context.scene.paint_stencil
        settings = context.tool_settings.image_paint
        if state.generated:
            if settings.stencil_image == state.generated:
                settings.stencil_image = state.previous
                settings.invert_stencil = state.inverted
                settings.use_stencil_layer = state.enabled
            state.generated = state.previous = None
            return {'FINISHED'}
        validate_maps(context)
        stack = context.object.active_material.paint_stack
        try:
            values = mask_values(stack)
        except ValueError as error:
            self.report({'WARNING'}, str(error))
            return {'CANCELLED'}
        rgba = np.ones((*values.shape, 4), dtype=np.float32)
        rgba[:, :, :3] = values[:, :, None]
        state.previous = settings.stencil_image
        state.enabled = settings.use_stencil_layer
        state.inverted = settings.invert_stencil
        state.generated = packed_map("Projected " + stack.map_type.title(), rgba)
        settings.stencil_image = state.generated
        settings.invert_stencil = True
        settings.use_stencil_layer = True
        return {'FINISHED'}


class MATERIAL_OT_paint_map_mask(bpy.types.Operator):
    bl_idname = "material.paint_map_mask"
    bl_label = "New Masked Fill"
    bl_description = "Add a fill layer with an editable mask derived from the current mesh map"
    bl_options = {'UNDO'}

    @classmethod
    def poll(cls, context):
        return MATERIAL_OT_paint_map_bake.poll(context)

    def execute(self, context):
        from .paint_maps import mask_values, validate_maps
        import numpy as np
        mat = context.object.active_material
        stack = mat.paint_stack
        validate_maps(context)
        try:
            values = mask_values(stack)
        except ValueError as error:
            self.report({'WARNING'}, str(error))
            return {'CANCELLED'}
        append_layer(mat, principled(mat))
        layer = stack.active
        layer.name = stack.map_type.title() + " Fill"
        layer.fill = True
        add_mask(layer)
        rgba = np.ones((*values.shape, 4), dtype=np.float32)
        rgba[:, :, 3] = values
        layer.mask.pixels.foreach_set(rgba.ravel())
        layer.mask.update()
        layer.mask.pack()
        context.view_layer.update()
        layer.edit_mask = True
        return {'FINISHED'}


class MaterialPaintStack(PropertyGroup):
    cache_mib: IntProperty(name="Preview Cache (MiB)", default=128, min=0, max=2048,
                           description="Maximum retained source composite. Zero disables reuse")
    tile_count: IntProperty(name="UDIM Tiles", min=1, max=100, default=1,
                            description="Consecutive tiles beginning with 1001. One uses a single image")
    export_format: EnumProperty(name="File Format", items=[
        ('EXR', "Linear EXR", "32-bit float with premultiplied alpha"),
        ('PNG', "16-bit PNG", "Straight sRGB color, linear data and height centered at half")])
    export_preset: EnumProperty(name="Export Preset", items=[
        ('SEPARATE', "Separate Maps", "Paint contribution with independent channel alpha"),
        ('ORM', "Base Color + ORM", "Opaque occlusion, roughness, metallic packed into RGB"),
        ('UNLIT', "Unlit Color", "Only the painted base color")])
    normal_convention: EnumProperty(name="Normal Format", items=[
        ('OPENGL', "OpenGL (+Y)", "Positive green axis"), ('DIRECTX', "DirectX (-Y)", "Negative green axis")])
    normal_strength: FloatProperty(name="Normal Strength", min=0, max=128, default=4)
    light_direction: FloatVectorProperty(name="Light Direction", subtype='DIRECTION', size=3, default=(.36, -.48, .8))
    light_fill: FloatProperty(name="Ambient Fill", min=0, max=1, default=.23)
    light_wrap: FloatProperty(name="Wrap", min=0, max=1, default=.25)
    map_axis: EnumProperty(name="Axis", items=[(c, c, "") for c in "XYZ"], default='Z')
    map_threshold: FloatProperty(name="Threshold", min=0, max=1, default=.5)
    map_width: FloatProperty(name="Transition", min=0, max=1, default=.2)
    map_inverse: BoolProperty(name="Invert Selection")
    maps: CollectionProperty(type=MaterialPaintMap)
    sculpt_maps: CollectionProperty(type=MaterialPaintMap)
    sculpt_padding: IntProperty(name="Edge Padding", min=0, max=32, default=4)
    map_type: EnumProperty(name="Mesh Map", items=MAPS, default='COVERAGE')
    results: CollectionProperty(type=MaterialPaintResult)
    inspection: EnumProperty(
        name="Inspect", update=inspect_channel,
        items=[('MATERIAL', "Material", "Shaded surface"),
               ('coverage', "Coverage", "Active layer alpha and opacity"),
               ('color', "Base Color", "Unlit base color"),
               ('roughness', "Roughness", "Unlit roughness"),
               ('metallic', "Metallic", "Unlit metallic value"),
               ('height', "Height", "Signed height centered on middle gray"),
               ('normal', "Normal", "World-space shading normal encoded as RGB")],
    )
    version: IntProperty(default=0, options={'HIDDEN'})
    resolution: IntProperty(name="Resolution", default=2048, min=32, max=8192)
    groups: CollectionProperty(type=MaterialPaintGroup)
    layers: CollectionProperty(type=MaterialPaintLayer)
    active_index: IntProperty(default=0, min=0, update=activate_layer)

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
    target = layer.pigment if layer.edit_color and layer.pigment and not layer.is_filter else layer.coverage
    if layer.edit_mask and layer.mask:
        target = layer.mask
    node = next((node for node in tree.nodes if node.get("paint_uid") == layer.uid and
                 node.type == 'TEX_IMAGE' and node.image == target), None)
    if not node:
        return False
    tree.nodes.active = node
    node.select = True
    for i, image in enumerate(material.texture_paint_images or ()):
        if image == target:
            material.paint_active_slot = i
            break
    return True


def append_layer(mat, shader):
    stack = mat.paint_stack
    tree = mat.node_tree
    for node in tree.nodes:
        if node.get("paint_uid"):
            node.location.x -= 1050
    image = new_canvas(stack, mat.name + " Coverage")
    image.pack()
    layer = stack.layers.add()
    layer.name = "Paint " + str(len(stack.layers))
    stack.active_index = len(stack.layers) - 1
    layer.uid = uuid4().hex
    layer.coverage = image
    node = tree.nodes.new("ShaderNodeTexImage")
    node["paint_uid"] = layer.uid
    node["paint_role"] = "canvas"
    node.label = layer.name + " Coverage"
    node.image = image
    node.location = shader.location.x - 1000, shader.location.y - 400
    connect_channels(tree, shader, layer, node)


class MATERIAL_OT_paint_layer_add(bpy.types.Operator):
    bl_idname = "material.paint_layer_add"
    bl_label = "Add Paint Layer"
    bl_options = {'UNDO'}

    @classmethod
    def poll(cls, context):
        mat = getattr(context.object, "active_material", None)
        return bool(mat and mat.is_editable and mat.paint_stack.version == 1 and
                    mat.paint_stack.inspection == 'MATERIAL' and principled(mat))

    def execute(self, context):
        mat = context.object.active_material
        append_layer(mat, principled(mat))
        context.view_layer.update()
        select_canvas(mat)
        return {'FINISHED'}


def reorder_layers(mat, index, destination):
    """Reconnect only the managed chain. Refuse an edited graph before changing it."""
    tree = mat.node_tree
    stack = mat.paint_stack
    shader = principled(mat)
    nodes = {(n.get("paint_uid"), n.get("paint_role")): n for n in tree.nodes if n.get("paint_uid")}
    order = [layer.uid for layer in stack.layers]
    removed = order[index]
    connections = {}
    for role, name in CHANNELS.items():
        target = shader.inputs[name if role != "height" else "Normal"]
        if role == "height":
            if not target.is_linked or target.links[0].from_node.get("paint_role") != "bump":
                return False
            target = target.links[0].from_node.inputs["Height"]
        for uid in reversed(order):
            node = nodes.get((uid, role))
            if not node or not target.is_linked or target.links[0].from_node != node:
                return False
            target = node.inputs[6 if role == "color" else 2]
        connections[role] = (target.links[0].from_socket if target.is_linked else None,
                             tuple(target.default_value) if role == "color" else target.default_value)

    order.pop(index)
    if destination is None:
        stack.layers.remove(index)
        for node in list(tree.nodes):
            if node.get("paint_uid") == removed:
                tree.nodes.remove(node)
    else:
        order.insert(destination, removed)
        stack.layers.move(index, destination)

    for role, name in CHANNELS.items():
        source, default = connections[role]
        for uid in order:
            node = nodes[uid, role]
            base = node.inputs[6 if role == "color" else 2]
            if base.is_linked:
                tree.links.remove(base.links[0])
            if source:
                tree.links.new(source, base)
            else:
                base.default_value = default
            source = node.outputs[2 if role == "color" else 0]
        target = shader.inputs[name] if role != "height" else shader.inputs["Normal"].links[0].from_node.inputs["Height"]
        tree.links.new(source, target)
    sync_clips(stack)
    stack.active_index = destination if destination is not None else min(index, len(order)-1)
    return True


class MATERIAL_OT_paint_layer_edit(bpy.types.Operator):
    bl_idname = "material.paint_layer_edit"
    bl_label = "Edit Paint Layers"
    bl_options = {'UNDO'}

    action: EnumProperty(items=[('UP', "Move Up", ""), ('DOWN', "Move Down", ""),
                                ('COPY', "Duplicate", ""), ('REMOVE', "Remove", "")])

    @classmethod
    def poll(cls, context):
        return MATERIAL_OT_paint_layer_add.poll(context) and bool(context.object.active_material.paint_stack.active)

    def execute(self, context):
        mat = context.object.active_material
        stack = mat.paint_stack
        index = stack.active_index
        if self.action == 'COPY':
            source = stack.active
            if not source.coverage:
                return {'CANCELLED'}
            import numpy as np
            append_layer(mat, principled(mat))
            layer = stack.active
            source = stack.layers[index]
            layer.name = source.name + " Copy"
            for key in (*CHANNELS, "group", "clip", "opacity", "visible", "fill", "exposure", "saturation", "roughness_offset", *("lock_" + key for key in CHANNELS)):
                setattr(layer, key, getattr(source, key))
            copy_pixels(stack, source.coverage, layer.coverage)
            layer.coverage.pack()
            if source.pigment:
                from .paint_style import store_color
                rgba = np.empty(len(source.pigment.pixels), dtype=np.float32)
                source.pigment.pixels.foreach_get(rgba)
                store_color(layer, rgba.reshape(stack.resolution, stack.resolution, 4)[:, :, :3])
                layer.is_filter = source.is_filter
                for prop in source.style.keys():
                    setattr(layer.style, prop, getattr(source.style, prop))
            if source.mask:
                add_mask(layer, source.mask)
                layer.use_mask = source.use_mask
                layer.invert_mask = source.invert_mask
        else:
            destination = {'UP': index+1, 'DOWN': index-1, 'REMOVE': None}[self.action]
            if len(stack.layers) <= 1 or (destination is not None and not 0 <= destination < len(stack.layers)):
                return {'CANCELLED'}
            if not reorder_layers(mat, index, destination):
                self.report({'WARNING'}, "The paint node chain has been edited")
                return {'CANCELLED'}
        context.view_layer.update()
        select_canvas(mat)
        return {'FINISHED'}


class MATERIAL_OT_paint_all_slots(bpy.types.Operator):
    bl_idname = "material.paint_all_slots"
    bl_label = "Select Canvases in All Slots"
    bl_description = "Use each stacked material's active layer for projected painting"
    bl_options = {'UNDO'}

    @classmethod
    def poll(cls, context):
        return context.object and context.object.type == 'MESH'

    def execute(self, context):
        count = 0
        for slot in context.object.material_slots:
            mat = slot.material
            if mat and mat.is_editable and mat.paint_stack.version == 1 and mat.paint_stack.active:
                count += int(select_canvas(mat))
        if not count:
            return {'CANCELLED'}
        context.tool_settings.image_paint.mode = 'MATERIAL'
        self.report({'INFO'}, "Selected paint canvases in %d material slots" % count)
        return {'FINISHED'}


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
        shader = principled(mat)
        append_layer(mat, shader)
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


# Scene-linear reflectance, roughness, metallic and signed relief.
PRESETS = {
    'WOOD': ("Warm Wood", (.34, .135, .046), .62, 0, .08),
    'LEATHER': ("Worn Leather", (.16, .052, .022), .48, 0, .04),
    'BRASS': ("Brushed Brass", (.87, .55, .19), .32, 1, .12),
    'STEEL': ("Cool Steel", (.5, .56, .65), .23, 1, .025),
    'CERAMIC': ("Glazed Ceramic", (.08, .42, .37), .16, 0, .14),
    'STONE': ("Chipped Stone", (.31, .29, .26), .89, 0, -.2),
}


class MATERIAL_OT_paint_stack_preset(bpy.types.Operator):
    bl_idname = "material.paint_stack_preset"
    bl_label = "Apply Material Preset"
    bl_options = {'UNDO'}

    preset: EnumProperty(items=[(key, values[0], "") for key, values in PRESETS.items()])

    @classmethod
    def poll(cls, context):
        return MATERIAL_OT_paint_stack_select.poll(context)

    def execute(self, context):
        layer = context.object.active_material.paint_stack.active
        for key, value in zip(CHANNELS, PRESETS[self.preset][1:]):
            if not getattr(layer, "lock_" + key):
                setattr(layer, key, value)
        return {'FINISHED'}


def sculpt_samples(mesh, slots, stack, channel):
    """Bilinear per-corner sampling with a single averaged value on shared UV seams."""
    import numpy as np
    count = len(mesh.vertices)
    loops = len(mesh.loops)
    uv = np.empty((loops, 2), np.float32)
    mesh.uv_layers.active.uv.foreach_get('vector', uv.ravel())
    vertices = np.empty(loops, np.int32)
    mesh.loops.foreach_get('vertex_index', vertices)
    materials = np.empty(len(mesh.polygons), np.int32)
    lengths = np.empty_like(materials)
    mesh.polygons.foreach_get('material_index', materials)
    mesh.polygons.foreach_get('loop_total', lengths)
    selected = np.repeat(np.isin(materials, list(slots)), lengths)
    # Choose the tile from the face center for loops precisely on a tile edge.
    starts = np.cumsum(lengths) - lengths
    centers = np.add.reduceat(uv, starts, axis=0) / lengths[:, None]
    tiles = np.repeat(np.floor(centers).astype(np.int32), lengths, axis=0)
    local = uv - tiles
    selected &= np.all((local >= -1e-5) & (local <= 1.00001), axis=1)
    selected &= (tiles[:, 0] >= 0) & (tiles[:, 0] < 10) & (tiles[:, 1] >= 0)
    ids = 1001 + tiles[:, 0] + 10 * tiles[:, 1]
    result = np.zeros(count, np.float32)
    weights = np.zeros(count, np.int32)
    n = stack.resolution
    for number in tile_numbers(stack):
        use = selected & (ids == number)
        if not use.any():
            continue
        values, alpha = composite(stack, channel if channel != 'coverage' else 'color', tile=number)
        image = (alpha if channel == 'coverage' else values)[:, :, 0]
        x, y = np.clip(local[use]*n - .5, 0, n-1).T
        u, v = x.astype(int), y.astype(int)
        a, b = np.minimum(u+1, n-1), np.minimum(v+1, n-1)
        fx, fy = x-u, y-v
        sample = ((1-fy)*((1-fx)*image[v, u] + fx*image[v, a]) +
                  fy*((1-fx)*image[b, u] + fx*image[b, a]))
        np.add.at(result, vertices[use], sample)
        np.add.at(weights, vertices[use], 1)
    if not weights.any() or not np.isfinite(result).all():
        raise ValueError("Check UV tiles and paint values")
    return result / np.maximum(weights, 1)


class MATERIAL_OT_paint_sculpt_transfer(bpy.types.Operator):
    """Transfer the active material's paint or sculpt a separate height layer"""
    bl_idname = "material.paint_sculpt_transfer"
    bl_label = "Transfer Sculpt and Paint"
    bl_options = {'REGISTER', 'UNDO'}

    mode: EnumProperty(items=(('HEIGHT', "Height to Sculpt Layer", ""),
                              ('COVERAGE', "Paint Coverage to Mask", ""),
                              ('ROUGHNESS', "Roughness to Mask", ""),
                              ('METALLIC', "Metallic to Mask", ""),
                              ('MASK', "Sculpt Mask to Paint Layer Mask", "Add a new mask to the active paint layer"),
                              ('TANGENT', "Tangent Normal", "Encode sculpt normals in the rest tangent frame"),
                              ('CAVITY', "Cavity", "Bake concave relief"),
                              ('WEAR', "Wear", "Bake convex relief"),
                              ('CHECK', "Check Sculpt Maps", "Compare rest mesh, UVs and current geometry"),
                              ('REFRESH', "Refresh Sculpt Maps", "Rebake changed maps in place"),
                              ('RELIEF', "Sculpt Relief to Image", "Pack signed displacement along the surface normal")))
    scale: FloatProperty(name="Height Scale", default=.05, soft_min=-1, soft_max=1)

    @classmethod
    def poll(cls, context):
        obj = context.sculpt_object
        return bool(obj and obj.active_material and obj.active_material.paint_stack.active and
                    obj.data.uv_layers.active and bpy.ops.sculpt.surface_mask.poll())

    def draw(self, context):
        self.layout.prop(self, "mode")
        if self.mode == 'HEIGHT':
            self.layout.prop(self, "scale")
        stack = context.sculpt_object.active_material.paint_stack
        if self.mode in {'TANGENT', 'WEAR', 'CAVITY', 'RELIEF', 'REFRESH'}:
            self.layout.prop(stack, "sculpt_padding")
            if self.mode in {'TANGENT', 'REFRESH'}:
                self.layout.prop(stack, "normal_convention")
        for entry in stack.sculpt_maps:
            self.layout.label(text=entry.name, icon='ERROR' if entry.stale else 'IMAGE_DATA')

    def invoke(self, context, event):
        return context.window_manager.invoke_props_dialog(self)

    def execute(self, context):
        import numpy as np
        from .paint_maps import fragments
        obj = context.sculpt_object
        mesh = obj.data
        mat = obj.active_material
        stack = mat.paint_stack
        slots = {i for i, slot in enumerate(obj.material_slots) if slot.material == mat}
        if self.mode in {'TANGENT', 'WEAR', 'CAVITY', 'RELIEF', 'CHECK', 'REFRESH'}:
            from .paint_maps import sculpt_bake, sculpt_refresh
            try:
                if self.mode in {'CHECK', 'REFRESH'}:
                    count = sculpt_refresh(mesh, slots, stack, self.mode == 'REFRESH')
                    label = " updated" if self.mode == 'REFRESH' else " need refresh"
                    self.report({'INFO'}, str(count) + " sculpt maps" + label)
                else:
                    image = sculpt_bake(mesh, slots, stack, self.mode)
                    self.report({'INFO'}, "Packed " + image.name)
            except (ValueError, RuntimeError) as ex:
                self.report({'ERROR'}, str(ex))
                return {'CANCELLED'}
            return {'FINISHED'}
        if self.mode == 'MASK':
            attr = mesh.attributes.get(".sculpt_mask")
            if not attr or stack.active.mask:
                self.report({'ERROR'}, "Requires a sculpt mask and a paint layer without a mask")
                return {'CANCELLED'}
            values = np.empty(len(mesh.vertices), np.float32)
            attr.data.foreach_get("value", values)
            add_mask(stack.active)
            image = stack.active.mask
            n = stack.resolution
            for number in tile_numbers(stack):
                rgba = np.zeros((n, n, 4), np.float32)
                for y, x, tri, weights in fragments(mesh, slots, n, tile=number):
                    samples = weights @ values[list(tri.vertices)]
                    rgba[y, x, :3] = samples[:, None]
                    rgba[y, x, 3] = samples if self.mode == 'MASK' else 1
                tile_buffer(image, number).pixels.foreach_set(rgba.ravel())
            image.update()
            image.pack()
            self.report({'INFO'}, "Packed " + image.name)
            return {'FINISHED'}
        if self.mode == 'HEIGHT' and not bpy.ops.sculpt.layer_edit.poll():
            self.report({'ERROR'}, "Height needs a single-user mesh without shape keys")
            return {'CANCELLED'}
        try:
            values = sculpt_samples(mesh, slots, stack, self.mode.lower())
        except ValueError as ex:
            self.report({'ERROR'}, str(ex))
            return {'CANCELLED'}
        attr = mesh.attributes.new(".paint_transfer", 'FLOAT', 'POINT')
        try:
            attr.data.foreach_set("value", values.astype(np.float32))
            if self.mode == 'HEIGHT':
                return bpy.ops.sculpt.layer_edit(action='HEIGHT', name="Paint Height", attribute=attr.name,
                                                 height_scale=self.scale)
            return bpy.ops.sculpt.surface_mask(source='ATTRIBUTE', name=attr.name)
        finally:
            mesh.attributes.remove(attr)


classes = (
    MATERIAL_OT_paint_sculpt_transfer,
    PaintStyle,
    MATERIAL_OT_paint_style,
    MATERIAL_OT_paint_export,
    MATERIAL_OT_paint_write_asset,
    MATERIAL_OT_paint_audit,
    MATERIAL_OT_paint_refresh,
    MATERIAL_OT_paint_refine,
    MATERIAL_OT_paint_style_convert,
    MATERIAL_OT_paint_style_preset,
    MaterialPaintGroup,
    MaterialPaintLayer,
    PaintStencilState,
    MATERIAL_OT_paint_map_restrict,
    MaterialPaintMap,
    MATERIAL_OT_paint_map_bake,
    MATERIAL_OT_paint_map_mask,
    MATERIAL_OT_paint_map_check,
    MaterialPaintResult,
    MaterialPaintStack,
    MATERIAL_OT_paint_stack_merge,
    MATERIAL_OT_paint_stack_pack,
    MATERIAL_OT_paint_stack_setup,
    MATERIAL_OT_paint_all_slots,
    MATERIAL_OT_paint_stack_select,
    MATERIAL_OT_paint_layer_add,
    MATERIAL_OT_paint_layer_mask,
    MATERIAL_OT_paint_layer_edit,
    MATERIAL_OT_paint_stack_preset,
)


def register():
    bpy.types.Scene.paint_stencil = PointerProperty(type=PaintStencilState)
    bpy.types.Material.paint_stack = PointerProperty(type=MaterialPaintStack)


def unregister():
    del bpy.types.Scene.paint_stencil
    del bpy.types.Material.paint_stack
