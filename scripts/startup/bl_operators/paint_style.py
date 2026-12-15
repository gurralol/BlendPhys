# SPDX-License-Identifier: GPL-2.0-or-later
"""Non-destructive color filters for a material's existing paint layers."""

import bpy


def luminance(rgb):
    return rgb[:, :, 0]*.2126 + rgb[:, :, 1]*.7152 + rgb[:, :, 2]*.0722


def simplify(rgb, alpha, levels):
    """Bilateral neighborhood followed by luminance bands in perceptual space."""
    import numpy as np
    total = rgb.copy()
    weight = np.ones_like(alpha)
    for dy, dx in ((0, 1), (1, 0), (1, 1), (1, -1)):
        for sign in (-1, 1):
            sy, sx = sign*dy, sign*dx
            shifted = np.roll(rgb, (sy, sx), axis=(0, 1))
            w = np.roll(alpha, (sy, sx), axis=(0, 1))
            if sy:
                w[0 if sy > 0 else -1] = 0
            if sx:
                w[:, 0 if sx > 0 else -1] = 0
            w *= np.exp(-14*np.sum((shifted-rgb)**2, axis=2, keepdims=True))
            total += shifted*w
            weight += w
    color = total/weight
    light = luminance(color)
    steps = levels - 1
    bands = (np.round(np.sqrt(light)*steps)/steps)**2
    return color*(bands/np.maximum(light, 1e-6))[:, :, None]


def box_blur(values, radius=2):
    import numpy as np
    for axis in (0, 1):
        widths = [(0, 0)]*values.ndim
        widths[axis] = (radius+1, radius)
        summed = np.cumsum(np.pad(values, widths, mode="edge"), axis=axis, dtype=np.float64)
        length = radius*2+1
        values = ((summed[length:]-summed[:-length]) if axis == 0 else
                  (summed[:, length:]-summed[:, :-length]))
        values = (values/length).astype(np.float32)
    return values


def orientation(rgb, alpha, fallback):
    """Undirected tangent of the local structure tensor, with an angle for flat regions."""
    import numpy as np
    y, x = np.gradient(luminance(rgb)*alpha[:, :, 0])
    xx, yy, xy = box_blur(x*x), box_blur(y*y), box_blur(x*y)
    angle = .5*np.arctan2(2*xy, xx-yy) + np.pi/2
    return np.where(np.hypot(xx-yy, 2*xy) > 1e-6, angle, fallback).astype(np.float32)


def finish(steps):
    while True:
        try:
            next(steps)
        except StopIteration as done:
            return done.value


def brushwork(rgb, alpha, angles, size, seed):
    return finish(stamp_rows(rgb, alpha, angles, size, seed))


def stamp_rows(rgb, alpha, angles, size, seed, use_gpu=False):
    """Stamp oriented broken ellipses on a jittered lattice in bounded row blocks."""
    import numpy as np
    rng = np.random.default_rng(seed)
    h, w = angles.shape
    rows, cols = (h+size-1)//size, (w+size-1)//size
    gy, gx = np.mgrid[:rows, :cols]
    def centers(grid, bound):
        return np.clip(((grid+rng.uniform(.18, .82, grid.shape))*size).astype(int), 0, bound-1)
    cy, cx = centers(gy, h), centers(gx, w)
    theta = angles[cy, cx]+rng.normal(0, .13, gy.shape).astype(np.float32)
    cos, sin = np.cos(theta), np.sin(theta)
    tint = rng.uniform(.94, 1.06, gy.shape).astype(np.float32)
    pigment = rgb[cy, cx]*tint[:, :, None]
    if use_gpu and not bpy.app.background:
        from .paint_gpu import render_marks
        try:
            return render_marks(rgb, alpha, cx, cy, cos, sin, pigment, tint, size)
        except (RuntimeError, ValueError, TypeError, AttributeError, MemoryError) as error:
            print("Texture Paint GPU fallback:", error)
    valid = alpha[cy, cx, 0] > 0
    cx, cy = cx.astype(np.float32), cy.astype(np.float32)
    output = rgb.copy()
    for start in range(0, h, 64):
        yield
        end = min(start+64, h)
        y, x = np.ogrid[start:end, :w]
        iy, ix = y//size, x//size
        y, x = y.astype(np.float32), x.astype(np.float32)
        best = np.zeros((end-start, w), dtype=np.float32)
        block = output[start:end]
        for j in (-1, 0, 1):
            for i in (-1, 0, 1):
                cell = (np.clip(iy+j, 0, rows-1), np.clip(ix+i, 0, cols-1))
                u = (x-cx[cell])/size
                v = (y-cy[cell])/size
                c, s = cos[cell], sin[cell]
                a = u*c + v*s
                b = v*c - u*s
                strength = 1 - .55*a*a - 3.5*b*b + .09*np.cos(44*b+tint[cell]*30)
                keep = (strength > best) & valid[cell]
                np.copyto(best, strength, where=keep)
                np.copyto(block, pigment[cell], where=keep[:, :, None])
        blend = np.clip(best*4, 0, 1)[:, :, None]*(alpha[start:end] > 0)
        block[:] = rgb[start:end] + blend*(block-rgb[start:end])
    return output


def detail_mask(rgb, alpha):
    """Preserve narrow lines, color edges and cutout boundaries."""
    import numpy as np
    diff = np.max(np.abs(rgb - box_blur(rgb, 1)), axis=2, keepdims=True)
    boundary = np.abs(alpha - box_blur(alpha, 1))
    return np.clip(np.maximum(diff, boundary)*8, 0, 1)


def palette_map(rgb, shadow, middle, light):
    import numpy as np
    level = np.sqrt(np.clip(luminance(rgb), 0, 1))[:, :, None]*2
    low, mid, high = (np.array(value, dtype=np.float32) for value in (shadow, middle, light))
    return low + np.minimum(level, 1)*(mid-low) + np.maximum(level-1, 0)*(high-mid)


def relief(rgb, curvature, edge, cavity):
    import numpy as np
    signed = (2*curvature[:, :, :1]-1)*curvature[:, :, 3:]
    dark = np.clip(-signed*3, 0, 1)*cavity
    bright = np.clip(signed*3, 0, 1)*edge
    return rgb*(1-dark) + np.maximum(1-rgb, 0)*bright


def lit_color(rgb, light, tint, amount):
    import numpy as np
    shadow = (1-light[:, :, :1])*light[:, :, 3:]*amount
    return rgb*(1 - shadow*(1-np.asarray(tint, dtype=np.float32)))


def surface(rgb, seed, amount, weave):
    import numpy as np
    y, x = np.ogrid[:rgb.shape[0], :rgb.shape[1]]
    fibers = np.sin(x*1.35+.24*np.sin(y*.18))*np.cos(y*1.46)
    grain = np.random.default_rng(seed).random(rgb.shape[:2], dtype=np.float32) - .5
    scale = 1 + .26*amount*grain + .105*weave*fibers.astype(np.float32)
    return rgb*scale[:, :, None]


def filter_steps(rgb, alpha, settings, stride=1):
    import numpy as np
    # Contrast around linear middle gray.
    result = np.maximum(0, .18 + (rgb - .18)*settings.contrast)
    yield
    if settings.simplify:
        smooth = simplify(result, alpha, settings.levels)
        result += settings.simplify*(smooth-result)

    yield
    if settings.strokes:
        angles = orientation(rgb, alpha, settings.direction)
        marks = yield from stamp_rows(result, alpha, angles, max(2, settings.size//stride), settings.seed, settings.use_gpu)
        result += settings.strokes*(marks-result)
    yield
    if settings.protect:
        result += settings.protect*detail_mask(rgb, alpha)*(rgb-result)
    if settings.palette:
        mapped = palette_map(result, settings.shadow, settings.middle, settings.light)
        result += settings.palette*(mapped-result)
    if settings.edge or settings.cavity:
        from .paint_maps import map_values
        bend = map_values(settings.id_data.paint_stack, 'CURVATURE')[::stride, ::stride]
        result = relief(result, bend, settings.edge, settings.cavity)
    if settings.lighting:
        from .paint_maps import map_values
        light = map_values(settings.id_data.paint_stack, 'LIGHT')[::stride, ::stride]
        result = lit_color(result, light, settings.shade_tint, settings.lighting)
    if settings.finish or settings.weave:
        result = surface(result, settings.seed, settings.finish, settings.weave)
    return result


# One shared cache, bounded by the current stack. It contains no Blender pointers.
_source_cache = None


def source_pixels(stack, index, stride=1):
    import numpy as np
    global _source_cache
    from .paint_stack import CompositeCache
    if _source_cache is None:
        _source_cache = CompositeCache()
    color, alpha = _source_cache.update(stack, 'color', layers=list(stack.layers)[:index], stride=stride)
    if not alpha.any():
        raise ValueError("Paint or fill a layer below the filter first")
    return np.divide(color, alpha, out=np.zeros_like(color), where=alpha > 0), alpha


def store_color(layer, rgb, preview=False):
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
    if preview and (not layer.preview or layer.preview.size[0] != size):
        layer.preview = bpy.data.images.new("Style Preview", size, size, float_buffer=True, alpha=False)
    image = layer.preview if preview else layer.pigment
    node = next(n for n in tree.nodes if n.get("paint_uid") == layer.uid and n.get("paint_role") == "pigment")
    node.image = image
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
    preview: bpy.props.BoolProperty()

    @classmethod
    def poll(cls, context):
        from .paint_stack import MATERIAL_OT_paint_layer_edit
        return MATERIAL_OT_paint_layer_edit.poll(context) and context.object.active_material.paint_stack.tile_count == 1

    def execute(self, context):
        from .paint_stack import append_layer, principled, select_canvas
        import numpy as np
        mat = context.object.active_material
        stack = mat.paint_stack
        if not self.create and not stack.active.is_filter:
            return {'CANCELLED'}
        try:
            stride = 4 if self.preview and not self.create else 1
            color, alpha = source_pixels(stack, len(stack.layers) if self.create else stack.active_index, stride)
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
        from .paint_maps import validate_maps
        if layer.style.edge or layer.style.cavity or layer.style.lighting:
            validate_maps(context)
        try:
            result = finish(filter_steps(color, alpha, layer.style, stride))
        except ValueError as error:
            self.report({'WARNING'}, str(error))
            return {'CANCELLED'}
        store_color(layer, result, stride > 1)
        context.view_layer.update()
        select_canvas(mat)
        return {'FINISHED'}


class MATERIAL_OT_paint_refine(bpy.types.Operator):
    bl_idname = "material.paint_refine"
    bl_label = "Refine Style"
    bl_description = "Rebuild full resolution in stages. Press Esc to cancel"
    bl_options = {'UNDO', 'BLOCKING'}

    @classmethod
    def poll(cls, context):
        return MATERIAL_OT_paint_style.poll(context) and context.object.active_material.paint_stack.active.is_filter

    def invoke(self, context, _event):
        from .paint_maps import validate_maps
        self.mat = context.object.active_material
        stack = self.mat.paint_stack
        self.uid = stack.active.uid
        if stack.active.style.edge or stack.active.style.cavity or stack.active.style.lighting:
            validate_maps(context)
        try:
            rgb, alpha = source_pixels(stack, stack.active_index)
        except ValueError as error:
            self.report({'WARNING'}, str(error))
            return {'CANCELLED'}
        self.steps = filter_steps(rgb, alpha, stack.active.style)
        self.timer = context.window_manager.event_timer_add(.01, window=context.window)
        context.window_manager.modal_handler_add(self)
        return {'RUNNING_MODAL'}

    def cancel(self, context):
        context.window_manager.event_timer_remove(self.timer)
        self.steps.close()

    def modal(self, context, event):
        if event.type in {'ESC', 'RIGHTMOUSE'}:
            self.cancel(context)
            return {'CANCELLED'}
        if event.type == 'TIMER':
            try:
                layer = self.mat.paint_stack.active
                if not layer or layer.uid != self.uid:
                    self.cancel(context)
                    return {'CANCELLED'}
                next(self.steps)
            except StopIteration as done:
                self.cancel(context)
                store_color(layer, done.value)
                return {'FINISHED'}
            except (ValueError, RuntimeError, ReferenceError, MemoryError) as error:
                self.cancel(context)
                self.report({'WARNING'}, str(error))
                return {'CANCELLED'}
        return {'RUNNING_MODAL'}


STYLES = {
    'GOUACHE': ("Gouache", dict(levels=8, simplify=.74, strokes=.66, size=14, protect=.64, finish=.13)),
    'OIL': ("Bristle Oil", dict(strokes=.92, size=19, protect=.32, simplify=.18, weave=.36)),
    'CEL': ("Cel Shading", dict(levels=4, simplify=1, strokes=0, protect=.16, contrast=1.18)),
    'PASTEL': ("Pastel", dict(contrast=.72, finish=.82, strokes=.54, size=6, palette=.24,
                              shadow=(.045, .023, .11), middle=(.47, .24, .33), light=(1, .9, .68))),
    'INK': ("Blue Ink", dict(levels=6, simplify=.82, strokes=.28, size=4, palette=.95,
                             shadow=(.005, .012, .04), middle=(.08, .28, .46), light=(.83, .91, .95))),
    'PARCHMENT': ("Parchment", dict(levels=9, simplify=.6, palette=.88, finish=.66, weave=.53,
                                   shadow=(.04, .018, .008), middle=(.43, .23, .095), light=(1, .83, .55))),
}


class MATERIAL_OT_paint_style_preset(bpy.types.Operator):
    bl_idname = "material.paint_style_preset"
    bl_label = "Apply Style Preset"
    bl_options = {'UNDO'}

    preset: bpy.props.EnumProperty(items=[(key, value[0], "") for key, value in STYLES.items()])

    @classmethod
    def poll(cls, context):
        return MATERIAL_OT_paint_refine.poll(context)

    def execute(self, context):
        style = context.object.active_material.paint_stack.active.style
        for key in list(style.keys()):
            if key in style.bl_rna.properties:
                style.property_unset(key)
        for key, value in STYLES[self.preset][1].items():
            setattr(style, key, value)
        return bpy.ops.material.paint_style(preview=True)
