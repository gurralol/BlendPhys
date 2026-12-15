# SPDX-License-Identifier: GPL-2.0-or-later
"""Fixed topology tools for the Sculpt sidebar."""

import math

import bpy
import numpy as np
from bpy.props import BoolProperty, EnumProperty, FloatProperty, PointerProperty
from bpy.types import Operator, Panel, PropertyGroup
from mathutils import Vector

from . import form_engine as engine


def choices(names):
    return [(v, v, "") for v in names]


class FormSettings(PropertyGroup):
    voxel_size: FloatProperty(name="Voxel Size", default=.05, min=.0001, soft_max=.3)

    depth: FloatProperty(name="Height Scale", default=.02, soft_min=-.2, soft_max=.2)
    mask_name: bpy.props.StringProperty(name="Mask", default="Features", maxlen=40)

    material: EnumProperty(name="Material", items=choices(engine.MATERIALS), default='Skin')
    tool: EnumProperty(name="Brush", items=choices([
        'Clay', 'Smooth', 'Gentle', 'Volume', 'Polish', 'Relax', 'Directional',
        'Grab', 'Inflate', 'Flatten', 'Pinch', 'Crease',
        'Tissue', 'Compress', 'Gather', 'Fold', 'Stretch', 'Flesh Grab',
        'Chisel', 'Ribbon', 'Hair Clump', 'Hair Groove', 'Edge Define', 'Stylized Fold',
        'Muscle', 'Fat Pad', 'Skin Tension', 'Wrinkle', 'Pores',
    ]))
    radius: FloatProperty(name="Local Radius", default=.25, min=.00001, soft_max=2)
    strength: FloatProperty(name="Strength", default=.5, min=.01, max=1)
    spacing: FloatProperty(name="Spacing", default=.15, min=.04, max=.75, subtype='FACTOR')
    smoothing: FloatProperty(name="Pressure Smoothing", default=.4, min=0, max=.95)
    size_power: FloatProperty(name="Pressure Size Exponent", default=.3, min=0, max=3)
    force_power: FloatProperty(name="Pressure Force Exponent", default=1, min=0, max=3)
    taper: FloatProperty(name="Entry Taper", default=.35, min=0, max=3)
    exit_taper: FloatProperty(name="Exit Taper", default=0, min=0, max=3,
                              description="Replay with a tapered end on pen lift, in brush radii")
    stabilize: FloatProperty(name="Path Smoothing", default=0, min=0, max=.9)
    aspect: FloatProperty(name="Tip Aspect", default=1, min=.1, max=1)
    tilt: BoolProperty(name="Orient with Tilt", default=True)
    connected: BoolProperty(name="Connected Only", default=True)


def read(data, field, width=3, dtype=np.float32):
    result = np.empty((len(data), width), dtype=dtype)
    data.foreach_get(field, result.ravel())
    return result


def protection(mesh):
    mask = np.zeros(len(mesh.vertices), dtype=np.float32)
    for name in ('.sculpt_mask', '.hide_vert'):
        attr = mesh.attributes.get(name)
        if attr:
            values = read(attr.data, 'value', 1, bool if name == '.hide_vert' else np.float32)
            np.maximum(mask, values.ravel(), out=mask)
    return mask


def supported(obj):
    return (obj and obj.type == 'MESH' and obj.mode in {'SCULPT', 'OBJECT'}
            and obj.is_editable and obj.data.is_editable and obj.data.users == 1
            and not obj.use_dynamic_topology_sculpting and len(obj.data.polygons)
            and not any(m.show_viewport for m in obj.modifiers))


def editable_layer(obj):
    keys = obj.data.shape_keys
    if not keys:
        return True
    key = obj.active_shape_key
    return (keys.use_relative and obj.active_shape_key_index > 0 and key and not key.mute
            and not key.lock_shape and key.value == 1 and not key.vertex_group
            and not obj.show_only_shape_key and key.relative_key == keys.reference_key
            and not any(k.relative_key == key for k in keys.key_blocks))


class SCULPT_OT_character_layer(Operator):
    """Add an independent relative shape key to hold editable sculpt displacements"""
    bl_idname = "sculpt.character_layer"
    bl_label = "New Sculpt Layer"
    bl_options = {'UNDO'}

    @classmethod
    def poll(cls, context):
        obj = context.object
        return bool(supported(obj) and (not obj.data.shape_keys or obj.data.shape_keys.use_relative))

    def execute(self, context):
        obj = context.object
        sculpt = obj.mode == 'SCULPT'
        if sculpt:
            bpy.ops.object.mode_set(mode='OBJECT')
        try:
            if not obj.data.shape_keys:
                obj.shape_key_add(name="Basis", from_mix=False)
            key = obj.shape_key_add(name="Sculpt", from_mix=False)
            key.slider_min = -1
            key.value = 1
            obj.active_shape_key_index = len(obj.data.shape_keys.key_blocks) - 1
            obj.show_only_shape_key = False
        finally:
            if sculpt:
                bpy.ops.object.mode_set(mode='SCULPT')
        return {'FINISHED'}


class SCULPT_OT_character_form(Operator):
    """Draw in the viewport. Wheel adjusts the last stroke, Enter accepts, Esc cancels the session"""
    bl_idname = "sculpt.character_form"
    bl_label = "Start Sculpting"
    bl_options = {'UNDO', 'BLOCKING'}

    @classmethod
    def poll(cls, context):
        return context.area and context.area.type == 'VIEW_3D' and bool(supported(context.object))

    def begin(self, context):
        obj = self.obj = context.object
        self.settings = context.scene.character_form
        self.was_sculpt = obj.mode == 'SCULPT'
        if self.was_sculpt:
            bpy.ops.object.mode_set(mode='OBJECT')
        context.view_layer.update()
        mesh = obj.data
        self.target = obj.active_shape_key.points if mesh.shape_keys else mesh.vertices
        self.base = read(self.target, 'co')
        evaluated = obj.evaluated_get(context.evaluated_depsgraph_get()).data
        self.original = read(evaluated.vertices, 'co')
        self.surface = engine.Surface(self.original, read(evaluated.vertices, 'normal'),
                                      read(mesh.edges, 'vertices', 2, np.int32), protection(mesh))
        axes = (obj.use_mesh_mirror_x, obj.use_mesh_mirror_y, obj.use_mesh_mirror_z)
        self.axes = [i for i, enabled in enumerate(axes) if enabled]
        self.signs = [np.ones(3)]
        for axis in self.axes:
            self.signs += [s * np.where(np.arange(3) == axis, -1, 1) for s in self.signs]
        self.last = self.before = self.result = None
        self.preview = None
        self.gain = 1.
        self.processed = False
        self.hit_vertices = ()
        self.pending_normals = False

    def publish(self):
        coords = self.surface.xyz
        if self.obj.data.shape_keys:
            coords = self.base + (coords - self.original)
            self.target.foreach_set('co', coords.ravel())
            self.obj.data.shape_keys.update_tag()
        else:
            self.obj.data.attributes['position'].data.foreach_set('vector', coords.ravel())
        self.obj.update_tag(refresh={'DATA'})

    def finish(self, accept):
        if not accept:
            self.surface.xyz[:] = self.original
            self.publish()
        if self.was_sculpt:
            bpy.ops.object.mode_set(mode='SCULPT')

    def hit(self, context, event):
        from bpy_extras.view3d_utils import region_2d_to_origin_3d, region_2d_to_vector_3d
        r = self.region
        mouse = event.mouse_x - r.x, event.mouse_y - r.y
        if not (0 <= mouse[0] < r.width and 0 <= mouse[1] < r.height):
            return None
        view = context.space_data.region_3d
        inv = self.obj.matrix_world.inverted_safe()
        origin = inv @ region_2d_to_origin_3d(r, view, mouse)
        ray = inv.to_3x3() @ region_2d_to_vector_3d(r, view, mouse)
        ok, pos, normal, face = self.obj.ray_cast(origin, ray.normalized())
        if not ok or face < 0:
            return None
        self.hit_vertices = tuple(self.obj.data.polygons[face].vertices)
        tilt = event.tilt if event.is_tablet and self.settings.tilt else (0., 0.)
        tangent = inv.to_3x3() @ (view.view_rotation @ Vector((*tilt, 0.)))
        pressure = event.pressure if event.is_tablet else 1.
        return np.array([*pos, *normal, pressure, *tangent], dtype=float)

    def stamp(self, sample, shift, invert, end=None):
        cfg = self.settings
        center, normal = sample[:3], engine.unit(sample[3:6])
        movement = center - self.previous
        self.distance += engine.length(movement)
        self.previous = center
        self.pressure, radius, factor = engine.dynamics(
            sample[6], self.pressure, cfg.smoothing, self.distance, cfg.radius, cfg.taper,
            cfg.size_power, cfg.force_power)
        if end is None:
            self.history.append((sample, shift, invert, self.hit_vertices))
        elif cfg.exit_taper and end > 0:
            factor *= min(1., max(0., (end - self.distance) / (cfg.radius * cfg.exit_taper)))
        radius *= self.width
        if engine.length(movement) > 1e-8:
            self.heading = engine.unit(movement)
        heading = sample[7:] if engine.length(sample[7:]) > .01 else self.heading
        mode = 'Smooth' if shift else cfg.tool
        direction = movement if mode in {'Grab', 'Flesh Grab'} else heading
        for sign in self.signs:
            pos = center * sign
            if np.any((sign < 0) & (np.abs(center) < 1e-8)):
                continue
            delta = self.surface.xyz - pos.astype(np.float32)
            ids = np.flatnonzero(np.einsum('ij,ij->i', delta, delta) < radius**2)
            seed = None
            if self.hit_vertices and np.all(sign > 0):
                seed = min(self.hit_vertices, key=lambda v: np.dot(delta[v], delta[v]))
            strength = cfg.strength * factor * (-1 if invert else 1)
            self.surface.dab(ids, pos, normal * sign, direction * sign, radius, cfg.aspect,
                             strength, mode, cfg.connected, cfg.material, seed)
        self.preview = center, normal, heading, radius

    def stroke(self, sample, shift=False, invert=False):
        # Do not bridge long jumps across silhouettes or generate unbounded dabs with tiny radii.
        last_dab = getattr(self, "previous", None)
        if self.last is not None and engine.length(sample[:3] - self.last[:3]) > 5 * self.settings.radius:
            self.end_stroke()
        if self.last is None:
            if self.pending_normals:
                evaluated = self.obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
                self.surface.normals = read(evaluated.data.vertices, 'normal')
                self.pending_normals = False
            self.history = []
            self.width = 1.
            self.before = self.surface.xyz.copy()
            self.previous = sample[:3]
            self.distance = self.carry = 0.
            self.pressure = None
            self.heading = np.eye(3)[np.argmin(np.abs(sample[3:6]))]
            self.stamp(sample, shift, invert)
        else:
            if self.settings.stabilize:
                sample = sample.copy()
                sample[:3] += (self.last[:3] - sample[:3]) * self.settings.stabilize
            iterator = engine.samples(self.last, sample, self.settings.radius,
                                      self.settings.spacing, self.carry)
            while True:
                try:
                    dab = next(iterator)
                except StopIteration as stop:
                    self.carry = stop.value
                    break
                self.stamp(dab, shift, invert)
        self.last = sample
        if self.previous is not last_dab:
            self.publish()

    def end_stroke(self):
        if self.last is not None:
            self.last = None
            self.gain = 1.
            if self.settings.exit_taper and self.distance > 0:
                self.replay(1.)
            else:
                self.result = self.surface.xyz.copy()
            self.processed = True
            self.pending_normals = True

    def replay(self, width):
        self.width = min(3., max(.25, width))
        end = self.distance
        first = self.history[0][0]
        self.surface.xyz[:] = self.before
        self.previous = first[:3]
        self.distance = 0.
        self.pressure = None
        self.heading = np.eye(3)[np.argmin(np.abs(first[3:6]))]
        current_face = self.hit_vertices
        for sample, shift, invert, vertices in self.history:
            self.hit_vertices = vertices
            self.stamp(sample, shift, invert, end)
        self.hit_vertices = current_face
        self.result = self.surface.xyz.copy()
        self.adjust(self.gain)

    def adjust(self, gain):
        self.gain = min(2., max(0., gain))
        self.surface.xyz[:] = self.before + self.gain * (self.result - self.before)
        self.publish()

    def draw_tip(self):
        if self.preview is None or bpy.context.region != self.region:
            return
        import gpu
        from gpu_extras.batch import batch_for_shader
        center, normal, heading, radius = self.preview
        axis = engine.unit(heading - normal * (heading @ normal))
        cross = np.cross(normal, axis) * self.settings.aspect
        shader = gpu.shader.from_builtin('UNIFORM_COLOR')
        for sign in self.signs:
            points = [self.obj.matrix_world @ Vector(sign * (center + radius * (
                math.cos(a) * axis + math.sin(a) * cross))) for a in np.linspace(0, math.tau, 49)]
            batch = batch_for_shader(shader, 'LINE_STRIP', {"pos": points})
            shader.bind()
            shader.uniform_float("color", (.95, .65, .18, 1.))
            batch.draw(shader)

    def invoke(self, context, event):
        if not editable_layer(context.object):
            self.report({'WARNING'}, "Add a layer or select an unlocked, unmasked relative layer at 1.0")
            return {'CANCELLED'}
        self.region = next(r for r in context.area.regions if r.type == 'WINDOW')
        self.begin(context)
        self.handle = bpy.types.SpaceView3D.draw_handler_add(self.draw_tip, (), 'WINDOW', 'POST_VIEW')
        context.window_manager.modal_handler_add(self)
        context.workspace.status_text_set("Drag to sculpt    Shift Smooth    Ctrl Invert    Wheel Strength    Shift Wheel Width    Enter Accept    Esc Discard")
        return {'RUNNING_MODAL'}

    def close(self, context, accept):
        bpy.types.SpaceView3D.draw_handler_remove(self.handle, 'WINDOW')
        context.workspace.status_text_set(None)
        self.finish(accept)
        context.area.tag_redraw()

    def cancel(self, context):
        self.close(context, False)

    def modal(self, context, event):
        try:
            return self.handle_event(context, event)
        except Exception:
            self.cancel(context)
            raise

    def handle_event(self, context, event):
        context.area.tag_redraw()
        if event.type in {'ESC', 'RIGHTMOUSE'}:
            self.cancel(context)
            return {'CANCELLED'}
        if event.type in {'RET', 'NUMPAD_ENTER'}:
            self.end_stroke()
            self.close(context, self.processed)
            return {'FINISHED'} if self.processed else {'CANCELLED'}
        if event.type in {'WHEELUPMOUSE', 'WHEELDOWNMOUSE'} and self.last is None and self.processed:
            change = .1 if event.type == 'WHEELUPMOUSE' else -.1
            if event.shift:
                self.replay(self.width + change)
            else:
                self.adjust(self.gain + change)
            context.workspace.status_text_set(
                f"Last stroke {self.gain:.0%}    Width {self.width:.0%}    Enter Accept    Esc Discard")
            return {'RUNNING_MODAL'}
        if event.type == 'Z' and event.ctrl and event.value == 'PRESS' and self.processed and self.last is None:
            self.adjust(1. if event.shift else 0.)
            return {'RUNNING_MODAL'}
        if event.type == 'LEFTMOUSE' and event.value == 'RELEASE':
            self.end_stroke()
        elif event.type in {'LEFTMOUSE', 'MOUSEMOVE'}:
            sample = self.hit(context, event)
            if sample is None:
                self.preview = None
                self.end_stroke()
            elif event.type == 'LEFTMOUSE' or self.last is not None:
                self.stroke(sample, event.shift, event.ctrl)
            else:
                n = sample[3:6]
                self.preview = sample[:3], n, np.eye(3)[np.argmin(abs(n))], self.settings.radius
        elif self.last is None and event.type in {'MIDDLEMOUSE', 'WHEELUPMOUSE', 'WHEELDOWNMOUSE'}:
            return {'PASS_THROUGH'}
        return {'RUNNING_MODAL'}


def point_values(mesh, name):
    attr = mesh.attributes.get(name)
    if not attr:
        return np.zeros(len(mesh.vertices), dtype=np.float32)
    if attr.domain != 'POINT' or attr.data_type != 'FLOAT':
        raise ValueError("Expected a float point attribute")
    return read(attr.data, 'value', 1).ravel()


def write_mask(mesh, values, name='.sculpt_mask'):
    attr = mesh.attributes.get(name) or mesh.attributes.new(name, 'FLOAT', 'POINT')
    if attr.domain != 'POINT' or attr.data_type != 'FLOAT':
        raise ValueError("Expected a float point attribute")
    attr.data.foreach_set("value", np.clip(values, 0, 1).astype(np.float32))
    mesh.update()


class SCULPT_OT_character_mask(Operator):
    """Edit the protection mask or store it on the mesh"""
    bl_idname = "sculpt.character_mask"
    bl_label = "Update Sculpt Mask"
    bl_options = {'UNDO'}
    action: EnumProperty(items=choices(['Save', 'Load', 'Cavity', 'Ridges', 'Grow', 'Shrink', 'Feather', 'Clear']))

    @classmethod
    def poll(cls, context):
        return bool(supported(context.object))

    def execute(self, context):
        from .paint_maps import vertex_curvature
        obj = context.object
        name = "Sculpt Mask " + context.scene.character_form.mask_name.strip()
        sculpt = obj.mode == 'SCULPT'
        if sculpt:
            bpy.ops.object.mode_set(mode='OBJECT')
        try:
            mesh = obj.data
            op = self.action
            values = point_values(mesh, '.sculpt_mask')
            if op == 'Save':
                write_mask(mesh, values, name)
                return {'FINISHED'}
            if op == 'Load':
                if name not in mesh.attributes:
                    raise ValueError("No mask saved under this name")
                values = point_values(mesh, name)
            elif op == 'Clear':
                values.fill(0)
            elif op in {'Cavity', 'Ridges'}:
                evaluated = obj.evaluated_get(context.evaluated_depsgraph_get())
                values = vertex_curvature(evaluated.data) * (-1 if op == 'Cavity' else 1)
            else:
                edges = read(mesh.edges, 'vertices', 2, np.int32)
                a, b = np.concatenate((edges, edges[:, ::-1])).T
                if op == 'Feather':
                    values = (values + np.bincount(a, values[b], minlength=len(values))) / (
                        1 + np.bincount(a, minlength=len(values)))
                else:
                    function = np.maximum if op == 'Grow' else np.minimum
                    function.at(values, a, values[b])
            write_mask(mesh, values)
        except ValueError as error:
            self.report({'WARNING'}, str(error))
            return {'CANCELLED'}
        finally:
            if sculpt:
                bpy.ops.object.mode_set(mode='SCULPT')
        return {'FINISHED'}



def sample_uv(mesh, image):
    uv = read(mesh.uv_layers.active.uv, "vector", 2)
    if np.any((uv < -1e-5) | (uv > 1.00001)):
        raise ValueError("UVs must be in tile 1001")
    h, w = image.shape
    x, y = np.clip(uv * [w, h] - .5, 0, [w - 1, h - 1]).T
    i, j = x.astype(int), y.astype(int)
    a, b = np.minimum(i + 1, w - 1), np.minimum(j + 1, h - 1)
    u, v = x - i, y - j
    samples = ((image[j, i] * (1 - u) + image[j, a] * u) * (1 - v) +
               (image[b, i] * (1 - u) + image[b, a] * u) * v)
    ids = read(mesh.loops, 'vertex_index', 1, np.int32).ravel()
    n = len(mesh.vertices)
    return np.bincount(ids, samples, minlength=n) / np.maximum(1, np.bincount(ids, minlength=n))


class SCULPT_OT_character_paint(Operator):
    """Exchange sculpt protection and signed height with the active material on a single UV tile"""
    bl_idname = "sculpt.character_paint"
    bl_label = "Transfer Paint"
    bl_options = {'UNDO'}
    action: EnumProperty(items=choices(['Height to Layer', 'Paint to Mask', 'Mask to Paint']))

    @classmethod
    def poll(cls, context):
        obj = context.object
        return bool(supported(obj) and obj.mode == 'OBJECT' and obj.data.uv_layers.active
                    and len(obj.material_slots) == 1 and obj.active_material
                    and obj.active_material.paint_stack.active and obj.active_material.paint_stack.tile_count == 1
                    and obj.active_material.is_editable)

    def execute(self, context):
        from . import paint_maps, paint_stack
        obj = context.object
        mesh = obj.data
        mat = obj.active_material
        stack = mat.paint_stack
        try:
            if self.action == 'Mask to Paint':
                shader = paint_stack.principled(mat)
                if not shader or stack.inspection != 'MATERIAL':
                    raise ValueError("Restore the painted material before adding a layer")
                values = point_values(mesh, '.sculpt_mask')
                size = stack.resolution
                rgba = np.ones((size, size, 4), dtype=np.float32)
                rgba[:, :, 3] = 0
                for y, x, tri, weights in paint_maps.fragments(mesh, {0}, size):
                    rgba[y, x, 3] = weights @ values[list(tri.vertices)]
                if not rgba[:, :, 3].any():
                    raise ValueError("No mask coverage in this tile")
                paint_stack.append_layer(mat, shader)
                layer = stack.active
                layer.name = "Sculpt Mask"
                layer.fill = True
                paint_stack.add_mask(layer)
                layer.mask.pixels.foreach_set(rgba.ravel())
                layer.mask.update()
                layer.mask.pack()
                layer.edit_mask = True
            elif self.action == 'Paint to Mask':
                layer = stack.active
                image = layer.mask if layer.mask else layer.coverage
                alpha = paint_stack.coverage_alpha(image, stack.resolution)
                write_mask(mesh, sample_uv(mesh, alpha))
            else:
                height, _ = paint_stack.composite(stack, 'height')
                values = sample_uv(mesh, height[:, :, 0]) * context.scene.character_form.depth
                normals = read(obj.evaluated_get(context.evaluated_depsgraph_get()).data.vertices, 'normal')
                if not bpy.ops.sculpt.character_layer.poll():
                    raise ValueError("Use relative shape keys")
                bpy.ops.sculpt.character_layer()
                key = obj.active_shape_key
                key.name = "Paint Height"
                coords = read(key.data, 'co') + normals * values[:, None]
                key.data.foreach_set('co', coords.astype(np.float32).ravel())
                mesh.shape_keys.update_tag()
        except ValueError as error:
            self.report({'WARNING'}, str(error))
            return {'CANCELLED'}
        return {'FINISHED'}


class SCULPT_OT_character_refine(Operator):
    """Refine unprotected edges on a separate copy, interpolating masks, UVs and relative layers"""
    bl_idname = "sculpt.character_refine"
    bl_label = "Refine Unmasked Copy"
    bl_options = {'UNDO'}

    @classmethod
    def poll(cls, context):
        obj = context.object
        return bool(supported(obj) and obj.mode == 'OBJECT' and
                    (not obj.data.shape_keys or obj.data.shape_keys.use_relative))

    def execute(self, context):
        import bmesh
        original = context.object
        mask = point_values(original.data, '.sculpt_mask')
        if not mask.any():
            self.report({'WARNING'}, "Mask the area that should keep its current density")
            return {'CANCELLED'}
        bm = bmesh.new()
        try:
            bm.from_mesh(original.data)
            edges = [e for e in bm.edges if all(mask[v.index] < .5 for v in e.verts)]
            if not edges:
                self.report({'WARNING'}, "No unprotected edges")
                return {'CANCELLED'}
            bmesh.ops.subdivide_edges(bm, edges=edges, cuts=1, use_grid_fill=True,
                                      use_only_quads=False, smooth=0.)
            bm.normal_update()
            mesh = original.data.copy()
            bm.to_mesh(mesh)
            mesh.update()
        finally:
            bm.free()
        copy = original.copy()
        copy.data = mesh
        copy.name = original.name + " Refined"
        context.collection.objects.link(copy)
        copy.location.x += max(.01, original.dimensions.x * 1.1)
        original.select_set(False)
        copy.select_set(True)
        context.view_layer.objects.active = copy
        return {'FINISHED'}


def projection(source, target):
    """Match new basis positions to source triangles for all sculpt layers and masks."""
    from mathutils.bvhtree import BVHTree
    from mathutils.interpolate import poly_3d_calc
    triangles = read(source.loop_triangles, 'vertices', 3, np.int32)
    coords = read(source.vertices, 'co')
    tree = BVHTree.FromPolygons(coords, triangles, all_triangles=True)
    ids = np.empty((len(target.vertices), 3), dtype=np.int32)
    weights = np.empty(ids.shape, dtype=np.float32)
    distances = np.empty(len(ids))
    for index, vertex in enumerate(target.vertices):
        hit, _, face, distance = tree.find_nearest(vertex.co)
        if face is None:
            raise ValueError("No matching surface")
        ids[index] = triangles[face]
        weights[index] = poly_3d_calc([Vector(co) for co in coords[ids[index]]], hit)
        distances[index] = distance
    if not np.isfinite(weights).all():
        raise ValueError("Invalid source triangle")
    return ids, weights, distances


class SCULPT_OT_character_remesh(Operator):
    """Voxelize the basis of a closed mesh on a separate copy. Transfer sculpt keys and masks. UVs are lost"""
    bl_idname = "sculpt.character_remesh"
    bl_label = "Voxel Copy with Layers"
    bl_options = {'UNDO'}

    @classmethod
    def poll(cls, context):
        return SCULPT_OT_character_refine.poll(context)

    def execute(self, context):
        source = context.object
        keys = source.data.shape_keys
        if keys and (keys.animation_data or any(k.vertex_group or k.relative_key != keys.reference_key
                                               for k in keys.key_blocks)):
            self.report({'WARNING'}, "Use independent, unanimated layers without group masks")
            return {'CANCELLED'}
        copy = bpy.data.objects.new(source.name + " Voxel", source.data.copy())
        context.collection.objects.link(copy)
        copy.matrix_world = source.matrix_world
        copy.location.x += source.dimensions.x * 1.1
        context.view_layer.objects.active = copy
        copy.select_set(True)
        mesh = copy.data
        success = False
        try:
            if keys:
                copy.shape_key_clear()
            mesh.remesh_voxel_size = context.scene.character_form.voxel_size
            if bpy.ops.object.voxel_remesh() != {'FINISHED'} or not mesh.polygons:
                raise ValueError("Voxel remesh needs a closed mesh and suitable voxel size")
            ids, weights, distance = projection(source.data, mesh)
            if keys:
                basis = read(keys.reference_key.points, 'co')
                target = read(mesh.vertices, 'co')
                copy.shape_key_add(name=keys.reference_key.name, from_mix=False)
                for layer in list(keys.key_blocks)[1:]:
                    delta = read(layer.points, 'co') - basis
                    coords = target + np.einsum("ij,ijk->ik", weights, delta[ids])
                    key = copy.shape_key_add(name=layer.name, from_mix=False)
                    key.points.foreach_set('co', coords.ravel())
                    key.slider_min, key.slider_max = layer.slider_min, layer.slider_max
                    key.value, key.mute, key.lock_shape = layer.value, layer.mute, layer.lock_shape
                copy.active_shape_key_index = source.active_shape_key_index
                mesh.shape_keys.update_tag()
            for attr in source.data.attributes:
                if attr.name == '.sculpt_mask' or attr.name.startswith("Sculpt Mask "):
                    values = point_values(source.data, attr.name)
                    write_mask(mesh, (values[ids] * weights).sum(axis=1), attr.name)
            error = mesh.attributes.new("Projection Distance", 'FLOAT', 'POINT')
            error.data.foreach_set("value", distance.astype(np.float32))
            self.report({'INFO'}, f"Max projection distance {distance.max():.5g} local units")
            source.select_set(False)
            success = True
        except (RuntimeError, ValueError) as error:
            self.report({'WARNING'}, str(error))
            return {'CANCELLED'}
        finally:
            if not success:
                bpy.data.objects.remove(copy, do_unlink=True)
                if not mesh.users:
                    bpy.data.meshes.remove(mesh)
                context.view_layer.objects.active = source
        return {'FINISHED'}


class VIEW3D_PT_character_form(Panel):
    bl_label = "Character Sculpt"
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'UI'
    bl_category = "Sculpt"

    @classmethod
    def poll(cls, context):
        obj = context.object
        return obj and obj.type == 'MESH' and obj.mode in {'OBJECT', 'SCULPT'}

    def draw(self, context):
        layout = self.layout
        cfg = context.scene.character_form
        layout.prop(cfg, 'tool')
        if cfg.tool in {'Tissue', 'Compress', 'Gather', 'Fold', 'Stretch', 'Flesh Grab'}:
            layout.prop(cfg, 'material')
        layout.prop(cfg, 'radius')
        layout.prop(cfg, 'strength')
        layout.operator('sculpt.character_form')
        if not supported(context.object):
            layout.label(text="Use a single-user mesh with", icon='INFO')
            layout.label(text="modifiers and Dyntopo off")
        else:
            layout.label(text="Enter accepts, Esc cancels")
        box = layout.box()
        box.label(text="Sculpt Layers")
        obj = context.object
        box.operator("sculpt.character_layer", icon='ADD')
        keys = obj.data.shape_keys
        if keys and keys.use_relative:
            box.template_shape_key_tree()
            box.operator("object.shape_key_folder_add", icon="NEWFOLDER")
            key = obj.active_shape_key
            if key and obj.active_shape_key_index:
                box.prop(key, 'value', text="Influence")
                box.prop_search(key, 'vertex_group', obj, 'vertex_groups', text="Mask")
            if not editable_layer(obj):
                box.label(text="Add a layer to sculpt", icon='INFO')
        header, body = layout.panel("character_masks", default_closed=True)
        header.label(text="Protection Masks")
        if body:
            body.prop(cfg, 'mask_name')
            grid = body.grid_flow(columns=2, align=True)
            for op in ('Save', 'Load', 'Cavity', 'Ridges', 'Grow', 'Shrink', 'Feather', 'Clear'):
                grid.operator('sculpt.character_mask', text=op).action = op

        header, body = layout.panel("character_paint", default_closed=True)
        header.label(text="Material Painting")
        if body:
            body.label(text="Object Mode · One UV tile")
            body.prop(cfg, 'depth')
            for op in ('Height to Layer', 'Paint to Mask', 'Mask to Paint'):
                body.operator('sculpt.character_paint', text=op).action = op
        layout.operator("sculpt.character_refine", icon='MOD_SUBSURF')
        header, body = layout.panel("character_remesh", default_closed=True)
        header.label(text="Voxel Transfer")
        if body:
            body.label(text="Closed meshes · Copy loses UVs")
            body.prop(cfg, 'voxel_size')
            body.operator("sculpt.character_remesh")
        header, body = layout.panel("character_form_dynamics", default_closed=True)
        header.label(text="Stroke")
        if body:
            for field in ('spacing', 'aspect', 'tilt', 'smoothing', 'size_power', 'force_power', 'taper', 'exit_taper', 'stabilize', 'connected'):
                body.prop(cfg, field)


classes = (
    SCULPT_OT_character_remesh,
    FormSettings, SCULPT_OT_character_refine, SCULPT_OT_character_paint, SCULPT_OT_character_mask,
    SCULPT_OT_character_layer, SCULPT_OT_character_form, VIEW3D_PT_character_form,
)


def register():
    bpy.types.Scene.character_form = PointerProperty(type=FormSettings)


def unregister():
    del bpy.types.Scene.character_form
