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
    tool: EnumProperty(name="Brush", items=choices([
        'Clay', 'Smooth', 'Gentle', 'Volume', 'Polish', 'Relax', 'Directional',
        'Grab', 'Inflate', 'Flatten', 'Pinch', 'Crease',
    ]))
    radius: FloatProperty(name="Local Radius", default=.25, min=.00001, soft_max=2)
    strength: FloatProperty(name="Strength", default=.5, min=.01, max=1)
    spacing: FloatProperty(name="Spacing", default=.15, min=.04, max=.75, subtype='FACTOR')
    smoothing: FloatProperty(name="Pressure Smoothing", default=.4, min=0, max=.95)
    size_power: FloatProperty(name="Pressure Size Exponent", default=.3, min=0, max=3)
    force_power: FloatProperty(name="Pressure Force Exponent", default=1, min=0, max=3)
    taper: FloatProperty(name="Entry Taper", default=.35, min=0, max=3)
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
        self.target = mesh.vertices
        self.base = read(self.target, 'co')
        self.surface = engine.Surface(self.base, read(mesh.vertices, 'normal'),
                                      read(mesh.edges, 'vertices', 2, np.int32), protection(mesh))
        self.axes = [i for i, enabled in enumerate((obj.use_mesh_mirror_x, obj.use_mesh_mirror_y, obj.use_mesh_mirror_z)) if enabled]
        self.signs = [np.ones(3)]
        for axis in self.axes:
            self.signs += [s * np.where(np.arange(3) == axis, -1, 1) for s in self.signs]
        self.last = self.before = self.result = None
        self.preview = None
        self.gain = 1.
        self.processed = False

    def publish(self):
        self.target.foreach_set('co', np.ascontiguousarray(self.surface.xyz, dtype=np.float32).ravel())
        self.obj.data.update()
        self.obj.update_tag(refresh={'DATA'})

    def finish(self, accept):
        if not accept:
            self.surface.xyz[:] = self.base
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
        tilt = event.tilt if event.is_tablet and self.settings.tilt else (0., 0.)
        tangent = inv.to_3x3() @ (view.view_rotation @ Vector((*tilt, 0.)))
        pressure = event.pressure if event.is_tablet else 1.
        return np.array([*pos, *normal, pressure, *tangent], dtype=float)

    def stamp(self, sample, shift, invert):
        cfg = self.settings
        center, normal = sample[:3], engine.unit(sample[3:6])
        movement = center - self.previous
        self.distance += engine.length(movement)
        self.previous = center
        self.pressure, radius, factor = engine.dynamics(
            sample[6], self.pressure, cfg.smoothing, self.distance, cfg.radius, cfg.taper,
            cfg.size_power, cfg.force_power)
        if engine.length(movement) > 1e-8:
            self.heading = engine.unit(movement)
        heading = sample[7:] if engine.length(sample[7:]) > .01 else self.heading
        mode = 'Smooth' if shift else cfg.tool
        direction = movement if mode == 'Grab' else heading
        for sign in self.signs:
            pos = center * sign
            if np.any(sign < 0) and engine.length(pos - center) < 1e-8:
                continue
            delta = self.surface.xyz - pos.astype(np.float32)
            ids = np.flatnonzero(np.einsum('ij,ij->i', delta, delta) < radius**2)
            strength = cfg.strength * factor * (-1 if invert else 1)
            self.surface.dab(ids, pos, normal * sign, direction * sign, radius, cfg.aspect,
                             strength, mode, cfg.connected)
        self.preview = center, normal, heading, radius

    def stroke(self, sample, shift=False, invert=False):
        if self.last is None:
            self.before = self.surface.xyz.copy()
            self.previous = sample[:3]
            self.distance = self.carry = 0.
            self.pressure = None
            self.heading = np.eye(3)[np.argmin(np.abs(sample[3:6]))]
            self.stamp(sample, shift, invert)
        else:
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
        self.publish()

    def end_stroke(self):
        if self.last is not None:
            self.result = self.surface.xyz.copy()
            self.last = None
            self.gain = 1.
            self.processed = True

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
        if context.object.data.shape_keys:
            self.report({'WARNING'}, "Use a mesh without shape keys")
            return {'CANCELLED'}
        self.region = next(r for r in context.area.regions if r.type == 'WINDOW')
        self.begin(context)
        self.handle = bpy.types.SpaceView3D.draw_handler_add(self.draw_tip, (), 'WINDOW', 'POST_VIEW')
        context.window_manager.modal_handler_add(self)
        context.workspace.status_text_set("Drag to sculpt    Shift Smooth    Ctrl Invert    Wheel Last Strength    Enter Accept    Esc Discard")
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
            self.adjust(self.gain + (.1 if event.type == 'WHEELUPMOUSE' else -.1))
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
        layout.prop(cfg, 'radius')
        layout.prop(cfg, 'strength')
        layout.operator('sculpt.character_form')
        if not supported(context.object):
            layout.label(text="Use a single-user mesh with", icon='INFO')
            layout.label(text="modifiers and Dyntopo off")
        else:
            layout.label(text="Enter accepts, Esc cancels")
        header, body = layout.panel("character_form_dynamics", default_closed=True)
        header.label(text="Stroke")
        if body:
            for field in ('spacing', 'aspect', 'tilt', 'smoothing', 'size_power', 'force_power', 'taper', 'connected'):
                body.prop(cfg, field)


classes = (FormSettings, SCULPT_OT_character_form, VIEW3D_PT_character_form)


def register():
    bpy.types.Scene.character_form = PointerProperty(type=FormSettings)


def unregister():
    del bpy.types.Scene.character_form

