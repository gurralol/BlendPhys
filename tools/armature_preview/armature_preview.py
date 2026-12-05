# SPDX-License-Identifier: GPL-2.0-or-later
"""Torso interpolation experiment. Installed only in the armature preview runtime."""

import math
from dataclasses import dataclass

import bpy
from bpy.app.handlers import persistent
from bpy.props import (
    BoolProperty, CollectionProperty, EnumProperty, FloatProperty, IntProperty,
    PointerProperty, StringProperty,
)
from bpy_extras.anim_utils import action_get_channelbag_for_slot
from mathutils import Euler, Matrix, Quaternion, Vector


CENTRAL = ("pelvis", "chest", "head")
LIMB = ("upper_arm", "forearm", "hand", "thigh", "shin", "foot")
ROLES = (*CENTRAL, *(part + "_" + side for side in ("l", "r") for part in LIMB))


def role_label(role):
    if role in CENTRAL:
        return role.title()
    part, side = role.rsplit("_", 1)
    return ("Left " if side == "l" else "Right ") + part.replace("_", " ").title()


class ArmaturePreviewMap(bpy.types.PropertyGroup):
    __annotations__ = {role: StringProperty(name=role_label(role)) for role in ROLES}
    pelvis_control: StringProperty(name="Pelvis FK control", description="Leave empty to use the pelvis")
    chest_control: StringProperty(name="Chest FK control", description="Leave empty to use the chest")


class ArmaturePreviewRestValue(bpy.types.PropertyGroup):
    """Value to restore when returning to an Action that does not key this component."""
    bone: StringProperty()
    channel: StringProperty()
    index: IntProperty()
    value: FloatProperty()


class ArmaturePreviewSettings(bpy.types.PropertyGroup):
    start: IntProperty(name="Start", default=0, min=-1048574, max=1048574)
    end: IntProperty(name="End", default=24, min=-1048574, max=1048574)
    strength: FloatProperty(name="Strength", default=0.7, min=0, max=1, subtype='FACTOR')
    show_map: BoolProperty(name="Humanoid Rig Map")
    source: PointerProperty(type=bpy.types.Action)
    result: PointerProperty(type=bpy.types.Action)
    slot_id: StringProperty()
    rest_values: CollectionProperty(type=ArmaturePreviewRestValue)


def mapped_controls(obj, selected):
    mapping = obj.data.armature_preview_map
    names = {role: getattr(mapping, role) for role in ROLES}
    assigned = {}
    for role, name in names.items():
        if not obj.data.bones.get(name):
            raise ValueError(f"Assign a bone to {role_label(role)} in Humanoid Rig Map")
        if name in assigned:
            raise ValueError(f"{role_label(role)} and {role_label(assigned[name])} both use {name}")
        assigned[name] = role
    controls = []
    for role in ("pelvis", "chest"):
        name = getattr(mapping, role + "_control") or names[role]
        bone = obj.pose.bones.get(name)
        if bone is None:
            raise ValueError(f"{role_label(role)} FK control '{name}' is missing")
        controls.append((role, bone))
    if controls[0][1] == controls[1][1]:
        raise ValueError("Pelvis and chest need distinct FK controls")
    controls = [(role, bone) for role, bone in controls if {names[role], bone.name} & selected]
    if not controls:
        raise ValueError("Select the mapped pelvis, chest, or their FK controls in Pose Mode")
    for role, bone in controls:
        if any(c.is_valid and not c.mute and c.influence for c in bone.constraints):
            raise ValueError(f"{role_label(role)} '{bone.name}' is constrained; assign its keyed FK control")
        paths = {bone.path_from_id(channel) for channel in ("location", rotation_channel(bone))}
        if any(fc.data_path in paths for fc in obj.animation_data.drivers):
            raise ValueError(f"{role_label(role)} '{bone.name}' is driven; assign its keyed FK control")
    controls.sort(key=lambda item: len(item[1].parent_recursive))
    return names, controls


def rotation_channel(bone):
    return {'QUATERNION': "rotation_quaternion", 'AXIS_ANGLE': "rotation_axis_angle"}.get(
        bone.rotation_mode, "rotation_euler")


def assign_action(obj, action, slot_id):
    adt = obj.animation_data
    slot = next((slot for slot in action.slots if slot.identifier == slot_id), None)
    if slot is None:
        raise ValueError(f"Action '{action.name}' has no slot '{slot_id}'")
    adt.action = action
    adt.action_slot = slot


def restore_values(obj, values):
    for name, channel, index, value in values:
        bone = obj.pose.bones.get(name)
        if bone:
            getattr(bone, channel)[index] = value


def stored_values(settings):
    return [(v.bone, v.channel, v.index, v.value) for v in settings.rest_values]


# Approximate relative segment masses. The center and moment arm come from this rig's rest pose.
MASS = dict(pelvis=0.16, chest=0.34, head=0.08, upper_arm=0.028, forearm=0.016,
            hand=0.006, thigh=0.10, shin=0.047, foot=0.013)


def body_dimensions(obj, names, role, control):
    control_rest = obj.matrix_world @ control.bone.matrix_local
    origin = control_rest.translation
    total = 0.0
    moment = 0.0
    center = Vector((0, 0, 0))
    for part, name in names.items():
        kind = part if part in CENTRAL else part.rsplit("_", 1)[0]
        if role == "chest" and kind in {"pelvis", "thigh", "shin", "foot"}:
            continue
        bone = obj.data.bones[name]
        head = obj.matrix_world @ bone.head_local
        tail = obj.matrix_world @ bone.tail_local
        offset = (head + tail) * 0.5 - origin
        mass = MASS[kind]
        total += mass
        center += mass * offset
        moment += mass * (offset.length_squared + (tail - head).length_squared / 12)
    return control_rest.to_quaternion().inverted() @ (center / total), max(moment / total, 1e-6)


@dataclass
class Sample:
    world: Matrix
    # The world-space transform preceding the directly keyed bone's local basis.
    parent_space: Matrix
    location: Vector
    rotation: tuple


def samples(context, obj, bone, frames):
    graph = context.evaluated_depsgraph_get()
    channel = rotation_channel(bone)
    result = []
    for frame in frames:
        context.scene.frame_set(frame)
        rig = obj.evaluated_get(graph)
        pb = rig.pose.bones[bone.name]
        world = rig.matrix_world @ pb.matrix
        result.append(Sample(world, world @ pb.matrix_basis.inverted_safe(),
                             pb.location.copy(), tuple(getattr(pb, channel))))
    return result


def shortest_rotation(quat):
    if quat.w < 0:
        quat.negate()
    return quat.to_exponential_map()


def smoothstep(t):
    t = min(1.0, max(0.0, t))
    return t * t * (3.0 - 2.0 * t)


def solve(track, dt, lever, moment, gravity, strength, translate):
    """Track keyed poses using a damped linear/angular spring integrated in world space."""
    # track[0] samples the incoming motion one frame before the requested interval.
    pos, rot, _ = track[1].world.decompose()
    velocity = (pos - track[0].world.translation) / dt
    angular_velocity = shortest_rotation(rot @ track[0].world.to_quaternion().inverted()) / dt
    previous_pivot_velocity = velocity.copy()
    frequency = min(28.0, math.sqrt(40.0 / math.sqrt(moment)))
    substeps = max(1, math.ceil(dt * max(120, 8 * frequency)))
    step = dt / substeps
    result = [track[1].world.copy()]
    last = len(track) - 2
    for i in range(1, last + 1):
        before, target = track[i].world, track[i + 1].world
        target_pos, target_rot, target_scale = target.decompose()
        pivot_velocity = (target_pos - before.translation) / dt
        pivot_acceleration = (pivot_velocity - previous_pivot_velocity) / dt
        previous_pivot_velocity = pivot_velocity
        start_rot = before.to_quaternion()
        for sub in range(1, substeps + 1):
            fraction = sub / substeps
            goal = before.translation.lerp(target_pos, fraction)
            goal_rot = start_rot.slerp(target_rot, fraction)
            error = shortest_rotation(goal_rot @ rot.inverted())
            torque = (rot @ lever).cross(gravity - pivot_acceleration) / moment
            angular_velocity += (frequency**2 * error - 1.65 * frequency * angular_velocity + torque) * step
            rot = Quaternion(angular_velocity * step) @ rot
            rot.normalize()
            if translate:
                velocity += (frequency**2 * (goal - pos) - 1.65 * frequency * velocity + gravity) * step
                pos += velocity * step
        # Fade the physical offset into each authored endpoint with zero slope.
        blend = strength * smoothstep(min(i, last - i) / max(1.0, last * 0.22))
        location = target_pos.lerp(pos, blend) if translate else target_pos
        result.append(Matrix.LocRotScale(location, target_rot.slerp(rot, blend), target_scale))
    return result


def local_keys(track, matrices, bone):
    channel = rotation_channel(bone)
    previous = None
    locations, rotations = [], []
    for i, world in enumerate(matrices):
        sample = track[i + 1]
        if i in (0, len(matrices) - 1):
            rotations.append(sample.rotation)
            locations.append(sample.location)
            if channel == "rotation_euler":
                previous = Euler(sample.rotation, bone.rotation_mode)
            elif channel == "rotation_quaternion":
                previous = Quaternion(sample.rotation)
            continue
        local = sample.parent_space.inverted_safe() @ world
        rotation = local.to_quaternion()
        if channel == "rotation_euler":
            value = rotation.to_euler(bone.rotation_mode, previous)
            previous = value
        elif channel == "rotation_axis_angle":
            axis, angle = rotation.to_axis_angle()
            value = (angle, *axis)
        else:
            rotation.make_compatible(previous)
            value = previous = rotation
        rotations.append(tuple(value))
        locations.append(local.translation)
    return locations, rotations


def split_preview_boundaries(curve, start, end):
    keys = curve.keyframe_points
    if not keys or (start <= keys[0].co.x and keys[-1].co.x <= end):
        return
    # Freeze this copy's original tangents before inserting samples. Blender subdivides
    # a Bézier segment at the requested frame when its adjacent handles are manual.
    for key in keys:
        key.handle_left_type = key.handle_right_type = 'FREE'
    for frame in (start, end):
        if keys[0].co.x < frame < keys[-1].co.x and not any(k.co.x == frame for k in keys):
            key = keys.insert(frame, curve.evaluate(frame), options={'FAST'})
            key.handle_left_type = key.handle_right_type = 'FREE'


def write_channel(bag, bone, channel, start, values, missing):
    path = bone.path_from_id(channel)
    end = start + len(values) - 1
    locks = bone.lock_location if channel == "location" else bone.lock_rotation
    if len(values[0]) == 4:
        locks = (bone.lock_rotation_w, *locks) if bone.lock_rotations_4d else (all(locks),) * 4
    for index in range(len(values[0])):
        if locks[index]:
            continue
        curve = bag.fcurves.find(path, index=index)
        if curve is None:
            missing.append((bone.name, channel, index, values[0][index]))
            curve = bag.fcurves.ensure(path, index=index, group_name=bone.name)
        elif curve.modifiers or curve.sampled_points or curve.mute:
            raise ValueError(f"'{bone.name}' has a modified, sampled, or muted {channel} curve")
        split_preview_boundaries(curve, start, end)
        keys = curve.keyframe_points
        for j in reversed(range(len(keys))):
            if start < keys[j].co.x < end:
                keys.remove(keys[j], fast=True)
        for i, value in enumerate(values):
            key = keys.insert(start + i, value[index], options={'FAST'})
            if i < len(values) - 1:
                key.interpolation = 'LINEAR'
        curve.update()


def rebuild(context):
    obj = context.object
    settings = obj.armature_preview
    adt = obj.animation_data
    if not adt or not adt.action or not adt.action_slot:
        raise ValueError("Assign a keyed Action to the armature first")
    if (adt.use_tweak_mode or adt.action_blend_type != 'REPLACE' or adt.action_influence != 1
            or (adt.use_nla and any(not t.mute and t.strips for t in adt.nla_tracks))):
        raise ValueError("Preview requires a full-strength active Action; mute contributing NLA tracks")
    if settings.end - settings.start < 2:
        raise ValueError("Choose a range with at least one frame between the endpoints")
    selected = {b.name for b in context.selected_pose_bones or ()}
    names, controls = mapped_controls(obj, selected)
    original, old_slot = adt.action, adt.action_slot.identifier
    from_preview = original == settings.result
    source = settings.source if from_preview else original
    slot_id = settings.slot_id if from_preview else old_slot
    if not source or len(source.layers) != 1 or len(source.layers[0].strips) != 1:
        raise ValueError("Preview needs an Action with one keyframe strip")
    scene = context.scene
    frame, subframe = scene.frame_current, scene.frame_subframe
    old_preview = settings.result
    preview = None
    missing = []
    try:
        if from_preview:
            assign_action(obj, source, slot_id)
            restore_values(obj, stored_values(settings))
        scene.frame_set(settings.start)
        preview = source.copy()
        preview.name = source.name + " · Physics"
        preview.use_fake_user = False
        assign_action(obj, preview, slot_id)
        bag = action_get_channelbag_for_slot(preview, adt.action_slot)
        if not bag:
            raise ValueError("The armature's Action slot has no keyframes")
        fps = scene.render.fps / scene.render.fps_base
        gravity = scene.gravity.copy() if scene.use_gravity else Vector((0, 0, 0))
        for role, bone in controls:
            if settings.strength == 0:
                break
            rotation = rotation_channel(bone)
            paths = {bone.path_from_id(rotation), bone.path_from_id("location")}
            if not any(fc.data_path in paths for fc in bag.fcurves):
                raise ValueError(f"Key the mapped {role_label(role)} control '{bone.name}' first")
            scene.frame_set(settings.start)
            lever, moment = body_dimensions(obj, names, role, bone)
            frames = range(settings.start - 1, settings.end + 1)
            track = samples(context, obj, bone, frames)
            translate = role == "pelvis" and not bone.bone.use_connect
            motion = solve(track, 1 / fps, lever, moment, gravity, settings.strength, translate)
            locations, rotations = local_keys(track, motion, bone)
            if translate:
                write_channel(bag, bone, "location", settings.start, locations, missing)
            write_channel(bag, bone, rotation, settings.start, rotations, missing)
            # The next control samples the pose with its parent's correction already applied.
            preview.update_tag()
        scene.frame_set(frame, subframe=subframe)
    except Exception:
        assign_action(obj, original, old_slot)
        restore_values(obj, missing)
        scene.frame_set(frame, subframe=subframe)
        if preview is not None and not preview.users:
            bpy.data.actions.remove(preview)
        raise
    settings.source, settings.result, settings.slot_id = source, preview, slot_id
    settings.rest_values.clear()
    for name, channel, index, value in missing:
        item = settings.rest_values.add()
        item.bone, item.channel, item.index, item.value = name, channel, index, value
    if old_preview and old_preview != source and not old_preview.users:
        bpy.data.actions.remove(old_preview)


class POSE_OT_armature_preview_rebuild(bpy.types.Operator):
    bl_idname = "pose.armature_preview_rebuild"
    bl_label = "Rebuild Preview"
    bl_description = "Calculate torso physics from the original Action for the selected controls"
    bl_options = {'REGISTER', 'UNDO'}

    @classmethod
    def poll(cls, context):
        return context.mode == 'POSE'

    def execute(self, context):
        try:
            rebuild(context)
        except ValueError as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        return {'FINISHED'}


class POSE_OT_armature_preview_switch(bpy.types.Operator):
    bl_idname = "pose.armature_preview_switch"
    bl_label = "Compare Torso Motion"
    bl_options = {'UNDO'}
    display: EnumProperty(items=[('SOURCE', "Original", ""), ('RESULT', "Physics", "")])

    @classmethod
    def poll(cls, context):
        return context.object and context.object.type == 'ARMATURE' and context.object.armature_preview.result

    def execute(self, context):
        obj = context.object
        settings = obj.armature_preview
        source = self.display == 'SOURCE'
        action = settings.source if source else settings.result
        if not action or not obj.animation_data:
            return {'CANCELLED'}
        leaving_preview = obj.animation_data.action == settings.result
        try:
            assign_action(obj, action, settings.slot_id)
        except ValueError as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        if source and leaving_preview:
            restore_values(obj, stored_values(settings))
        scene = context.scene
        scene.frame_set(scene.frame_current, subframe=scene.frame_subframe)
        return {'FINISHED'}


class VIEW3D_PT_armature_preview(bpy.types.Panel):
    bl_label = "Armature Physics Preview"
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'UI'
    bl_category = "Armature Physics"

    @classmethod
    def poll(cls, context):
        return context.object and context.object.type == 'ARMATURE'

    def draw(self, context):
        layout = self.layout
        obj = context.object
        settings = obj.armature_preview
        mapping = obj.data.armature_preview_map
        layout.prop(settings, "show_map", emboss=False,
                    icon='TRIA_DOWN' if settings.show_map else 'TRIA_RIGHT')
        if settings.show_map:
            for role in ROLES:
                layout.prop_search(mapping, role, obj.data, "bones")
            for control in ("pelvis_control", "chest_control"):
                layout.prop_search(mapping, control, obj.data, "bones")
        row = layout.row(align=True)
        row.prop(settings, "start")
        row.prop(settings, "end")
        layout.prop(settings, "strength")
        layout.operator("pose.armature_preview_rebuild", icon='FILE_REFRESH')
        if settings.result:
            active = obj.animation_data.action if obj.animation_data else None
            row = layout.row(align=True)
            for mode, label, action in [('SOURCE', "Original", settings.source), ('RESULT', "Physics", settings.result)]:
                row.operator("pose.armature_preview_switch", text=label, depress=(active == action)).display = mode


CLASSES = (ArmaturePreviewMap, ArmaturePreviewRestValue, ArmaturePreviewSettings,
           POSE_OT_armature_preview_rebuild, POSE_OT_armature_preview_switch, VIEW3D_PT_armature_preview)


def show_demo_controls():
    # Panel categories become available after the first window draw. Only adjust the packaged demo.
    scene = bpy.context.scene
    if not scene or not scene.get("armature_preview_demo") or not bpy.context.window_manager.windows:
        return None
    window = bpy.context.window_manager.windows[0]
    for area in window.screen.areas:
        if area.type == 'VIEW_3D':
            region = next((r for r in area.regions if r.type == 'UI'), None)
            if region and area.spaces.active.show_region_ui:
                try:
                    region.active_panel_category = 'Armature Physics'
                except (TypeError, RuntimeError):
                    return None
        elif area.type == 'DOPESHEET_EDITOR' and area.ui_type == 'TIMELINE':
            region = next(r for r in area.regions if r.type == 'WINDOW')
            with bpy.context.temp_override(window=window, area=area, region=region):
                bpy.ops.action.view_all()
    return None


@persistent
def demo_loaded(_unused):
    if not bpy.app.background and not bpy.app.timers.is_registered(show_demo_controls):
        bpy.app.timers.register(show_demo_controls, first_interval=0.5)


def register():
    for cls in CLASSES:
        bpy.utils.register_class(cls)
    bpy.types.Armature.armature_preview_map = PointerProperty(type=ArmaturePreviewMap)
    bpy.types.Object.armature_preview = PointerProperty(type=ArmaturePreviewSettings)
    bpy.app.handlers.load_post.append(demo_loaded)


def unregister():
    bpy.app.handlers.load_post.remove(demo_loaded)
    if bpy.app.timers.is_registered(show_demo_controls):
        bpy.app.timers.unregister(show_demo_controls)
    del bpy.types.Object.armature_preview
    del bpy.types.Armature.armature_preview_map
    for cls in reversed(CLASSES):
        bpy.utils.unregister_class(cls)
