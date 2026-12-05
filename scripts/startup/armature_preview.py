# SPDX-License-Identifier: GPL-2.0-or-later
"""Author, preview and bake physics intervals on armature Actions."""

import math
import armature_balance
from dataclasses import dataclass

import bpy
from bpy.app.handlers import persistent
from bpy.props import (
    BoolProperty, CollectionProperty, EnumProperty, FloatProperty, IntProperty,
    PointerProperty, StringProperty,
)
from bpy_extras.anim_utils import action_get_channelbag_for_slot
from mathutils import Euler, Matrix, Quaternion, Vector
from armature_ground import GroundPhase, location_key, rotation_channel, set_frame, smoothstep


CENTRAL = ("pelvis", "chest", "head")
LIMB = ("upper_arm", "forearm", "hand", "thigh", "shin", "foot")
ROLES = (*CENTRAL, *(part + "_" + side for side in ("l", "r") for part in LIMB))


def role_label(role):
    if role in CENTRAL:
        return role.title()
    part, side = role.rsplit("_", 1)
    return ("Left " if side == "l" else "Right ") + part.replace("_", " ").title()


class ArmaturePreviewSupport(bpy.types.PropertyGroup):
    upper: StringProperty(name="Upper segment")
    lower: StringProperty(name="Lower segment")
    tip: StringProperty(name="Contact bone")
    ik: StringProperty(name="IK control (optional)")


class ArmaturePreviewMap(bpy.types.PropertyGroup):
    __annotations__ = {role: StringProperty(name=role_label(role)) for role in ROLES}
    humanoid: BoolProperty(name="Use Humanoid Map",
                           get=lambda self: self.get("use_humanoid", any(getattr(self, r) for r in ROLES)),
                           set=lambda self, value: self.__setitem__("use_humanoid", bool(value)))
    supports: CollectionProperty(type=ArmaturePreviewSupport)
    pelvis_control: StringProperty(name="Pelvis FK control", description="Leave empty to use the pelvis")
    chest_control: StringProperty(name="Chest FK control", description="Leave empty to use the chest")
    foot_l_control: StringProperty(name="Left foot IK control", description="Optional keyed IK target for ground contact")
    foot_r_control: StringProperty(name="Right foot IK control", description="Optional keyed IK target for ground contact")


class ArmaturePreviewRestValue(bpy.types.PropertyGroup):
    """Value to restore when returning to an Action that does not key this component."""
    bone: StringProperty()
    channel: StringProperty()
    index: IntProperty()
    value: FloatProperty()


def set_section_time(section, field, value):
    whole = math.floor(value)
    setattr(section, field, whole)
    section[field + "_fraction"] = value - whole


class ArmaturePoseAnchor(bpy.types.PropertyGroup):
    frame: FloatProperty(name="Pose frame")


class ArmaturePreviewSection(bpy.types.PropertyGroup):
    anchors: CollectionProperty(type=ArmaturePoseAnchor)
    slot_handle: IntProperty()
    enabled: BoolProperty(name="Enabled", default=True, description="Include this section on the next rebuild")
    expanded: BoolProperty()
    body: EnumProperty(name="Controls", items=[
        ('CHEST', "Chest", ""), ('PELVIS', "Pelvis", ""), ('BOTH', "Pelvis + Chest", ""),
        ('BONE', "Named bone", "Apply follow-through to this keyed bone"),
    ])
    target: StringProperty(name="Bone")
    start: IntProperty(name="Start", default=0, min=-1048574, max=1048574)
    end: IntProperty(name="End", default=24, min=-1048574, max=1048574)
    strength: FloatProperty(name="Strength", default=.7, min=0, max=1, subtype='FACTOR')
    start_time: FloatProperty(name="Start", min=-1048574, max=1048574,
                              get=lambda s: s.start + s.get("start_fraction", 0.0),
                              set=lambda s, v: set_section_time(s, "start", v))
    end_time: FloatProperty(name="End", min=-1048574, max=1048574,
                            get=lambda s: s.end + s.get("end_fraction", 0.0),
                            set=lambda s, v: set_section_time(s, "end", v))


class ArmatureContactTiming(bpy.types.PropertyGroup):
    early: IntProperty(name="Release early", description="Frames before body takeoff", min=0, max=240)
    late: IntProperty(name="Plant late", description="Frames after body touchdown", min=0, max=240)


class ArmaturePreviewSettings(bpy.types.PropertyGroup):
    contact_timing: CollectionProperty(type=ArmatureContactTiming)
    motion: EnumProperty(name="Motion", items=[
        ('FOLLOW', "Follow-Through", "Add weight to selected keyed controls"),
        ('JUMP', "Ballistic Jump", "Move the selected body control between two poses under scene gravity"),
        ('SECTIONS', "Follow-Through Sections", "Apply timed control settings from the source Action"),
        ('BALANCE', "Live Foot Balance", "Anticipate a keyed foot lift over a pinned support foot"),
        ('BODY_BALANCE', "Auto Balance Pose", "Keep the current center of mass over the stance as you pose the rig"),
    ], default='FOLLOW')
    balance_hip: StringProperty(name='Pelvis control')
    balance_chest: StringProperty(name='Chest control')
    balance_head: StringProperty(name='Head control')
    balance_share: BoolProperty(name='Share with Knees and Arms', description='Plant both feet and share the hip-drag response through the spine, leg IK and hand IK')
    balance_hand_l: StringProperty(name='Left hand IK')
    balance_hand_r: StringProperty(name='Right hand IK')
    balance_pin: StringProperty(name='Pinned foot IK')
    balance_lift: StringProperty(name='Lifting foot IK')
    balance_lead: IntProperty(name='Anticipation frames', default=10, min=1, max=120)
    balance_anchor: PointerProperty(type=bpy.types.Object)
    balance_offset: PointerProperty(type=bpy.types.Object)
    balance_error: StringProperty()
    flight_from_keys: BoolProperty(name="Use Two Pose Keys", default=True,
                                   description="Use two selected key times on the jump control, or its only two keys")
    prepare_land: BoolProperty(name="Prepare and Land",
                               description="Use the mapped support limbs to push off and absorb the landing")
    preparation_frames: IntProperty(name="Preparation", description="Grounded frames before takeoff",
                                    default=12, min=0, max=240)
    recovery_frames: IntProperty(name="Recovery", description="Grounded frames after landing",
                                 default=16, min=0, max=240)
    start: IntProperty(name="Start", default=0, min=-1048574, max=1048574)
    end: IntProperty(name="End", default=24, min=-1048574, max=1048574)
    strength: FloatProperty(name="Strength", default=0.7, min=0, max=1, subtype='FACTOR')
    source: PointerProperty(type=bpy.types.Action)
    result: PointerProperty(type=bpy.types.Action)
    slot_id: StringProperty()
    rest_values: CollectionProperty(type=ArmaturePreviewRestValue)


def mapped_controls(obj, selected, jump=False):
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
    return names, controls


def validate_controls(obj, controls, jump):
    for role, bone in controls:
        if any(c.is_valid and not c.mute and c.influence for c in bone.constraints):
            raise ValueError(f"'{bone.name}' is constrained. Choose its keyed FK control")
        channels = ("location",) if jump and role == "pelvis" else ("location", rotation_channel(bone))
        paths = {bone.path_from_id(channel) for channel in channels}
        if any(fc.data_path in paths for fc in obj.animation_data.drivers):
            raise ValueError(f"'{bone.name}' is driven. Choose its keyed FK control")
    controls.sort(key=lambda item: len(item[1].parent_recursive))


def support_chains(obj, names):
    mapping = obj.data.armature_preview_map
    if mapping.humanoid:
        return {s: ([names[k + "_" + s] for k in ("thigh", "shin", "foot")], getattr(mapping, "foot_" + s + "_control"))
                for s in ("l", "r")}
    chains = {}
    used = set()
    for support in mapping.supports:
        chain = [support.upper, support.lower, support.tip]
        if not all(obj.pose.bones.get(n) for n in chain):
            raise ValueError("Assign the upper segment, lower segment and contact bone for every support")
        if len(set(chain)) != 3 or used.intersection(chain):
            raise ValueError("Each support needs three distinct bones belonging to that limb")
        used.update(chain)
        chains[support.tip] = (chain, support.ik)
    if not chains:
        raise ValueError("Add a support limb in Armature Data → Armature Physics Setup to prepare and land")
    return chains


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
    if role == "bone":
        segment = obj.matrix_world @ control.bone.tail_local - origin
        return control_rest.to_quaternion().inverted() @ (segment * .5), max(segment.length_squared / 3, 1e-6)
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
        set_frame(context.scene, frame)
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


def section_weight(frame, start, end, strength):
    # Ease the physical offset into each authored boundary with zero slope.
    return strength * smoothstep(min(frame - start, end - frame) / ((end - start) * .5))


def section_tracks(sections, role, bone):
    """Solve each continuous span once. Overlapping settings use the strongest influence."""
    groups = []
    for section in sorted(sections, key=lambda s: s.start_time):
        if section.body == 'BONE':
            if section.target != bone.name:
                continue
        elif role == "bone" or section.body not in ('BOTH', role.upper()):
            continue
        if groups and section.start_time < groups[-1][1]:
            group = groups[-1]
            group[1] = max(group[1], section.end_time)
            group[2].append(section)
        else:
            groups.append([section.start_time, section.end_time, [section]])
    for start, end, group in groups:
        boundaries = {start, end}
        for section in group:
            if section.anchors:
                boundaries.update((section.start_time, section.end_time))
                boundaries.update(a.frame for a in section.anchors if section.start_time < a.frame < section.end_time)
        ordered = sorted(boundaries)
        for left, right in zip(ordered, ordered[1:]):
            steps = max(2, math.ceil(right - left))
            frames = [left + (right - left) * i / steps for i in range(steps)] + [right]
            spans = [(max(left, s.start_time), min(right, s.end_time), s.strength) for s in group
                     if s.start_time < right and left < s.end_time]
            weights = [max(section_weight(f, a, b, strength) for a, b, strength in spans) for f in frames]
            yield frames, weights


def solve(track, dt, lever, moment, weights, translate):
    """Track supported animation with a damped linear/angular spring in world space."""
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
            # The keyed pose already supports the segment's weight. Only acceleration
            # of its pivot supplies an additional inertial load for follow-through.
            torque = (rot @ lever).cross(-pivot_acceleration) / moment
            angular_velocity += (frequency**2 * error - 1.65 * frequency * angular_velocity + torque) * step
            rot = Quaternion(angular_velocity * step) @ rot
            rot.normalize()
            if translate:
                velocity += (frequency**2 * (goal - pos) - 1.65 * frequency * velocity) * step
                pos += velocity * step
        blend = weights[i]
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


def write_channel(bag, bone, channel, frames, values, missing, midpoints=None):
    path = bone.path_from_id(channel)
    start, end = frames[0], frames[-1]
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
        keys = curve.keyframe_points
        # A new ballistic tangent faces inward. Keep the original extrapolation on
        # the outward side even if the source used linear or constant interpolation.
        left_value = right_value = None
        if midpoints is not None and keys and curve.extrapolation == 'LINEAR':
            if start <= keys[0].co.x:
                left_value = curve.evaluate(start - 1)
            if end >= keys[-1].co.x:
                right_value = curve.evaluate(end + 1)
        split_preview_boundaries(curve, start, end)
        for j in reversed(range(len(keys))):
            if start < keys[j].co.x < end:
                keys.remove(keys[j], fast=True)
        for frame, value in zip(frames, values):
            key = keys.insert(frame, value[index], options={'FAST'})
            if frame < end:
                key.interpolation = 'LINEAR' if midpoints is None else 'BEZIER'
        if midpoints is not None:
            # A quadratic through each interval's endpoints and midpoint. This represents
            # constant acceleration exactly between frames in a stationary control space.
            span = [k for k in keys if start <= k.co.x <= end]
            for left, right, middle in zip(span, span[1:], midpoints):
                third = (right.co.x - left.co.x) / 3
                left.handle_right_type = right.handle_left_type = 'FREE'
                left.handle_right = (left.co.x + third, (4 * middle[index] - right.co.y) / 3)
                right.handle_left = (right.co.x - third, (4 * middle[index] - left.co.y) / 3)
            if left_value is not None:
                keys[0].handle_left_type = 'FREE'
                keys[0].handle_left = (start - 1, left_value)
            if right_value is not None:
                keys[-1].interpolation = 'BEZIER'
                keys[-1].handle_right_type = 'FREE'
                keys[-1].handle_right = (end + 1, right_value)
        curve.update()


def flight_keys(bag, control):
    paths = {control.path_from_id(prop) for prop in ("location", rotation_channel(control), "scale")}
    times, selected = set(), set()
    for curve in bag.fcurves:
        if curve.data_path in paths:
            for key in curve.keyframe_points:
                times.add(key.co.x)
                if key.select_control_point:
                    selected.add(key.co.x)
    if len(times) == 2:
        return sorted(times)
    if len(selected) == 2:
        return sorted(selected)
    raise ValueError("Select two key times on the original jump control, or enter Takeoff and Landing frames")


def bake_flight(context, obj, control, pelvis_name, bag, frames, gravity, fps, missing):
    if control.bone.use_connect and control.parent:
        raise ValueError(f"'{control.name}' is connected to its parent; map a movable pelvis FK control")
    scene = context.scene
    graph = context.evaluated_depsgraph_get()
    start, end = frames[0], frames[-1]
    duration = (end - start) / fps

    def evaluated(frame):
        set_frame(scene, frame)
        return obj.evaluated_get(graph)

    def pelvis_position(rig):
        return rig.matrix_world @ rig.pose.bones[pelvis_name].head

    takeoff, landing = pelvis_position(evaluated(start)), pelvis_position(evaluated(end))

    def target(frame):
        t = (frame - start) / (end - start)
        return takeoff.lerp(landing, t) - gravity * (0.5 * duration**2 * t * (1 - t))

    def local_position(frame):
        rig = evaluated(frame)
        bone = rig.pose.bones[control.name]
        if frame in (start, end):
            return bone.location.copy()
        # Translate the anatomical pelvis even when the keyed control's pivot is elsewhere.
        return location_key(rig, bone, target(frame) - pelvis_position(rig))

    centers = [(left + right) * 0.5 for left, right in zip(frames, frames[1:])]
    probes = sorted([*frames, *centers])
    locations = [local_position(time) for time in probes]
    first, middle, last = locations[0], locations[len(probes) // 2], locations[-1]
    bow = 4 * (middle - first.lerp(last, .5))
    # A stationary control space needs just two Bézier keys per axis. A moving or
    # rotating parent can turn the same world parabola into a non-quadratic local path.
    for time, location in zip(probes, locations):
        t = (time - start) / (end - start)
        if (first.lerp(last, t) + bow * (t * (1 - t)) - location).length > 1e-6:
            midpoints = [local_position((a + b) * .5) for a, b in zip(probes, probes[1:])]
            write_channel(bag, control, "location", probes, locations, missing, midpoints)
            break
    else:
        write_channel(bag, control, "location", (start, end), (first, last), missing, [middle])
    obj.animation_data.action.update_tag()
    return [(time, target(time)) for time in probes]


def rebuild(context):
    obj = context.object
    settings = obj.armature_preview
    adt = obj.animation_data
    if not adt or not adt.action or not adt.action_slot:
        raise ValueError("Assign a keyed Action to the armature first")
    if (adt.use_tweak_mode or adt.action_blend_type != 'REPLACE' or adt.action_influence != 1
            or (adt.use_nla and any(not t.mute and t.strips for t in adt.nla_tracks))):
        raise ValueError("Preview requires a full-strength active Action; mute contributing NLA tracks")
    jump = settings.motion == 'JUMP'
    use_sections = settings.motion == 'SECTIONS'
    original, old_slot = adt.action, adt.action_slot.identifier
    from_preview = original == settings.result
    source = settings.source if from_preview else original
    if not source or len(source.layers) != 1 or len(source.layers[0].strips) != 1:
        raise ValueError("Preview needs an Action with one keyframe strip")
    handle = adt.action_slot.handle
    source_slot = next((slot for slot in source.slots if slot.handle == handle), None)
    if source_slot is None:
        raise ValueError("Choose an Action slot that also exists on the original")
    slot_id = source_slot.identifier
    mapping = obj.data.armature_preview_map
    targets = set()
    if use_sections:
        sections = [s for s in source.armature_preview_sections
                    if s.slot_handle == handle and s.enabled and s.strength > 0]
        for section in sections:
            if section.end_time <= section.start_time:
                raise ValueError(f"Choose a range with an in-between frame for '{section.name}'")
        targets = {s.target for s in sections if s.body == 'BONE'}
        selected = {getattr(mapping, role) for role in ("pelvis", "chest")
                    if any(s.body in ('BOTH', role.upper()) for s in sections)}
        if selected and not mapping.humanoid:
            raise ValueError("Choose Named Bone for generic sections or enable the humanoid map")
    else:
        selected = {b.name for b in obj.pose.bones if b.select}
    names, controls = {}, []
    if mapping.humanoid and (selected or not use_sections):
        names, controls = mapped_controls(obj, selected, jump)
    elif not use_sections:
        targets = selected
        if not targets or (jump and len(targets) != 1):
            raise ValueError("Select one movable jump control" if jump else "Select the keyed bones for follow-through")
    for target in sorted(targets):
        bone = obj.pose.bones.get(target)
        if not bone:
            raise ValueError(f"Choose an existing bone for the section targeting '{target}'")
        if all(pb != bone for _, pb in controls):
            controls.append(("pelvis" if jump else "bone", bone))
        if jump:
            names["pelvis"] = target
    validate_controls(obj, controls, jump)
    pelvis_control = next((bone for role, bone in controls if role == "pelvis"), None)
    if jump and pelvis_control is None:
        raise ValueError("Select the mapped pelvis or its FK control to build a ballistic jump")
    start, end = settings.start, settings.end
    if jump and settings.flight_from_keys:
        source_bag = action_get_channelbag_for_slot(source, source_slot)
        if not source_bag:
            raise ValueError("The original armature slot has no keyframes")
        start, end = flight_keys(source_bag, pelvis_control)
    segments = []
    if not use_sections:
        if end <= start or (not jump and end - start < 2):
            raise ValueError("Landing must follow takeoff" if jump else "Choose a range with an in-between frame")
        steps = math.ceil(end - start)
        frames = [start + i * (end - start) / steps for i in range(steps)] + [end]
        segments.append(frames)
    scene = context.scene
    frame, subframe = scene.frame_current, scene.frame_subframe
    old_preview = settings.result
    preview = None
    missing = []
    try:
        if from_preview:
            assign_action(obj, source, slot_id)
            restore_values(obj, stored_values(settings))
        set_frame(scene, frame + subframe if use_sections else start)
        preview = source.copy()
        preview.name = source.name + " · Physics"
        preview.use_fake_user = False
        assign_action(obj, preview, slot_id)
        bag = action_get_channelbag_for_slot(preview, adt.action_slot)
        if not bag:
            raise ValueError("The armature's Action slot has no keyframes")
        fps = scene.render.fps / scene.render.fps_base
        gravity = scene.gravity.copy() if scene.use_gravity else Vector((0, 0, 0))
        stances = []

        def write(bone, channel, times, values, midpoints=None):
            write_channel(bag, bone, channel, times, values, missing, midpoints)
            preview.update_tag()

        if jump:
            flight_path = bake_flight(context, obj, pelvis_control, names["pelvis"], bag, frames, gravity, fps, missing)
            if settings.prepare_land:
                duration = (end - start) / fps
                mean_velocity = (flight_path[-1][1] - flight_path[0][1]) / duration
                for contact, span in ((start, -settings.preparation_frames), (end, settings.recovery_frames)):
                    if span:
                        sign = -1 if span < 0 else 1
                        velocity = mean_velocity + gravity * (sign * duration * .5)
                        supports = support_chains(obj, names)
                        offsets = {}
                        for label, (chain, _) in supports.items():
                            timing = settings.contact_timing.get(chain[-1])
                            offsets[label] = (timing.early if span < 0 else timing.late) if timing else 0
                        stance = GroundPhase(context, obj, names["pelvis"], supports, offsets, pelvis_control,
                                             contact, span, velocity, gravity, fps)
                        stances.append(stance)
                for stance in stances:
                    stance.move_pelvis(write)
                    segments.append(stance.frames[::4])
                    flight_path.extend(zip(stance.frames, stance.path))
                segments.sort(key=lambda segment: segment[0])
        for role, bone in controls:
            if jump and role == "pelvis":
                continue
            if not use_sections and settings.strength == 0:
                continue
            rotation = rotation_channel(bone)
            paths = {bone.path_from_id(rotation), bone.path_from_id("location")}
            if not any(fc.data_path in paths for fc in bag.fcurves):
                raise ValueError(f"Key the control '{bone.name}' first")
            translate = role == "pelvis" and not bone.bone.use_connect
            if role == "bone" and not bone.parent:
                translate = any(fc.data_path == bone.path_from_id("location") for fc in bag.fcurves)
            if use_sections:
                tracks = section_tracks(sections, role, bone)
            else:
                tracks = ((s, [section_weight(i, 0, len(s) - 1, settings.strength) for i in range(len(s))])
                          for s in segments)
            baked_segments = []
            for segment, weights in tracks:
                set_frame(scene, segment[0])
                lever, moment = body_dimensions(obj, names, role, bone)
                dt = segment[1] - segment[0]
                track = samples(context, obj, bone, [segment[0] - dt, *segment])
                motion = solve(track, dt / fps, lever, moment, weights, translate)
                locations, rotations = local_keys(track, motion, bone)
                baked_segments.append((segment, locations, rotations))
            # Sample incoming velocity from the authored control at every anchor
            # before writing this control. Children still see their corrected parent.
            for segment, locations, rotations in baked_segments:
                if translate:
                    write(bone, "location", segment, locations)
                write(bone, rotation, segment, rotations)
        for stance in stances:
            stance.plant_feet(write)
        # A shared parent or IK control can affect both feet. Check the completed rig.
        for stance in stances:
            stance.verify_contacts()
        if jump:
            # Also check the final pose when another control or rig constraint affects the pelvis.
            graph = context.evaluated_depsgraph_get()
            for time, target in flight_path:
                set_frame(scene, time)
                rig = obj.evaluated_get(graph)
                position = rig.matrix_world @ rig.pose.bones[names["pelvis"]].head
                if (position - target).length > max(1e-4, 2e-6 * target.length):
                    raise ValueError(f"'{pelvis_control.name}' cannot place the mapped pelvis on the jump arc")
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
    bl_description = "Calculate the selected motion from the original Action"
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
    bl_label = "Compare Armature Motion"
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


def section_action(obj):
    adt = obj.animation_data
    settings = obj.armature_preview
    if not adt or not adt.action_slot:
        return None
    return settings.source if adt.action == settings.result else adt.action


class POSE_OT_armature_preview_section(bpy.types.Operator):
    bl_idname = "pose.armature_preview_section"
    bl_label = "Edit Physics Sections"
    bl_options = {'UNDO'}
    remove_index: IntProperty(default=-1)

    @classmethod
    def poll(cls, context):
        return context.mode == 'POSE' and section_action(context.object) is not None

    def execute(self, context):
        obj = context.object
        sections = section_action(obj).armature_preview_sections
        handle = obj.animation_data.action_slot.handle
        if self.remove_index >= 0:
            if self.remove_index >= len(sections) or sections[self.remove_index].slot_handle != handle:
                return {'CANCELLED'}
            sections.remove(self.remove_index)
        else:
            mapping = obj.data.armature_preview_map
            selected = {b.name for b in context.selected_pose_bones or ()}
            roles = [role for role in ("pelvis", "chest")
                     if {getattr(mapping, role), getattr(mapping, role + "_control")} & selected]
            section = sections.add()
            section.slot_handle = handle
            if not mapping.humanoid:
                section.body = 'BONE'
                section.target = context.active_pose_bone.name if context.active_pose_bone else ""
            elif roles:
                section.body = 'BOTH' if len(roles) == 2 else roles[0].upper()
            section.name = "Follow-through"
            section.start = context.scene.frame_current
            section.end = section.start + 24
            section.expanded = True
        return {'FINISHED'}


class POSE_OT_physics_between_keys(bpy.types.Operator):
    bl_idname = "pose.physics_between_keys"
    bl_label = "Physics Between Keys…"
    bl_description = "Apply follow-through between successive selected key times, preserving each selected pose"
    bl_options = {'UNDO'}
    strength: FloatProperty(name="Strength", default=.7, min=0, max=1, subtype='FACTOR')

    @classmethod
    def poll(cls, context):
        return (context.mode == 'POSE' and context.object and context.object.type == 'ARMATURE'
                and section_action(context.object) is not None)

    def selection(self, context):
        obj = context.object
        adt = obj.animation_data
        bones = [b for b in obj.pose.bones if b.select and not b.bone.hide]
        if not bones:
            raise ValueError("Select the pose controls to animate")
        bag = action_get_channelbag_for_slot(adt.action, adt.action_slot)
        paths = {b.path_from_id(channel) for b in bones for channel in ("location", rotation_channel(b), "scale")}
        space = context.space_data
        if space and space.type == 'DOPESHEET_EDITOR' and space.mode == 'ACTION' and context.active_action != adt.action:
            raise ValueError("Show the active armature Action in this editor")
        visible = None
        if space and space.type == 'GRAPH_EDITOR':
            if space.mode != 'FCURVES':
                raise ValueError("Switch the Graph Editor to F-Curves")
            visible = set(context.visible_fcurves)
        times = {key.co.x for fc in (bag.fcurves if bag else ())
                 if fc.data_path in paths and (visible is None or fc in visible)
                 for key in fc.keyframe_points if key.select_control_point}
        if len(times) < 2:
            raise ValueError("Select at least two different key times on the selected pose controls")
        return bones, sorted(times)

    def invoke(self, context, _event):
        try:
            bones, times = self.selection(context)
        except ValueError as exc:
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        self.interval_label = f"{times[0]:g}–{times[-1]:g}  ·  {len(times)} poses  ·  " + ", ".join(b.name for b in bones)
        return context.window_manager.invoke_props_dialog(self, title="Follow-through between keys",
                                                          confirm_text="Preview")

    def draw(self, _context):
        self.layout.label(text=self.interval_label)
        self.layout.prop(self, "strength")

    def execute(self, context):
        obj = context.object
        settings = obj.armature_preview
        source = section_action(obj)
        if not source.is_editable:
            self.report({'ERROR'}, "Make the Action local to store physics intervals")
            return {'CANCELLED'}
        sections = source.armature_preview_sections
        count, old_mode = len(sections), settings.motion
        try:
            bones, times = self.selection(context)
            start, end = times[0], times[-1]
            mapping = obj.data.armature_preview_map
            for bone in bones:
                section = sections.add()
                section.name = section.target = bone.name
                section.body = 'BONE'
                if mapping.humanoid:
                    for role in ("pelvis", "chest"):
                        if bone.name in {getattr(mapping, role), getattr(mapping, role + "_control")}:
                            section.body = role.upper()
                section.slot_handle = obj.animation_data.action_slot.handle
                section.start_time, section.end_time, section.strength = start, end, self.strength
                for frame in times[1:-1]:
                    section.anchors.add().frame = frame
            settings.motion = 'SECTIONS'
            rebuild(context)
        except Exception as exc:
            while len(sections) > count:
                sections.remove(len(sections) - 1)
            settings.motion = old_mode
            self.report({'ERROR'}, str(exc))
            return {'CANCELLED'}
        self.report({'INFO'}, f"Previewing frames {start:g}–{end:g}. Adjust in the Armature Physics sidebar")
        return {'FINISHED'}


class POSE_OT_bake_physics_action(bpy.types.Operator):
    bl_idname = "pose.bake_physics_action"
    bl_label = "Bake Editable Copy"
    bl_description = "Keep the displayed physics curves in a new editable Action and retain the original in this file"
    bl_options = {'UNDO'}

    @classmethod
    def poll(cls, context):
        obj = context.object
        return (context.mode == 'POSE' and obj.animation_data and obj.armature_preview.result
                and obj.animation_data.action == obj.armature_preview.result)

    def execute(self, context):
        obj = context.object
        settings = obj.armature_preview
        baked = settings.result.copy()
        baked.name = settings.source.name + " · Baked"
        baked.use_fake_user = False
        handle = obj.animation_data.action_slot.handle
        for i in reversed(range(len(baked.armature_preview_sections))):
            if baked.armature_preview_sections[i].slot_handle == handle:
                baked.armature_preview_sections.remove(i)
        assign_action(obj, baked, obj.animation_data.action_slot.identifier)
        if settings.source.library is None:
            settings.source.use_fake_user = True
        self.report({'INFO'}, f"Editing '{baked.name}'")
        return {'FINISHED'}


def draw_sections(layout, obj, frame):
    action = section_action(obj)
    if not action:
        layout.label(text="Assign a keyed Action first")
        return
    handle = obj.animation_data.action_slot.handle
    for i, section in enumerate(action.armature_preview_sections):
        if section.slot_handle != handle:
            continue
        box = layout.box()
        row = box.row(align=True)
        row.prop(section, "enabled", text="")
        row.prop(section, "expanded", text=section.name, emboss=False,
                 icon='TRIA_DOWN' if section.expanded else 'TRIA_RIGHT')
        row.label(text=f"{section.start_time:g}–{section.end_time:g}")
        if section.expanded:
            row = box.row(align=True)
            row.prop(section, "name", text="")
            row.operator("pose.armature_preview_section", text="", icon='X').remove_index = i
            if obj.data.armature_preview_map.humanoid or section.body != 'BONE':
                box.prop(section, "body")
            if section.body == 'BONE':
                box.prop_search(section, "target", obj.data, "bones")
            row = box.row(align=True)
            row.prop(section, "start_time")
            row.prop(section, "end_time")
            box.prop(section, "strength")
            if section.anchors:
                count = sum(section.start_time < a.frame < section.end_time for a in section.anchors)
                box.label(text=f"{count} interior poses preserved")
    layout.operator("pose.armature_preview_section", text="Add Section", icon='ADD')
    if obj.animation_data.action == obj.armature_preview.result:
        baked = obj.armature_preview.result.armature_preview_sections
        roles = [role.title() for role in ("pelvis", "chest")
                 if any(s.slot_handle == handle and s.enabled and s.strength > 0 and s.start_time < frame < s.end_time
                        and s.body in ('BOTH', role.upper()) for s in baked)]
        roles.extend(sorted({s.target for s in baked if s.body == 'BONE' and s.slot_handle == handle
                             and s.enabled and s.strength > 0 and s.start_time < frame < s.end_time}))
        layout.label(text=" + ".join(roles) if roles else "Authored motion", icon='TIME')


class DATA_PT_armature_physics_setup(bpy.types.Panel):
    bl_label = "Armature Physics Setup"
    bl_space_type = 'PROPERTIES'
    bl_region_type = 'WINDOW'
    bl_context = "data"
    bl_options = {'DEFAULT_CLOSED'}

    @classmethod
    def poll(cls, context):
        return context.armature is not None

    def draw(self, context):
        data = context.armature
        mapping = data.armature_preview_map
        layout = self.layout
        layout.prop(mapping, "humanoid")
        if mapping.humanoid:
            for role in (*ROLES, "pelvis_control", "chest_control", "foot_l_control", "foot_r_control"):
                layout.prop_search(mapping, role, data, "bones")
        else:
            for i, support in enumerate(mapping.supports):
                box = layout.box()
                row = box.row()
                row.label(text=support.tip or "Support limb")
                row.operator("pose.armature_preview_support", text="", icon='X').index = i
                for field in ("upper", "lower", "tip", "ik"):
                    box.prop_search(support, field, data, "bones")
            layout.operator("pose.armature_preview_support", text="Add Support Limb", icon='ADD')


class POSE_OT_balance_select_control(bpy.types.Operator):
    bl_idname = "pose.balance_select_control"
    bl_label = "Select Auto-Pose Control"
    bl_options = {'UNDO'}
    bone: StringProperty()

    def execute(self, context):
        rig = context.object
        if not rig or rig.mode != 'POSE' or rig.type != 'ARMATURE':
            return {'CANCELLED'}
        target = rig.pose.bones.get(self.bone)
        if not target:
            return {'CANCELLED'}
        for collection in target.bone.collections:
            while collection:
                collection.is_visible = True
                collection = collection.parent
        target.bone.hide = target.bone.hide_select = False
        for bone in rig.pose.bones:
            bone.select = bone == target
        rig.data.bones.active = target.bone
        return {'FINISHED'}


class POSE_OT_armature_live_balance(bpy.types.Operator):
    bl_idname = "pose.armature_live_balance"
    bl_label = "Toggle Live Foot Balance"
    bl_options = {'UNDO'}

    @classmethod
    def poll(cls, context):
        return context.object and context.object.type == 'ARMATURE' and context.mode == 'POSE'

    def execute(self, context):
        rig = context.object
        if rig.armature_preview.balance_offset:
            armature_balance.stop(rig)
        else:
            try:
                if rig.armature_preview.motion == 'BODY_BALANCE':
                    armature_balance.start_body(context, rig)
                else:
                    armature_balance.start(context, rig)
            except (ValueError, RuntimeError) as exc:
                self.report({'ERROR'}, str(exc))
                return {'CANCELLED'}
        context.view_layer.update()
        return {'FINISHED'}


class VIEW3D_PT_armature_preview(bpy.types.Panel):
    bl_label = "Armature Physics"
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'UI'
    bl_category = "Armature Physics"

    @classmethod
    def poll(cls, context):
        return context.mode == 'POSE'

    def draw(self, context):
        layout = self.layout
        obj = context.object
        settings = obj.armature_preview
        mapping = obj.data.armature_preview_map
        active_balance = bool(settings.balance_offset)
        choice = layout.row()
        choice.enabled = not active_balance
        choice.prop(settings, "motion")
        if settings.motion == 'BODY_BALANCE':
            if not active_balance:
                controls = layout.column()
                for field in ("balance_hip", "balance_chest", "balance_head"):
                    controls.prop_search(settings, field, obj.data, "bones")
                for field, label in (("balance_lift", "First foot IK"), ("balance_pin", "Second foot IK"),
                                     ("balance_hand_l", "Left hand IK"), ("balance_hand_r", "Right hand IK")):
                    controls.prop_search(settings, field, obj.data, "bones", text=label)
                controls.prop(settings, "balance_share")
            if active_balance:
                layout.label(text="Select a posing control")
                grid = layout.grid_flow(columns=2, align=True)
                for label, name in (("Pelvis", settings.balance_hip), ("Chest", settings.balance_chest),
                                    ("Head", settings.balance_head or mapping.head),
                                    ("Left hand", settings.balance_hand_l), ("Right hand", settings.balance_hand_r),
                                    (settings.balance_lift, settings.balance_lift), (settings.balance_pin, settings.balance_pin)):
                    if name in obj.pose.bones:
                        grid.operator("pose.balance_select_control", text=label,
                                      depress=obj.pose.bones[name].select).bone = name
            if settings.balance_error:
                layout.label(text=settings.balance_error, icon='ERROR')
            layout.operator("pose.armature_live_balance",
                            text="Stop Auto Balance" if active_balance else "Balance From Current Stance")
            return
        if settings.motion == 'BALANCE' or active_balance:
            controls = layout.column()
            controls.enabled = not active_balance
            for field in ("balance_hip", "balance_chest", "balance_pin", "balance_lift"):
                controls.prop_search(settings, field, obj.data, "bones")
            layout.prop(settings, "balance_lead")
            layout.prop(settings, "strength")
            if settings.balance_error:
                layout.label(text=settings.balance_error, icon='ERROR')
            if not active_balance:
                layout.label(text="Start with both feet on the ground.")
            layout.operator("pose.armature_live_balance",
                            text="Stop Live Balance" if active_balance else "Pin Foot and Start Live Balance")
            return
        jump = settings.motion == 'JUMP'
        use_sections = settings.motion == 'SECTIONS'
        if not mapping.humanoid and not use_sections:
            layout.label(text="Select one movable body control" if jump else "Select keyed bones in Pose Mode")
        if use_sections:
            draw_sections(layout, obj, context.scene.frame_current_final)
        if jump:
            layout.prop(settings, "flight_from_keys")
        if not use_sections and (not jump or not settings.flight_from_keys):
            row = layout.row(align=True)
            row.prop(settings, "start", text="Takeoff" if jump else "Start")
            row.prop(settings, "end", text="Landing" if jump else "End")
        if jump:
            layout.prop(settings, "prepare_land")
            if settings.prepare_land:
                row = layout.row(align=True)
                row.prop(settings, "preparation_frames")
                row.prop(settings, "recovery_frames")
                tips = ([mapping.foot_l, mapping.foot_r] if mapping.humanoid else [s.tip for s in mapping.supports])
                for tip in filter(None, tips):
                    timing = settings.contact_timing.get(tip)
                    if timing:
                        box = layout.box()
                        box.label(text=tip)
                        box.prop(timing, "early")
                        box.prop(timing, "late")
                if any(tip and not settings.contact_timing.get(tip) for tip in tips):
                    layout.operator("pose.armature_contact_timing", text="Set Per-Limb Timing")
                if not any(tips):
                    layout.label(text="Add limbs in Armature Data → Physics Setup")
        if settings.motion == 'FOLLOW' or (jump and any(b.name in {mapping.chest, mapping.chest_control}
                                                      for b in context.selected_pose_bones or ())):
            layout.prop(settings, "strength", text="Chest Strength" if jump else "Strength")
        layout.operator("pose.armature_preview_rebuild", icon='FILE_REFRESH')
        active = obj.animation_data.action if obj.animation_data else None
        if settings.result and active in (settings.source, settings.result):
            row = layout.row(align=True)
            for mode, label, action in [('SOURCE', "Original", settings.source), ('RESULT', "Physics", settings.result)]:
                row.operator("pose.armature_preview_switch", text=label, depress=(active == action)).display = mode
            if active == settings.result:
                layout.operator("pose.bake_physics_action", icon='ACTION')


class POSE_OT_armature_contact_timing(bpy.types.Operator):
    bl_idname = "pose.armature_contact_timing"
    bl_label = "Set Per-Limb Timing"
    bl_options = {'UNDO'}

    def execute(self, context):
        obj = context.object
        mapping = obj.data.armature_preview_map
        timings = obj.armature_preview.contact_timing
        tips = [mapping.foot_l, mapping.foot_r] if mapping.humanoid else [s.tip for s in mapping.supports]
        for tip in filter(None, tips):
            if timings.get(tip) is None:
                timings.add().name = tip
        return {'FINISHED'}


class POSE_OT_armature_preview_support(bpy.types.Operator):
    bl_idname = "pose.armature_preview_support"
    bl_label = "Edit Support Limbs"
    bl_options = {'UNDO'}
    index: IntProperty(default=-1)

    def execute(self, context):
        data = getattr(context, "armature", None) or context.object.data
        supports = data.armature_preview_map.supports
        if self.index < 0:
            supports.add()
        elif self.index < len(supports):
            supports.remove(self.index)
        return {'FINISHED'}


CLASSES = (ArmaturePreviewSupport, ArmaturePreviewMap, ArmaturePreviewRestValue, ArmaturePoseAnchor, ArmaturePreviewSection,
           ArmatureContactTiming, ArmaturePreviewSettings, POSE_OT_armature_contact_timing,
           POSE_OT_armature_preview_rebuild, POSE_OT_armature_preview_switch, POSE_OT_armature_preview_section,
           POSE_OT_physics_between_keys, POSE_OT_bake_physics_action, DATA_PT_armature_physics_setup,
           POSE_OT_balance_select_control, POSE_OT_armature_live_balance, VIEW3D_PT_armature_preview)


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
    bpy.types.Action.armature_preview_sections = CollectionProperty(type=ArmaturePreviewSection)
    bpy.app.timers.register(armature_balance.tick, first_interval=.25, persistent=True)
    bpy.app.timers.register(armature_balance.drag_tick, first_interval=.25, persistent=True)
    bpy.app.handlers.load_post.append(demo_loaded)


def unregister():
    if bpy.app.timers.is_registered(armature_balance.drag_tick):
        bpy.app.timers.unregister(armature_balance.drag_tick)
    if bpy.app.timers.is_registered(armature_balance.tick):
        bpy.app.timers.unregister(armature_balance.tick)
    bpy.app.handlers.load_post.remove(demo_loaded)
    if bpy.app.timers.is_registered(show_demo_controls):
        bpy.app.timers.unregister(show_demo_controls)
    del bpy.types.Object.armature_preview
    del bpy.types.Action.armature_preview_sections
    del bpy.types.Armature.armature_preview_map
    for cls in reversed(CLASSES):
        bpy.utils.unregister_class(cls)
