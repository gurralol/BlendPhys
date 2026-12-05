# SPDX-License-Identifier: GPL-2.0-or-later
"""Ground contact baking for a jump. Positions and velocities at contact come from the flight."""

import math

from mathutils import Euler, Quaternion


def set_frame(scene, time):
    frame = math.floor(time)
    scene.frame_set(frame, subframe=time - frame)


def rotation_channel(bone):
    return {'QUATERNION': "rotation_quaternion", 'AXIS_ANGLE': "rotation_axis_angle"}.get(
        bone.rotation_mode, "rotation_euler")


def local_basis(bone, pose):
    parent = bone.parent
    space = dict(parent_matrix=parent.matrix, parent_matrix_local=parent.bone.matrix_local) if parent else {}
    return bone.bone.convert_local_to_pose(pose, bone.bone.matrix_local, invert=True, **space)


def location_key(rig, bone, delta):
    pose = bone.matrix.copy()
    pose.translation += rig.matrix_world.to_3x3().inverted() @ delta
    value = local_basis(bone, pose).translation
    for axis, locked in enumerate(bone.lock_location):
        if locked and abs(value[axis] - bone.location[axis]) > 1e-5:
            raise ValueError(f"Unlock {'XYZ'[axis]} Location on '{bone.name}' to reach the jump path")
    return value


def rotation_key(bone, pose, previous):
    rotation = local_basis(bone, pose).to_quaternion()
    if bone.rotation_mode == 'QUATERNION':
        rotation.make_compatible(Quaternion(previous))
        return tuple(rotation)
    if bone.rotation_mode == 'AXIS_ANGLE':
        rotation.make_compatible(Quaternion(previous[1:], previous[0]))
        axis, angle = rotation.to_axis_angle()
        return (angle, *axis)
    return tuple(rotation.to_euler(bone.rotation_mode, Euler(previous, bone.rotation_mode)))


def rotate_about_head(matrix, swing):
    pose = swing.to_matrix().to_4x4() @ matrix
    pose.translation = matrix.translation
    return pose


def perpendicular(direction, axis):
    return direction - direction.dot(axis) * axis


def knee_position(hip, knee, ankle, target, pole):
    upper, lower = (knee - hip).length, (ankle - knee).length
    reach = target - hip
    distance = reach.length
    tolerance = 1e-5 * (upper + lower)
    if (distance < 1e-7 or distance > upper + lower + tolerance or
            distance < abs(upper - lower) - tolerance):
        raise ValueError("ankle is outside the leg's reach")
    axis = reach / distance
    along = (upper * upper - lower * lower + distance * distance) / (2 * distance)
    bend = perpendicular(pole, axis)
    if bend.length < 1e-6:
        bend = axis.orthogonal()
    return hip + axis * along + bend.normalized() * math.sqrt(max(0, upper * upper - along * along))


def smoothstep(t):
    t = min(1.0, max(0.0, t))
    return t * t * (3 - 2 * t)


class GroundPhase:
    """One planted stance. Negative span runs the loading response backward from liftoff."""

    def __init__(self, context, obj, body_name, supports, offsets, pelvis_control, contact, span, velocity, gravity, fps):
        self.scene = context.scene
        self.graph = context.evaluated_depsgraph_get()
        self.obj = obj
        self.pelvis_name = body_name
        self.pelvis_control = pelvis_control
        self.label = "preparation" if span < 0 else "landing"
        self.legs = {name: chain for name, (chain, _) in supports.items()}
        self.ik_controls = {name: control for name, (_, control) in supports.items()}
        outer = contact + span
        first, last = sorted((outer, contact))
        # Eighth-frame probes resolve the rapid knee rotation near an extended contact pose.
        self.frames = [first + i / 8 for i in range(8 * abs(span))] + [last]
        self.targets = {side: [] for side in self.legs}
        self.poles = {}
        self.path = []
        if min(offsets.values()) != 0:
            raise ValueError(f"Keep at least one limb supporting the body at {self.label} contact")
        if max(offsets.values()) >= abs(span):
            raise ValueError(f"Each limb's offset must fit inside the {self.label} interval")

        rig = self.evaluated(contact)
        origin = self.hip(rig)
        anchors = {}
        leg_lengths = []
        for side, chain in self.legs.items():
            thigh, shin, foot = (rig.pose.bones[name] for name in chain)
            a, b, c = (rig.matrix_world @ pb.head for pb in (thigh, shin, foot))
            length = (a - b).length + (b - c).length
            if min((a - b).length, (b - c).length, (a - c).length) < 1e-6:
                raise ValueError(f"Check the mapped {side.upper()} leg length")
            leg_lengths.append(length)
            anchors[side] = rig.matrix_world @ foot.matrix
            axis = (c - a).normalized()
            bend = perpendicular(b - a, axis)
            if bend.length < .015 * length:
                bend = perpendicular(rig.matrix_world.to_3x3() @ (foot.tail - foot.head), axis)
            self.poles[side] = bend.normalized() if bend.length > 1e-6 else axis.orthogonal().normalized()

        duration = abs(span) / fps
        sign = 1 if span > 0 else -1
        limb_anchors = dict(anchors)
        for side, offset in offsets.items():
            if offset:
                rig = self.evaluated(contact + sign * offset)
                limb_anchors[side] = rig.matrix_world @ rig.pose.bones[self.legs[side][-1]].matrix
        length = min(leg_lengths)
        # Unit-mass critically damped support: x = v*t*exp(-omega*t). Scale stiffness
        # with leg length, available stance time and a comfortable fraction of leg travel.
        omega = max(2.1 * math.sqrt(gravity.length / length), 3.2 / duration,
                    velocity.length / (math.e * .38 * length))
        # Parallel support springs add stiffness. Carry displacement and velocity
        # continuously across each additional contact, running backward for takeoff.
        events = []
        x, speed, previous, frequency = 0.0, 1.0, 0.0, 0.0
        for offset in sorted(set(offsets.values())):
            t = offset / fps
            dt = t - previous
            slope = speed + frequency * x
            decay = math.exp(-frequency * dt)
            x, speed = (x + slope * dt) * decay, (speed - frequency * slope * dt) * decay
            count = sum(delay <= offset for delay in offsets.values())
            frequency = omega * math.sqrt(count / len(offsets))
            events.append((t, x, speed + frequency * x, frequency))
            previous = t
        rest = self.hip(self.evaluated(outer))
        rest_velocity = (self.hip(self.evaluated(outer + sign * .05)) - rest) * (sign * fps / .05)
        for frame in self.frames:
            rig = self.evaluated(frame)
            elapsed = abs(frame - contact) / fps
            u = min(1.0, elapsed / duration)
            baseline = origin.lerp(rest, smoothstep(u)) + rest_velocity * (span / fps * (u**3 - u**2))
            # Fade the last, small residual into the animator's outer pose at rest.
            release = smoothstep((u - .55) / .45)
            t, x, slope, frequency = next(event for event in reversed(events) if elapsed >= event[0])
            dt = elapsed - t
            response = sign * (x + slope * dt) * math.exp(-frequency * dt)
            self.path.append(baseline + velocity * (response * (1 - release)))
            for side, chain in self.legs.items():
                authored = rig.matrix_world @ rig.pose.bones[chain[2]].matrix
                offset = offsets[side] / fps
                if elapsed < offset:
                    progress = elapsed / offset
                    target = anchors[side].lerp(limb_anchors[side], smoothstep(progress))
                    target.translation -= gravity.normalized() * (.065 * length * math.sin(math.pi * progress)**2)
                else:
                    supported = (elapsed - offset) / (duration - offset)
                    target = limb_anchors[side].lerp(authored, smoothstep((supported - .55) / .45))
                self.targets[side].append(target)

    def evaluated(self, frame):
        set_frame(self.scene, frame)
        return self.obj.evaluated_get(self.graph)

    def hip(self, rig):
        return rig.matrix_world @ rig.pose.bones[self.pelvis_name].head

    def move_pelvis(self, write):
        values = []
        for frame, target in zip(self.frames, self.path):
            rig = self.evaluated(frame)
            bone = rig.pose.bones[self.pelvis_control.name]
            values.append(location_key(rig, bone, target - self.hip(rig)))
        write(self.pelvis_control, "location", self.frames[::2], values[::2], values[1::2])

    def fk_pose(self, rig, side, index, anchor):
        thigh, shin, foot = (rig.pose.bones[name] for name in self.legs[side])
        target = rig.matrix_world.inverted() @ anchor
        if index == 2:
            swing = target.to_quaternion() @ foot.matrix.to_quaternion().inverted()
            return rotate_about_head(foot.matrix, swing)
        if index == 1:
            swing = (foot.head - shin.head).rotation_difference(target.translation - shin.head)
            return rotate_about_head(shin.matrix, swing)
        pole = rig.matrix_world.to_3x3().inverted() @ self.poles[side]
        knee = knee_position(thigh.head, shin.head, foot.head, target.translation, pole)
        swing = (shin.head - thigh.head).rotation_difference(knee - thigh.head)
        return rotate_about_head(thigh.matrix, swing)

    def plant_feet(self, write):
        for side, chain in self.legs.items():
            control = self.ik_controls[side]
            if self.feet_match(side):
                continue  # An existing world-space IK target can already hold this foot.
            if control and not self.obj.pose.bones.get(control):
                raise ValueError(f"The {side.upper()} foot IK control '{control}' is missing")
            for index, name in enumerate([control] if control else chain):
                bone = self.obj.pose.bones[name]
                channel = rotation_channel(bone)
                if any(c.is_valid and not c.mute and c.influence for c in bone.constraints):
                    raise ValueError(f"Map a writable {side.upper()} foot IK control for constrained bone '{name}'")
                paths = {bone.path_from_id(channel)}
                if control:
                    paths.add(bone.path_from_id("location"))
                if any(fc.data_path in paths for fc in self.obj.animation_data.drivers):
                    raise ValueError(f"Map a writable {side.upper()} foot IK control for driven bone '{name}'")
                locations, rotations = [], []
                for frame, anchor in zip(self.frames, self.targets[side]):
                    rig = self.evaluated(frame)
                    pb = rig.pose.bones[name]
                    if control:
                        foot = rig.matrix_world @ rig.pose.bones[chain[2]].matrix
                        pose = rig.matrix_world.inverted() @ anchor @ foot.inverted() @ rig.matrix_world @ pb.matrix
                        locations.append(local_basis(pb, pose).translation)
                    else:
                        try:
                            pose = self.fk_pose(rig, side, index, anchor)
                        except ValueError as exc:
                            raise ValueError(f"{side.upper()} leg, {self.label}, frame {frame:g}: {exc}") from exc
                    authored = tuple(getattr(pb, channel))
                    value = rotation_key(pb, pose, rotations[-1] if rotations else authored)
                    # Preserve the animator's representation at both ends, including quaternion sign.
                    rotations.append(authored if frame in (self.frames[0], self.frames[-1]) else value)
                if control:
                    write(bone, "location", self.frames[::2], locations[::2], locations[1::2])
                write(bone, channel, self.frames[::2], rotations[::2], rotations[1::2])

    def verify_contacts(self):
        for side in self.legs:
            if not self.feet_match(side):
                raise ValueError(f"Cannot plant {side.upper()} foot during {self.label}. Check leg mapping and locks")

    def feet_match(self, side):
        foot = self.legs[side][2]
        for frame, target in zip(self.frames, self.targets[side]):
            rig = self.evaluated(frame)
            actual = rig.matrix_world @ rig.pose.bones[foot].matrix
            angle = actual.to_quaternion().rotation_difference(target.to_quaternion()).angle
            if (actual.translation - target.translation).length > .001 or min(angle, math.tau - angle) > .005:
                return False
        return True
