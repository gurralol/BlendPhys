# SPDX-License-Identifier: GPL-2.0-or-later
"""Interactive, keyed single-support balance for rigs with independent foot IK controls."""

import math

import bpy
from bpy_extras.anim_utils import action_get_channelbag_for_slot
from mathutils import Matrix, Quaternion, Vector


def lift_curves(rig):
    ad = rig.animation_data
    if not ad or not ad.action or not ad.action_slot:
        return ()
    bag = action_get_channelbag_for_slot(ad.action, ad.action_slot)
    if not bag:
        return ()
    path = rig.pose.bones[rig.armature_preview.balance_lift].path_from_id("location")
    return tuple(fc for fc in bag.fcurves if fc.data_path == path and not fc.mute)


def signature(curves):
    return tuple((fc.array_index, tuple((tuple(k.co), tuple(k.handle_left), tuple(k.handle_right),
                                        k.interpolation) for k in fc.keyframe_points)) for fc in curves)


def transfer_keys(curves, helper, lead):
    """Infer contact episodes from height above the user-captured two-foot stance."""
    keys = [k.co.x for fc in curves for k in fc.keyframe_points]
    if not keys:
        return [(0, 0)]
    lo, hi = math.floor(min(keys)), math.ceil(max(keys))
    if hi - lo > 20000:
        raise ValueError("Balance Preview supports lift tracks up to 20,000 frames")
    basis, rest = helper["vertical"], helper["rest"]
    scale = helper["lift_scale"]
    episodes = []
    start = None
    peak = 0
    for frame in range(lo, hi + 1):
        height = sum(basis[fc.array_index] * (fc.evaluate(frame) - rest[fc.array_index]) for fc in curves)
        if height > scale * .025:
            if start is None:
                start = frame
            peak = max(peak, min(1., height / scale))
        elif start is not None:
            episodes.append((start - 1, frame, peak))
            start, peak = None, 0
    if start is not None:
        episodes.append((start - 1, None, peak))
    if not episodes:
        return [(lo, 0)]
    # Combine overlapping preparations and recoveries without dipping between close lifts.
    weights = {}

    def merge(frame, value):
        weights[frame] = max(weights.get(frame, 0), value)

    for first, last, peak in episodes:
        for i in range(lead + 1):
            t = i / lead
            w = peak * t * t * (3 - 2 * t)
            merge(first - lead + i, w)
            if last is not None:
                merge(last + lead - i, w)
        for frame in range(first, (hi if last is None else last) + 1):
            merge(frame, peak)
    frames = sorted(weights)
    return [(f, weights[f]) for i, f in enumerate(frames)
            if i == 0 or i == len(frames) - 1 or
            weights[frames[i - 1]] != weights[f] or weights[frames[i + 1]] != weights[f] or
            frames[i + 1] != f + 1 or frames[i - 1] != f - 1]

def refresh(rig, force=False):
    s = rig.armature_preview
    helper = s.balance_offset
    if not helper or helper.get("balance_owner") != rig:
        return
    if not rig.pose.bones.get(s.balance_lift):
        raise ValueError("The lifting control was renamed. Stop and reselect it")
    curves = lift_curves(rig)
    stamp = (signature(curves), s.balance_lead, s.strength)
    if not force and _cache.get(helper.session_uid) == stamp:
        return
    keys = transfer_keys(curves, helper, s.balance_lead)
    delta, axis = Vector(helper["delta"]), Vector(helper["axis"])
    action = helper.animation_data.action if helper.animation_data else None
    if action:
        bag = action_get_channelbag_for_slot(action, helper.animation_data.action_slot)
        for fc in list(bag.fcurves):
            bag.fcurves.remove(fc)
    for frame, value in keys:
        w = value * s.strength
        helper.location = delta * w
        helper.rotation_quaternion = Quaternion(axis, helper["tilt"] * w)
        helper.keyframe_insert("location", frame=frame)
        helper.keyframe_insert("rotation_quaternion", frame=frame)
    bag = action_get_channelbag_for_slot(helper.animation_data.action, helper.animation_data.action_slot)
    for fc in bag.fcurves:
        for key in fc.keyframe_points:
            key.interpolation = 'LINEAR'
        fc.update()
    # Key insertion leaves the helper at the last sample until the timeline changes.
    # Evaluate its channels now so edits also appear on a stationary playhead.
    now = bpy.context.scene.frame_current_final
    for fc in bag.fcurves:
        getattr(helper, fc.data_path)[fc.array_index] = fc.evaluate(now)
    helper.animation_data.action.update_tag()
    helper.update_tag()
    _cache[helper.session_uid] = stamp


_cache = {}
_dragging = set()


def preview_pose(rig):
    """Layer the unkeyed change in foot height over the anticipated, keyed balance."""
    s = rig.armature_preview
    helper = s.balance_offset
    if not helper or helper.get("balance_owner") != rig:
        return
    lift = rig.pose.bones.get(s.balance_lift)
    if not lift or not helper.animation_data or not helper.animation_data.action:
        return
    frame = bpy.context.scene.frame_current_final
    rest = Vector(helper["rest"])
    vertical = Vector(helper["vertical"])
    keyed = rest.copy()
    for fc in lift_curves(rig):
        keyed[fc.array_index] = fc.evaluate(frame)
    scale = helper["lift_scale"]

    def fraction(location):
        return min(1., max(0., vertical.dot(location - rest) / scale))

    change = s.strength * (fraction(lift.location) - fraction(keyed))
    uid = helper.session_uid
    if abs(change) < 1e-5:
        if uid not in _dragging:
            return
        _dragging.discard(uid)
        # A confirmed key may have replaced the unkeyed pose since the last slow refresh.
        refresh(rig)
    else:
        _dragging.add(uid)

    bag = action_get_channelbag_for_slot(helper.animation_data.action, helper.animation_data.action_slot)
    if not bag:
        return
    delta = Vector(helper["delta"])
    axis = max(range(3), key=lambda i: abs(delta[i]))
    fc = bag.fcurves.find("location", index=axis)
    if not fc:
        return
    base = fc.evaluate(frame) / delta[axis]
    weight = min(s.strength, max(0., base + change))
    location = delta * weight
    rotation = Quaternion(Vector(helper["axis"]), helper["tilt"] * weight)
    if (helper.location - location).length_squared > 1e-14:
        helper.location = location
    if sum((a - b)**2 for a, b in zip(helper.rotation_quaternion, rotation)) > 1e-14:
        helper.rotation_quaternion = rotation


def drag_tick():
    rig = bpy.context.object
    if rig and rig.type == 'ARMATURE' and rig.mode == 'POSE' and rig.armature_preview.balance_offset:
        try:
            if rig.armature_preview.balance_offset.get("mass_bones"):
                update_body(rig)
            else:
                preview_pose(rig)
        except (RuntimeError, ValueError) as exc:
            if rig.armature_preview.balance_error != str(exc):
                rig.armature_preview.balance_error = str(exc)
        return 1 / 30
    return .25


def tick():
    for rig in bpy.context.scene.objects if bpy.context.scene else ():
        if rig.type == 'ARMATURE' and rig.armature_preview.balance_offset:
            try:
                if rig.armature_preview.balance_offset.get("mass_bones"):
                    continue
                refresh(rig)
                preview_pose(rig)
                if rig.armature_preview.balance_error:
                    rig.armature_preview.balance_error = ""
            except (ValueError, RuntimeError) as exc:
                if rig.armature_preview.balance_error != str(exc):
                    rig.armature_preview.balance_error = str(exc)
    return .25


def stop(rig):
    s = rig.armature_preview
    helper = s.balance_offset
    targets = [helper, s.balance_anchor]
    if helper and helper.get("balance_owner") == rig:
        targets.extend(helper.get(key) for key in ("hand_offset", "foot_pin_0", "foot_pin_1"))
    s.balance_offset = s.balance_anchor = None
    targets = [obj for obj in targets if obj and obj.get("balance_owner") == rig]
    for bone in rig.pose.bones:
        for constraint in list(bone.constraints):
            if getattr(constraint, "target", None) in targets:
                bone.constraints.remove(constraint)
    for obj in targets:
        _cache.pop(obj.session_uid, None)
        _dragging.discard(obj.session_uid)
        action = obj.animation_data.action if obj.animation_data else None
        bpy.data.objects.remove(obj, do_unlink=True)
        if action and not action.users:
            bpy.data.actions.remove(action)
    s.balance_error = ""


def start(context, rig):
    s = rig.armature_preview
    bones = [rig.pose.bones.get(getattr(s, "balance_" + field)) for field in ("hip", "chest", "pin", "lift")]
    if None in bones or len(set(b.name for b in bones)) != 4:
        raise ValueError("Choose four different controls for the pelvis, chest and feet")
    hip, chest, pin, lift = bones
    if any(hip in b.parent_recursive or chest in b.parent_recursive for b in (pin, lift)):
        raise ValueError("Choose independent foot IK targets outside the pelvis and chest chains")
    ad = rig.animation_data
    if ad and (ad.use_tweak_mode or (ad.use_nla and any(not t.mute and t.strips for t in ad.nla_tracks))):
        raise ValueError("Use a directly keyed Action for the balance preview")
    world = rig.matrix_world
    up = -context.scene.gravity.normalized() if context.scene.use_gravity and context.scene.gravity.length else Vector((0, 0, 1))
    stance = world @ pin.matrix
    pelvis = world @ hip.head
    horizontal = stance.translation - pelvis
    horizontal -= up * horizontal.dot(up)
    height = abs((pelvis - stance.translation).dot(up))
    if height < .0001 or horizontal.length < height * .005:
        raise ValueError("Start in a grounded stance with the pelvis between the feet")
    # Keep both legs within reach during transfer and counter-lean the torso toward the free leg.
    delta = horizontal - up * min(.025*height, horizontal.length*.12)
    axis = horizontal.normalized().cross(up).normalized()
    basis = rig.convert_space(pose_bone=lift, matrix=Matrix.Identity(4),
                              from_space='LOCAL', to_space='WORLD').to_3x3()
    def target(label, field):
        obj = bpy.data.objects.new(rig.name + " · " + label, None)
        context.scene.collection.objects.link(obj)
        setattr(s, field, obj)
        obj["balance_owner"] = rig
        obj.empty_display_size = .02 * height
        obj.hide_set(True)
        return obj
    def constrain(bone, kind, obj):
        c = bone.constraints.new(kind)
        c.name = "Live balance"
        c.target = obj
        c.target_space = c.owner_space = 'WORLD'
        return c
    try:
        anchor = target("Support pin", "balance_anchor")
        anchor.matrix_world = stance
        helper = target("Balance offset", "balance_offset")
        helper.rotation_mode = 'QUATERNION'
        helper["vertical"] = tuple(basis.col[i].dot(up) for i in range(3))
        helper["rest"] = tuple(lift.location)
        helper["lift_scale"] = .12 * height
        helper["delta"], helper["axis"] = tuple(delta), tuple(axis)
        helper["tilt"] = min(math.radians(9), .5 * math.atan2(horizontal.length, height))
        constrain(pin, 'COPY_LOCATION', anchor)
        constrain(pin, 'COPY_ROTATION', anchor)
        constrain(hip, 'COPY_LOCATION', helper).use_offset = True
        constrain(chest, 'COPY_ROTATION', helper).mix_mode = 'BEFORE'
        refresh(rig, True)
    except Exception:
        stop(rig)
        raise


def segment_weights(rig):
    from armature_preview import MASS, ROLES
    mapping = rig.data.armature_preview_map
    if mapping.humanoid:
        weights = {}
        for role in ROLES:
            name = getattr(mapping, role)
            if name not in rig.pose.bones or name in weights:
                raise ValueError("Complete the humanoid segment map or turn off Use Humanoid Map")
            weights[name] = MASS[role.rsplit("_", 1)[0] if role.endswith(("_l", "_r")) else role]
        return weights
    # Similar-shaped segments have volume proportional to the cube of their rest length.
    return {b.name: b.length**3 for b in rig.data.bones if b.use_deform and b.length > .0001}


def projected_center(rig, helper):
    bones = rig.pose.bones
    total = Vector((0, 0, 0))
    for name, weight in helper["mass_bones"].items():
        bone = bones.get(name)
        if not bone:
            raise ValueError("A mass segment was renamed. Stop and recapture the stance")
        total += (bone.head + bone.tail) * (.5 * weight)
    center = rig.matrix_world @ total
    return Vector((center.dot(Vector(helper["east"])), center.dot(Vector(helper["north"]))))


def apply_body_offset(helper, mode, amount):
    tangent = Vector(helper["east"]) * amount.x + Vector(helper["north"]) * amount.y
    if mode == "hip":
        helper.location = tangent
    else:
        hands = helper.get("hand_offset")
        if hands:
            # Reach into the counter-lean, with a small lowering of the pelvis that
            # flexes both IK legs against the captured foot transforms.
            height = helper["height"]
            reach = tangent * (.65 * height)
            max_reach = .18 * height
            if reach.length > max_reach:
                reach = reach.normalized() * max_reach
            hands.location = reach
            flex = min(.055, .15 * (math.hypot(amount.length, .01) - .01))
            helper.delta_location = -Vector(helper["up"]) * (height * flex)
        axis = Vector(helper["up"]).cross(tangent)
        helper.rotation_quaternion = Quaternion(axis.normalized(), tangent.length) if axis.length else Quaternion()


def update_body(rig):
    s = rig.armature_preview
    helper = s.balance_offset
    if helper.get("balance_owner") != rig:
        return
    hip, chest = rig.pose.bones.get(s.balance_hip), rig.pose.bones.get(s.balance_chest)
    if not hip or not chest:
        raise ValueError("A balance control was renamed. Stop and choose the controls again")
    # Hand back a selected foot to the animator. Capture its final world transform
    # before re-enabling the plant when they move on to another control.
    for index, name in enumerate((s.balance_lift, s.balance_pin)):
        pin = helper.get("foot_pin_" + str(index))
        foot = rig.pose.bones.get(name)
        if pin and foot:
            constraints = [c for c in foot.constraints if getattr(c, "target", None) == pin]
            if constraints and constraints[0].mute != foot.select:
                if not foot.select:
                    pin.matrix_world = rig.matrix_world @ foot.matrix
                for c in constraints:
                    c.mute = foot.select
    # A directly posed pelvis stays at the requested location. For other controls,
    # translate the pelvis without rotating their parent frame.
    if hip.select and chest.select:
        return
    mode = "chest" if hip.select else "hip"
    error = Vector(helper["goal"]) - projected_center(rig, helper)
    if error.length < .00025 * helper["height"]:
        return
    a, b, c, d = helper[mode + "_inverse"]
    correction = Vector((a * error.x + b * error.y, c * error.x + d * error.y))
    old = Vector(helper[mode + "_amount"])
    amount = old + correction * .75
    limit = .23 * helper["height"] if mode == "hip" else math.radians(35)
    if amount.length > limit:
        amount = amount.normalized() * limit
    if (amount - old).length > 1e-6 * limit:
        helper[mode + "_amount"] = tuple(amount)
        apply_body_offset(helper, mode, amount)


def setup_shared_stance(context, rig, helper):
    s = rig.armature_preview
    names = (s.balance_lift, s.balance_pin, s.balance_hand_l, s.balance_hand_r)
    if (len(set((*names, s.balance_hip, s.balance_chest))) != 6 or
            not all(rig.pose.bones.get(n) for n in names)):
        raise ValueError("Choose two foot IK controls and two hand IK controls, all distinct")

    def target(key, label):
        obj = bpy.data.objects.new(rig.name + " · " + label, None)
        helper[key] = obj
        obj["balance_owner"] = rig
        context.scene.collection.objects.link(obj)
        obj.hide_set(True)
        return obj

    hands = target("hand_offset", "Arm counterbalance")
    for index, name in enumerate(names):
        bone = rig.pose.bones[name]
        if index < 2:
            obj = target("foot_pin_" + str(index), "Plant " + name)
            obj.matrix_world = rig.matrix_world @ bone.matrix
        else:
            obj = hands
        kinds = ('COPY_LOCATION', 'COPY_ROTATION') if index < 2 else ('COPY_LOCATION',)
        for kind in kinds:
            constraint = bone.constraints.new(kind)
            constraint.name = "Shared standing balance"
            constraint.target = obj
            constraint.target_space = constraint.owner_space = 'WORLD'
            if kind == 'COPY_LOCATION':
                constraint.use_offset = index >= 2


def start_body(context, rig):
    s = rig.armature_preview
    hip, chest = (rig.pose.bones.get(n) for n in (s.balance_hip, s.balance_chest))
    if not hip or not chest or hip == chest:
        raise ValueError("Choose distinct movable pelvis and chest controls")
    weights = segment_weights(rig)
    if not weights:
        raise ValueError("Map the body segments or enable Deform on the mass-bearing bones")
    total = sum(weights.values())
    up = -context.scene.gravity.normalized() if context.scene.use_gravity and context.scene.gravity.length else Vector((0, 0, 1))
    east = up.orthogonal().normalized()
    helper = bpy.data.objects.new(rig.name + " · Pose balance", None)
    try:
        context.scene.collection.objects.link(helper)
        s.balance_offset = helper
        helper["balance_owner"] = rig
        helper.hide_set(True)
        helper.rotation_mode = 'QUATERNION'
        helper["mass_bones"] = {name: w / total for name, w in weights.items()}
        helper["east"], helper["north"], helper["up"] = tuple(east), tuple(up.cross(east)), tuple(up)
        heights = [(rig.matrix_world @ rig.pose.bones[n].head).dot(up) for n in weights]
        helper["height"] = max(.001, max(heights) - min(heights))
        if s.balance_share:
            setup_shared_stance(context, rig, helper)
        for bone, kind in ((hip, 'COPY_LOCATION'), (chest, 'COPY_ROTATION')):
            constraint = bone.constraints.new(kind)
            constraint.name = "Auto Balance Pose"
            constraint.target = helper
            constraint.target_space = constraint.owner_space = 'WORLD'
            if kind == 'COPY_LOCATION':
                constraint.use_offset = True
            else:
                constraint.mix_mode = 'BEFORE'
        context.view_layer.update()
        goal = projected_center(rig, helper)
        helper["goal"] = tuple(goal)
        # Measure how this rig's actual constraints and IK transmit a small correction.
        for mode, step in (("chest", .012), ("hip", .006 * helper["height"])):
            columns = []
            for direction in ((step, 0), (0, step)):
                apply_body_offset(helper, mode, Vector(direction))
                context.view_layer.update()
                columns.append((projected_center(rig, helper) - goal) / step)
            x, y = columns
            determinant = x.x * y.y - x.y * y.x
            if abs(determinant) < .0001 * x.length * y.length or abs(determinant) < 1e-12:
                raise ValueError("Choose a pelvis and chest control that can move the mapped body mass")
            helper[mode + "_inverse"] = (y.y / determinant, -y.x / determinant,
                                        -x.y / determinant, x.x / determinant)
            apply_body_offset(helper, mode, Vector((0., 0.)))
            context.view_layer.update()
        helper["hip_amount"] = helper["chest_amount"] = (0., 0.)
    except Exception:
        stop(rig)
        raise
