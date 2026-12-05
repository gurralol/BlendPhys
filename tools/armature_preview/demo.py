# SPDX-License-Identifier: GPL-2.0-or-later
"""Generate the bundled torso, jump and dance previews."""

import filecmp
import math
import shutil
import sys
from pathlib import Path
from tempfile import NamedTemporaryFile

import bpy
from mathutils import Euler, Quaternion, Vector


def create_rig(alternate=False, name="Torso Turn"):
    scene = bpy.context.scene
    armature = bpy.data.armatures.new("Humanoid")
    rig = bpy.data.objects.new(name, armature)
    scene.collection.objects.link(rig)
    bpy.context.view_layer.objects.active = rig
    rig.select_set(True)
    bpy.ops.object.mode_set(mode='EDIT')
    names = {}
    scale = (.79, 1.12, 1.22) if alternate else (1, 1, 1)

    def bone(role, head, tail, parent=None):
        name = f"Joint {len(names) + 1:02d}" if alternate else role.replace("_", " ").title()
        item = armature.edit_bones.new(name)
        item.head = [v * s for v, s in zip(head, scale)]
        item.tail = [v * s for v, s in zip(tail, scale)]
        if parent:
            item.parent = armature.edit_bones[names[parent]]
            item.use_connect = (item.head - item.parent.tail).length < 1e-5
        names[role] = item.name

    bone("pelvis", (0, 0, .91), (0, 0, 1.13))
    if alternate:
        bone("spine", (0, 0, 1.13), (0, 0, 1.27), "pelvis")
    bone("chest", (0, 0, 1.27 if alternate else 1.13), (0, 0, 1.53), "spine" if alternate else "pelvis")
    bone("head", (0, 0, 1.55), (0, -.01, 1.8), "chest")
    for side, sign in [('l', 1), ('r', -1)]:
        def limb(role, head, tail, parent):
            bone(role + "_" + side, (sign * head[0], *head[1:]), (sign * tail[0], *tail[1:]), parent)
        limb("upper_arm", (.205, 0, 1.46), (.35, -.035, 1.20), "chest")
        limb("forearm", (.35, -.035, 1.20), (.40, -.20, 1.05), "upper_arm_" + side)
        limb("hand", (.40, -.20, 1.05), (.41, -.27, .96), "forearm_" + side)
        limb("thigh", (.105, 0, .935), (.13, -.025, .49), "pelvis")
        limb("shin", (.13, -.025, .49), (.15, 0, .09), "thigh_" + side)
        limb("foot", (.15, 0, .09), (.15, -.19, .06), "shin_" + side)
    bpy.ops.object.mode_set(mode='OBJECT')
    mapping = armature.armature_preview_map
    for role, name in names.items():
        if role != "spine":
            setattr(mapping, role, name)
    scene.frame_start, scene.frame_end = 0, 24
    scene.render.fps = 24
    return rig, names


def key_torso_turn(rig, names):
    pelvis, chest, elbow = (rig.pose.bones[names[r]] for r in ("pelvis", "chest", "forearm_l"))
    for pb in (pelvis, chest, elbow):
        pb.rotation_mode = 'XYZ'
    # Turn and reach, then hold. Local Y is the torso's long axis.
    for frame, x, hip_turn, chest_turn, lean, bend in [
            (0, -.06, -22, -15, 4, 8), (9, .06, 30, 25, -9, 58), (24, .08, 34, 30, -6, 70)]:
        pelvis.location.x = x
        pelvis.rotation_euler.y = math.radians(hip_turn)
        chest.rotation_euler = (math.radians(lean), math.radians(chest_turn), 0)
        elbow.rotation_euler.x = math.radians(bend)
        pelvis.keyframe_insert("location", frame=frame, group=pelvis.name)
        for pb in (pelvis, chest, elbow):
            pb.keyframe_insert("rotation_euler", frame=frame, group=pb.name)
    rig.animation_data.action.name = "Turn and reach"
    bpy.context.scene.frame_set(0)


def make_mannequin(rig, names):
    # One skinned mesh, with separate tapered shells so joint motion reads in Solid view.
    dims = {"pelvis": (.18, .115), "chest": (.22, .13), "head": (.102, .103),
            "upper_arm": (.065, .065), "forearm": (.054, .05), "hand": (.054, .03),
            "thigh": (.092, .089), "shin": (.065, .06), "foot": (.064, .052)}
    colors = [("Porcelain", (.64, .77, .77, 1)), ("Petrol", (.055, .20, .22, 1)),
              ("Ochre", (.91, .40, .12, 1))]
    mesh = bpy.data.meshes.new("Segment shells")
    model = bpy.data.objects.new("Articulated mannequin", mesh)
    bpy.context.scene.collection.objects.link(model)
    verts, faces, materials, groups = [], [], [], {}
    for role, name in names.items():
        if role == "spine":
            continue
        part = role.rsplit("_", 1)[0] if role.endswith(("_l", "_r")) else role
        bone = rig.data.bones[name]
        width, depth = dims[part]
        base = len(verts)
        sides = 16
        rings = [(-.02, .38), (.09, .85), (.30, 1.0), (.72, .94), (.93, .73), (1.01, .30)]
        for along, radius in rings:
            for i in range(sides):
                angle = math.tau * i / sides
                v = Vector((width * radius * math.cos(angle), bone.length * along,
                            depth * radius * math.sin(angle)))
                verts.append(bone.matrix_local @ v)
        material = 1 if part in {"pelvis", "hand", "foot"} else 0
        for row in range(len(rings) - 1):
            for i in range(sides):
                a = base + row * sides + i
                b = base + row * sides + (i + 1) % sides
                faces.append((a, a + sides, b + sides, b))
                face_material = material
                if part == "head" and row == 2 and 2 <= i <= 5:
                    face_material = 1
                if part == "chest" and (row == 3 or (row == 2 and i in (2, 3))):
                    face_material = 2
                if role == "forearm_l" and row == 1:
                    face_material = 2
                materials.append(face_material)
        faces.extend([tuple(base + i for i in range(sides)),
                      tuple(base + (len(rings) - 1) * sides + i for i in reversed(range(sides)))])
        materials.extend((material, material))
        groups[name] = list(range(base, len(verts)))
    mesh.from_pydata(verts, [], faces)
    mesh.update()
    for name, color in colors:
        mat = bpy.data.materials.new(name)
        mat.diffuse_color = color
        mesh.materials.append(mat)
    for poly, material in zip(mesh.polygons, materials):
        poly.material_index = material
        poly.use_smooth = True
    for name, indices in groups.items():
        model.vertex_groups.new(name=name).add(indices, 1, 'REPLACE')
    model.parent = rig
    model.modifiers.new("Pose", 'ARMATURE').object = rig
    return model


def select_torso(rig, names, roles=("pelvis", "chest")):
    bpy.context.view_layer.objects.active = rig
    if rig.mode != 'POSE':
        bpy.ops.object.mode_set(mode='POSE')
    selected = {names[r] for r in roles}
    for pb in rig.pose.bones:
        pb.select = pb.name in selected
    rig.data.bones.active = rig.data.bones[names[roles[-1]]]


TAKEOFF, LANDING = 14, 32
PAD_X = 1.0


def key_jump(rig, names, two_poses=False):
    scene = bpy.context.scene
    scene.frame_end = 52
    rig.rotation_euler.z = math.pi / 2  # The character faces the landing pad along world +X.
    # Absolute pitches in the sagittal plane, in degrees. The body coils, extends,
    # draws its knees up in flight, then absorbs the landing through the legs.
    # frame, chest, head, thighs, shins, upper arms, forearms
    poses = (
        (0, 4, 0, -4, 4, 0, -10),
        (4, 4, 0, -4, 4, 0, -10),
        (10, 34, 8, -60, 53, 47, 22),
        (TAKEOFF, 18, 1, 8, 24, -77, -101),
        (23, 24, 0, -54, 48, -42, -88),
        (LANDING, 6, -3, -23, -8, -58, -85),
        (37, 39, 12, -65, 53, 9, -23),
        (45, 12, 0, -20, 15, 17, -8),
        (50, 4, 0, -4, 4, 0, -10),
    )
    for frame, chest, head, thigh, shin, arm, forearm in poses:
        if two_poses and frame not in (TAKEOFF, LANDING):
            continue
        rotations = {"chest": chest, "head": head - chest}
        for side in ("l", "r"):
            rotations.update({f"thigh_{side}": thigh, f"shin_{side}": shin - thigh,
                              f"foot_{side}": -shin, f"upper_arm_{side}": arm - chest,
                              f"forearm_{side}": forearm - arm})
        for role, degrees in rotations.items():
            pb = rig.pose.bones[names[role]]
            axis = pb.bone.matrix_local.to_quaternion().inverted() @ Vector((1, 0, 0))
            pb.rotation_quaternion = Quaternion(axis, math.radians(degrees))
            pb.keyframe_insert("rotation_quaternion", frame=frame, group=pb.name)

    hip = rig.pose.bones[names["pelvis"]]
    ankle = rig.pose.bones[names["foot_l"]]
    # Place both ankles on the pads for the authored support poses.
    supported = {}
    ground_frames = (TAKEOFF, LANDING) if two_poses else (*range(TAKEOFF + 1), *range(LANDING, scene.frame_end + 1))
    for frame in ground_frames:
        scene.frame_set(frame)
        pad = -PAD_X if frame <= TAKEOFF else PAD_X
        supported[frame] = ankle.bone.head_local - ankle.head + Vector((0, -pad, 0))
    if not two_poses:
        seconds = (LANDING - TAKEOFF) * scene.render.fps_base / scene.render.fps
        for frame in range(TAKEOFF + 1, LANDING):
            t = (frame - TAKEOFF) / (LANDING - TAKEOFF)
            offset = supported[TAKEOFF].lerp(supported[LANDING], t)
            offset.z += 0.5 * abs(scene.gravity.z) * seconds**2 * t * (1 - t)
            supported[frame] = offset
    to_local = hip.bone.matrix_local.to_quaternion().inverted()
    for frame, offset in sorted(supported.items()):
        hip.location = to_local @ offset
        hip.keyframe_insert("location", frame=frame, group=hip.name)

    rig.animation_data.action.name = "Takeoff and landing" if two_poses else "Standing broad jump"
    if two_poses:
        scene.frame_start, scene.frame_end = TAKEOFF - 5, LANDING + 6
    for frame, label in ((TAKEOFF, "Takeoff"), ((TAKEOFF + LANDING) // 2, "Apex"), (LANDING, "Landing")):
        scene.timeline_markers.new(label, frame=frame)
    scene.frame_set(0)


def add_jump_pads(model):
    top = min(v.co.z for v in model.data.vertices)
    for x, name, color in ((-PAD_X, "Takeoff", (.065, .24, .26, 1)),
                           (PAD_X, "Landing", (.72, .29, .085, 1))):
        bpy.ops.mesh.primitive_cube_add(size=1, location=(x, 0, top - .095))
        pad = bpy.context.object
        pad.name = name + " pad"
        pad.dimensions = (1.15, .95, .19)
        bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
        bevel = pad.modifiers.new("Rounded edges", 'BEVEL')
        bevel.width, bevel.segments = .035, 3
        pad.modifiers.new("Surface normals", 'WEIGHTED_NORMAL')
        mat = bpy.data.materials.new(name)
        mat.diffuse_color = color
        pad.data.materials.append(mat)
        pad.select_set(False)


def dance_footwork(rig, names):
    # Independent foot targets keep the support leg planted during a simulated hip sway.
    bpy.ops.object.mode_set(mode='EDIT')
    for side in ('l', 'r'):
        foot = rig.data.edit_bones[names["foot_" + side]]
        target = rig.data.edit_bones.new("Step " + side.upper())
        target.head, target.tail, target.roll = foot.head.copy(), foot.tail.copy(), foot.roll
        target.use_deform = False
        knee = rig.data.edit_bones.new("Knee pole " + side.upper())
        knee.head = rig.data.edit_bones[names["shin_" + side]].head + Vector((.12 if side == 'l' else -.12, -.7, 0))
        knee.tail = knee.head + Vector((0, -.10, 0))
        knee.parent = rig.data.edit_bones[names["pelvis"]]
        knee.use_deform = False
    bpy.ops.object.mode_set(mode='OBJECT')
    # Swing windows, destination (x, y) and lift in metres. The other foot carries the weight.
    steps = {
        'l': [(3, 12, .43, -.04, .13), (36, 48, .19, 0, .13), (50, 59, .17, -.02, .17),
              (70, 81, .02, -.04, .14), (94, 106, .20, -.05, .32), (109, 120, .39, 0, .17),
              (132, 144, .20, 0, .15)],
        'r': [(14, 24, -.05, .03, .14), (26, 36, -.29, .02, .16), (60, 69, -.48, .05, .12),
              (82, 94, -.20, 0, .16), (121, 131, -.08, -.04, .18), (145, 153, -.20, 0, .10)]}
    for side, swings in steps.items():
        target = rig.pose.bones["Step " + side.upper()]
        foot = rig.pose.bones[names["foot_" + side]]
        ik = rig.pose.bones[names["shin_" + side]].constraints.new('IK')
        ik.target, ik.subtarget, ik.chain_count, ik.use_stretch = rig, target.name, 2, False
        ik.pole_target, ik.pole_subtarget, ik.pole_angle = rig, "Knee pole " + side.upper(), -math.pi / 2
        orient = foot.constraints.new('COPY_ROTATION')
        orient.target, orient.subtarget = rig, target.name
        orient.owner_space = orient.target_space = 'POSE'
        setattr(rig.data.armature_preview_map, "foot_" + side + "_control", target.name)
        rest = target.bone.head_local
        basis = target.bone.matrix_local.to_quaternion().inverted()
        position = Vector((.20 if side == 'l' else -.20, 0, rest.z))

        def place(frame, point):
            target.location = basis @ (point - rest)
            target.keyframe_insert("location", frame=frame, group=target.name)

        place(0, position)
        for start, end, x, y, lift in swings:
            destination = Vector((x, y, rest.z))
            place(start, position)
            place((start + end) / 2, position.lerp(destination, .5) + Vector((0, -.065, lift)))
            place(end, destination)
            position = destination
        place(156, position)


def key_dance(rig, names):
    # Arm directions in chest space, expressed as outward, forward, up.
    shapes = {
        'low': ((.30, -.10, -.90), (.24, .38, -.75)),
        'hip': ((.75, -.22, -.72), (-.60, .40, .15)),
        'guard': ((.58, .22, -.62), (-.38, .68, .69)),
        'cross': ((-.32, .72, -.19), (-.84, .10, .45)),
        'open': ((.95, .18, .04), (.95, .12, .18)),
        'high': ((.72, .12, .78), (.49, .08, .95)),
        'hook': ((.90, -.12, .22), (-.12, .40, .94)),
        'point': ((.17, .86, -.15), (-.08, .95, .18)),
    }
    # Frame, hip travel and sink, hip yaw, chest twist and lean, left and right arm shapes.
    poses = (
        (0, 0, .13, 0, 0, 0, 'low', 'low'), (6, -.09, .18, -8, 12, -9, 'guard', 'hip'),
        (12, .10, .11, 12, -18, 8, 'open', 'guard'), (18, .24, .19, 17, -34, 15, 'high', 'cross'),
        (24, .16, .12, -4, 25, -12, 'hook', 'open'), (30, .20, .17, -17, 40, -8, 'cross', 'high'),
        (36, -.01, .19, 10, -31, 16, 'open', 'hook'), (42, -.14, .12, 14, -38, -7, 'high', 'guard'),
        (48, -.07, .16, -8, 10, -6, 'guard', 'open'),
        (54, -.17, .10, -2, 0, 0, 'cross', 'cross'), (57, -.15, .12, 3, 5, 3, 'cross', 'cross'),
        (60, -.05, .17, 13, -12, 8, 'open', 'open'), (66, .05, .20, 22, -18, 11, 'point', 'hip'),
        (72, -.24, .12, -23, 18, -14, 'hip', 'open'), (78, -.33, .18, -12, 11, -9, 'guard', 'hook'),
        (84, -.10, .21, 21, -19, 13, 'open', 'hip'), (90, -.02, .12, 9, -11, 8, 'hook', 'point'),
        (96, -.13, .16, -16, 15, -12, 'guard', 'open'),
        (102, -.16, .10, -8, 19, -10, 'high', 'hook'), (108, -.02, .17, 7, -8, 4, 'low', 'low'),
        (114, -.11, .23, -18, 33, -10, 'cross', 'low'), (120, .10, .12, 19, -28, 17, 'open', 'cross'),
        (126, .22, .18, 25, -40, 14, 'high', 'open'), (132, .09, .14, -17, 31, -15, 'hook', 'high'),
        (138, -.01, .21, -24, 37, -12, 'open', 'hook'), (144, .06, .12, 10, -20, 7, 'high', 'high'),
        (150, .09, .17, 5, -8, 4, 'hook', 'guard'), (156, 0, .13, 0, 0, 0, 'low', 'low'),
    )
    previous = {}

    def rotate(role, rotation, frame):
        bone = rig.pose.bones[names[role]]
        axes = bone.bone.matrix_local.to_quaternion()
        local = axes.inverted() @ rotation @ axes
        if role in previous:
            local.make_compatible(previous[role])
        previous[role] = local
        bone.rotation_quaternion = local
        bone.keyframe_insert("rotation_quaternion", frame=frame, group=bone.name)

    hip = rig.pose.bones[names["pelvis"]]
    for frame, x, sink, yaw, twist, lean, left, right in poses:
        hip.location = hip.bone.matrix_local.to_quaternion().inverted() @ Vector((x, 0, -sink))
        hip.keyframe_insert("location", frame=frame, group=hip.name)
        for role, angles in (("pelvis", (3, .28 * lean, yaw)), ("chest", (8, lean, twist)),
                             ("head", (-6, -.6 * lean, -.62 * twist))):
            rotate(role, Euler(tuple(map(math.radians, angles))).to_quaternion(), frame)
        for side, sign, shape in (("l", 1, left), ("r", -1, right)):
            parent = Quaternion()
            for part, (out, forward, up) in zip(("upper_arm", "forearm"), shapes[shape]):
                role = part + "_" + side
                bone = rig.data.bones[names[role]]
                goal = parent.inverted() @ Vector((sign * out, -forward, up))
                swing = (bone.tail_local - bone.head_local).rotation_difference(goal)
                rotate(role, swing, frame)
                parent = parent @ swing
    dance_footwork(rig, names)
    action = rig.animation_data.action
    action.name = "Step Touch"
    rig.armature_preview.motion = 'SECTIONS'
    for label, body, start, end, strength in (
            ("Chest accents", 'CHEST', 12, 48, .80), ("Hip groove", 'PELVIS', 60, 96, .72),
            ("Final sweep", 'BOTH', 108, 144, .78)):
        section = action.armature_preview_sections.add()
        section.slot_handle = rig.animation_data.action_slot.handle
        section.name, section.body, section.start, section.end, section.strength = label, body, start, end, strength
    scene = bpy.context.scene
    scene.frame_start, scene.frame_end = 0, 156
    for frame, label in ((0, "Pickup"), (12, "Chest"), (48, "Cross · authored"), (60, "Pelvis"),
                         (96, "Knee lift · authored"), (108, "Pelvis + chest"), (144, "Finish · authored")):
        scene.timeline_markers.new(label, frame=frame)
    scene.frame_set(0)


def add_dance_floor(model):
    top = min(v.co.z for v in model.data.vertices)
    bpy.ops.mesh.primitive_cylinder_add(vertices=96, radius=1.22, depth=.08, location=(0, 0, top - .04))
    stage = bpy.context.object
    stage.name = "Dance floor"
    material = bpy.data.materials.new("Slate blue")
    material.diffuse_color = (.18, .29, .32, 1)
    stage.data.materials.append(material)
    bevel = stage.modifiers.new("Rounded edge", 'BEVEL')
    bevel.width, bevel.segments = .018, 3
    stage.modifiers.new("Surface normals", 'WEIGHTED_NORMAL')
    stage.select_set(False)


def create_fox():
    scene = bpy.context.scene
    data = bpy.data.armatures.new("Fox skeleton")
    rig = bpy.data.objects.new("Fox", data)
    scene.collection.objects.link(rig)
    bpy.context.view_layer.objects.active = rig
    rig.select_set(True)
    bpy.ops.object.mode_set(mode='EDIT')

    def joint(name, head, tail, parent=None):
        bone = data.edit_bones.new(name)
        bone.head, bone.tail = head, tail
        if parent:
            bone.parent = data.edit_bones[parent]

    joint("Trunk", (0, .28, .62), (0, -.34, .68))
    joint("Mask", (0, -.35, .71), (0, -.63, .82), "Trunk")
    joint("Brush", (0, .29, .64), (0, .63, .78), "Trunk")
    joint("Brush tip", (0, .63, .78), (0, .96, .85), "Brush")
    limbs = []
    for pair, y, bend in (("Front", -.27, .10), ("Rear", .25, -.13)):
        for side, x in (("L", .12), ("R", -.12)):
            label = f"{pair} {side}"
            upper, lower, paw = [label + " " + part for part in ("upper", "lower", "paw")]
            joint(upper, (x, y, .60), (x, y + bend, .32), "Trunk")
            joint(lower, (x, y + bend, .32), (x, y, .08), upper)
            joint(paw, (x, y, .08), (x, y - .12, .06), lower)
            limbs.append((upper, lower, paw))
    bpy.ops.object.mode_set(mode='OBJECT')
    mapping = data.armature_preview_map
    for upper, lower, paw in limbs:
        limb = mapping.supports.add()
        limb.upper, limb.lower, limb.tip = upper, lower, paw
    fur = bpy.data.materials.new("Copper")
    fur.diffuse_color = (.72, .19, .045, 1)
    dark = bpy.data.materials.new("Charcoal")
    dark.diffuse_color = (.07, .045, .045, 1)
    cream = bpy.data.materials.new("Cream")
    cream.diffuse_color = (.94, .79, .58, 1)

    def shell(name, bone, center, size, rotation, material):
        bpy.ops.mesh.primitive_uv_sphere_add(segments=16, ring_count=10, location=center)
        obj = bpy.context.object
        obj.rotation_mode = 'QUATERNION'
        obj.name, obj.scale, obj.rotation_quaternion = name, size, rotation
        obj.data.materials.append(material)
        for poly in obj.data.polygons:
            poly.use_smooth = True
        obj.parent = rig
        obj.vertex_groups.new(name=bone).add(range(len(obj.data.vertices)), 1, 'REPLACE')
        obj.modifiers.new("Skeleton", 'ARMATURE').object = rig
        obj.select_set(False)

    for bone in data.bones:
        length = bone.length
        radius = .045 if bone.name.endswith(("lower", "paw")) else .062
        width, depth = {"Trunk": (.20, .195), "Mask": (.145, .15), "Brush": (.09, .09),
                        "Brush tip": (.10, .10)}.get(bone.name, (radius, radius))
        mat = dark if bone.name.endswith(("lower", "paw")) else cream if bone.name == "Brush tip" else fur
        shell(bone.name, bone.name, (bone.head_local + bone.tail_local) / 2,
              (width, length * .64, depth), bone.matrix_local.to_quaternion(), mat)
    for sign in (-1, 1):
        shell("Ear", "Mask", (sign * .095, -.47, .93), (.048, .052, .10), Quaternion(), fur)
        shell("Eye", "Mask", (sign * .104, -.602, .846), (.025, .02, .024), Quaternion(), dark)
    shell("Muzzle", "Mask", (0, -.66, .791), (.085, .105, .062), Quaternion(), cream)
    shell("Nose", "Mask", (0, -.753, .80), (.033, .027, .026), Quaternion(), dark)
    bpy.ops.mesh.primitive_cube_add(size=1, location=(0, 0, -.025))
    stage = bpy.context.object
    stage.name, stage.dimensions = "Ground", (1.05, 2.45, .09)
    bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
    stone = bpy.data.materials.new("Slate")
    stone.diffuse_color = (.18, .27, .29, 1)
    stage.data.materials.append(stone)
    bevel = stage.modifiers.new("Rounded edge", 'BEVEL')
    bevel.width, bevel.segments = .02, 3
    stage.select_set(False)
    trunk = rig.pose.bones["Trunk"]
    for frame, y in ((12, .36), (26, -.36)):
        trunk.location = trunk.bone.matrix_local.to_quaternion().inverted() @ Vector((0, y, 0))
        trunk.keyframe_insert("location", frame=frame)
    for name in ("Brush", "Brush tip"):
        bone = rig.pose.bones[name]
        for frame, angle in ((0, 0), (12, -.3), (19, .5), (26, -.2), (40, 0)):
            bone.rotation_quaternion = Quaternion((1, 0, 0), angle)
            bone.keyframe_insert("rotation_quaternion", frame=frame)
    rig.select_set(True)
    select_torso(rig, {"body": "Trunk"}, ("body",))
    settings = rig.armature_preview
    settings.motion, settings.prepare_land = 'JUMP', True
    settings.preparation_frames, settings.recovery_frames = 10, 12
    scene.frame_start, scene.frame_end = 0, 40
    scene.render.fps = 24
    bpy.ops.pose.armature_preview_rebuild()
    scene.frame_set(19)
    for area in bpy.context.screen.areas:
        if area.type == 'VIEW_3D':
            area.spaces.active.overlay.show_relationship_lines = False


def save_demo(path, focus, distance, direction):
    bpy.context.scene["armature_preview_demo"] = True
    for area in bpy.context.screen.areas:
        if area.type == 'VIEW_3D':
            space = area.spaces.active
            space.region_3d.view_rotation = Vector(direction).to_track_quat('-Z', 'Y')
            space.region_3d.view_distance = distance
            space.region_3d.view_location = focus
            space.region_3d.view_perspective = 'ORTHO'
            space.shading.color_type = 'MATERIAL'
            space.overlay.show_extras = False
            space.overlay.show_cursor = False
            space.show_region_ui = True
    bpy.context.preferences.filepaths.file_preview_type = 'NONE'
    bpy.context.preferences.filepaths.save_version = 0
    bpy.ops.wm.save_as_mainfile(filepath=str(path), copy=True, compress=True)


def generate(package):
    config = Path(bpy.utils.user_resource('CONFIG')).resolve()
    if not config.is_relative_to(package / "portable"):
        raise RuntimeError(f"Expected isolated portable preferences, got {config}")
    turn, jump = package / "Torso Turn.blend", package / "Standing Jump.blend"
    ballistic = package / "Two Pose Jump.blend"
    grounded = package / "Grounded Jump.blend"
    dance = package / "Step Touch.blend"
    startup = config / "startup.blend"
    update_startup = not startup.exists() or any(
        p.exists() and filecmp.cmp(p, startup, shallow=False) for p in (turn, jump, ballistic, grounded, dance))
    bpy.ops.wm.read_factory_settings(use_empty=True)
    if not (config / "userpref.blend").exists():
        bpy.context.preferences.view.show_splash = False
        bpy.ops.wm.save_userpref()
    rig, names = create_rig()
    key_torso_turn(rig, names)
    make_mannequin(rig, names)
    select_torso(rig, names)
    bpy.ops.pose.armature_preview_rebuild()
    bpy.context.scene.frame_set(6)
    save_demo(turn, (0, 0, .94), 2.75, (-.30, 1, -.10))

    for path in (jump, ballistic, grounded):
        bpy.ops.wm.read_factory_settings(use_empty=True)
        two_poses = path != jump
        rig, names = create_rig(name={jump: "Broad Jumper", ballistic: "Two-Pose Jumper", grounded: "Grounded Jumper"}[path])
        key_jump(rig, names, two_poses=two_poses)
        add_jump_pads(make_mannequin(rig, names))
        rig.select_set(True)
        select_torso(rig, names, ("pelvis", "chest") if two_poses else ("chest",))
        preview = rig.armature_preview
        preview.motion = 'JUMP' if two_poses else 'FOLLOW'
        preview.start, preview.end = (TAKEOFF, LANDING) if two_poses else (0, bpy.context.scene.frame_end)
        preview.strength = .85
        if path == grounded:
            preview.prepare_land = True
            scene = bpy.context.scene
            scene.frame_start, scene.frame_end = 0, 52
            scene.timeline_markers.new("Prepare", frame=TAKEOFF - preview.preparation_frames)
            scene.timeline_markers.new("Recovered", frame=LANDING + preview.recovery_frames)
        bpy.ops.pose.armature_preview_rebuild()
        bpy.context.scene.frame_set(bpy.context.scene.frame_start)
        save_demo(path, (.30, 0, 1.20), 4.35, (-.22, 1, -.11))
    bpy.ops.wm.read_factory_settings(use_empty=True)
    rig, names = create_rig(name="Step Touch Dancer")
    key_dance(rig, names)
    add_dance_floor(make_mannequin(rig, names))
    rig.select_set(True)
    select_torso(rig, names)
    bpy.ops.pose.armature_preview_rebuild()
    bpy.context.scene.frame_set(18)
    save_demo(dance, (.13, 0, .91), 3.25, (-.28, 1, -.14))
    bpy.ops.wm.read_factory_settings(use_empty=True)
    create_fox()
    save_demo(package / "Fox Hop.blend", (0, 0, .67), 2.85, (-1, .32, -.18))
    if update_startup:
        with NamedTemporaryFile(dir=config, delete=False) as staged:
            staged_path = Path(staged.name)
        try:
            shutil.copyfile(dance, staged_path)
            staged_path.replace(startup)
        finally:
            staged_path.unlink(missing_ok=True)


if __name__ == "__main__":
    generate(Path(sys.argv[sys.argv.index("--") + 1]).resolve())
