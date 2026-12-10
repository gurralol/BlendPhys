# SPDX-License-Identifier: GPL-2.0-or-later
"""Run with the staged BlendPhys-ArmaturePreview.exe --background --python-exit-code 1."""

import math
import runpy
import sys
from pathlib import Path

import bpy
from bpy_extras.anim_utils import action_get_channelbag_for_slot


demo = runpy.run_path(str(Path(__file__).resolve().parents[2] / "tools/armature_preview/demo.py"))
TOL = 1e-5


def difference(a, b):
    return max(abs(x - y) for row_a, row_b in zip(a, b) for x, y in zip(row_a, row_b))


def sample(rig, frames):
    result = {}
    for frame in frames:
        integer = math.floor(frame)
        bpy.context.scene.frame_set(integer, subframe=frame - integer)
        obj = rig.evaluated_get(bpy.context.evaluated_depsgraph_get())
        result[frame] = {pb.name: (pb.matrix.copy(), pb.matrix_basis.copy()) for pb in obj.pose.bones}
    return result


def compare_at(a, b, frames):
    for frame in frames:
        for name, (world, local) in a[frame].items():
            assert difference(world, b[frame][name][0]) < TOL, (frame, name, world, b[frame][name][0])
            assert difference(local, b[frame][name][1]) < TOL, (frame, name)


def curves_signature(rig):
    adt = rig.animation_data
    bag = action_get_channelbag_for_slot(adt.action, adt.action_slot)
    return [(f.data_path, f.array_index,
             [(tuple(k.co), k.interpolation, tuple(k.handle_left), tuple(k.handle_right)) for k in f.keyframe_points])
            for f in bag.fcurves]


def original():
    assert bpy.ops.pose.armature_preview_switch(display='SOURCE') == {'FINISHED'}


def physics():
    assert bpy.ops.pose.armature_preview_switch(display='RESULT') == {'FINISHED'}


def rebuild():
    assert bpy.ops.pose.armature_preview_rebuild() == {'FINISHED'}


def world_pelvis(rig, time):
    frame = math.floor(time)
    bpy.context.scene.frame_set(frame, subframe=time - frame)
    evaluated = rig.evaluated_get(bpy.context.evaluated_depsgraph_get())
    return evaluated.matrix_world @ evaluated.pose.bones[rig.data.armature_preview_map.pelvis].head


def check_ballistic_demo():
    rig, scene = bpy.context.object, bpy.context.scene
    settings = rig.armature_preview
    assert settings.motion == 'JUMP' and settings.flight_from_keys
    original()
    signature = curves_signature(rig)
    times = {co[0] for _, _, keys in signature for co, *_ in keys}
    assert times == {14, 32}, times
    start, end = sorted(times)
    endpoints = sample(rig, [9, 14, 32, 38])
    a, b = world_pelvis(rig, start), world_pelvis(rig, end)
    original_apex = world_pelvis(rig, 23)
    physics()
    bag = action_get_channelbag_for_slot(settings.result, rig.animation_data.action_slot)
    hip = rig.pose.bones[rig.data.armature_preview_map.pelvis]
    for axis in range(3):
        curve = bag.fcurves.find(hip.path_from_id("location"), index=axis)
        assert len(curve.keyframe_points) == 2 and curve.keyframe_points[0].interpolation == 'BEZIER'
    compare_at(endpoints, sample(rig, endpoints), endpoints)
    for frame in (14, 14.25, 16.75, 23, 25.125, 31.5, 32):
        t = (frame - start) / (end - start)
        expected = a.lerp(b, t)
        expected.z += .5 * 9.81 * (.75 ** 2) * t * (1 - t)
        assert (world_pelvis(rig, frame) - expected).length < 1e-5, frame
    assert abs(world_pelvis(rig, 23).z - original_apex.z - .68977) < .001
    rebuild()
    original()
    assert curves_signature(rig) == signature
    bag = action_get_channelbag_for_slot(settings.source, rig.animation_data.action_slot)
    for curve in bag.fcurves:
        if curve.data_path == hip.path_from_id("location"):
            curve.extrapolation = 'LINEAR'
            for key in curve.keyframe_points:
                key.interpolation = 'LINEAR'
            curve.update()
    before, after = world_pelvis(rig, 10), world_pelvis(rig, 36)
    rebuild()
    assert (world_pelvis(rig, 10) - before).length < TOL
    assert (world_pelvis(rig, 36) - after).length < TOL
    print("PASS two source poses, exact endpoints, 0.690 m gravity arc including subframes, rebuild and restore")


def check_ballistic_control():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    rig, names = demo["create_rig"](alternate=True)
    bpy.ops.object.mode_set(mode='EDIT')
    hip = rig.data.edit_bones[names["pelvis"]]
    root = rig.data.edit_bones.new("Moving base")
    root.head, root.tail = (0, 0, 0), (0, 0, .3)
    fk = rig.data.edit_bones.new("Hip FK")
    fk.head, fk.tail = (.25, -.1, .6), (.3, .05, .9)
    fk.parent = root
    hip.parent = fk
    bpy.ops.object.mode_set(mode='OBJECT')
    mapping = rig.data.armature_preview_map
    mapping.pelvis_control = "Hip FK"
    rig.data.bones["Hip FK"].use_local_location = False
    fk, root = rig.pose.bones["Hip FK"], rig.pose.bones["Moving base"]
    fk.rotation_mode = root.rotation_mode = 'XYZ'
    rig.scale = (1.3, .85, 1.15)
    start, end = 2.5, 17.5
    for frame, move in ((start, 0), (end, 1)):
        rig.location = (2 + move, -.5 * move, .3)
        rig.keyframe_insert("location", frame=frame)
        root.rotation_euler.z = .6 * move
        root.keyframe_insert("rotation_euler", frame=frame)
        fk.location = (.7 * move, -.4 * move, .35 * move)
        fk.rotation_euler.x = .5 * move
        fk.keyframe_insert("location", frame=frame)
        fk.keyframe_insert("rotation_euler", frame=frame)
    demo["select_torso"](rig, names, ("pelvis",))
    settings = rig.armature_preview
    settings.motion = 'JUMP'
    scene.gravity = (.7, -1.5, -7.5)
    scene.render.fps, scene.render.fps_base = 30, 1.25
    a, b = world_pelvis(rig, start), world_pelvis(rig, end)
    assert abs(a.z - b.z) > .1
    rebuild()
    duration = (end - start) / 24
    for frame in (start, 5.75, 10, 14.2, end):
        t = (frame - start) / (end - start)
        expected = a.lerp(b, t) - scene.gravity * (.5 * duration ** 2 * t * (1 - t))
        assert (world_pelvis(rig, frame) - expected).length < 2e-5, (frame, expected)

    original()
    # A missing vertical location curve must still acquire lift in the preview.
    # Retime the landing pose and have the next solve discover its new time.
    bag = action_get_channelbag_for_slot(settings.source, rig.animation_data.action_slot)
    for fc in bag.fcurves:
        for key in fc.keyframe_points:
            if key.co.x == end:
                key.co.x = 26.5
        fc.update()
    end = 26.5
    fk.location.z = .1
    bag.fcurves.remove(bag.fcurves.find(fk.path_from_id("location"), index=2))
    a, b = world_pelvis(rig, start), world_pelvis(rig, end)
    rebuild()
    expected = a.lerp(b, .5) - scene.gravity / 8  # 24 frames at 24 effective FPS.
    assert (world_pelvis(rig, 14.5) - expected).length < 2e-5
    original()
    assert abs(fk.location.z - .1) < TOL
    # Select a pair in a longer source clip. An unrelated later pose must survive the rebuild.
    scene.frame_set(39)
    fk.location.x += .3
    fk.keyframe_insert("location", index=0, frame=39)
    for fc in bag.fcurves:
        for key in fc.keyframe_points:
            key.select_control_point = key.co.x in (start, end)
    before, after = world_pelvis(rig, 1), world_pelvis(rig, 34.25)
    rebuild()
    assert (world_pelvis(rig, 1) - before).length < TOL
    assert (world_pelvis(rig, 34.25) - after).length < TOL
    original()
    # The manual range also works for a clip with more than two pose keys.
    settings.flight_from_keys, settings.start, settings.end = False, 4, 20
    scene.use_gravity = False
    a, b = world_pelvis(rig, 4), world_pelvis(rig, 20)
    rebuild()
    assert (world_pelvis(rig, 12) - a.lerp(b, .5)).length < 2e-5
    original()
    # An unachievable flight must leave the Action and the playhead intact.
    scene.use_gravity = True
    fk.lock_location = (True, True, True)
    scene.frame_set(9, subframe=.25)
    try:
        rebuild()
    except RuntimeError as exc:
        assert "Unlock" in str(exc)
    else:
        raise AssertionError("Expected locked location to prevent a ballistic jump")
    assert rig.animation_data.action == settings.source and scene.frame_current_final == 9.25
    print("PASS offset FK, moving parent, tilted gravity, retiming, fractional keys/FPS, manual range and locks")


def check_grounded_demo():
    rig, scene = bpy.context.object, bpy.context.scene
    settings, mapping = rig.armature_preview, rig.data.armature_preview_map
    start, end = (scene.timeline_markers[k].frame for k in ("Takeoff", "Landing"))
    ready, recovered = start - settings.preparation_frames, end + settings.recovery_frames
    assert settings.prepare_land and ready == 2 and recovered == 48
    original()
    signature = curves_signature(rig)
    assert {co[0] for _, _, keys in signature for co, *_ in keys} == {start, end}
    boundaries = [0, ready, start, end, recovered, 52]
    source = sample(rig, boundaries)
    a, b = world_pelvis(rig, start), world_pelvis(rig, end)
    physics()
    compare_at(source, sample(rig, boundaries), boundaries)
    fps = scene.render.fps / scene.render.fps_base
    duration = (end - start) / fps
    speed = (b - a) / duration
    depths, drift = [], 0
    for contact, outer, sign in ((start, ready, -1), (end, recovered, 1)):
        # A 1/100-frame difference samples either side of the contact tangent.
        center = world_pelvis(rig, contact)
        velocity = speed + scene.gravity * (sign * duration * .5)
        for dt in (-.01, .01):
            measured = (world_pelvis(rig, contact + dt) - center) * (fps / dt)
            assert (measured - velocity).length < .035, (contact, measured, velocity)
        deepest = 0
        feet = [mapping.foot_l, mapping.foot_r]
        for i in range(16 * abs(outer - contact) + 1):
            time = contact + sign * i / 16
            position = world_pelvis(rig, time)
            deepest = max(deepest, center.z - position.z)
            evaluated = rig.evaluated_get(bpy.context.evaluated_depsgraph_get())
            for name in feet:
                delta = difference(evaluated.pose.bones[name].matrix, source[contact][name][0])
                drift = max(drift, (evaluated.pose.bones[name].matrix.translation -
                                    source[contact][name][0].translation).length)
                assert delta < .002, (time, name, delta)
        assert .12 < deepest < .32, deepest
        depths.append(deepest)
    assert drift < .001, drift
    generated = sample(rig, [0, 7, 11, 14, 23, 32, 35, 44, 52])
    for time in (14.125, 19.75, 23, 30.625, 31.875):
        u = (time - start) / (end - start)
        expected = a.lerp(b, u) - scene.gravity * (.5 * duration ** 2 * u * (1 - u))
        assert (expected - world_pelvis(rig, time)).length < TOL
    rebuild()
    compare_at(generated, sample(rig, generated), generated)
    original()
    assert curves_signature(rig) == signature
    settings.preparation_frames = 0
    scene.gravity.z *= .5
    rebuild()
    assert (world_pelvis(rig, 10) - a).length < TOL
    softer_landing = max(b.z - world_pelvis(rig, f).z for f in range(end, recovered + 1))
    assert 0 < softer_landing < depths[1] - .015, softer_landing
    # A failed leg solve restores the last preview Action, including the playhead.
    saved = settings.result
    rig.pose.bones[mapping.shin_l].lock_rotation = (True,) * 3
    scene.frame_set(9, subframe=.25)
    try:
        rebuild()
    except RuntimeError as exc:
        assert "plant L foot" in str(exc)
    else:
        raise AssertionError("Expected the locked knee to prevent planting the foot")
    assert rig.animation_data.action == settings.result == saved and scene.frame_current_final == 9.25
    original()
    assert curves_signature(rig) == signature
    print(f"PASS two-pose preparation and landing, contact velocity, foot drift {1000 * drift:.3f} mm, "
          f"preload {depths[0]:.3f} m, impact {depths[1]:.3f} m, lower gravity {softer_landing:.3f} m")


def check_grounded_ik():
    from armature_ground import local_basis
    rig, scene = bpy.context.object, bpy.context.scene
    mapping = rig.data.armature_preview_map
    original()
    # Build a pelvis-parented target on the left. The right leg stays in FK.
    bpy.ops.object.mode_set(mode='EDIT')
    deform = rig.data.edit_bones[mapping.foot_l]
    control = rig.data.edit_bones.new("Sole IK")
    control.head, control.tail, control.roll = deform.head.copy(), deform.tail.copy(), deform.roll
    control.parent = rig.data.edit_bones[mapping.pelvis]
    bpy.ops.object.mode_set(mode='POSE')
    foot, shin = rig.pose.bones[mapping.foot_l], rig.pose.bones[mapping.shin_l]
    target = rig.pose.bones["Sole IK"]
    target.rotation_mode = 'XYZ'
    for time in (14, 32):
        scene.frame_set(time)
        target.matrix_basis = local_basis(target, foot.matrix.copy())
        target.keyframe_insert("location", frame=time)
        target.keyframe_insert("rotation_euler", frame=time)
    ik = shin.constraints.new('IK')
    ik.target, ik.subtarget, ik.chain_count, ik.use_stretch = rig, target.name, 2, False
    orient = foot.constraints.new('COPY_ROTATION')
    orient.target, orient.subtarget = rig, target.name
    orient.owner_space = orient.target_space = 'POSE'
    mapping.foot_l_control = target.name
    rig.data.bones.active = rig.data.bones[mapping.pelvis]
    rig.pose.bones[mapping.pelvis].select = True
    source = sample(rig, [2, 14, 32, 48])
    rebuild()
    generated = sample(rig, [2, 10, 14, 32, 35, 48])
    for time, contact in ((10, 14), (35, 32)):
        assert difference(generated[time][foot.name][0], source[contact][foot.name][0]) < .002
        assert difference(generated[time][target.name][1], source[contact][target.name][1]) > .05
        assert difference(generated[time][shin.name][1], source[contact][shin.name][1]) < TOL
    print("PASS ground contacts on a mixed IK/FK rig with a pelvis-parented foot target")


def check_grounded_guides():
    from mathutils import Quaternion
    rig, scene = bpy.context.object, bpy.context.scene
    settings, mapping = rig.armature_preview, rig.data.armature_preview_map
    original()
    hip, chest, arm = (rig.pose.bones[name] for name in (mapping.pelvis, mapping.chest, mapping.upper_arm_l))
    for frame, contact, offset in ((2, 14, -.04), (48, 32, .03)):
        scene.frame_set(contact)
        hip.location.x += offset
        hip.keyframe_insert("location", frame=frame)
        for bone, angle in ((chest, .1), (arm, .6)):
            bone.rotation_quaternion = bone.rotation_quaternion @ Quaternion((1, 0, 0), angle)
            bone.keyframe_insert("rotation_quaternion", frame=frame)
    settings.flight_from_keys = False
    source = sample(rig, [0, 2, 8, 14, 23, 32, 38, 48, 52])
    signature = curves_signature(rig)
    rebuild()
    result = sample(rig, source)
    compare_at(source, result, [0, 2, 14, 32, 48, 52])
    for time in result:
        assert difference(source[time][arm.name][1], result[time][arm.name][1]) < TOL
    assert difference(source[38][hip.name][0], result[38][hip.name][0]) > .05
    original()
    assert curves_signature(rig) == signature
    print("PASS optional ready and recovered poses, authored arm motion and source restoration")


def check_torso_demo():
    rig = bpy.context.object
    assert rig and rig.mode == 'POSE', "The standalone preview must open on the mapped demo"
    settings = rig.armature_preview
    assert settings.result and settings.source and settings.result != settings.source
    selected = {rig.data.armature_preview_map.pelvis, rig.data.armature_preview_map.chest}
    frames = range(25)
    original()
    signature = curves_signature(rig)
    authored = sample(rig, frames)
    physics()
    generated = sample(rig, frames)
    compare_at(authored, generated, [0, 24])
    chest = rig.data.armature_preview_map.chest
    peak = max(math.degrees(authored[i][chest][0].to_quaternion().rotation_difference(
        generated[i][chest][0].to_quaternion()).angle) for i in frames)
    assert 3 < peak < 100, peak
    for i in frames:
        for pb in rig.pose.bones:
            if pb.name not in selected:
                assert difference(authored[i][pb.name][1], generated[i][pb.name][1]) < TOL
            # Unit scale, and all connected joints still meet.
            if pb.bone.use_connect:
                parent = rig.pose.bones[pb.parent.name]
                p = generated[i][parent.name][0]
                end = p.translation + p.to_3x3().col[1] * parent.length
                assert (generated[i][pb.name][0].translation - end).length < TOL
    compare_at(generated, sample(rig, [17, 3, 24, 6]), [17, 3, 24, 6])
    bpy.context.scene.frame_set(9, subframe=.5)
    rebuild()
    assert bpy.context.scene.frame_current_final == 9.5
    compare_at(generated, sample(rig, frames), frames)
    original()
    assert curves_signature(rig) == signature
    settings.strength = 0
    rebuild()
    compare_at(authored, sample(rig, frames), frames)
    original()
    compare_at(authored, sample(rig, frames), frames)
    print(f"PASS demo, endpoints, local selection, joints, repeated build, scrubbing, zero strength; peak {peak:.1f} degrees")


def check_jump_demo():
    scene = bpy.context.scene
    rig = bpy.context.object
    assert rig.mode == 'POSE' and rig.animation_data.action == rig.armature_preview.result
    assert {pb.name for pb in bpy.context.selected_pose_bones} == {rig.data.armature_preview_map.chest}
    takeoff, apex, landing = (scene.timeline_markers[k].frame for k in ("Takeoff", "Apex", "Landing"))
    assert scene.frame_start < takeoff < apex < landing < scene.frame_end
    pads = [scene.objects[name] for name in ("Takeoff pad", "Landing pad")]
    assert abs(pads[1].location.x - pads[0].location.x - 2) < TOL
    frames = range(scene.frame_start, scene.frame_end + 1)
    original()
    authored = sample(rig, frames)
    physics()
    generated = sample(rig, frames)
    hip, chest = rig.data.armature_preview_map.pelvis, rig.data.armature_preview_map.chest
    feet = [getattr(rig.data.armature_preview_map, role) for role in ("foot_l", "foot_r")]
    for frame in frames:
        for name in (hip, *feet):
            assert difference(authored[frame][name][0], generated[frame][name][0]) < TOL
        for name in feet:
            world = rig.matrix_world @ generated[frame][name][0].translation
            if takeoff < frame < landing:
                assert world.z > .18, (frame, name, world.z)
            else:
                pad = pads[int(frame >= landing)]
                assert abs(world.x - pad.location.x) < .001 and abs(world.z - .09) < .001
    takeoff_height = generated[takeoff][hip][0].translation.z
    assert generated[apex][hip][0].translation.z - takeoff_height > .6
    rebound = max(math.degrees(authored[i][chest][0].to_quaternion().rotation_difference(
        generated[i][chest][0].to_quaternion()).angle) for i in range(landing + 1, scene.frame_end))
    assert 10 < rebound < 45, rebound
    rebuild()
    compare_at(generated, sample(rig, [takeoff, apex, landing, landing + 9]), [takeoff, apex, landing, landing + 9])
    print(f"PASS jump crosses the gap, feet plant on both pads, repeatable chest follow-through ({rebound:.1f} degrees)")


def check_other_rig():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    rig, names = demo["create_rig"](alternate=True)
    demo["key_torso_turn"](rig, names)
    # Separate keyed FK control with a constrained deform chest and a multi-slot Action.
    bpy.ops.object.mode_set(mode='EDIT')
    deform = rig.data.edit_bones[names["chest"]]
    control = rig.data.edit_bones.new("FK Upper")
    control.head, control.tail = deform.head.copy(), deform.tail.copy()
    control.parent = deform.parent
    control.roll = deform.roll
    bpy.ops.object.mode_set(mode='OBJECT')
    fk = rig.pose.bones["FK Upper"]
    fk.rotation_mode = 'QUATERNION'
    chest = rig.pose.bones[names["chest"]]
    copy = chest.constraints.new('COPY_TRANSFORMS')
    copy.target, copy.subtarget = rig, fk.name
    copy.target_space = copy.owner_space = 'POSE'
    fk.rotation_quaternion = (1, 0, 0, 0)
    fk.keyframe_insert("rotation_quaternion", frame=0)
    fk.rotation_quaternion = (.91, .11, .38, 0)
    fk.keyframe_insert("rotation_quaternion", frame=24)
    rig.data.armature_preview_map.chest_control = fk.name
    rig.animation_data.action.slots.new('OBJECT', "Another rig")
    rig.location = (1, 2, 0)
    rig.rotation_euler.z = .47
    rig.scale = (1.3,) * 3
    demo["select_torso"](rig, names, ("chest",))
    frames = [0, 5, 14, 24]
    source = sample(rig, frames)
    rebuild()
    result = sample(rig, frames)
    compare_at(source, result, [0, 24])
    for i in frames:
        assert difference(source[i][names["pelvis"]][1], result[i][names["pelvis"]][1]) < TOL
    assert difference(source[5][fk.name][1], result[5][fk.name][1]) > .01
    assert difference(source[5][chest.name][0], result[5][chest.name][0]) > .01
    original()
    compare_at(source, sample(rig, frames), frames)
    assert rig.animation_data.action_slot.identifier == rig.armature_preview.slot_id
    mapping = rig.data.armature_preview_map
    mapping.foot_r = mapping.foot_l
    try:
        rebuild()
    except RuntimeError as exc:
        assert "Right Foot" in str(exc) and "Left Foot" in str(exc)
    else:
        raise AssertionError("Expected a mapping error")
    assert rig.animation_data.action == rig.armature_preview.source
    print("PASS alternate proportions, names, extra spine, separate FK, selected chest, and invalid map")


def check_key_edits_and_partial_channels():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    rig, names = demo["create_rig"]()
    demo["key_torso_turn"](rig, names)
    demo["select_torso"](rig, names, ("pelvis",))
    hip = rig.pose.bones[names["pelvis"]]
    source = rig.animation_data.action
    bag = action_get_channelbag_for_slot(source, rig.animation_data.action_slot)
    path = hip.path_from_id("location")
    bag.fcurves.remove(bag.fcurves.find(path, index=2))
    hip.location.z = .12
    hip.lock_location[1] = True
    settings = rig.armature_preview
    settings.start, settings.end = 3, 18
    frames = [1, 3, 7, 18, 21]
    source_poses = sample(rig, frames)
    rebuild()
    first = sample(rig, frames)
    compare_at(source_poses, first, [1, 3, 18, 21])
    for frame in frames:
        for name in (names["chest"], names["forearm_l"]):
            assert difference(source_poses[frame][name][1], first[frame][name][1]) < TOL
    original()
    compare_at(source_poses, sample(rig, frames), frames)
    assert abs(hip.location.z - .12) < TOL
    bpy.context.scene.frame_set(9)
    hip.location.x += .20
    hip.keyframe_insert("location", index=0, frame=9)
    changed = sample(rig, frames)
    rebuild()
    rebuilt = sample(rig, frames)
    compare_at(changed, rebuilt, [1, 3, 18, 21])
    assert difference(first[7][hip.name][0], rebuilt[7][hip.name][0]) > .01
    original()
    compare_at(changed, sample(rig, frames), frames)
    print("PASS pelvis only, partial channels, interior range, source edit and rebuild")


def check_dance():
    rig, scene = bpy.context.object, bpy.context.scene
    settings, mapping = rig.armature_preview, rig.data.armature_preview_map
    assert settings.motion == 'SECTIONS' and rig.animation_data.action == settings.result
    sections = settings.source.armature_preview_sections
    assert [(s.body, s.start, s.end) for s in sections] == [
        ('CHEST', 12, 48), ('PELVIS', 60, 96), ('BOTH', 108, 144)]
    original()
    signature = curves_signature(rig)
    hip_path = rig.pose.bones[mapping.pelvis].path_from_id("location")
    poses = {co[0] for path, _, keys in signature if path == hip_path for co, *_ in keys}
    assert len(poses) == 28 and scene.frame_end == 156
    frames = [i / 2 for i in range(313)]
    authored = sample(rig, frames)
    physics()
    baked = sample(rig, frames)
    peaks = {role: [] for role in ("pelvis", "chest")}
    drift = 0
    for frame in frames:
        active = {role for role in peaks if any(s.body in (role.upper(), 'BOTH') and s.start < frame < s.end
                                                for s in sections)}
        if not active:
            compare_at(authored, baked, [frame])
        for role in peaks:
            bone = getattr(mapping, role)
            delta = difference(authored[frame][bone][1], baked[frame][bone][1])
            if role in active:
                peaks[role].append((frame, delta))
            else:
                assert delta < TOL, (frame, role, delta)
        for side in ('l', 'r'):
            for role in ("upper_arm", "forearm", "hand", "head"):
                name = getattr(mapping, role if role == "head" else role + "_" + side)
                assert difference(authored[frame][name][1], baked[frame][name][1]) < TOL
            foot, target = getattr(mapping, "foot_" + side), getattr(mapping, "foot_" + side + "_control")
            for clip in (authored, baked):
                drift = max(drift, (clip[frame][foot][0].translation - clip[frame][target][0].translation).length)
    assert drift < .002, drift
    for foot, start, end in ((mapping.foot_l, 12, 36), (mapping.foot_r, 69, 82), (mapping.foot_r, 94, 121)):
        anchor = authored[start][foot][0].translation
        for time in frames:
            if start <= time <= end:
                assert (baked[time][foot][0].translation - anchor).length < .002, (foot, time)
    for section in sections:
        for role, values in peaks.items():
            if section.body in (role.upper(), 'BOTH'):
                assert max(d for f, d in values if section.start < f < section.end) > .075

    # Muting only the hip groove removes that effect from the copied Action.
    sections[1].enabled = False
    scene.frame_set(73, subframe=.5)
    rebuild()
    assert scene.frame_current_final == 73.5
    compare_at(authored, sample(rig, [66, 73.5, 88]), [66, 73.5, 88])
    compare_at(baked, sample(rig, [21, 54, 123, 151]), [21, 54, 123, 151])
    for s in sections:
        s.enabled = False
    rebuild()
    assert curves_signature(rig) == signature
    for s in sections:
        s.enabled = True
    rebuild()
    compare_at(baked, sample(rig, [119, 68, 3.5, 27, 154]), [119, 68, 3.5, 27, 154])
    original()
    assert curves_signature(rig) == signature

    # Overlapping sections on the same bone combine without doubling identical settings.
    scene.frame_set(12)
    assert bpy.ops.pose.armature_preview_section() == {'FINISHED'}
    added = sections[-1]
    added.body, added.start, added.end, added.strength = 'CHEST', 12, 48, sections[0].strength
    rebuild()
    compare_at(baked, sample(rig, [26, 73, 124]), [26, 73, 124])
    added.end = 66
    rebuild()
    mixed = sample(rig, [54, 63])
    assert difference(mixed[54][mapping.chest][1], authored[54][mapping.chest][1]) > .01
    assert difference(mixed[63][mapping.pelvis][1], baked[63][mapping.pelvis][1]) < TOL
    assert bpy.ops.pose.armature_preview_section(remove_index=3) == {'FINISHED'}
    rebuild()
    compare_at(baked, sample(rig, [54, 63]), [54, 63])
    # A section on another Action slot belongs to that rig only.
    other_slot = settings.source.slots.new('OBJECT', "Another dancer")
    other = sections.add()
    other.slot_handle, other.body, other.start, other.end = other_slot.handle, 'BOTH', 0, 156
    rebuild()
    compare_at(authored, sample(rig, [6, 54, 101, 151]), [6, 54, 101, 151])
    # A range between existing keys must also preserve the surrounding Bézier motion.
    sections[0].start, sections[0].end = 16, 43
    untouched = [12.5, 15.5, 16, 43, 43.5, 47.5]
    rebuild()
    compare_at(authored, sample(rig, untouched), untouched)
    print(f"PASS dance, {len(poses)} keyed poses, three masks, authored gaps, overlaps, toggle/rebuild, "
          f"preserved arm keys and foot targets within {drift * 1000:.2f} mm")


def check_generic_fox():
    rig, scene = bpy.context.object, bpy.context.scene
    settings, mapping = rig.armature_preview, rig.data.armature_preview_map
    assert not mapping.humanoid and not mapping.pelvis and len(mapping.supports) == 4
    original()
    signature = curves_signature(rig)
    frames = [i / 2 for i in range(81)]
    source = sample(rig, frames)
    physics()
    result = sample(rig, frames)
    compare_at(source, result, [0, 2, 12, 26, 38, 40])
    assert result[19]["Trunk"][0].translation.z - source[19]["Trunk"][0].translation.z > .4
    for limb in mapping.supports:
        for frame in frames:
            if frame <= 12 or frame >= 26:
                contact = 12 if frame <= 12 else 26
                assert difference(result[frame][limb.tip][0], source[contact][limb.tip][0]) < .002
    original()
    mapping.supports.clear()
    scene.frame_set(9, subframe=.5)
    try:
        rebuild()
    except RuntimeError as exc:
        assert "Add a support limb" in str(exc)
    else:
        raise AssertionError("Expected missing support limbs to prevent a grounded jump")
    assert rig.animation_data.action == settings.source and scene.frame_current_final == 9.5
    settings.prepare_land = False
    rebuild()
    assert difference(sample(rig, [19])[19]["Trunk"][0], result[19]["Trunk"][0]) < TOL
    original()
    for pb in rig.pose.bones:
        pb.select = pb.name.startswith("Brush")
    settings.motion, settings.start, settings.end = 'FOLLOW', 12, 26
    rebuild()
    tail = sample(rig, [12, 18, 26])
    compare_at(source, tail, [12, 26])
    for name in ("Brush", "Brush tip"):
        assert difference(source[18][name][1], tail[18][name][1]) > .01
    assert difference(source[18]["Trunk"][0], tail[18]["Trunk"][0]) < TOL
    original()
    settings.motion = 'SECTIONS'
    rig.data.bones.active = rig.data.bones["Brush tip"]
    scene.frame_set(12)
    assert bpy.ops.pose.armature_preview_section() == {'FINISHED'}
    section = settings.source.armature_preview_sections[-1]
    assert section.body == 'BONE' and section.target == "Brush tip"
    section.end = 26
    rebuild()
    scoped = sample(rig, [6, 18, 35])
    compare_at(source, scoped, [6, 35])
    assert difference(source[18]["Brush tip"][1], scoped[18]["Brush tip"][1]) > .01
    assert difference(source[18]["Brush"][1], scoped[18]["Brush"][1]) < TOL
    original()
    assert curves_signature(rig) == signature
    print("PASS four planted fox paws, unmapped ballistic trunk, two tail controls and a named tail-tip section")


def check_staggered_support():
    rig = bpy.context.object
    settings = rig.armature_preview
    assert bpy.ops.pose.armature_contact_timing() == {'FINISHED'}
    baseline = sample(rig, [10, 12, 26, 28, 30, 34])
    for timing in settings.contact_timing:
        if timing.name.startswith("Rear"):
            timing.late = 4
        else:
            timing.early = 4
    rebuild()
    staggered = sample(rig, baseline)
    compare_at(baseline, staggered, [12, 26])
    for timing in settings.contact_timing:
        foot = timing.name
        swing, support = (28, 10) if timing.late else (10, 28)
        assert staggered[swing][foot][0].translation.z > baseline[swing][foot][0].translation.z + .015
        assert difference(staggered[support][foot][0], baseline[support][foot][0]) < .001
        assert difference(staggered[30][foot][0], baseline[30][foot][0]) < .001
    assert staggered[28]["Trunk"][0].translation.z < baseline[28]["Trunk"][0].translation.z - .003
    print("PASS per-paw lift, contact anchors, preserved flight endpoints and reduced initial support stiffness")


def check_keyframe_workflow():
    import tempfile
    bpy.ops.wm.read_factory_settings(use_empty=True)
    rig, names = demo["create_rig"](name="New shot")
    rig.data.armature_preview_map.humanoid = False
    demo["select_torso"](rig, names)
    bones = [rig.pose.bones[names[role]] for role in ("pelvis", "chest")]
    for bone in bones:
        bone.rotation_mode = 'XYZ'
        for frame, angle in ((0, 0), (3.5, .15), (9, .7), (15.25, -.25), (22, .45), (34, 0)):
            bone.rotation_euler.x = angle
            bone.keyframe_insert("rotation_euler", frame=frame)
    active = rig.animation_data
    source = active.action
    authored = curves_signature(rig)
    area = next(a for a in bpy.context.screen.areas if a.type == 'VIEW_3D')
    for editor, times in (('DOPESHEET_EDITOR', (3.5, 9, 15.25)), ('GRAPH_EDITOR', (22, 34)),
                          ('GRAPH_EDITOR', (3.5, 15.25, 22))):
        area.type = editor
        if editor == 'DOPESHEET_EDITOR':
            area.spaces.active.mode = 'ACTION'
        bag = action_get_channelbag_for_slot(active.action, active.action_slot)
        for curve in bag.fcurves:
            curve.select = True
            for key in curve.keyframe_points:
                key.select_control_point = key.co.x in times
        region = next(r for r in area.regions if r.type == 'WINDOW')
        with bpy.context.temp_override(area=area, region=region):
            assert bpy.ops.pose.physics_between_keys(strength=.65) == {'FINISHED'}
        assert active.action == rig.armature_preview.result
    assert [(s.start_time, s.end_time) for s in source.armature_preview_sections] == [
        (3.5, 15.25), (3.5, 15.25), (22, 34), (22, 34), (3.5, 22), (3.5, 22)]
    area.type = 'VIEW_3D'
    original()
    assert curves_signature(rig) == authored
    expected = sample(rig, [0, 3.5, 6, 9, 12, 15.25, 19, 22, 34])
    physics()
    generated = sample(rig, expected)
    compare_at(expected, generated, [0, 3.5, 9, 15.25, 22, 34])
    for frame in (6, 12):
        assert difference(expected[frame][bones[1].name][1], generated[frame][bones[1].name][1]) > .01
    assert bpy.ops.pose.bake_physics_action() == {'FINISHED'}
    assert active.action != source and source.use_fake_user and not active.action.armature_preview_sections
    with tempfile.TemporaryDirectory() as temp:
        file = str(Path(temp) / "Shot.blend")
        name, baked_name = rig.name, active.action.name
        bpy.ops.wm.save_as_mainfile(filepath=file, copy=True)
        bpy.ops.wm.open_mainfile(filepath=file)
        rig = bpy.data.objects[name]
        assert rig.animation_data.action.name == baked_name
        compare_at(generated, sample(rig, generated), generated)
        assert len(rig.armature_preview.source.armature_preview_sections) == 6
        assert [a.frame for a in rig.armature_preview.source.armature_preview_sections[0].anchors] == [9]
    print("PASS new shot, Dope Sheet and Graph Editor selections, fractional keys, repeat intervals, editable bake and reopen")


def check_supported_pose_anchors():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    rig, names = demo["create_rig"](name="Hip anchor regression")
    rig.data.armature_preview_map.humanoid = False
    demo["select_torso"](rig, names, ("pelvis",))
    hip = rig.pose.bones[names["pelvis"]]
    hip.rotation_mode = 'YZX'
    times = (84, 96, 114, 129)
    for frame in times:
        hip.rotation_euler.x = -.8
        hip.keyframe_insert("rotation_euler", frame=frame)
        hip.keyframe_insert("location", frame=frame)
    source = rig.animation_data.action
    curves = action_get_channelbag_for_slot(source, rig.animation_data.action_slot).fcurves
    for curve in curves:
        for key in curve.keyframe_points:
            key.interpolation = 'LINEAR'
            key.select_control_point = True
        curve.update()
    frames = range(84, 130)
    held = sample(rig, frames)
    assert bpy.ops.pose.physics_between_keys(strength=1) == {'FINISHED'}
    compare_at(held, sample(rig, frames), frames)
    original()
    pitch = curves.find(hip.path_from_id("rotation_euler"), index=0)
    for key, angle in zip(pitch.keyframe_points, (-.5, -1.15, -1.10, -.74)):
        key.co.y = angle
    pitch.update()
    source.update_tag()
    authored = sample(rig, frames)
    rebuild()
    baked = sample(rig, frames)
    compare_at(authored, baked, times)
    def peak_step(track):
        rotations = [track[f][hip.name][0].to_quaternion() for f in frames]
        return max(a.rotation_difference(b).angle for a, b in zip(rotations, rotations[1:]))
    assert peak_step(baked) < 1.65 * peak_step(authored)
    assert difference(baked[90][hip.name][1], authored[90][hip.name][1]) > .01
    print("PASS supported hold, full-strength moving hip, limited catch-up and exact interior poses")


def check_live_balance():
    import armature_balance
    bpy.ops.wm.read_factory_settings(use_empty=True)
    rig, names = demo["create_rig"]()
    bpy.ops.object.mode_set(mode='EDIT')
    for name, x in (("Pin", -.15), ("Lift", .15)):
        b = rig.data.edit_bones.new(name)
        b.head, b.tail = (x, 0, .1), (x, .1, .1)
    bpy.ops.object.mode_set(mode='POSE')
    s = rig.armature_preview
    s.balance_hip, s.balance_chest = names["pelvis"], names["chest"]
    s.balance_pin, s.balance_lift = "Pin", "Lift"
    s.strength = 1
    hip, pin, lift = (rig.pose.bones[n] for n in (s.balance_hip, "Pin", "Lift"))
    scene = bpy.context.scene
    for frame, z in ((1, 0), (12, 0), (20, .2), (28, 0)):
        lift.location.z = z
        lift.keyframe_insert("location", frame=frame)
    scene.frame_set(1)
    action = rig.animation_data.action
    initial = pin.matrix.copy()
    assert bpy.ops.pose.armature_live_balance() == {'FINISHED'}
    scene.frame_set(12)
    assert hip.head.x < -.08 and difference(initial, pin.matrix) < TOL
    curves = action_get_channelbag_for_slot(action, rig.animation_data.action_slot).fcurves
    curve = curves.find(lift.path_from_id("location"), index=2)
    curve.keyframe_points[2].co.y = 0
    curve.update()
    armature_balance.tick()
    bpy.context.view_layer.update()
    assert abs(hip.head.x) < TOL, "Rekeying should update the held frame"
    assert bpy.ops.pose.armature_live_balance() == {'FINISHED'}
    assert rig.animation_data.action == action and not hip.constraints and not pin.constraints
    scene.frame_set(1)
    assert bpy.ops.pose.armature_live_balance() == {'FINISHED'}
    chest = rig.pose.bones[s.balance_chest]
    rest_rotation = chest.matrix.to_quaternion()
    rest_location = lift.location.copy()
    count = len(curve.keyframe_points)
    lift.location.z += .06
    armature_balance.drag_tick()
    bpy.context.view_layer.update()
    assert hip.head.x < -.03 and chest.matrix.to_quaternion().rotation_difference(rest_rotation).angle > .02
    assert difference(initial, pin.matrix) < TOL and len(curve.keyframe_points) == count
    held = hip.head.copy()
    armature_balance.drag_tick()
    bpy.context.view_layer.update()
    assert (hip.head - held).length < TOL
    lift.location = rest_location
    armature_balance.drag_tick()
    bpy.context.view_layer.update()
    assert abs(hip.head.x) < TOL
    assert bpy.ops.pose.armature_live_balance() == {'FINISHED'}
    print("PASS live balance anticipation, pin, stationary-playhead key edit and stop")


def check_body_balance():
    import armature_balance as balance
    bpy.ops.wm.read_factory_settings(use_empty=True)
    rig, names = demo["create_rig"]()
    demo["select_torso"](rig, names, ("pelvis",))
    s = rig.armature_preview
    s.motion = 'BODY_BALANCE'
    s.balance_hip, s.balance_chest = names["pelvis"], names["chest"]
    hip = rig.pose.bones[s.balance_hip]
    assert bpy.ops.pose.armature_live_balance() == {'FINISHED'}
    helper = s.balance_offset
    goal = balance.projected_center(rig, helper)

    def settle():
        for _ in range(12):
            bpy.context.view_layer.update()
            balance.drag_tick()
        bpy.context.view_layer.update()

    hip.location.x -= .025
    bpy.context.view_layer.update()
    target = hip.head.copy()
    settle()
    assert (hip.head - target).length < TOL
    assert (goal - balance.projected_center(rig, helper)).length < .001
    assert helper.rotation_quaternion.angle > .02
    lean = helper.rotation_quaternion.copy()
    demo["select_torso"](rig, names, ("chest",))
    chest = rig.pose.bones[s.balance_chest]
    chest.rotation_mode = 'XYZ'
    chest.rotation_euler.x += .2
    settle()
    assert helper.location.length > .005 and helper.rotation_quaternion.rotation_difference(lean).angle < TOL
    assert (goal - balance.projected_center(rig, helper)).length < .001
    assert bpy.ops.pose.armature_live_balance() == {'FINISHED'}
    assert not hip.constraints and not chest.constraints and abs(chest.rotation_euler.x - .2) < TOL
    print("PASS pose balance on successive pelvis and chest edits, selection handoff and stop")

    # Give all four limbs independent IK controls at the current chain endpoints.
    chains = [names[part + "_" + side] for part in ("shin", "forearm") for side in ("l", "r")]
    ends = [rig.pose.bones[name].tail.copy() for name in chains]
    bpy.ops.object.mode_set(mode='EDIT')
    for name, end in zip(chains, ends):
        control = rig.data.edit_bones.new(name + " target")
        control.head = end
        control.tail = end.copy()
        control.tail.z += .1
    bpy.ops.object.mode_set(mode='POSE')
    for name in chains:
        ik = rig.pose.bones[name].constraints.new('IK')
        ik.target, ik.subtarget, ik.chain_count = rig, name + " target", 2
    s.balance_lift, s.balance_pin, s.balance_hand_l, s.balance_hand_r = [n + " target" for n in chains]
    s.balance_share = True
    demo["select_torso"](rig, names, ("pelvis",))
    bpy.context.view_layer.update()
    assert bpy.ops.pose.armature_live_balance() == {'FINISHED'}
    helper = s.balance_offset
    feet = [rig.pose.bones[n].tail.copy() for n in chains[:2]]
    hip.location.x -= .03
    settle()
    assert helper["hand_offset"].location.length > .01 and helper.delta_location.z < -.003
    assert max((rig.pose.bones[n].tail - pos).length for n, pos in zip(chains[:2], feet)) < .002
    foot = rig.pose.bones[s.balance_lift]
    assert bpy.ops.pose.balance_select_control(bone=foot.name) == {'FINISHED'}
    settle()
    foot.location.x += .03
    settle()
    moved = foot.head.copy()
    assert bpy.ops.pose.balance_select_control(bone=names["head"]) == {'FINISHED'}
    settle()
    assert (foot.head - moved).length < TOL
    assert not any(c.mute for c in foot.constraints if c.target == helper["foot_pin_0"])
    assert bpy.ops.pose.armature_live_balance() == {'FINISHED'}
    assert not any(c.name == "Shared standing balance" for bone in rig.pose.bones for c in bone.constraints)
    print("PASS four-limb standing balance, planted feet and constraint cleanup")


if __name__ == "__main__":
    check_body_balance()
    check_live_balance()
    # Packaged Windows demos live beside the executable. Other builds can test the
    # same scenes by passing their directory after Blender's argument separator.
    package = Path(sys.argv[sys.argv.index("--") + 1]) if "--" in sys.argv else Path(bpy.app.binary_path).parent
    check_supported_pose_anchors()
    check_keyframe_workflow()
    bpy.ops.wm.open_mainfile(filepath=str(package / "Fox Hop.blend"))
    check_staggered_support()
    bpy.ops.wm.open_mainfile(filepath=str(package / "Fox Hop.blend"))
    check_generic_fox()
    bpy.ops.wm.open_mainfile(filepath=str(package / "Step Touch.blend"))
    check_dance()
    bpy.ops.wm.open_mainfile(filepath=str(package / "Grounded Jump.blend"))
    check_grounded_demo()
    bpy.ops.wm.open_mainfile(filepath=str(package / "Grounded Jump.blend"))
    check_grounded_ik()
    bpy.ops.wm.open_mainfile(filepath=str(package / "Grounded Jump.blend"))
    check_grounded_guides()
    bpy.ops.wm.open_mainfile(filepath=str(package / "Two Pose Jump.blend"))
    check_ballistic_demo()
    check_ballistic_control()
    bpy.ops.wm.open_mainfile(filepath=str(package / "Standing Jump.blend"))
    check_jump_demo()
    bpy.ops.wm.open_mainfile(filepath=str(package / "Torso Turn.blend"))
    check_torso_demo()
    check_other_rig()
    check_key_edits_and_partial_channels()
