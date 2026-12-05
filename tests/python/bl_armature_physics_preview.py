# SPDX-License-Identifier: GPL-2.0-or-later
"""Run with the staged BlendPhys-ArmaturePreview.exe --background --python-exit-code 1."""

import math
import runpy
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
        bpy.context.scene.frame_set(frame)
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


if __name__ == "__main__":
    package = Path(bpy.app.binary_path).parent
    bpy.ops.wm.open_mainfile(filepath=str(package / "Standing Jump.blend"))
    check_jump_demo()
    bpy.ops.wm.open_mainfile(filepath=str(package / "Torso Turn.blend"))
    check_torso_demo()
    check_other_rig()
    check_key_edits_and_partial_channels()
