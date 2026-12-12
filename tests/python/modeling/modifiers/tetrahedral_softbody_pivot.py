# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Independent pivot radii, material-frame bending and angular damping."""

import os
import sys
import tempfile

import bpy
import numpy as np

DEVICE = sys.argv[sys.argv.index("--") + 1] if "--" in sys.argv else 'CPU'


def mesh_object(name, positions, faces):
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(positions, [], faces)
    mesh.update()
    obj = bpy.data.objects.new(name, mesh)
    bpy.context.collection.objects.link(obj)
    return obj


def setup(gaps):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.physics_device = DEVICE
    scene.physics_substeps = 8
    scene.gravity = (3, 0, 0)
    target = mesh_object("Target", [(-1, -1, 0), (1, -1, 0), (0, 1, 0)], [(0, 1, 2)])
    target.modifiers.new("Surface", 'COLLISION')
    shape = np.array([(0, 0, 0), (.002, 0, 0), (0, .002, 0), (0, 0, .002)])
    rest = np.concatenate([shape + (0, i * .02, z) for i, z in enumerate(gaps)])
    faces = [tuple(4 * i + j for j in f) for i in range(len(gaps))
             for f in [(0, 2, 1), (0, 1, 3), (0, 3, 2), (1, 2, 3)]]
    obj = mesh_object("Pivots", rest, faces)
    for channel, first in (("ab", 0), ("cd", 2)):
        attr = obj.data.attributes.new(".blendphys_tet_" + channel, 'INT32_2D', 'EDGE')
        for i, row in enumerate(attr.data):
            row.value = (4 * i + first, 4 * i + first + 1) if i < len(gaps) else (-1, -1)
    body = obj.modifiers.new("Body", 'TETRAHEDRAL_SOFT_BODY')
    body.use_floor = body.use_collision = False
    body.damping = 0
    selected = obj.vertex_groups.new(name="Attached")
    selected.add(list(range(len(rest))), 1, 'REPLACE')
    link = body.attachments.new()
    assert link.mode == 'FIXED'
    link.mode = 'PIVOT'
    assert link.bend_stiffness == link.bend_damping == 0
    link.vertex_group = selected.name
    link.target = target
    link.max_distance = 0.1
    return scene, obj, body, link, target, rest


def play(obj, end):
    result = []
    for frame in range(1, end + 1):
        bpy.context.scene.frame_set(frame)
        mesh = obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data
        result.append([v.co[:] for v in mesh.vertices])
    assert bpy.context.evaluated_depsgraph_get().scene_eval.physics_groups[0].active_device == DEVICE
    return np.array(result)


def radii_and_paint():
    scene, obj, _, link, target, rest = setup([.04, .04, .06, 0])
    target.keyframe_insert(data_path="location", frame=1)
    target.location.y = .005
    target.keyframe_insert(data_path="location", frame=8)
    group = obj.vertex_groups.new(name="Stiff")
    group.add(list(range(4, 8)), 1, 'REPLACE')
    link.bend_stiffness = 1
    link.bend_stiffness_group = group.name
    end = play(obj, 8)[-1]
    anchors = rest.copy()
    anchors[:, 2] = 0
    anchors[:, 1] += .005
    np.testing.assert_allclose(np.linalg.norm(end - anchors, axis=1), rest[:, 2], atol=8e-5)
    np.testing.assert_allclose(end[4:8], rest[4:8] + (0, .005, 0), atol=8e-5)
    assert end[0, 0] > .003 and end[8, 0] > .003, end
    scene.frame_set(1)
    group.add(list(range(4)), 1, 'REPLACE')
    np.testing.assert_allclose(play(obj, 8)[-1, :4], rest[:4] + (0, .005, 0), atol=8e-5)

    scene.frame_set(1)
    target.rotation_euler.y = 0
    target.keyframe_insert(data_path="rotation_euler", frame=1)
    target.rotation_euler.y = .65
    target.keyframe_insert(data_path="rotation_euler", frame=12)
    link.bend_damping = .53
    link.bend_damping_group = group.name
    with tempfile.TemporaryDirectory() as tmp:
        path = os.path.join(tmp, "pivots.blend")
        bpy.ops.wm.save_as_mainfile(filepath=path)
        bpy.ops.wm.open_mainfile(filepath=path)
    obj, target = bpy.data.objects["Pivots"], bpy.data.objects["Target"]
    link = obj.modifiers[0].attachments[0]
    assert link.mode == 'PIVOT' and link.bend_stiffness_group == link.bend_damping_group == "Stiff"
    np.testing.assert_allclose([link.bend_stiffness, link.bend_damping], [1, .53])
    end = play(obj, 12)[-1]
    transform = np.array(target.matrix_world)
    np.testing.assert_allclose(end[:8], rest[:8] @ transform[:3, :3].T + transform[:3, 3], atol=8e-5)


def damped_release(stiffness):
    scene, obj, body, link, target, rest = setup([.04, .04])
    scene.use_gravity = False
    target.keyframe_insert(data_path="location", frame=1)
    target.location.x = .015
    target.keyframe_insert(data_path="location", frame=4)
    pin = body.pin_groups.new()
    pin.vertex_group = "Attached"
    pin.strength = 1
    pin.keyframe_insert(data_path="strength", frame=6)
    pin.strength = 0
    pin.keyframe_insert(data_path="strength", frame=7)
    link.bend_stiffness = stiffness
    link.bend_damping = .3
    painted = obj.vertex_groups.new(name="Damped")
    painted.add(list(range(4, 8)), 1, 'REPLACE')
    link.bend_damping_group = painted.name
    x = play(obj, 60)[:, ::4, 0]
    if stiffness:
        amplitude = np.max(np.abs(x[-12:] - .015), axis=0)
        assert amplitude[0] > amplitude[1] + .0002, amplitude
    else:
        # With no restoring torque the damped piece settles away from its rest direction.
        assert np.ptp(x[-8:, 1]) < .001 and abs(x[-1, 1] - .015) > .001, x[-8:]


def two_way_pull():
    scene, obj, body, _, target, _ = setup([.04])
    scene.use_gravity = False
    target.modifiers.remove(target.modifiers[0])
    target.modifiers.new("Cloth", 'CLOTH').collision_settings.use_collision = False
    body.pin_groups.new().vertex_group = "Attached"
    obj.keyframe_insert(data_path="location", frame=1)
    obj.location.z = .02
    obj.keyframe_insert(data_path="location", frame=10)
    assert play(target, 10)[-1, :, 2].max() > .005


def self_and_common_motion():
    # Bind the upper piece back to the lower tetrahedron in the same object.
    scene, obj, body, link, target, rest = setup([0, .04])
    bpy.data.objects.remove(target, do_unlink=True)
    link.target = None
    for i, co in enumerate([(-.2, -.2, 0), (.2, -.2, 0), (0, .2, 0), (0, 0, -.05)]):
        obj.data.vertices[i].co = co
    upper = obj.vertex_groups.new(name="Upper")
    upper.add(list(range(4, 8)), 1, 'REPLACE')
    link.vertex_group = upper.name
    link.bend_damping = 1
    # Free fall translates both sides together. Damping cannot impede that motion.
    free = play(obj, 8)
    assert free[-1, 0, 0] - free[0, 0, 0] > .01
    shifts = free - free[0]
    np.testing.assert_allclose(shifts - shifts[:, :1], 0, atol=1e-4)
    scene.frame_set(1)
    lower = obj.vertex_groups.new(name="Base")
    lower.add(list(range(4)), 1, 'REPLACE')
    body.pin_groups.new().vertex_group = lower.name
    link.bend_damping = 0
    end = play(obj, 8)[-1]
    anchor = rest[4].copy()
    anchor[2] = 0
    assert end[4, 0] > .003
    np.testing.assert_allclose(np.linalg.norm(end[4] - anchor), .04, atol=8e-5)
    scene.frame_set(1)
    link.strength = 0
    link.bend_stiffness = link.bend_damping = 1
    released = play(obj, 8)[-1]
    assert np.linalg.norm(released[4] - anchor) > .05


def check_weld():
    scene, obj, _, link, target, rest = setup([.04])
    link.mode = 'WELD'
    target.keyframe_insert(data_path="rotation_euler", frame=1)
    target.rotation_euler.y = 0.3
    target.keyframe_insert(data_path="rotation_euler", frame=12)
    final = play(obj, 12)[-1]
    expected = rest @ np.array(target.matrix_world)[:3, :3].T
    np.testing.assert_allclose(final, expected, atol=8e-5)


check_weld()
radii_and_paint()
damped_release(.001)
damped_release(0)
two_way_pull()
self_and_common_motion()
print("Per-vertex attachment pivot checks passed")
