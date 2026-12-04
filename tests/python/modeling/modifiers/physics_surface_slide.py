# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Painted surface sliding under gravity and after a prescribed 10 cm excursion."""

import os
import sys
import tempfile

import bpy
import numpy as np


DEVICE = sys.argv[sys.argv.index("--") + 1] if "--" in sys.argv else 'CPU'
GAP = 0.003


def mesh_object(name, points, edges, faces):
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(points, edges, faces)
    mesh.update()
    obj = bpy.data.objects.new(name, mesh)
    bpy.context.collection.objects.link(obj)
    return obj


def setup(substeps=4, columns=None):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.physics_device = DEVICE
    scene.physics_substeps = substeps
    scene.use_gravity = False
    if columns is None:
        columns = [(x / 100, 0) for x in range(-20, 21, 2)]
    vertices = [(x, y, z) for x, z in columns for y in (-0.1, 0.1)]
    faces = [(i, i + 2, i + 3, i + 1) for i in range(0, len(vertices) - 2, 2)]
    target = mesh_object("Surface", vertices, [], faces)
    target.modifiers.new("Surface", 'COLLISION')
    # Three independent pieces receive exactly the same load.
    points = [(0.007, y + offset, GAP) for y in (-0.06, 0.0, 0.06) for offset in (0, 0.005)]
    obj = mesh_object("Sliders", points, [(0, 1), (2, 3), (4, 5)], [])
    body = obj.modifiers.new("Strands", 'STRAND')
    body.use_collision = False
    group = obj.vertex_groups.new(name="Attached")
    group.add(list(range(6)), 1.0, 'REPLACE')
    attachment = body.attachments.new()
    assert attachment.mode == 'FIXED'
    attachment.mode = 'SURFACE_SLIDE'
    assert attachment.use_smooth_crossings and attachment.surface_smoothing > 0
    attachment.use_smooth_crossings = False
    attachment.vertex_group = group.name
    attachment.target = target
    attachment.max_distance = GAP * 2
    return scene, obj, body, attachment, target


def paint(obj, name, values):
    group = obj.vertex_groups.new(name=name)
    for i, value in enumerate(values):
        if value:
            group.add([2 * i, 2 * i + 1], value, 'REPLACE')
    return group


def sample(obj):
    mesh = obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data
    return np.array([v.co[:] for v in mesh.vertices])


def play(obj, start, end, subframes=False):
    scene = bpy.context.scene
    for frame in range(start, end + 1):
        scene.frame_set(frame)
        if subframes and frame < end:
            scene.frame_set(frame, subframe=0.37)
    return sample(obj)


def gravity_pull(strength, repaint=False):
    scene, obj, body, attachment, target = setup()
    scene.use_gravity = True
    scene.gravity = (3, 0, 9.81)
    group = paint(obj, "Freedom", (0, 0.25, 1))
    attachment.slide_group = group.name
    attachment.spring_strength = strength
    result = play(obj, 1, 40)
    np.testing.assert_allclose(result[:, 2], GAP, atol=2e-5)
    displacement = result[::2, 0] - 0.007
    assert abs(displacement[0]) < 1e-5, displacement
    assert displacement[2] > 2 * displacement[1] > 0.001, displacement
    assert bpy.context.evaluated_depsgraph_get().scene_eval.physics_groups[0].active_device == DEVICE
    if repaint:
        group.add([4, 5], 0, 'REPLACE')
        replay = play(obj, 1, 40)
        np.testing.assert_allclose(replay[4:, 0], 0.007, atol=2e-5)
    return displacement


def release(substeps, iterations, hold, subframes=False, bake=False):
    scene, obj, body, attachment, target = setup(substeps)
    body.iterations = iterations
    attachment.use_smooth_crossings = bake
    attachment.surface_smoothing = 0.034
    attachment.return_time = 0.41
    attachment.settle_group = paint(obj, "Settle", (0, 0.5, 1)).name
    target.keyframe_insert(data_path="location", frame=1)
    target.location.x = -0.10
    target.keyframe_insert(data_path="location", frame=12)
    pin = body.pin_groups[0]
    pin.vertex_group = attachment.vertex_group
    pin.strength = 1.0
    pin.keyframe_insert(data_path="strength", frame=hold)
    pin.strength = 0.0
    pin.keyframe_insert(data_path="strength", frame=hold + 1)
    end = hold + 45
    scene.physics_frame_end = end
    result = play(obj, 1, end, subframes)
    expected = 0.007 + np.array([-0.10, -0.05, 0])
    np.testing.assert_allclose(result[::2, 0], expected, atol=0.0005)
    np.testing.assert_allclose(result[:, 2], GAP, atol=2e-5)
    np.testing.assert_allclose(play(obj, 1, end), result, atol=2e-6)
    if bake:
        scene.frame_set(1)
        cache = scene.physics_groups[0].point_cache
        with bpy.context.temp_override(point_cache=cache):
            assert bpy.ops.ptcache.bake(bake=True) == {'FINISHED'}
        assert cache.is_baked
        scene.frame_set(1)
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, "slide.blend")
            bpy.ops.wm.save_as_mainfile(filepath=path)
            bpy.ops.wm.open_mainfile(filepath=path)
        bpy.context.scene.frame_set(end)
        loaded = bpy.data.objects["Sliders"]
        loaded_attachment = loaded.modifiers[0].attachments[0]
        assert loaded_attachment.mode == 'SURFACE_SLIDE' and loaded_attachment.settle_group == "Settle"
        assert loaded_attachment.use_smooth_crossings
        np.testing.assert_allclose((loaded_attachment.surface_smoothing, loaded_attachment.return_time),
                                   (0.034, 0.41), atol=1e-6)
        np.testing.assert_allclose(sample(loaded), result, atol=2e-6)
    return result


def folded_edge(smooth):
    # A second flap, only 8 mm above the first, extends past its open edge.
    scene, obj, body, attachment, target = setup(columns=[
        (-0.04, 0), (0.04, 0), (0.06, 0.004), (0.04, 0.008), (-0.08, 0.008)])
    attachment.use_smooth_crossings = smooth
    attachment.settle_group = "Attached"
    scene.use_gravity = True
    scene.gravity = (-5, 0, 9.81)
    target.keyframe_insert(data_path="location", frame=1)
    target.location.z = 0.02
    target.keyframe_insert(data_path="location", frame=25)
    final = play(obj, 1, 45)
    np.testing.assert_allclose(final[:, 0], -0.04, atol=0.0004)
    np.testing.assert_allclose(final[:, 2], 0.02 + GAP, atol=2e-5)


def around_corner():
    # Pull along one face, around the crease and up the inclined face. Then let go.
    scene, obj, body, attachment, target = setup(1, columns=[(-0.15, 0), (0.04, 0), (0.14, 0.10)])
    scene.render.fps = 60
    body.iterations = 1
    attachment.spring_strength = 120.0
    pin = body.pin_groups[0]
    pin.vertex_group = attachment.vertex_group
    for frame, x, z in [(1, 0, 0), (10, 0.032, 0), (22, 0.09, 0.057 + GAP * (np.sqrt(2) - 1))]:
        obj.location = (x, 0, z)
        obj.keyframe_insert(data_path="location", frame=frame)
    pin.keyframe_insert(data_path="strength", frame=25)
    pin.strength = 0
    pin.keyframe_insert(data_path="strength", frame=26)
    crossing = play(obj, 1, 26) + np.array(obj.location)
    assert np.all(crossing[:, 0] < 0.04)
    np.testing.assert_allclose(crossing[:, 2], GAP, atol=2e-5)
    final = play(obj, 27, 80) + np.array(obj.location)
    np.testing.assert_allclose(final[:, 0], 0.007, atol=0.0005)
    np.testing.assert_allclose(final[:, 2], GAP, atol=0.0001)


def around_opening():
    # A straight spring from one arm of this U to the other would pull into the open edge.
    scene, obj, body, attachment, old = setup()
    xs = (-0.02, 0.025, 0.08, 0.13)
    ys = (-0.105, -0.075, 0.04)
    points = [(x, y, 0) for y in ys for x in xs]
    faces = [(i, i + 1, i + 5, i + 4) for i in (0, 1, 2, 4, 6)]
    target = mesh_object("U", points, [], faces)
    target.modifiers.new("Surface", 'COLLISION')
    attachment.target = target
    bpy.data.objects.remove(old, do_unlink=True)
    pin = body.pin_groups[0]
    pin.vertex_group = attachment.vertex_group
    for frame, x, y in [(1, 0, 0), (12, 0, -0.09), (14, 0, -0.09),
                        (27, 0.1, -0.09), (29, 0.1, -0.09), (40, 0.1, 0)]:
        obj.location = (x, y, 0)
        obj.keyframe_insert(data_path="location", frame=frame)
    pin.keyframe_insert(data_path="strength", frame=42)
    pin.strength = 0
    pin.keyframe_insert(data_path="strength", frame=43)
    final = play(obj, 1, 120) + np.array(obj.location)
    np.testing.assert_allclose(final[2], (0.007, 0, GAP), atol=0.0005)


def cross_crease(smooth, width):
    # A 15 mm gap on a convex crease used to jump as soon as the anchor changed triangles.
    scene, obj, body, attachment, _ = setup(columns=[(-0.15, 0), (0.04, 0), (0.24, -0.20)])
    for v in obj.data.vertices:
        v.co.z = 0.015
    obj.data.update()
    attachment.max_distance = 0.03
    attachment.use_smooth_crossings = smooth
    attachment.surface_smoothing = width
    attachment.return_time = 10.0
    attachment.settle_group = "Attached"
    scene.render.fps = 120
    scene.use_gravity = True
    scene.gravity = (1.0, 0, 0)
    points = []
    for frame in range(1, 66):
        scene.frame_set(frame)
        points.append(sample(obj)[2])
    points = np.array(points)
    assert points[-1, 0] > 0.07 and points[-1, 2] < 0, points[-1]
    return points


def timed_return(seconds):
    scene, obj, body, attachment, target = setup(substeps=8)
    scene.render.fps = 60
    attachment.return_time = seconds
    np.testing.assert_allclose(attachment.spring_strength * seconds, 0.755, atol=0.0001)
    pin = body.pin_groups[0]
    pin.vertex_group = attachment.vertex_group
    target.keyframe_insert(data_path="location", frame=1)
    target.location.x = -0.10
    target.keyframe_insert(data_path="location", frame=10)
    pin.keyframe_insert(data_path="strength", frame=19)
    pin.strength = 0.0
    pin.keyframe_insert(data_path="strength", frame=20)
    # An unforced 10 cm excursion has about 5 mm left after one Return Time.
    end = 20 + round(seconds * 60)
    result = play(obj, 1, end)
    assert 0.002 < result[2, 0] - (0.007 - 0.10) < 0.008, result[2]


def peak_step_change(points):
    return np.linalg.norm(np.diff(points, n=2, axis=0), axis=1).max()


def lift_cloth():
    scene, obj, body, attachment, target = setup()
    target.modifiers.remove(target.modifiers[0])
    target.modifiers.new("Sheet", 'CLOTH').collision_settings.use_collision = False
    attachment.use_smooth_crossings = True
    body.pin_groups[0].vertex_group = attachment.vertex_group
    obj.keyframe_insert(data_path="location", frame=1)
    obj.location.z = 0.02
    obj.keyframe_insert(data_path="location", frame=16)
    play(obj, 1, 16)
    # Only the source has animated pins. Its moving normal constraint lifts the target.
    assert sample(target)[:, 2].max() > 0.018


def hair_attributes():
    scene, unused, _, _, target = setup()
    bpy.data.objects.remove(unused, do_unlink=True)
    curves = bpy.data.hair_curves.new("Guides")
    curves.add_curves([4, 4])
    curves.attributes.new("Tips", 'FLOAT', 'POINT')
    curves.attributes.new("Freedom", 'FLOAT', 'POINT')
    for guide, y in enumerate((-0.03, 0.03)):
        for j, (x, z) in enumerate([(0, 0.10), (0, 0.08), (-0.02, 0.04), (0.007, GAP)]):
            curves.points[4 * guide + j].position = (x, y, z)
        curves.attributes["Tips"].data[4 * guide + 3].value = 1.0
    curves.attributes["Freedom"].data[7].value = 1.0
    obj = bpy.data.objects.new("Hair", curves)
    scene.collection.objects.link(obj)
    body = obj.modifiers.new("Guides", 'STRAND')
    body.use_collision = False
    body.bending_compliance = 100000.0
    attachment = body.attachments.new()
    attachment.mode = 'SURFACE_SLIDE'
    attachment.target = target
    attachment.point_attribute = "Tips"
    attachment.slide_group = "Freedom"
    attachment.settle_group = "Tips"
    attachment.spring_strength = 0.1
    target.keyframe_insert(data_path="location", frame=1)
    target.location.x = 0.01
    target.keyframe_insert(data_path="location", frame=4)
    for frame in range(1, 5):
        scene.frame_set(frame)
    points = obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data.points
    np.testing.assert_allclose(points[3].position[:], (0.017, -0.03, GAP), atol=0.0001)
    assert points[7].position.x < 0.013
    np.testing.assert_allclose(points[7].position.z, GAP, atol=2e-5)


soft = gravity_pull(1.0, repaint=True)
firm = gravity_pull(3.0)
assert soft[2] > 3 * firm[2], (soft, firm)
brief = release(4, 1, 15, bake=True)
long = release(8, 8, 30, subframes=True)
np.testing.assert_allclose(brief, long, atol=0.0005)
folded_edge(False)
folded_edge(True)
around_corner()
around_opening()
sharp = cross_crease(False, 0.02)
np.testing.assert_allclose(cross_crease(True, 0.0), sharp, atol=1e-6)
rounded = cross_crease(True, 0.02)
wide = cross_crease(True, 0.04)
assert peak_step_change(rounded) < 0.5 * peak_step_change(sharp)
assert np.linalg.norm(wide - rounded, axis=1).max() > 0.0001
timed_return(0.25)
timed_return(0.75)
lift_cloth()
hair_attributes()
print("Painted surface slide checks passed on", DEVICE)
