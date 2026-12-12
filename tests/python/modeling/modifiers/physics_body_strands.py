# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""The Strand modifier on meshes made of edges: cords and necklaces."""

import math

import bpy
import numpy as np


def coords(obj, frame):
    bpy.context.scene.frame_set(frame)
    mesh = obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data
    out = np.empty((len(mesh.vertices), 3))
    mesh.vertices.foreach_get("co", out.ravel())
    return out


def play(obj, last):
    for frame in range(1, last):
        bpy.context.scene.frame_set(frame)
    return coords(obj, last)


def polyline_object(name, points, closed=False):
    count = len(points)
    edges = [(i, i + 1) for i in range(count - 1)]
    if closed:
        edges.append((count - 1, 0))
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(points, edges, [])
    obj = bpy.data.objects.new(name, mesh)
    bpy.context.collection.objects.link(obj)
    return obj


def cord(length=0.4, count=21, z=0.5):
    return [(length * i / (count - 1), 0.0, z) for i in range(count)]


def pin(obj, indices, body):
    group = obj.vertex_groups.new(name="Pin")
    group.add(indices, 1.0, 'REPLACE')
    body.pin_groups[0].vertex_group = "Pin"


def lengths(positions, closed=False):
    out = np.linalg.norm(np.diff(positions, axis=0), axis=1)
    if closed:
        out = np.append(out, np.linalg.norm(positions[0] - positions[-1]))
    return out


def check_hanging():
    """A cord held at one end swings down and hangs without stretching."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    obj = polyline_object("Cord", cord())
    body = obj.modifiers.new("Strand", 'STRAND')
    pin(obj, [0], body)
    rest = coords(obj, 1)
    final = play(obj, 72)
    assert final[-1, 2] < 0.5 - 0.3, final[-1]
    np.testing.assert_allclose(lengths(final), lengths(rest), rtol=0.01)


def droop(bending_compliance):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    obj = polyline_object("Cord", cord(length=0.2))
    body = obj.modifiers.new("Strand", 'STRAND')
    body.bending_compliance = bending_compliance
    pin(obj, [0, 1], body)
    return 0.5 - play(obj, 48)[-1, 2]


def check_bending():
    """A stiffer cord held at one end droops less."""
    stiff = droop(1.0)
    floppy = droop(1000000.0)
    assert stiff < 0.5 * floppy, (stiff, floppy)


def neck_scene(gap=False):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.mesh.primitive_cylinder_add(vertices=24, radius=0.04, depth=0.3, location=(0, 0, 0.15))
    neck = bpy.context.object
    neck.modifiers.new("Collision", 'COLLISION')
    neck.collision.thickness_outer = 0.001
    bpy.ops.mesh.primitive_plane_add(size=0.5, location=(0, 0, 0.05))
    shoulders = bpy.context.object
    shoulders.modifiers.new("Collision", 'COLLISION')
    shoulders.collision.thickness_outer = 0.001
    # With a gap, the ends sit on either side of +X, one segment apart.
    offset = 0.5 if gap else 0.0
    ring = [(0.07 * math.cos(2 * math.pi * (i + offset) / 40),
             0.07 * math.sin(2 * math.pi * (i + offset) / 40), 0.2) for i in range(40)]
    necklace = polyline_object("Necklace", ring, closed=not gap)
    body = necklace.modifiers.new("Strand", 'STRAND')
    body.use_collision = True
    return neck, necklace, body


def check_necklace():
    """A necklace falls around a neck onto the shoulders and stays around the neck as it moves."""
    neck, necklace, body = neck_scene()
    rest = coords(necklace, 1)
    settled = play(necklace, 30)
    expected = 0.05 + 0.001 + body.distance_min + body.radius
    assert abs(settled[:, 2].min() - expected) < 0.004, settled[:, 2].min()
    np.testing.assert_allclose(lengths(settled, True), lengths(rest, True), rtol=0.02)

    neck, necklace, body = neck_scene()
    neck.keyframe_insert("location", frame=20)
    neck.location.x = 0.06
    neck.keyframe_insert("location", frame=40)
    final = play(necklace, 50)
    axis = np.array([0.06, 0.0])
    distance = np.linalg.norm(final[:, :2] - axis, axis=1)
    assert distance.min() > 0.04, distance.min()
    # The neck pushed the necklace along.
    assert final[:, 0].mean() > 0.015, final[:, 0].mean()


def clasp_gap(clasped):
    """An open necklace with its gap facing +X, around a neck that moves toward the gap.
    Return the gap between its ends at the end."""
    neck, necklace, body = neck_scene(gap=True)
    if clasped:
        group = necklace.vertex_groups.new(name="Clasp")
        group.add([0, 39], 1.0, 'REPLACE')
        attachment = body.attachments.new()
        attachment.vertex_group = "Clasp"
        attachment.max_distance = 0.015
    neck.keyframe_insert("location", frame=20)
    neck.location.x = 0.06
    neck.keyframe_insert("location", frame=40)
    final = play(necklace, 50)
    return np.linalg.norm(final[0] - final[39])


def check_clasp():
    """A clasp joins the two ends of one strand, so the neck drags the necklace along instead of
    opening it."""
    step = 2 * math.pi * 0.07 / 40
    clasped = clasp_gap(True)
    assert abs(clasped - step) < 0.3 * step, (clasped, step)
    opened = clasp_gap(False)
    assert opened > 2 * step, (opened, step)


def check_pendant():
    """A heavy cloth tag attached to a cord drags the cord down and stays below it."""
    def sag(attached):
        bpy.ops.wm.read_factory_settings(use_empty=True)
        # A slack cord between its pinned ends, 5 cm lower in the middle.
        xs = [-0.1 + 0.2 * i / 20 for i in range(21)]
        line = polyline_object("Cord", [(x, 0.0, 0.5 - 0.05 * (1 - (x / 0.1) ** 2)) for x in xs])
        body = line.modifiers.new("Strand", 'STRAND')
        body.bending_compliance = 1000000.0
        pin(line, [0, 20], body)
        # A vertical square of cloth whose top edge is 1 mm below the middle of the cord.
        bpy.ops.mesh.primitive_grid_add(x_subdivisions=3, y_subdivisions=3, size=0.02,
                                        location=(0, 0, 0.439), rotation=(math.pi / 2, 0, 0))
        tag = bpy.context.object
        bpy.ops.object.transform_apply(location=True, rotation=True)
        cloth = tag.modifiers.new("Cloth", 'CLOTH')
        # 8 g of cloth, four times the mass of the cord.
        cloth.settings.density = 20.0
        cloth.collision_settings.use_collision = False
        body.use_collision = False
        if attached:
            hook = tag.vertex_groups.new(name="Hook")
            hook.add([v.index for v in tag.data.vertices if v.co.z > 0.448], 1.0, 'REPLACE')
            attachment = cloth.attachments.new()
            attachment.vertex_group = "Hook"
            attachment.target = line
            attachment.max_distance = 0.015
        for frame in range(1, 48):
            bpy.context.scene.frame_set(frame)
        cord = coords(line, 48)
        tag_points = coords(tag, 48)
        return 0.5 - cord[10, 2], 0.5 - tag_points[:, 2].max()

    cord_alone, fallen = sag(False)
    cord_loaded, tag_drop = sag(True)
    assert fallen > 1.0, fallen
    # Its weight pulls the cord from a curve toward a V, which would be 1 cm deeper.
    assert cord_loaded > cord_alone + 0.003, (cord_loaded, cord_alone)
    # The tag's top stays about as far below the cord as it was at rest.
    assert abs(tag_drop - cord_loaded - 0.001) < 0.01, (tag_drop, cord_loaded)


def check_crossing():
    """A cord falling onto a taut one across it comes to rest on top of it."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    lower = [(-0.1 + 0.2 * i / 20, 0.0, 0.3) for i in range(21)]
    upper = [(0.0, -0.1 + 0.2 * i / 20, 0.35) for i in range(21)]
    mesh = bpy.data.meshes.new("Cords")
    edges = [(i, i + 1) for i in range(20)] + [(21 + i, 22 + i) for i in range(20)]
    mesh.from_pydata(lower + upper, edges, [])
    obj = bpy.data.objects.new("Cords", mesh)
    bpy.context.collection.objects.link(obj)
    body = obj.modifiers.new("Strand", 'STRAND')
    body.use_self_collision = True
    # Only the lower cord is held, at both ends.
    pin(obj, [0, 20], body)
    final = play(obj, 30)
    middle_lower = final[10]
    middle_upper = final[31]
    gap = middle_upper[2] - middle_lower[2]
    assert gap > body.self_distance_min, gap


def check_wind():
    """Wind blows a hanging cord sideways."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    points = [(0.0, 0.0, 0.5 - 0.3 * i / 20) for i in range(21)]
    obj = polyline_object("Cord", points)
    body = obj.modifiers.new("Strand", 'STRAND')
    pin(obj, [0], body)
    bpy.ops.object.effector_add(type='WIND', rotation=(0.0, math.pi / 2, 0.0))
    field = bpy.context.object.field
    field.shape = 'PLANE'
    field.strength = 5.0
    # Air pushing on the cord's width, not an acceleration of the whole body.
    field.wind_factor = 1.0
    final = play(obj, 48)
    assert final[-1, 0] > 0.02, final[-1]


def rod_pose(*, curved=False, roll=0, twist=0, cross=1, tip=1, root=1, sample=False):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.render.fps = 60
    scene.use_gravity = not curved
    points = [(0.025 * i, 0.0015 * i * (i - 1) if curved else 0, 0) for i in range(9)]
    obj = polyline_object("Rod", points)
    body = obj.modifiers.new("Rod", 'STRAND')
    pin(obj, [0, 1], body)
    body.use_rods = True
    body.use_collision = False
    body.damping = 8
    body.bending_compliance = 500
    body.twist_compliance = 100
    body.tip_radius_ratio = tip
    body.root_stiffness = root
    body.cross_stiffness = cross
    for frame, t in ((1, 0), (25, 1), (60, 1)):
        body.root_roll = roll * t
        body.rest_twist = twist * t
        body.keyframe_insert('root_roll', frame=frame)
        body.keyframe_insert('rest_twist', frame=frame)
    for frame in range(1, 61):
        scene.frame_set(frame)
        if sample and frame in (2, 10, 25, 30):
            scene.frame_set(frame, subframe=0.5)
            obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
    final = coords(obj, 60)
    scene.frame_set(1)
    np.testing.assert_allclose(coords(obj, 60), final, atol=1e-6)
    return final


def check_rods():
    rest = rod_pose(curved=True)
    np.testing.assert_allclose(rest, [(0.025 * i, 0.0015 * i * (i - 1), 0) for i in range(9)], atol=1e-6)
    rolled = rod_pose(curved=True, roll=1)
    np.testing.assert_allclose(rolled[-1], [0.2, 0.084 * math.cos(1), 0.084 * math.sin(1)], atol=0.001)
    twisted = rod_pose(curved=True, twist=1)
    assert 0.01 < twisted[-1, 2] < rolled[-1, 2], twisted
    np.testing.assert_allclose(lengths(twisted), lengths(rest), rtol=0.001)
    np.testing.assert_allclose(rod_pose(curved=True, twist=1, sample=True), twisted, atol=1e-6)
    drop = -rod_pose()[-1, 2]
    for pose in (rod_pose(cross=5), rod_pose(root=10), rod_pose(tip=0.2)):
        assert 0 < -pose[-1, 2] < 0.8 * drop, (pose, drop)


check_rods()
check_hanging()
check_bending()
check_necklace()
check_crossing()
check_wind()
check_clasp()
check_pendant()
print("Strand checks passed")
