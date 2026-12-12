# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Hair: a Curves object with the Strand modifier. Its guides swing with a moving head, settle,
and rest on the shoulders and on cloth."""

import math

import bpy
import numpy as np


def curve_points(obj, frame):
    bpy.context.scene.frame_set(frame)
    curves = obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data
    out = np.empty((len(curves.points), 3))
    curves.points.foreach_get("position", out.ravel())
    matrix = np.array(obj.matrix_world)
    return out @ matrix[:3, :3].T + matrix[:3, 3]


def mesh_points(obj, frame):
    bpy.context.scene.frame_set(frame)
    mesh = obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data
    out = np.empty((len(mesh.vertices), 3))
    mesh.vertices.foreach_get("co", out.ravel())
    matrix = np.array(obj.matrix_world)
    return out @ matrix[:3, :3].T + matrix[:3, 3]


def play(last):
    for frame in range(1, last):
        bpy.context.scene.frame_set(frame)


def hair(name, roots, length=0.15, count=16, direction=(1.0, 0.0, 0.0)):
    """Straight guides from each root, sticking out sideways."""
    curves = bpy.data.hair_curves.new(name)
    curves.add_curves([count] * len(roots))
    direction = np.array(direction)
    positions = []
    for root in roots:
        for i in range(count):
            positions.append(np.array(root) + direction * length * i / (count - 1))
    curves.points.foreach_set("position", np.array(positions).ravel())
    obj = bpy.data.objects.new(name, curves)
    bpy.context.collection.objects.link(obj)
    return obj, count


def head_scene():
    """A head (a Collision sphere) above shoulders (a Collision plane), with two guides growing
    sideways from its top."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.mesh.primitive_uv_sphere_add(radius=0.1, location=(0, 0, 0.5))
    head = bpy.context.object
    head.modifiers.new("Collision", 'COLLISION')
    # A thin margin, since the roots sit on the scalp.
    head.collision.thickness_outer = 0.001
    bpy.ops.mesh.primitive_plane_add(size=1.0, location=(0, 0, 0.3))
    shoulders = bpy.context.object
    shoulders.modifiers.new("Collision", 'COLLISION')
    guides, count = hair("Hair", [(0.0, -0.02, 0.6), (0.0, 0.02, 0.6)])
    strand = guides.modifiers.new("Strand", 'STRAND')
    # Hair bends far more easily than a cord, and air stops it quickly.
    strand.bending_compliance = 100000.0
    strand.damping = 5.0
    return head, shoulders, guides, strand, count


def check_supported():
    """Curves objects accept the Strand modifier."""
    _, _, guides, strand, _ = head_scene()
    assert strand is not None and strand.type == 'STRAND'


def check_settle():
    """Guides growing sideways from the top of the head fall, drape over it and settle, while
    their roots stay put."""
    head, _, guides, strand, count = head_scene()
    rest = curve_points(guides, 1)
    play(46)
    before = curve_points(guides, 46)
    final = curve_points(guides, 48)
    roots = [0, count]
    np.testing.assert_allclose(final[roots], rest[roots], atol=1e-6)
    # A 15 cm guide draped over a 10 cm head drops a few centimeters, not its whole length.
    tips = [count - 1, 2 * count - 1]
    assert (final[tips, 2] < 0.6 - 0.04).all(), final[tips]
    assert np.abs(final - before).max() < 0.002, np.abs(final - before).max()
    lengths = np.linalg.norm(np.diff(final[:count], axis=0), axis=1).sum()
    assert abs(lengths - 0.15) < 0.005, lengths
    # The guides lie on the head instead of passing through it.
    distance = np.linalg.norm(final - [0, 0, 0.5], axis=1)
    assert distance.min() > 0.1, distance.min()


def check_follow_head():
    """Moving the head and its hair together carries the roots along, and the guides swing."""
    head, _, guides, strand, count = head_scene()
    for obj in (head, guides):
        obj.keyframe_insert("location", frame=1)
        obj.location.x += 0.1
        obj.keyframe_insert("location", frame=12)
    play(12)
    moved = curve_points(guides, 12)
    roots = [0, count]
    np.testing.assert_allclose(moved[roots, 0], [0.1, 0.1], atol=1e-6)
    # The tips lag behind the roots while the head moves.
    tips = [count - 1, 2 * count - 1]
    assert (moved[tips, 0] < 0.1 + 0.1).all()


def check_rest_on_cloth():
    """A long guide growing sideways from the head falls onto a cloth sheet held above the
    shoulders and rests on it."""
    head, shoulders, guides, strand, count = head_scene()
    bpy.data.objects.remove(guides)
    guides, count = hair("Long", [(0.05, 0.0, 0.40)], length=0.2, direction=(1, 0, 0))
    guides.modifiers.new("Strand", 'STRAND').bending_compliance = 100000.0
    bpy.ops.mesh.primitive_grid_add(x_subdivisions=9, y_subdivisions=9, size=0.4,
                                    location=(0.15, 0, 0.35))
    sheet = bpy.context.object
    group = sheet.vertex_groups.new(name="Edges")
    group.add([v.index for v in sheet.data.vertices
               if max(abs(v.co.x), abs(v.co.y)) > 0.199], 1.0, 'REPLACE')
    cloth = sheet.modifiers.new("Cloth", 'CLOTH')
    cloth.settings.vertex_group_mass = "Edges"
    play(40)
    strands = curve_points(guides, 40)
    cloth_points = mesh_points(sheet, 40)
    near = np.linalg.norm(cloth_points[:, :2] - [0.15, 0.0], axis=1) < 0.05
    assert strands[:, 2].min() > cloth_points[near, 2].min() - 0.002, (
        strands[:, 2].min(), cloth_points[near, 2].min())


def check_tip_attachment(mask):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    obj, count = hair("Guides", [(0, -0.02, 0), (0, 0.02, 0)])
    strand = obj.modifiers.new("Strand", 'STRAND')
    strand.use_collision = False
    strand.bending_compliance = 100000.0
    bpy.ops.mesh.primitive_plane_add(size=0.1, location=(0.15, 0, 0),
                                     rotation=(0, math.pi / 2, 0))
    target = bpy.context.object
    target.modifiers.new("Anchor", 'COLLISION')
    target.keyframe_insert("location", frame=1)
    target.location.z = 0.025
    target.keyframe_insert("location", frame=12)
    attachment = strand.attachments.new()
    attachment.target = target
    attachment.max_distance = 0.002
    if mask:
        attr = obj.data.attributes.new("Tips", mask, 'POINT')
        attr.data[count - 1].value = True if mask == 'BOOLEAN' else 0.25
        attachment.point_attribute = attr.name
    play(12)
    heights = curve_points(obj, 12)[[count - 1, 2 * count - 1], 2]
    assert abs(heights[0] - 0.025) < 0.0001, heights
    if mask:
        assert heights[1] < -0.01, heights
    else:
        assert abs(heights[1] - 0.025) < 0.0001, heights


def rod_guides(compliance):
    """Two clumps of tapered guides follow their roots without linking across groups."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    roots = [(0, y, 0) for y in (0, 0.04, 0.12, 0.16)]
    obj, count = hair("Clumps", roots, count=9)
    strand = obj.modifiers.new("Strand", 'STRAND')
    strand.use_rods = True
    strand.use_collision = False
    strand.clump_size = 2
    strand.clump_strength = 0.8
    strand.tip_radius_ratio = 0.4
    strand.damping = 8
    strand.bending_compliance = compliance
    rest = curve_points(obj, 1)
    play(25)
    final = curve_points(obj, 25)
    np.testing.assert_allclose(final[::count], rest[::count], atol=1e-6)
    tips = final[count - 1::count]
    np.testing.assert_allclose(final[1::count], rest[1::count], atol=1e-6)
    assert (np.linalg.norm(tips[::2] - tips[1::2], axis=1) < 0.02).all(), tips
    np.testing.assert_allclose(tips[2:] - tips[:2], [[0, 0.12, 0]] * 2, atol=1e-4)
    return -tips[:, 2]


def check_rod_guides():
    stiff = rod_guides(5000)
    soft = rod_guides(100000)
    assert (stiff > 0).all() and (soft > 2 * stiff).all(), (stiff, soft)
    assert (soft > 0.02).all(), soft


check_rod_guides()
check_supported()
for point_mask in (None, 'BOOLEAN', 'FLOAT'):
    check_tip_attachment(point_mask)
check_settle()
check_follow_head()
check_rest_on_cloth()
print("Hair checks passed")
