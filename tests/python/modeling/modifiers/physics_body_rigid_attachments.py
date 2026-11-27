# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Attachments between rigid bodies and deformable bodies, from either side: a pendant on a
necklace, and a cloth strip held to an animated rigid body."""

import bpy
import numpy as np


def coords(obj, frame):
    bpy.context.scene.frame_set(frame)
    depsgraph = bpy.context.evaluated_depsgraph_get()
    evaluated = obj.evaluated_get(depsgraph)
    mesh = evaluated.data
    out = np.empty((len(mesh.vertices), 3))
    mesh.vertices.foreach_get("co", out.ravel())
    matrix = np.array(evaluated.matrix_world)
    return out @ matrix[:3, :3].T + matrix[:3, 3]


def transform(obj, frame):
    bpy.context.scene.frame_set(frame)
    return np.array(obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).matrix_world)


def play(last):
    for frame in range(1, last + 1):
        bpy.context.scene.frame_set(frame)


def group(obj, name, indices):
    vertex_group = obj.vertex_groups.new(name=name)
    vertex_group.add(list(indices), 1.0, 'REPLACE')


def necklace():
    """A strand hanging in an arc between two held ends, with no collisions of its own."""
    count = 21
    xs = [-0.1 + 0.2 * i / (count - 1) for i in range(count)]
    points = [(x, 0.0, 0.2 - 0.06 * (1.0 - (x / 0.1) ** 2)) for x in xs]
    mesh = bpy.data.meshes.new("Necklace")
    mesh.from_pydata(points, [(i, i + 1) for i in range(count - 1)], [])
    obj = bpy.data.objects.new("Necklace", mesh)
    bpy.context.collection.objects.link(obj)
    strand = obj.modifiers.new("Strand", 'STRAND')
    strand.use_collision = False
    group(obj, "Ends", (0, count - 1))
    strand.pin_groups[0].vertex_group = "Ends"
    return obj, strand


def pendant():
    bpy.ops.mesh.primitive_cube_add(size=0.02, location=(0.0, 0.0, 0.14 - 0.011))
    obj = bpy.context.object
    obj.name = "Pendant"
    bpy.ops.rigidbody.object_add(type='ACTIVE')
    obj.rigid_body.collision_shape = 'BOX'
    obj.rigid_body.mass = 0.05
    group(obj, "Hook", [v.index for v in obj.data.vertices if v.co.z > 0.0])
    return obj


def middle_after(attach):
    """The necklace's middle height after it settles, with a pendant attached by \\a attach:
    None, "pendant" or "necklace"."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    line, strand = necklace()
    weight = None
    if attach:
        weight = pendant()
        if attach == "pendant":
            attachment = weight.rigid_body.new_attachment()
            attachment.vertex_group = "Hook"
            attachment.target = line
        else:
            group(line, "Middle", (9, 10, 11))
            attachment = strand.attachments.new()
            attachment.vertex_group = "Middle"
            attachment.target = weight
        attachment.max_distance = 0.02
    play(60)
    points = coords(line, 60)
    if weight is not None:
        top = transform(weight, 60) @ np.array([0.0, 0.0, 0.01, 1.0])
        assert np.linalg.norm(top[:3] - points[10]) < 0.02, (top, points[10])
    return points[10][2]


def check_pendant_drags_necklace():
    """A pendant attached from its own side or from the necklace's pulls the arc down."""
    free = middle_after(None)
    for side in ("pendant", "necklace"):
        loaded = middle_after(side)
        assert loaded < free - 0.003, (side, free, loaded)


def check_cloth_follows_rigid_body():
    """A cloth strip held to an animated rigid body moves along with it."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.mesh.primitive_cube_add(size=0.04, location=(0.0, 0.0, 0.1))
    holder = bpy.context.object
    bpy.ops.rigidbody.object_add(type='PASSIVE')
    holder.rigid_body.collision_shape = 'BOX'
    holder.rigid_body.kinematic = True
    holder.keyframe_insert("location", frame=1)
    holder.location.x = 0.2
    holder.keyframe_insert("location", frame=24)
    bpy.ops.mesh.primitive_grid_add(x_subdivisions=5, y_subdivisions=5, size=0.04,
                                    location=(0.0, 0.0, 0.07))
    strip = bpy.context.object
    cloth = strip.modifiers.new("Cloth", 'CLOTH')
    cloth.collision_settings.use_collision = False
    top = [v.index for v in strip.data.vertices if v.co.y > 0.019]
    group(strip, "Top", top)
    attachment = cloth.attachments.new()
    attachment.vertex_group = "Top"
    attachment.target = holder
    attachment.max_distance = 0.02
    play(36)
    points = coords(strip, 36)
    held = points[top]
    assert abs(held[:, 0].mean() - 0.2) < 0.01, held[:, 0].mean()
    assert abs(held[:, 2].mean() - 0.07) < 0.01, held[:, 2].mean()
    # The rest of the strip hangs below.
    assert points[:, 2].min() < 0.05, points[:, 2].min()


check_pendant_drags_necklace()
check_cloth_follows_rigid_body()
print("Rigid attachment checks passed")
