# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Soft bodies that simulate in the world of another soft body object."""

import bpy
import numpy as np


def coords(obj, frame):
    bpy.context.scene.frame_set(frame)
    mesh = obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data
    out = np.empty((len(mesh.vertices), 3))
    mesh.vertices.foreach_get("co", out.ravel())
    return out


def world_coords(obj, frame):
    local = coords(obj, frame)
    matrix = np.array(obj.matrix_world)
    return local @ matrix[:3, :3].T + matrix[:3, 3]


def play(objects, last):
    for frame in range(1, last):
        bpy.context.scene.frame_set(frame)
    return [world_coords(obj, last) for obj in objects]


def add_body(name, location, size=0.04):
    bpy.ops.mesh.primitive_cube_add(size=size)
    obj = bpy.context.object
    obj.name = name
    obj.modifiers.new("Volume", 'TETRAHEDRALIZE').target_size = size / 2
    bpy.ops.object.modifier_apply(modifier="Volume")
    obj.location = location
    body = obj.modifiers.new("Simulation", 'TETRAHEDRAL_SOFT_BODY')
    return obj, body


def two_bodies(shared):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    host, host_body = add_body("Host", (0, 0, 0.1))
    member, member_body = add_body("Member", (0.3, 0, 0.15))
    member_body.floor_height = 0.02
    if shared:
        member_body.world_object = host
    return host, member, host_body, member_body


def check_pass_through():
    """Bodies that don't touch move exactly as they would alone."""
    alone = play(two_bodies(False)[:2], 30)
    together = play(two_bodies(True)[:2], 30)
    for a, b in zip(alone, together):
        np.testing.assert_array_equal(a, b)
    # The member did fall onto its own floor.
    assert abs(together[1][:, 2].min() - 0.02) < 1e-4, together[1][:, 2].min()


def check_scrubbing():
    """Jumping back and forth replays the same run."""
    host, member, _, _ = two_bodies(True)
    first = play([host, member], 30)
    world_coords(member, 10)
    again = [world_coords(host, 30), world_coords(member, 30)]
    for a, b in zip(first, again):
        np.testing.assert_array_equal(a, b)


def check_edits():
    """Moving a member at the start frame and changing its settings later both update."""
    host, member, _, member_body = two_bodies(True)
    start = world_coords(member, 1)
    member.location.x += 0.1
    moved = world_coords(member, 1)
    np.testing.assert_allclose(moved - start, [[0.1, 0, 0]] * len(start), atol=1e-6)

    play([host, member], 30)
    member_body.floor_height = 0.05
    raised = world_coords(member, 30)
    assert abs(raised[:, 2].min() - 0.05) < 1e-4, raised[:, 2].min()


def check_leaving():
    """A body that leaves the world simulates on its own again."""
    alone = play(two_bodies(False)[:2], 20)[1]
    host, member, _, member_body = two_bodies(True)
    play([host, member], 20)
    member_body.world_object = None
    np.testing.assert_array_equal(play([member], 20)[0], alone)


check_pass_through()
check_scrubbing()
check_edits()
check_leaving()
print("Tetrahedral soft body world checks passed")
