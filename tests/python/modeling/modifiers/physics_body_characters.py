# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Characters in one world: each is a rig carrying a finely meshed flesh block, and the blocks of
different characters touch and hold each other off, also under a steady load."""

import bpy
import numpy as np

# The test bodies are a few centimeters across, so they keep a clearance to match.
CLEARANCE = 0.003


def coords(obj, frame):
    bpy.context.scene.frame_set(frame)
    depsgraph = bpy.context.evaluated_depsgraph_get()
    evaluated = obj.evaluated_get(depsgraph)
    mesh = evaluated.data
    out = np.empty((len(mesh.vertices), 3))
    mesh.vertices.foreach_get("co", out.ravel())
    matrix = np.array(evaluated.matrix_world)
    return out @ matrix[:3, :3].T + matrix[:3, 3]


def group(obj, name, indices):
    vertex_group = obj.vertex_groups.new(name=name)
    vertex_group.add([int(i) for i in indices], 1.0, 'REPLACE')


def block(name, location, target_size):
    """A 6 cm cube of flesh."""
    bpy.ops.mesh.primitive_cube_add(size=0.06, location=location)
    flesh = bpy.context.object
    flesh.name = name
    volume = flesh.modifiers.new("Volume", 'TETRAHEDRALIZE')
    volume.allow_surface_modifications = True
    volume.target_size = target_size
    bpy.ops.object.modifier_apply(modifier="Volume")
    body = flesh.modifiers.new("Simulation", 'TETRAHEDRAL_SOFT_BODY')
    body.use_collision = True
    body.distance_min = CLEARANCE
    return flesh, body


def character(name, x, direction, step=0.026, target_size=0.015):
    """A character at \\a x facing along \\a direction that walks \\a step toward it from frame 1
    to 20. Its flesh block is held at its back by its rig's bone. Returns the flesh and the indices
    of the middle of its front, away from the edges."""
    bpy.ops.object.armature_add(location=(x, 0, 0))
    rig = bpy.context.object
    rig.name = name + " Rig"
    bone = rig.pose.bones["Bone"]
    bone.keyframe_insert("location", frame=1)
    bone.location = (direction * step, 0, 0)
    bone.keyframe_insert("location", frame=20)

    flesh, body = block(name + " Flesh", (x, 0, 0.1), target_size)
    local = np.array([v.co for v in flesh.data.vertices])
    group(flesh, "Back", np.flatnonzero(local[:, 0] * direction < -0.029))
    body.use_floor = False
    body.pin_groups.new().vertex_group = "Back"
    body.pin_groups[0].object = rig
    body.pin_groups[0].bone = "Bone"
    middle = (local[:, 0] * direction > 0.029) & (np.abs(local[:, 1]) < 0.021) & (
        np.abs(local[:, 2]) < 0.021)
    return flesh, np.flatnonzero(middle)


def front_gaps(a, front_a, b, front_b):
    """For each point of the middle of A's front, how far it is behind B's front, measured at the
    nearest point of the middle of B's front across the contact."""
    pa = a[front_a]
    pb = b[front_b]
    across = np.linalg.norm(pa[:, None, 1:] - pb[None, :, 1:], axis=2)
    nearest = pb[np.argmin(across, axis=1)]
    return nearest[:, 0] - pa[:, 0]


def walk_into_each_other(target_a, target_b):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    flesh_a, front_a = character("A", -0.05, 1.0, target_size=target_a)
    flesh_b, front_b = character("B", 0.05, -1.0, target_size=target_b)
    rest_a = coords(flesh_a, 1)
    rest_b = coords(flesh_b, 1)
    history = [(coords(flesh_a, frame), coords(flesh_b, frame)) for frame in range(1, 41)]
    for frame, (a, b) in enumerate(history, start=1):
        assert np.isfinite(a).all() and np.isfinite(b).all(), frame
        gaps = front_gaps(a, front_a, b, front_b)
        # The fronts never cross, and the contact keeps most of its clearance under the load.
        assert gaps.min() > 0.5 * CLEARANCE, (frame, gaps.min())
    a, b = history[-1]
    gaps = front_gaps(a, front_a, b, front_b)
    assert abs(gaps.mean() - CLEARANCE) < 0.001, gaps.mean()
    # Without the other character, each front would end 6 mm past the middle. Each was pressed
    # back about as much as the other.
    dent_a = 0.026 - (a[front_a, 0] - rest_a[front_a, 0]).mean()
    dent_b = 0.026 + (b[front_b, 0] - rest_b[front_b, 0]).mean()
    # They hold still once the walk is over.
    late = np.array([np.concatenate(pair) for pair in history[29:]])
    assert np.abs(late - late[-1]).max() < 0.001, np.abs(late - late[-1]).max()
    return dent_a, dent_b


def check_characters_hold_each_other_off():
    """Two characters of the same build walk into each other. Their flesh keeps its clearance
    and both are dented alike."""
    dent_a, dent_b = walk_into_each_other(0.015, 0.015)
    assert dent_a > 0.005 and dent_b > 0.005, (dent_a, dent_b)
    assert abs(dent_a - dent_b) < 0.1 * max(dent_a, dent_b), (dent_a, dent_b)


def check_different_resolutions():
    """A finely and a coarsely meshed character hold each other off as well."""
    dent_a, dent_b = walk_into_each_other(0.015, 0.03)
    assert dent_a > 0.003 and dent_b > 0.003, (dent_a, dent_b)


def check_stacked_bodies_rest():
    """A finely meshed block dropped onto another one comes to rest on top of it."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    lower, lower_body = block("Lower", (0, 0, 0.03), 0.015)
    lower_body.use_floor = True
    upper, upper_body = block("Upper", (0, 0, 0.12), 0.015)
    upper.rotation_euler.z = 0.5236
    for body in (lower_body, upper_body):
        body.self_friction = 50.0
    lower_top = np.flatnonzero(coords(lower, 1)[:, 2] > 0.059)
    for frame in (10, 20, 30, 40):
        top = coords(lower, frame)[lower_top]
        up = coords(upper, frame)
        # The upper block's corners hang over the edges. Its points over the lower block stay on
        # it: above the nearest point of its top, which is dented under the load.
        over = up[(np.abs(up[:, 0]) < 0.025) & (np.abs(up[:, 1]) < 0.025)]
        across = np.linalg.norm(over[:, None, :2] - top[None, :, :2], axis=2)
        heights = over[:, 2] - top[np.argmin(across, axis=1), 2]
        assert heights.min() > 0.5 * CLEARANCE, (frame, heights.min())
    center = coords(upper, 40).mean(axis=0)
    assert np.linalg.norm(center[:2]) < 0.01, center
    assert 0.08 < center[2] < 0.1, center


check_characters_hold_each_other_off()
check_different_resolutions()
check_stacked_bodies_rest()
print("Character world checks passed")
