# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Pinches: animated colliders and characters crush flesh and cloth further than it can give way.
The contacts give up softly and the bodies come back out once the pinch lets go."""

import bpy
import numpy as np

characters = {}
exec(open(__file__.replace("physics_body_pinch.py", "physics_body_characters.py")).read().split(
    "\ncheck_characters_hold_each_other_off()")[0], characters)
coords = characters["coords"]


def collider_box(name, size, keys):
    """A box with Collision physics whose center height follows \\a keys of (frame, height)."""
    bpy.ops.mesh.primitive_cube_add(size=size)
    box = bpy.context.object
    box.name = name
    box.modifiers.new("Collision", 'COLLISION')
    box.collision.thickness_outer = 0.001
    box.collision.cloth_friction = 50.0
    for frame, z in keys:
        box.location.z = z
        box.keyframe_insert("location", frame=frame)
    return box


def play(obj, frames):
    """The positions at each frame, and the largest distance any point moved between frames."""
    history = {}
    jumps = {}
    previous = None
    for frame in frames:
        points = coords(obj, frame)
        assert np.isfinite(points).all(), frame
        if previous is not None:
            jumps[frame] = float(np.linalg.norm(points - previous, axis=1).max())
        history[frame] = previous = points
    return history, jumps


def check_cloth_clamp():
    """A sheet lying on a box is clamped by a second box that comes down onto the first, holds
    and lifts off again. No point of the sheet gets lost inside a box, and the sheet ends up
    lying on the lower box again."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    # Keep the five substeps used by this cloth contact regression.
    bpy.context.scene.physics_substeps = 5
    collider_box("Lower", 0.1, [(1, 0.0)])
    collider_box("Upper", 0.1, [(1, 0.14), (20, 0.1), (30, 0.1), (40, 0.14)])
    bpy.ops.mesh.primitive_grid_add(x_subdivisions=13, y_subdivisions=13, size=0.16,
                                    location=(0, 0, 0.06))
    sheet = bpy.context.object
    cloth = sheet.modifiers.new("Cloth", 'CLOTH')
    cloth.collision_settings.distance_min = 0.005
    clearance = 0.005 + 0.001
    history, _ = play(sheet, range(1, 61))
    middle = np.flatnonzero(np.linalg.norm(history[1][:, :2], axis=1) < 0.03)
    for frame in range(20, 31):
        squeezed = history[frame][middle, 2]
        # Pressed between the boxes, the sheet gives way into them by at most its clearance.
        assert squeezed.min() > 0.05 - clearance - 0.002, (frame, squeezed.min())
        assert squeezed.max() < 0.05 + clearance + 0.002, (frame, squeezed.max())
    for frame in range(45, 61):
        points = history[frame]
        over = (np.abs(points[:, 0]) < 0.048) & (np.abs(points[:, 1]) < 0.048)
        # Back on top of the lower box, nothing left inside it.
        assert points[over, 2].min() > 0.05, (frame, points[over, 2].min())
        assert abs(points[middle, 2].mean() - (0.05 + clearance)) < 0.002, points[middle, 2].mean()
    assert np.abs(history[60] - history[50]).max() < 0.002


def crush(depth):
    """A flesh block pinned at its bottom, and a narrower press that comes down to \\a depth above
    the pinned bottom at frame 20, holds and lifts off again by frame 40."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    flesh, body = characters["block"]("Flesh", (0, 0, 0.03), 0.015)
    local = np.array([v.co for v in flesh.data.vertices])
    characters["group"](flesh, "Bottom", np.flatnonzero(local[:, 2] < -0.029))
    body.use_floor = False
    body.pin_groups.new().vertex_group = "Bottom"
    collider_box("Press", 0.04, [(1, 0.09), (20, depth + 0.02), (30, depth + 0.02), (40, 0.09)])
    rest = coords(flesh, 1)
    history, jumps = play(flesh, range(1, 61))
    # Once the press is gone, the flesh is back in its rest shape, sagging a little, and it
    # settles. After a hard crush, its corners still ring a little.
    assert np.linalg.norm(history[60] - rest, axis=1).max() < 0.002
    assert np.abs(history[60] - history[50]).max() < 0.002
    return history, jumps


def check_flesh_crush():
    """A press crushing flesh by a quarter moves it smoothly. Crushed by half, the flesh can't
    flow aside fast enough and the contacts give way, and it still recovers."""
    _, jumps = crush(0.045)
    # The press moves up to 4 mm per frame.
    assert max(jumps.values()) < 0.006, max(jumps.values())
    crush(0.03)


def check_characters_squeeze():
    """Two characters squeeze into each other by a third of their flesh and step back. Their
    fronts stay apart, and they let go of each other."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bodies = []
    for name, x, direction in (("A", -0.05, 1.0), ("B", 0.05, -1.0)):
        flesh, middle = characters["character"](name, x, direction, 0.04)
        bone = bpy.data.objects[name + " Rig"].pose.bones["Bone"]
        bone.location = (0, 0, 0)
        bone.keyframe_insert("location", frame=40)
        bodies.append((flesh, middle))
    (flesh_a, front_a), (flesh_b, front_b) = bodies
    for frame in range(1, 61):
        a = coords(flesh_a, frame)
        b = coords(flesh_b, frame)
        assert np.isfinite(a).all() and np.isfinite(b).all(), frame
        gaps = characters["front_gaps"](a, front_a, b, front_b)
        assert gaps.min() > -0.003, (frame, gaps.min())
    assert gaps.mean() > 0.035, gaps.mean()


check_cloth_clamp()
check_flesh_crush()
check_characters_squeeze()
print("Pinch checks passed")
