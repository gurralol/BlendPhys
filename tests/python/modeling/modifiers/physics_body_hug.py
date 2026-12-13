# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Two dressed characters hug: each is a rig carrying a flesh block with a vest bound to its
front, and they press into each other. The scene plays back stably."""

import os

import bpy
import numpy as np

characters = {}
exec(open(__file__.replace("physics_body_hug.py", "physics_body_characters.py")).read().split(
    "\ncheck_characters_hold_each_other_off()")[0], characters)
coords = characters["coords"]
CLEARANCE = characters["CLEARANCE"]


def apply_preset(subdir, name, menu, **context):
    path = os.path.join(bpy.utils.preset_paths(subdir)[0], name + ".py")
    with bpy.context.temp_override(**context):
        bpy.ops.script.execute_preset(filepath=path, menu_idname=menu)


def dressed(name, x, direction, step, target_size=0.015, grid=7):
    """A character with a vest bound all over to its flesh's front, 1 mm in front of it. The
    flesh and the vest use the Flesh and Cotton presets."""
    flesh, middle = characters["character"](name, x, direction, step, target_size)
    apply_preset("tetrahedral_soft_body", "Flesh", "PHYSICS_PT_tetrahedral_soft_body_presets",
                 object=flesh, active_object=flesh)
    bpy.ops.mesh.primitive_grid_add(x_subdivisions=grid, y_subdivisions=grid, size=0.06,
                                    location=(x + direction * 0.031, 0, 0.1),
                                    rotation=(0, 1.5707963, 0))
    vest = bpy.context.object
    vest.name = name + " Vest"
    characters["group"](vest, "All", range(len(vest.data.vertices)))
    cloth = vest.modifiers.new("Cloth", 'CLOTH')
    apply_preset("cloth", "Cotton", "CLOTH_PT_presets", cloth=cloth)
    cloth.collision_settings.distance_min = CLEARANCE
    attachment = cloth.attachments.new()
    attachment.vertex_group = "All"
    attachment.target = flesh
    attachment.max_distance = 0.005
    return flesh, middle, vest


def positions(objects, frame):
    return [coords(obj, frame) for obj in objects]


def check_dressed_characters_hug():
    """Walking into each other, the characters press their vests together. The vests never
    cross, each stays on its own flesh, and once the walk is over they all hold still. Played
    back from the cache, every frame comes out the same."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    flesh_a, front_a, vest_a = dressed("A", -0.05, 1.0, 0.026)
    flesh_b, front_b, vest_b = dressed("B", 0.05, -1.0, 0.026)
    objects = (flesh_a, vest_a, flesh_b, vest_b)
    history = {frame: positions(objects, frame) for frame in range(1, 41)}
    for frame, (fa, va, fb, vb) in history.items():
        for points in (fa, va, fb, vb):
            assert np.isfinite(points).all(), frame
        # Pressed together, the vests keep a good part of their clearance, measured at the
        # nearest point of the other vest across the contact. Their lower corners sag past each
        # other below the flesh.
        gaps = characters["front_gaps"](va, np.arange(len(va)), vb, np.arange(len(vb)))
        assert gaps.min() > CLEARANCE / 3, (frame, gaps.min())
        # Each vest stays in front of its own flesh.
        assert va[:, 0].mean() > fa[front_a, 0].mean(), frame
        assert vb[:, 0].mean() < fb[front_b, 0].mean(), frame
    fa, va, fb, vb = history[40]
    # They pressed into each other: without the other, each front would end 6 mm past the middle.
    assert fa[front_a, 0].mean() < -0.001 and fb[front_b, 0].mean() > 0.001
    late = np.array([np.concatenate(history[frame]) for frame in range(30, 41)])
    assert np.abs(late - late[-1]).max() < 0.001, np.abs(late - late[-1]).max()
    # Playing back from the cache, backwards and forwards.
    for frame in (40, 25, 10, 33):
        again = positions(objects, frame)
        for before, after in zip(history[frame], again):
            np.testing.assert_array_equal(before, after)


def bonded_islands(separate):
    """Two zero-offset membranes must only refresh points on their own character."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    objects = []
    for name, direction in (("A", 1), ("B", -1)):
        x = -direction * 0.1
        flesh, _, vest = dressed(name, x, direction, 0.018)
        vest.location.x = x + direction * 0.03
        objects.extend((flesh, vest))
        if separate and name == "B":
            group = scene.physics_groups.new("B")
            group.assign(flesh)
            group.assign(vest)
    history = [np.concatenate(positions(objects, frame)) for frame in range(1, 13)]
    groups = bpy.context.evaluated_depsgraph_get().scene_eval.physics_groups
    assert sum(g.embedded_points for g in groups) == sum(len(v.data.vertices) for v in objects[1::2])
    return history


def check_wake_on_contact():
    """A free body at rest in zero gravity wakes when a rig presses into it."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.context.scene.gravity = (0, 0, 0)
    characters["character"]("Moving", -0.04, 1)
    target, body = characters["block"]("Resting", (0.04, 0, 0.1), 0.015)
    body.use_floor = False
    history = np.array([coords(target, frame) for frame in range(1, 25)])
    np.testing.assert_allclose(history[5], history[0], atol=1e-7)
    assert (history[-1, :, 0] - history[0, :, 0]).mean() > 0.001
    np.testing.assert_array_equal(coords(target, 5), history[4])
    np.testing.assert_array_equal(coords(target, 24), history[-1])


if __name__ == "__main__":
    check_dressed_characters_hug()
    together = bonded_islands(False)
    np.testing.assert_array_equal(together, bonded_islands(False))
    # Separate groups can round differently when exporting float mesh coordinates.
    np.testing.assert_allclose(together, bonded_islands(True), atol=1e-8, rtol=0)
    check_wake_on_contact()
    print("Hug checks passed")
