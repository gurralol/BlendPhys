# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Exercise quality changes on a skinned character, a mechanism and a free jiggle chain."""

import math
from pathlib import Path
import runpy
import sys

import bpy
import numpy as np


DEVICE = sys.argv[sys.argv.index("--") + 1] if "--" in sys.argv else 'CPU'
LAST = 14


def fixture(name):
    return runpy.run_path(str(Path(__file__).with_name(name + ".py")))


def character():
    rig, flesh = fixture("physics_body_character")["build_jiggle_scene"](True, single_rig=True)
    scene = bpy.context.scene
    scene.physics_frame_end = LAST
    scene.physics_substeps = 7
    group = scene.physics_groups[0]
    group.effective_substeps = 4

    def read(graph):
        pose = rig.evaluated_get(graph).pose.bones["Jiggle"].matrix
        mesh = flesh.evaluated_get(graph).data
        xyz = np.empty(3 * len(mesh.vertices), dtype=np.float32)
        mesh.vertices.foreach_get("co", xyz)
        return np.concatenate((xyz, np.array(pose).ravel()))

    return group.point_cache, read


def mechanism():
    tools = fixture("physics_rigid_constraints")
    scene = tools["reset"]()
    anchor = tools["box"]((0, 0, 3), scale=(0.2,) * 3, kind='PASSIVE')
    door = tools["box"]((0.6, 0, 3), scale=(1, 0.5, 0.05))
    tools["constraint"]('HINGE', anchor, door, (0, 0, 3), rotation=(math.pi / 2, 0, 0))
    world = scene.rigidbody_world
    world.substeps_per_frame = 4
    world.point_cache.frame_end = LAST
    return world.point_cache, lambda graph: np.array(door.evaluated_get(graph).matrix_world).ravel()


def jiggle():
    rig, constraints = fixture("physics_body_jiggle")["swinging_rig"](chain=2)
    for constraint in constraints:
        constraint.substeps = 4
        constraint.use_world = False
    return None, lambda graph: np.array(rig.evaluated_get(graph).pose.bones["Jiggle1"].matrix).ravel()


def check(build, quality):
    cache, read = build()
    scene = bpy.context.scene
    assert scene.physics_quality == 'STANDARD'
    scene.physics_device = DEVICE
    scene.physics_quality = quality

    def sample(frame):
        scene.frame_set(frame)
        graph = bpy.context.evaluated_depsgraph_get()
        return read(graph)

    def play():
        result = np.array([sample(i) for i in range(1, LAST + 1)])
        assert np.isfinite(result).all() and np.max(np.ptp(result, axis=0)) > 1e-5
        for frame in (6, 13, 3, LAST):
            np.testing.assert_array_equal(sample(frame), result[frame - 1])
        return result

    live = play()
    if build == character:
        assert bpy.context.evaluated_depsgraph_get().scene_eval.physics_groups[0].active_device == DEVICE
    elif build == mechanism:
        assert bpy.context.evaluated_depsgraph_get().scene_eval.rigidbody_world.active_physics_device == DEVICE

    scene.frame_set(1)
    saved_info = cache.info if cache is not None else None
    scene.physics_quality = 'PREVIEW'
    preview = play()
    if cache is not None:
        assert cache.info == saved_info, (saved_info, cache.info)
        assert not cache.is_baked
    assert not np.array_equal(preview, live), (build.__name__, quality)
    scene.frame_set(1)
    scene.physics_quality = quality
    np.testing.assert_array_equal(play(), live)

    if cache is not None:
        # Even when launched from the cheaper preview, the bake must match Standard.
        if quality == 'STANDARD':
            scene.frame_set(1)
            scene.physics_quality = 'PREVIEW'
            np.testing.assert_array_equal(play(), preview)
        with bpy.context.temp_override(point_cache=cache):
            assert bpy.ops.ptcache.bake(bake=True) == {'FINISHED'}
        assert cache.is_baked
        scene.physics_quality = 'PREVIEW'
        for frame in (LAST, 4, 12, 1, 7):
            np.testing.assert_allclose(sample(frame), live[frame - 1], atol=1e-5, rtol=0)
        assert cache.is_baked
    print(build.__name__, quality, DEVICE, "replay and isolation passed", flush=True)
    return live, preview


for setup in (mechanism, jiggle, character):
    standard, preview = check(setup, 'STANDARD')
    high, repeated = check(setup, 'HIGH')
    np.testing.assert_array_equal(preview, repeated)
    assert not np.array_equal(standard, high), setup.__name__


def check_group_clock():
    # A freely falling, undamped cell has a distinct analytic displacement for
    # every number of semi-implicit Euler steps. Measure the clock through motion.
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.physics_device = DEVICE
    scene.physics_substeps = 1
    scene.gravity = (0, 0, -9)
    group = scene.physics_groups[0]
    mesh = bpy.data.meshes.new("Clock")
    mesh.from_pydata([(0, 0, 0), (1, 0, 0), (0, 1, 0), (0, 0, 1)], [], [(0, 1, 2)])
    mesh.attributes.new(".blendphys_tet_center", 'INT', 'FACE').data[0].value = 3
    obj = bpy.data.objects.new("Free fall", mesh)
    scene.collection.objects.link(obj)
    body = obj.modifiers.new("Free fall", 'TETRAHEDRAL_SOFT_BODY')
    body.use_collision = body.use_floor = False
    body.damping = 0

    def sample(frame):
        scene.frame_set(frame)
        graph = bpy.context.evaluated_depsgraph_get()
        return obj.evaluated_get(graph).data.vertices[0].co.z

    def check_rate(fps, base, steps):
        scene.render.fps = fps
        scene.render.fps_base = base
        dt = scene.render.fps_base / fps / steps
        heights = np.array([sample(i) for i in range(1, LAST + 1)])
        ticks = np.arange(LAST) * steps
        np.testing.assert_allclose(heights, -9 * dt * dt * ticks * (ticks + 1) / 2, atol=1e-6)
        assert bpy.context.evaluated_depsgraph_get().scene_eval.physics_groups[0].active_device == DEVICE
        for frame in (4, 13, 2, LAST):
            assert sample(frame) == heights[frame - 1]
        scene.frame_set(1)
        return heights

    default = check_rate(30, 1.0, 2)
    group.effective_substeps = 0
    assert group.override_substeps and group.effective_substeps == 0 and scene.physics_substeps == 1
    draft = check_rate(30, 1.0, 1)
    assert not np.array_equal(default, draft)
    check_rate(24, 1.001, 1)
    check_rate(12, 1.0, 2)
    scene.physics_quality = 'HIGH'
    np.testing.assert_array_equal(check_rate(30, 1.0, 2), default)
    scene.physics_quality = 'STANDARD'
    group.override_substeps = False
    np.testing.assert_array_equal(check_rate(30, 1.0, 2), default)
    print("Group draft, fixed clock and replay passed", DEVICE, flush=True)


check_group_clock()
