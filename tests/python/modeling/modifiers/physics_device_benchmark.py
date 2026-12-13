# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Run with BlendPhys -b --factory-startup --python-exit-code 1 --python this.py."""

import json
import runpy
import sys
from pathlib import Path
from statistics import median
from time import perf_counter

import bpy
import numpy as np


def benchmark(scene_name, setup, *, measure_edit=False):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    device = sys.argv[sys.argv.index("--") + 1] if "--" in sys.argv else 'CPU'
    if hasattr(bpy.context.scene, "physics_device"):
        bpy.context.scene.physics_device = device
    elif device != 'CPU':
        raise RuntimeError("This binary only supports CPU physics")
    objects = setup()

    def evaluate(frame):
        start = perf_counter()
        bpy.context.scene.frame_set(frame)
        depsgraph = bpy.context.evaluated_depsgraph_get()
        for obj in objects:
            evaluated = obj.evaluated_get(depsgraph)
            vertices = evaluated.data.vertices
            coords = np.empty(3 * len(vertices), dtype=np.float32)
            vertices.foreach_get("co", coords)
            assert np.isfinite(coords).all() and np.isfinite(np.array(evaluated.matrix_world)).all()
        return perf_counter() - start

    timings = [evaluate(frame) for frame in range(1, 41)]
    depsgraph = bpy.context.evaluated_depsgraph_get()
    groups = {g.identifier: {"name": g.name, "device": g.active_device,
                             "particles": g.particles, "tetrahedra": g.tetrahedra,
                             "cloth_faces": g.cloth_faces, "strand_edges": g.strand_edges,
                             "embedded_points": g.embedded_points, "rigid_bodies": g.rigid_bodies,
                             "last_solve_ms": g.solve_ms}
              for g in depsgraph.scene_eval.physics_groups if g.active_device != 'NONE'}
    if scene_name == "rigid_stack" and hasattr(depsgraph.scene_eval.rigidbody_world, "active_physics_device"):
        active = depsgraph.scene_eval.rigidbody_world.active_physics_device
        assert active == ('CPU' if device == 'AUTO' else device), active
        groups["standalone"] = {"device": active}
    elif hasattr(bpy.context.scene, "physics_device") and scene_name != "rigid_stack":
        assert groups and (device == 'AUTO' or all(g["device"] == device for g in groups.values())), groups
    if measure_edit:
        assert len(groups) == (2 if scene_name == "unrelated_independent" else 1), groups
    edit = {}
    if measure_edit:
        # Measure the rebuild and replay after editing only A's material.
        bpy.context.scene.frame_set(1)
        start = perf_counter()
        objects[0].modifiers["Simulation"].density *= 1.25
        evaluate(1)
        edit["edit_update_s"] = perf_counter() - start
        edit["edit_playback_s"] = sum(evaluate(frame) for frame in range(2, 41))
    print(json.dumps(dict(scene=scene_name, requested=device, groups=groups, **edit,
                          vertices=sum(len(o.data.vertices) for o in objects),
                          first_s=timings[0], median_s=median(timings[1:]), total_s=sum(timings))),
          flush=True)


def hug(target_size, grid):
    dressed = runpy.run_path(str(Path(__file__).with_name("physics_body_hug.py")))["dressed"]
    objects = []
    for name, x, direction in (("A", -0.05, 1), ("B", 0.05, -1)):
        flesh, _, vest = dressed(name, x, direction, 0.026, target_size, grid)
        objects.extend((flesh, vest))
    return objects


def rigid():
    objects = []
    for i in range(17):
        bpy.ops.mesh.primitive_cube_add(size=1, location=(0, 0, i * 1.05))
        obj = bpy.context.object
        bpy.ops.rigidbody.object_add(type='ACTIVE' if i else 'PASSIVE')
        obj.rigid_body.collision_shape = 'BOX'
        objects.append(obj)
    return objects


def unrelated(joint):
    dressed = runpy.run_path(str(Path(__file__).with_name("physics_body_hug.py")))["dressed"]
    objects = []
    for name, x in (("A", -1.0), ("B", 1.0)):
        flesh, _, vest = dressed(name, x, 1, 0.026)
        if not joint and name == "B":
            group = bpy.context.scene.physics_groups.new("B")
            group.assign(flesh)
            group.assign(vest)
        flesh.modifiers["Simulation"].use_collision = joint
        vest.modifiers["Cloth"].collision_settings.use_collision = joint
        objects.extend((flesh, vest))
    return objects


if "--tissue" in sys.argv:
    tissue = runpy.run_path(str(Path(__file__).with_name("physics_device_tissue.py")))
    for offset in (0, 50):
        tissue["measure"](sys.argv[sys.argv.index("--") + 1], offset)
elif "--world-groups" in sys.argv:
    benchmark("unrelated_independent", lambda: unrelated(False), measure_edit=True)
    benchmark("unrelated_joint", lambda: unrelated(True), measure_edit=True)
else:
    benchmark("hug", lambda: hug(0.015, 7))
    benchmark("dense_hug", lambda: hug(0.0075, 17))
    benchmark("rigid_stack", rigid)
