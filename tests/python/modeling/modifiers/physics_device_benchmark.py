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


def benchmark(scene_name, setup):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    device = sys.argv[sys.argv.index("--") + 1] if "--" in sys.argv else 'CPU'
    if hasattr(bpy.context.scene, "physics_device"):
        bpy.context.scene.physics_device = device
    elif device != 'CPU':
        raise RuntimeError("This binary only supports CPU physics")
    objects = setup()
    timings = []
    for frame in range(1, 41):
        start = perf_counter()
        bpy.context.scene.frame_set(frame)
        depsgraph = bpy.context.evaluated_depsgraph_get()
        for obj in objects:
            evaluated = obj.evaluated_get(depsgraph)
            vertices = evaluated.data.vertices
            coords = np.empty(3 * len(vertices), dtype=np.float32)
            vertices.foreach_get("co", coords)
            assert np.isfinite(coords).all() and np.isfinite(np.array(evaluated.matrix_world)).all()
        timings.append(perf_counter() - start)
    hosts = [md.active_physics_device for obj in objects
             for md in obj.evaluated_get(depsgraph).modifiers
             if getattr(md, "active_physics_device", 'NONE') != 'NONE']
    if hasattr(bpy.context.scene, "physics_device") and scene_name != "rigid_stack":
        assert hosts and (device == 'AUTO' or set(hosts) == {device}), hosts
    print(json.dumps(dict(scene=scene_name, requested=device, hosts=hosts,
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


benchmark("hug", lambda: hug(0.015, 7))
benchmark("dense_hug", lambda: hug(0.0075, 17))
benchmark("rigid_stack", rigid)
