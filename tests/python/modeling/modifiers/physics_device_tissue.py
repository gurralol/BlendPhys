# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Human-scale CUDA precision benchmark. Run with -- CUDA or -- CPU."""

from itertools import combinations, permutations
import json
import math
from statistics import median
import sys
from time import perf_counter

import bpy
import numpy as np
from mathutils.bvhtree import BVHTree


def layer(name, radii, offset, modulus):
    # Split each annular brick on a consistent diagonal, including across the seam.
    n, length = 24, 40
    r, z, angle = np.meshgrid(radii, np.linspace(0, 0.30, length + 1),
                              np.arange(n) * (2 * math.pi / n), indexing='ij')
    xyz = np.stack((r * np.cos(angle), r * np.sin(angle), z), axis=-1).reshape(-1, 3)
    ids = np.arange(len(xyz)).reshape(r.shape)
    ids = np.concatenate((ids, ids[:, :, :1]), axis=2)
    cells = []
    for order in permutations(range(3)):
        corner = [slice(None, -1)] * 3
        tet = [ids[tuple(corner)]]
        for axis in order:
            corner[axis] = slice(1, None)
            tet.append(ids[tuple(corner)])
        cells.append(np.stack(tet, axis=-1).reshape(-1, 4))
    cells = np.concatenate(cells).astype(np.int32)
    reverse = np.linalg.det(xyz[cells[:, 1:]] - xyz[cells[:, :1]]) < 0
    cells[reverse, :2] = cells[reverse, :2][:, ::-1]
    faces = cells[:, [[1, 2, 3], [0, 3, 2], [0, 1, 3], [0, 2, 1]]].reshape(-1, 3)
    _, index, count = np.unique(np.sort(faces), axis=0, return_index=True, return_counts=True)
    boundary = faces[np.sort(index[count == 1])]
    edges = cells[:, list(combinations(range(4), 2))].reshape(-1, 2)
    edges = np.unique(np.sort(edges), axis=0)
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(xyz.tolist(), edges.tolist(), boundary.tolist())
    for key, pair in (("ab", cells[:, :2]), ("cd", cells[:, 2:])):
        data = np.full((len(mesh.edges), 2), -1, dtype=np.int32)
        data[:len(pair)] = pair
        attr = mesh.attributes.new(".blendphys_tet_" + key, 'INT32_2D', 'EDGE')
        attr.data.foreach_set("value", data.ravel())
    obj = bpy.data.objects.new(name, mesh)
    obj.location.x = offset
    bpy.context.collection.objects.link(obj)
    obj.vertex_groups.new(name="Inner").add(ids[0, :, :-1].ravel().tolist(), 1, 'REPLACE')
    body = obj.modifiers.new("Simulation", 'TETRAHEDRAL_SOFT_BODY')
    body.young_modulus = modulus
    body.poisson_ratio = 0.42
    body.damping = 24
    body.use_collision = False
    return obj, body, cells, boundary


def arm(offset=0):
    bpy.ops.object.armature_add(location=(offset, 0, 0), enter_editmode=True)
    rig = bpy.context.object
    rig.data.edit_bones[0].tail = (0, 0, 0.30)
    bpy.ops.object.mode_set(mode='OBJECT')
    bone = rig.pose.bones[0]
    bone.rotation_mode = 'XYZ'
    for frame, angle in ((1, 0), (25, math.radians(30))):
        bone.rotation_euler.x = angle
        bone.keyframe_insert("rotation_euler", frame=frame)
    muscle = layer("Muscle", np.linspace(0.008, 0.038, 5), offset, 45000)
    fat = layer("Fat", np.linspace(0.0385, 0.05, 3), offset, 12000)
    pin = muscle[1].pin_groups.new()
    pin.vertex_group = "Inner"
    pin.object = rig
    pin.bone = bone.name
    bond = fat[1].attachments.new()
    bond.vertex_group = "Inner"
    bond.target = muscle[0]
    bond.max_distance = 0.002
    bond.strength = 1
    return muscle, fat


def measure(device, offset):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.physics_device = device
    layers = arm(offset)
    timings, history = [], []
    for frame in range(1, 76):
        start = perf_counter()
        scene.frame_set(frame)
        graph = bpy.context.evaluated_depsgraph_get()
        points = []
        for obj, *_ in layers:
            coords = np.empty(3 * len(obj.data.vertices), dtype=np.float32)
            obj.evaluated_get(graph).data.vertices.foreach_get("co", coords)
            points.append(coords.reshape(-1, 3).astype(float))
        timings.append(perf_counter() - start)
        history.append(points)
    group = graph.scene_eval.physics_groups[0]
    assert group.tetrahedra == sum(len(layer[2]) for layer in layers), group.tetrahedra
    assert group.embedded_points > 0
    assert device == 'AUTO' or group.active_device == device, group.active_device
    volumes, motion = [], []
    for i, (_, _, cells, _) in enumerate(layers):
        path = np.array([points[i] for points in history])
        assert np.isfinite(path).all()
        assert np.linalg.norm(path[-1] - path[0], axis=1).max() > 0.1
        motion.append(float(np.linalg.norm(np.diff(path[24:], axis=0), axis=2).max()))
        x = path[-1]
        volumes.append(float(np.linalg.det(x[cells[:, 1:]] - x[cells[:, :1]]).sum() / 6))
    surface = BVHTree.FromPolygons(history[-1][0].tolist(), layers[0][3].tolist(), all_triangles=True)
    inside = 0
    for vertex in history[-1][1]:
        point, normal, _, distance = surface.find_nearest(vertex)
        inside += int(distance > 1e-6 and np.dot(vertex - point, normal) < 0)
    print(json.dumps(dict(scene="tissue", device=group.active_device, offset=offset,
                          cells=group.tetrahedra, median_s=median(timings[1:]), volumes=volumes,
                          hold_mm=1000 * max(motion), inside=inside)), flush=True)


if __name__ == "__main__":
    for distance in (0, 50):
        measure(sys.argv[sys.argv.index("--") + 1] if "--" in sys.argv else 'CUDA', distance)
