# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Measure shear, stretch, compression, strain energy and damped flight at equal times."""

from itertools import permutations, product
import math
import sys

import bpy
import numpy as np

DEVICE = sys.argv[sys.argv.index("--") + 1] if "--" in sys.argv else 'CPU'


def lattice(n):
    """Split each cube around its long diagonal into six equal-volume cells."""
    rest = np.indices((n + 1,) * 3).reshape((3, -1)).T / n * 0.1
    cells = []
    strides = ((n + 1) ** 2, n + 1, 1)
    for index in product(range(n), repeat=3):
        a = sum(i * j for i, j in zip(index, strides))
        for x, y, z in permutations(strides):
            cell = [a, a + x, a + x + y, a + x + y + z]
            if np.linalg.det(rest[cell[1:]] - rest[a]) < 0:
                cell[1], cell[2] = cell[2], cell[1]
            cells.append(cell)
    return rest, np.array(cells, dtype=np.int32)


def block(rest, cells, mode):
    mesh = bpy.data.meshes.new("Lattice")
    mesh.from_pydata(rest, [], cells[:, :3].tolist())
    centers = mesh.attributes.new(".blendphys_tet_center", 'INT', 'FACE')
    centers.data.foreach_set("value", cells[:, 3].copy())
    obj = bpy.data.objects.new(mode, mesh)
    bpy.context.collection.objects.link(obj)
    body = obj.modifiers.new("Material", 'TETRAHEDRAL_SOFT_BODY')
    body.use_collision = False
    body.damping = 2 if mode == 'free' else 16
    body.young_modulus = 20000
    body.poisson_ratio = 0.3
    if mode != 'free':
        pins = obj.vertex_groups.new(name="Fixed")
        pins.add(np.flatnonzero(rest[:, 2] == (0.1 if mode == 'stretch' else 0)).tolist(), 1.0, 'REPLACE')
        body.pin_vertex_group = pins.name
    return obj


def strain(rest, cells, positions):
    # Cell edges are rows. Transpose the solution to get the deformation gradient.
    def edges(x):
        return x[cells[:, 1:]] - x[cells[:, 0, None]]

    deformation = np.linalg.solve(edges(rest), edges(positions)).transpose(0, 2, 1)
    volume = np.linalg.det(deformation)
    assert np.min(volume) > 0
    green = (deformation.transpose(0, 2, 1) @ deformation - np.eye(3)) / 2
    dev = green - green.trace(axis1=1, axis2=2)[:, None, None] * np.eye(3) / 3
    shear = 20000 / (2 * (1 + 0.3))
    bulk = 20000 / (3 * (1 - 2 * 0.3))
    energy = shear * (dev ** 2).sum((1, 2)) + 0.5 * bulk * (volume - 1) ** 2
    return 2 * green[:, 0, 2].mean(), energy.mean()


def measure(n, steps, fps):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.physics_device = DEVICE
    scene.physics_groups[0].show_diagnostics = True
    scene.physics_substeps = steps
    scene.render.fps = fps
    scene.gravity = (3, 0, -9.81)
    rest, cells = lattice(n)
    objects = [block(rest, cells, mode) for mode in ('stretch', 'compress', 'free')]
    # Half a second, on a whole tick at every tested rate.
    for frame in range(1, fps // 2 + 2):
        scene.frame_set(frame)
    graph = bpy.context.evaluated_depsgraph_get()
    group = graph.scene_eval.physics_groups[0]
    assert group.inverted_cells == 0 and group.peak_strain > 0
    assert group.state_kib > 0
    assert group.active_device == DEVICE and group.tetrahedra == 3 * len(cells)
    result = []
    for i, obj in enumerate(objects):
        x = np.array([v.co[:] for v in obj.evaluated_get(graph).data.vertices])
        if i == 2:
            # From rest under constant acceleration and linear drag of 2/s.
            distance = -(x - rest)[:, 2]
            np.testing.assert_allclose(distance, 9.81 * math.exp(-1) / 4, rtol=0.01)
            result.append(distance.mean())
            continue
        shear, energy = strain(rest, cells, x)
        free_face = rest[:, 2] == (0 if i == 0 else 0.1)
        displacement = -(x - rest)[free_face, 2].mean()
        result.extend((shear * (-1 if i == 0 else 1), displacement, energy))
    assert np.all(np.array(result) > 0), result
    print(n, steps, fps, np.round(result, 7), flush=True)
    return result


def compare(samples, tolerance):
    change = np.ptp(samples, axis=0) / np.min(samples, axis=0)
    assert np.all(change < tolerance), change


for rate in (24, 60, 120):
    samples = np.array([[measure(n, steps, rate) for n in (3, 4, 5)] for steps in (8, 32)])
    for resolutions in samples:
        compare(resolutions, 0.10)
    compare(samples, 0.05)
    if rate == 24:
        reference = samples
    else:
        np.testing.assert_allclose(samples, reference, rtol=1e-5)
