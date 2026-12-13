# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Measure the same material patch on each pad. Run with -- --full for the full sweep."""

import json
from pathlib import Path
import runpy
import sys
import time

import bpy
import numpy as np
from mathutils import Vector
from mathutils.bvhtree import BVHTree
from mathutils.geometry import barycentric_transform


def patch_displacement(mesh, rest, final):
    # Equal-area quadrature over the central 40 mm disk. Locate the samples in
    # the undeformed surface once, so sliding does not change the measured area.
    faces = [p.vertices[:] for p in mesh.polygons]
    tree = BVHTree.FromPolygons(rest.tolist(), faces, all_triangles=True)
    offsets = []
    for x in range(-19, 20, 2):
        for y in range(-19, 20, 2):
            if x * x + y * y > 400:
                continue
            point, _, face, distance = tree.find_nearest(Vector((x, y, 40)) * 0.001)
            assert face is not None and distance < 1e-6, (x, y, distance)
            a, b, c = faces[face]
            endpoint = barycentric_transform(point, Vector(rest[a]), Vector(rest[b]), Vector(rest[c]),
                                               Vector(final[a]), Vector(final[b]), Vector(final[c]))
            offsets.append(endpoint.z - point.z)
    assert np.isfinite(offsets).all()
    group = bpy.context.evaluated_depsgraph_get().scene_eval.physics_groups[0]
    assert group.tetrahedra > 0 and group.cloth_faces > 0
    assert group.particles > len(mesh.vertices)
    assert group.strand_edges == group.rigid_bodies == 0
    assert group.solve_ms >= 0
    return float(np.mean(offsets))


def benchmark(pad_lift, size, high_quality, fps, substeps):
    start = time.perf_counter()
    attached, loose = (pad_lift(strength, substeps, size=size, high_quality=high_quality,
                                fps=fps, sample=patch_displacement) for strength in (1, 0))
    print(json.dumps(dict(size_mm=size * 1000, high_quality=high_quality, fps=fps, substeps=substeps,
                          lift_mm=1000 * (attached - loose), loose_mm=1000 * loose,
                          seconds=time.perf_counter() - start)), flush=True)
    return attached - loose


if __name__ == "__main__":
    pad_lift = runpy.run_path(str(Path(__file__).with_name("tetrahedral_softbody_attachments.py")))["pad_lift"]
    full = "--full" in sys.argv
    for target, quality in ((0.02, False), (0.02, True), (0.015, True), (0.01, True)):
        # Integer multiples of 24 sample the same animation and endpoint exactly.
        for rate in ((24, 48, 120) if full else (24,)):
            for steps in ((4, 8, 16, 32) if full else (8, 32)):
                benchmark(pad_lift, target, quality, rate, steps)
