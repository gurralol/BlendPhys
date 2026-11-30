# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Mirror a tetrahedral mesh and simulate the whole volume with a Tetrahedral Soft Body."""

from collections import Counter
from itertools import combinations

import bpy
import numpy as np


def reset():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.context.scene.frame_set(1)


def half_cube(method, quarter=False):
    """A unit cube that touches the X = 0 plane (and the Y = 0 plane for a quarter)."""
    bpy.ops.mesh.primitive_cube_add(size=1, location=(0, 0, 3))
    obj = bpy.context.object
    for v in obj.data.vertices:
        v.co.x += 0.5
        if quarter:
            v.co.y += 0.5
    volume = obj.modifiers.new("Volume", 'TETRAHEDRALIZE')
    volume.method = method
    volume.target_size = 0.5
    return obj


def mirror(obj, axes=(True, False, False), merge=True, bisect=(False, False, False)):
    mod = obj.modifiers.new("Mirror", 'MIRROR')
    mod.use_axis = axes
    mod.use_mirror_merge = merge
    mod.use_bisect_axis = bisect
    return mod


def evaluated(obj):
    return obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data


def positions(mesh):
    return np.array([v.co[:] for v in mesh.vertices])


def cells_of(mesh):
    ab = mesh.attributes[".blendphys_tet_ab"].data
    cd = mesh.attributes[".blendphys_tet_cd"].data
    cells = [(*a.value, *c.value) for a, c in zip(ab, cd)]
    return np.array([cell for cell in cells if cell != (-1, -1, -1, -1)])


def check_volume(mesh, total, pieces):
    points = positions(mesh)
    cells = cells_of(mesh)
    assert np.array_equal(np.unique(cells), np.arange(len(points)))
    a, b, c, d = points[cells].transpose(1, 0, 2)
    volumes = np.einsum("ij,ij->i", b - a, np.cross(c - a, d - a)) / 6
    assert np.all(volumes > 0), "mirrored cells must keep a positive orientation"
    np.testing.assert_allclose(volumes.sum(), total, rtol=2e-5)
    assert len({tuple(sorted(cell)) for cell in cells.tolist()}) == len(cells)
    # The surface is exactly the boundary of the cells: no face is inside the volume, and none is
    # missing.
    faces_per_triangle = Counter(tuple(sorted(face)) for cell in cells.tolist()
                                 for face in combinations(cell, 3))
    boundary = {face for face, count in faces_per_triangle.items() if count == 1}
    surface = [tuple(sorted(p.vertices)) for p in mesh.polygons]
    assert all(len(face) == 3 for face in surface)
    assert len(surface) == len(set(surface))
    assert set(surface) == boundary
    # Count the separate volumes through shared cell vertices.
    parent = list(range(len(points)))

    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i
    for cell in cells.tolist():
        for v in cell[1:]:
            parent[find(v)] = find(cell[0])
    assert len({find(i) for i in range(len(points))}) == pieces


def falls(obj):
    rest = positions(evaluated(obj))
    obj.modifiers.new("Body", 'TETRAHEDRAL_SOFT_BODY')
    bpy.context.scene.frame_set(1)
    bpy.context.scene.frame_set(6)
    moved = positions(evaluated(obj))
    assert np.all(moved[:, 2] < rest[:, 2] - 0.1), "the soft body must simulate the mirrored mesh"


for method in ('CONFORM', 'RADIAL'):
    # Merged on the plane: one volume, with the two caps on the plane removed.
    reset()
    obj = half_cube(method)
    mirror(obj)
    mesh = evaluated(obj)
    check_volume(mesh, 2, 1)
    assert not any(abs(p.center.x) < 1e-6 and abs(p.normal.x) > 0.999 for p in mesh.polygons)
    falls(obj)

    # Without merging, the mirror image is a second, separate volume.
    reset()
    obj = half_cube(method)
    mirror(obj, merge=False)
    check_volume(evaluated(obj), 2, 2)
    falls(obj)

    # Two axes mirror the already mirrored cells again.
    reset()
    obj = half_cube(method, quarter=True)
    mirror(obj, axes=(True, True, False))
    check_volume(evaluated(obj), 4, 1)
    falls(obj)

    # Applied tetrahedra are mirrored the same way.
    reset()
    obj = half_cube(method)
    assert bpy.ops.object.modifier_apply(modifier="Volume") == {'FINISHED'}
    mirror(obj)
    check_volume(evaluated(obj), 2, 1)

# Bisect cuts through cells, which then can't be kept.
reset()
obj = half_cube('CONFORM')
mirror(obj, bisect=(True, False, False))
assert ".blendphys_tet_ab" not in evaluated(obj).attributes

print("Verified mirrored tetrahedral volumes")
