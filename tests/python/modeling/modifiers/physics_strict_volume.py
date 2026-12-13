# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Final signed volume, exact pins and rejected frames on a two-cell fixture."""

import os
from pathlib import Path
import sys
import tempfile

import bpy
import numpy as np


DEVICE = sys.argv[sys.argv.index("--") + 1] if "--" in sys.argv else 'CPU'
MODE = os.environ.get("BLENDPHYS_STRICT_VOLUME")
assert MODE in ("1", "2"), MODE


def build(vertices, cells, held):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.render.fps = 60
    scene.physics_substeps = 1
    scene.physics_frame_end = 4
    scene.physics_device = DEVICE
    scene.physics_groups[0].show_diagnostics = True
    mesh = bpy.data.meshes.new("Cells")
    mesh.from_pydata(vertices.tolist(), [], [cell[:3] for cell in cells])
    centers = mesh.attributes.new(".blendphys_tet_center", 'INT', 'FACE')
    centers.data.foreach_set("value", [cell[3] for cell in cells])
    obj = bpy.data.objects.new("Tissue", mesh)
    scene.collection.objects.link(obj)
    pins = obj.vertex_groups.new(name="Fixed")
    pins.add(held, 1.0, 'REPLACE')
    body = obj.modifiers.new("Physics", 'TETRAHEDRAL_SOFT_BODY')
    body.pin_vertex_group = pins.name
    body.use_collision = False
    body.use_floor = False
    body.iterations = 1
    body.young_modulus = 3.0
    return scene, obj


def sample(obj, frame):
    bpy.context.scene.frame_set(frame)
    graph = bpy.context.evaluated_depsgraph_get()
    group = graph.scene_eval.physics_groups[0]
    points = np.array([v.co[:] for v in obj.evaluated_get(graph).data.vertices])
    assert np.isfinite(points).all()
    return points, group


def shared_vertices():
    # Two neighboring cells with one movable corner in their common face.
    vertices = np.array(((0, 0, 0), (1, 0, 0), (0, 0.25, 0), (0, 0, 1), (0, -0.25, 0))) / 64
    cells = np.array(((0, 1, 2, 3), (0, 1, 3, 4)))
    scene, obj = build(vertices, cells.tolist(), [1, 2, 3, 4])
    scene.gravity = (0, 0, 0)
    # The last floor projection flips both cells. Their gradients have opposing Y
    # components, so correcting the second can invert the first again.
    obj.modifiers[0].use_floor = True
    obj.modifiers[0].floor_height = 1 / 32

    def signed(x):
        return np.linalg.det(x[cells[:, 1:]] - x[cells[:, 0, None]])

    rest, _ = sample(obj, 1)
    assert np.min(signed(rest)) > 0
    result, group = sample(obj, 2)
    assert group.active_device == DEVICE and group.tetrahedra == 2
    assert group.inverted_cells == 0
    np.testing.assert_array_equal(result[1:], rest[1:])
    assert result[0, 2] == 1 / 32
    assert result[0, 0] < -1 / 64
    ratios = signed(result) / signed(rest)
    assert np.min(ratios) > 0, ratios
    sample(obj, 1)
    np.testing.assert_array_equal(sample(obj, 2)[0], result)


def fixed_pins(directory):
    vertices = np.array(((0, 0, 0), (1, 0, 0), (0, 1, 0), (0, 0, 1))) / 8
    scene, obj = build(vertices, [(0, 1, 2, 3)], [0, 1, 2, 3])
    obj.shape_key_add(name="Basis")
    flip = obj.shape_key_add(name="Invert")
    flip.data[3].co.z *= -1
    # Frame 2 has J = 1/512, below the repair margin but strictly positive.
    # No amount of subdivision can satisfy the frame 3 targets and keep J positive.
    for frame, value in ((1, 0.0), (2, 0.5 - 1 / 1024), (3, 1.0), (4, 1.0)):
        flip.value = value
        flip.keyframe_insert("value", frame=frame)
    scene.frame_set(1)
    bpy.ops.wm.save_as_mainfile(filepath=str(directory / "volume.blend"))
    cache = scene.physics_groups[0].point_cache
    cache.use_disk_cache = True

    def files():
        return {p.name: p.read_bytes() for p in (directory / "blendcache_volume").glob("*.bphys")}

    sample(obj, 1)
    near, group = sample(obj, 2)
    assert group.active_device == DEVICE and group.tetrahedra == 1
    assert group.inverted_cells == 0
    vertices[3, 2] /= 512
    np.testing.assert_array_equal(near, vertices)
    accepted = files()
    assert accepted, cache.info
    invalid, group = sample(obj, 3)
    if MODE == "1":
        assert group.active_device == DEVICE and group.inverted_cells == 1
        assert invalid[3, 2] == -0.125
        assert len(files()) > len(accepted)
    else:
        assert group.active_device == 'NONE'
        assert files() == accepted
        _, group = sample(obj, 4)
        assert group.active_device == 'NONE'
        assert files() == accepted
        assert not cache.is_baked

        # Both lock paths must reject the incomplete take. A failed frame may not
        # be filled in by interpolation from a later successful one.
        for bake in (bpy.ops.ptcache.bake, bpy.ops.ptcache.bake_all):
            scene.frame_set(1)
            with bpy.context.temp_override(point_cache=cache):
                try:
                    bake(bake=True)
                except RuntimeError as error:
                    assert "Strict volume solve failed" in str(error), error
                else:
                    raise AssertionError("Baked a rejected frame")
            assert not cache.is_baked
            assert not any("_000003_" in f or "_000004_" in f for f in files())

        # Converting a live cache bypasses both bakers. It must not lock gaps either.
        with bpy.context.temp_override(point_cache=cache):
            try:
                bpy.ops.ptcache.bake_from_cache()
            except RuntimeError as error:
                assert "Missing physics frame" in str(error), error
            else:
                raise AssertionError("Converted an incomplete cache")
        assert not cache.is_baked

        # Correct the impossible target. The same group must now be usable.
        scene.frame_set(1)
        obj.data.shape_keys.animation_data_clear()
        flip.value = 0.0
        with bpy.context.temp_override(point_cache=cache):
            assert bpy.ops.ptcache.bake(bake=True) == {'FINISHED'}
        assert cache.is_baked
        vertices[3, 2] = 0.125
        np.testing.assert_array_equal(sample(obj, 4)[0], vertices)
        with bpy.context.temp_override(point_cache=cache):
            assert bpy.ops.ptcache.free_bake() == {'FINISHED'}
            for frame in range(1, 5):
                sample(obj, frame)
            assert bpy.ops.ptcache.bake_from_cache() == {'FINISHED'}
        assert cache.is_baked


def interior_collapse():
    # The fully pinned cell makes a half turn in one tick. Both endpoints
    # have J = 1, but the two animated edges vanish halfway through.
    vertices = np.array(((0, 0, 0), (1, 0, 0), (0, 1, 0), (0, 0, 1))) / 8
    scene, obj = build(vertices, [(0, 1, 2, 3)], [0, 1, 2, 3])
    obj.shape_key_add(name="Basis")
    turn = obj.shape_key_add(name="Turn")
    turn.data[1].co.x *= -1
    turn.data[2].co.y *= -1
    for frame, value in ((1, 0.0), (2, 1.0)):
        turn.value = value
        turn.keyframe_insert("value", frame=frame)
    sample(obj, 1)
    result, group = sample(obj, 2)
    if MODE == "1":
        assert group.active_device == DEVICE and group.inverted_cells == 0
        assert result[1, 0] == -0.125 and result[2, 1] == -0.125
    else:
        assert group.active_device == 'NONE'


def fiber_volume():
    # A heavy load on a soft, fully mobile apex tests the bulk row. Its
    # three other corners remain fixed. Measure against a passive solid.
    vertices = np.array(((0, 0, 0), (1, 0, 0), (0, 1, 0), (0, 0, 1))) / 32
    scene, obj = build(vertices, [(0, 1, 2, 3)], [0, 1, 2])
    scene.gravity = (0, 0, -30)
    passive = obj.copy()
    passive.data = obj.data.copy()
    scene.collection.objects.link(passive)
    passive.location.x = 0.1
    obj.modifiers[0].fiber_modulus = 1.0
    passive.modifiers[0].fiber_modulus = 0.0
    sample(obj, 1)
    result, group = sample(obj, 2)
    control, _ = sample(passive, 2)
    assert group.active_device == DEVICE
    np.testing.assert_array_equal(result[:3], vertices[:3])
    print("Bulk volume ratios", result[3, 2] * 32, control[3, 2] * 32)
    assert abs(result[3, 2] * 32 - 1.0) < 0.001
    assert control[3, 2] * 32 < 0.95


if os.environ.get("BLENDPHYS_TISSUE") == "1":
    fiber_volume()
shared_vertices()
interior_collapse()
with tempfile.TemporaryDirectory() as temp:
    fixed_pins(Path(temp))
print("Verified signed-volume mode", MODE, "on", DEVICE)
