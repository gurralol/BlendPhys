# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Exercise the Physics Cache panel's operators on an evaluated tetrahedral mesh."""

from pathlib import Path
from tempfile import TemporaryDirectory

import bpy
import numpy as np


def new_body():
    bpy.ops.mesh.primitive_cube_add(size=0.01, location=(0, 0, 0.05))
    obj = bpy.context.object
    volume = obj.modifiers.new("Conform", 'TETRAHEDRALIZE')
    volume.target_size = 0.005
    body = obj.modifiers.new("Simulation", 'TETRAHEDRAL_SOFT_BODY')
    body.use_floor = False
    # Create an independent simulation group for each body.
    body.use_collision = False
    group = bpy.context.scene.physics_groups.new(obj.name)
    group.assign(obj)
    group.override_frame_range = True
    group.point_cache.frame_start = 3
    group.point_cache.frame_end = 10
    return obj, group


def points(obj, frame, subframe=0.0):
    bpy.context.scene.frame_set(frame, subframe=subframe)
    mesh = obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data
    return np.array([tuple(v.co) for v in mesh.vertices])


def run_cache_op(body, operator, **kwargs):
    with bpy.context.temp_override(point_cache=body.point_cache):
        assert operator(**kwargs) == {'FINISHED'}


def check_bake(directory, disk):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    obj, body = new_body()
    name = obj.name
    cache = body.point_cache
    assert bpy.context.scene.path_resolve(cache.path_from_id()) == cache
    expected = {f: points(obj, f) for f in range(2, 11)}
    np.testing.assert_allclose(expected[2], expected[3], atol=1e-12)
    assert expected[10][:, 2].mean() < expected[3][:, 2].mean() - 0.1

    path = directory / ("disk.blend" if disk else "memory.blend")
    bpy.ops.wm.save_as_mainfile(filepath=str(path))
    cache.use_disk_cache = disk
    points(obj, 6, 0.5)
    run_cache_op(body, bpy.ops.ptcache.bake, bake=True)
    assert cache.is_baked
    assert bpy.context.scene.frame_current_final == 6.5
    if disk:
        files = list((directory / "blendcache_disk").glob("*.bphys"))
        assert len(files) == 8, files

    # A locked bake must survive arbitrary seeks, gravity edits and reopening the file.
    bpy.context.scene.gravity.z = 0.0
    bpy.ops.wm.save_as_mainfile(filepath=str(path))
    bpy.ops.wm.open_mainfile(filepath=str(path))
    obj = bpy.data.objects[name]
    body = bpy.context.scene.physics_groups[name]
    assert body.point_cache.is_baked and body.point_cache.use_disk_cache == disk
    for f in (8, 3, 10, 5, 2, 14):
        np.testing.assert_array_equal(points(obj, f), expected[min(f, 10)])
    np.testing.assert_allclose(points(obj, 6, 0.5), (expected[6] + expected[7]) / 2, atol=1e-7)

    # Bake a second take, select between them and remove only the selected slot.
    run_cache_op(body, bpy.ops.ptcache.add)
    assert not body.point_cache.is_baked and len(body.point_cache.point_caches) == 2
    body.point_cache.frame_end = 10
    bpy.context.scene.gravity.z = 9.81
    points(obj, 1)
    rising = points(obj, 8)
    assert rising[:, 2].mean() > expected[3][:, 2].mean() + 0.1
    run_cache_op(body, bpy.ops.ptcache.bake, bake=False)
    run_cache_op(body, bpy.ops.ptcache.bake_from_cache)
    assert body.point_cache.is_baked
    bpy.context.scene.gravity.z = 0.0
    np.testing.assert_allclose(points(obj, 8), rising, atol=1e-8)
    bpy.ops.wm.save_as_mainfile(filepath=str(path))
    bpy.ops.wm.open_mainfile(filepath=str(path))
    obj = bpy.data.objects[name]
    body = bpy.context.scene.physics_groups[name]
    assert body.point_cache.point_caches.active_index == 1
    np.testing.assert_allclose(points(obj, 8), rising, atol=1e-8)
    body.point_cache.point_caches.active_index = 0
    np.testing.assert_array_equal(points(obj, 8), expected[8])
    body.point_cache.point_caches.active_index = 1
    run_cache_op(body, bpy.ops.ptcache.remove)
    assert len(body.point_cache.point_caches) == 1 and body.point_cache.is_baked
    run_cache_op(body, bpy.ops.ptcache.free_bake)
    assert not body.point_cache.is_baked
    points(obj, 3)
    np.testing.assert_allclose(points(obj, 10), expected[3], atol=1e-8)


def check_delete_unsaved_cloth_bake():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.physics_frame_end = 6
    bpy.ops.mesh.primitive_plane_add(size=4)
    bpy.context.object.modifiers.new("Ground", 'COLLISION')
    bpy.ops.mesh.primitive_cube_add(size=0.2, location=(0, 0, 1))
    cloth = bpy.context.object
    cloth.modifiers.new("Cloth", 'CLOTH')
    group = scene.physics_groups[0]
    assert not bpy.data.is_saved and not group.point_cache.use_disk_cache
    rest = points(cloth, 1)
    run_cache_op(group, bpy.ops.ptcache.bake, bake=True)
    assert group.point_cache.is_baked
    falling = points(cloth, 5)
    assert falling[:, 2].mean() < rest[:, 2].mean() - 0.02

    scene.gravity.z = 0
    np.testing.assert_array_equal(points(cloth, 5), falling)
    run_cache_op(group, bpy.ops.ptcache.free_bake)
    assert not group.point_cache.is_baked
    # Resume at the displayed frame, using the edited gravity and the live collider.
    np.testing.assert_allclose(points(cloth, 5), rest, atol=1e-6)
    run_cache_op(group, bpy.ops.ptcache.bake, bake=True)
    assert group.point_cache.is_baked
    np.testing.assert_allclose(points(cloth, 5), rest, atol=1e-6)


def check_scene_bake():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    obj, body = new_body()
    other, second = new_body()
    second.point_cache.frame_start = 5
    second.point_cache.frame_end = 8
    points(obj, 7)
    assert bpy.ops.ptcache.bake_all(bake=False) == {'FINISHED'}
    assert not body.point_cache.is_baked and not second.point_cache.is_baked
    assert bpy.ops.ptcache.bake_all(bake=True) == {'FINISHED'}
    assert body.point_cache.is_baked and second.point_cache.is_baked
    bpy.context.scene.gravity.z = 0.0
    assert points(obj, 10)[:, 2].mean() < points(other, 10)[:, 2].mean() - 0.1
    assert bpy.ops.ptcache.free_bake_all() == {'FINISHED'}
    assert not body.point_cache.is_baked and not second.point_cache.is_baked


def check_group_isolation(directory):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    source, source_group = new_body()
    receiver, receiver_group = new_body()
    name = source.name
    expected = {frame: points(source, frame) for frame in range(3, 11)}
    run_cache_op(source_group, bpy.ops.ptcache.bake, bake=True)
    receiver.modifiers["Simulation"].density *= 2
    run_cache_op(receiver_group, bpy.ops.ptcache.bake, bake=True)
    run_cache_op(receiver_group, bpy.ops.ptcache.free_bake)
    assert source_group.point_cache.is_baked and not receiver_group.point_cache.is_baked
    path = directory / "independent.blend"
    bpy.ops.wm.save_as_mainfile(filepath=str(path))
    bpy.ops.wm.open_mainfile(filepath=str(path))
    source = bpy.data.objects[name]
    assert bpy.context.scene.physics_groups[name].point_cache.is_baked
    for frame in (10, 4, 8, 3):
        np.testing.assert_array_equal(points(source, frame), expected[frame])


def check_group_settings(directory):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    default = scene.physics_groups[0]
    obj, group = new_body()
    default.assign(obj)
    group.override_frame_range = False
    scene.physics_substeps = 6
    scene.physics_frame_start = 2
    scene.physics_frame_end = 8
    scene.physics_colliders = bpy.data.collections.new("Scene Colliders")
    assert group.effective_substeps == default.effective_substeps == 6
    assert group.effective_colliders == default.effective_colliders == scene.physics_colliders

    def reset(setting):
        with bpy.context.temp_override(physics_group=group):
            assert bpy.ops.wm.context_set_boolean(
                data_path="physics_group.override_" + setting, value=False) == {'FINISHED'}

    group.effective_substeps = 4
    assert group.override_substeps and default.effective_substeps == 6
    reset("substeps")
    assert group.effective_substeps == 6
    group.effective_frame_end = 5
    assert group.override_frame_range and group.effective_frame_start == 2
    assert default.effective_frame_end == 8
    reset("frame_range")
    group.effective_frame_start = 3
    assert group.effective_frame_end == 8 and default.effective_frame_start == 2
    reset("frame_range")
    assert group.effective_frame_start == 2
    group.effective_colliders = None
    assert group.override_colliders and group.effective_colliders is None
    reset("colliders")
    assert group.effective_colliders == scene.physics_colliders
    group.effective_colliders = bpy.data.collections.new("Group Colliders")
    assert default.effective_colliders == scene.physics_colliders
    group.baked_source = default

    scene.active_physics_group_index = 0
    run_cache_op(default, bpy.ops.ptcache.bake, bake=True)
    assert default.point_cache.is_baked
    scene.physics_frame_end = 12
    assert default.effective_frame_end == 8
    assert group.effective_frame_end == 12
    run_cache_op(default, bpy.ops.ptcache.add)
    assert not default.point_cache.is_baked and default.effective_frame_end == 12
    default.point_cache.point_caches.active_index = 0
    assert default.point_cache.is_baked and default.effective_frame_end == 8
    survivor, protected = new_body()
    try:
        scene.physics_groups.remove(protected)
    except RuntimeError as error:
        assert "default group's bakes" in str(error)
    else:
        raise AssertionError("Moved an object into a baked default group")
    assert [member.object for member in protected.members] == [survivor]
    bpy.data.objects.remove(survivor, do_unlink=True)
    scene.physics_groups.remove(protected)
    assert len(group.point_cache.point_caches) == 1

    path = directory / "group_settings.blend"
    bpy.ops.wm.save_as_mainfile(filepath=str(path))
    bpy.ops.wm.open_mainfile(filepath=str(path))
    default, group = bpy.context.scene.physics_groups
    assert default.effective_colliders.name == "Scene Colliders"
    assert group.effective_colliders.name == "Group Colliders"
    assert group.baked_source == default
    assert default.point_cache.is_baked and default.effective_frame_end == 8


def check_group_removal(directory):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    deleted, empty = new_body()
    empty.name = "Empty after deletion"
    bpy.data.objects.remove(deleted, do_unlink=True)

    deleted, mixed = new_body()
    mixed.name = "Mixed"
    for name in ("First", "Second"):
        bpy.ops.mesh.primitive_cube_add()
        bpy.context.object.name = name
        mixed.assign(bpy.context.object)
    bpy.data.objects.remove(deleted, do_unlink=True)

    path = directory / "group_removal.blend"
    bpy.ops.wm.save_as_mainfile(filepath=str(path))
    bpy.ops.wm.open_mainfile(filepath=str(path))
    groups = bpy.context.scene.physics_groups
    groups.remove(groups["Empty after deletion"])
    assert bpy.ops.scene.physics_group_remove() == {'FINISHED'}
    assert len(groups) == 1
    assert {m.object.name for m in groups[0].members} == {"First", "Second"}


def check_preroll(directory, disk):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    obj, body = new_body()
    cache = body.point_cache
    cache.frame_start = -2
    cache.frame_end = 2
    path = directory / "preroll.blend"
    bpy.ops.wm.save_as_mainfile(filepath=str(path))
    cache.use_disk_cache = disk
    expected = {f: points(obj, f) for f in range(-2, 3)}
    run_cache_op(body, bpy.ops.ptcache.bake, bake=True)
    bpy.ops.wm.save_as_mainfile(filepath=str(path))
    bpy.ops.wm.open_mainfile(filepath=str(path))
    obj = bpy.context.object
    for f in (0, -1, 2, -2, 1):
        np.testing.assert_array_equal(points(obj, f), expected[f])
    np.testing.assert_allclose(points(obj, -1, 0.5), (expected[-1] + expected[0]) / 2, atol=1e-7)


assert hasattr(bpy.types, "SCENE_PT_physics_groups")
assert not hasattr(bpy.types, "PHYSICS_PT_tetrahedral_soft_body_cache")
check_delete_unsaved_cloth_bake()
with TemporaryDirectory() as temp:
    check_group_removal(Path(temp))
    check_group_settings(Path(temp))
    check_group_isolation(Path(temp))
    for disk in (False, True):
        check_bake(Path(temp), disk)
        check_preroll(Path(temp), disk)
check_scene_bake()
