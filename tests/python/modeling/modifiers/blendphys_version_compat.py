# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Cross-version check. Run with the previous Blender using -- write DIRECTORY,
then with the upgraded Blender using -- read DIRECTORY. Use write-classic and read-classic for stock Blender cloth caches. All runs use factory startup.
"""

import sys
from pathlib import Path

import bpy
import numpy as np


def write_fixture(directory):
    cube = bpy.context.object
    cube.name = "Legacy flesh"
    cube.location.z = 3
    cube.shape_key_add(name="Basis")
    smile = cube.shape_key_add(name="Smile")
    cube.active_shape_key_index = 1
    smile.select = True
    bpy.ops.object.shape_key_folder_add(name="Face")
    cube.data.shape_keys.folders["Face"].is_collapsed = True
    cube.modifiers.new("Volume", 'TETRAHEDRALIZE').target_size = 0.65
    cube.modifiers.new("Body", 'TETRAHEDRAL_SOFT_BODY').density = 845
    bpy.ops.wm.save_as_mainfile(filepath=str(directory / "legacy.blend"))


def check_scene(path):
    bpy.ops.wm.open_mainfile(filepath=str(path))
    scene = bpy.context.scene
    cube = scene.objects["Legacy flesh"]
    keys = cube.data.shape_keys
    assert keys.folders["Face"].is_collapsed
    assert keys.key_blocks["Smile"].folder_id == keys.folders["Face"].identifier
    assert [m.type for m in cube.modifiers] == ['TETRAHEDRALIZE', 'TETRAHEDRAL_SOFT_BODY']
    assert abs(cube.modifiers["Volume"].target_size - 0.65) < 1e-5
    assert cube.modifiers["Body"].density == 845

    def positions():
        mesh = cube.evaluated_get(bpy.context.evaluated_depsgraph_get()).data
        assert ".blendphys_tet_ab" in mesh.attributes
        return np.array([vertex.co[:] for vertex in mesh.vertices])

    scene.frame_set(1)
    rest = positions()
    for frame in range(2, 5):
        scene.frame_set(frame)
    deformed = positions()
    assert len(rest) > 8 and np.isfinite(deformed).all()
    assert deformed[:, 2].mean() < rest[:, 2].mean()
    scene.frame_set(1)
    return np.stack((rest, deformed))


if __name__ == "__main__":
    action, path = sys.argv[sys.argv.index("--") + 1:]
    directory = Path(path).resolve()
    if action == "write-classic":
        directory.mkdir(parents=True, exist_ok=True)
        bpy.ops.mesh.primitive_grid_add(location=(3, 4, 2))
        cache = bpy.context.object.modifiers.new("Classic", 'CLOTH').point_cache
        cache.frame_end = 4
        with bpy.context.temp_override(point_cache=cache):
            assert bpy.ops.ptcache.bake(bake=True) == {'FINISHED'}
        assert cache.is_baked
        bpy.ops.wm.save_as_mainfile(filepath=str(directory / "classic.blend"))
    elif action == "read-classic":
        bpy.ops.wm.open_mainfile(filepath=str(directory / "classic.blend"))
        cache = bpy.context.scene.physics_groups["Grid"].point_cache
        assert not cache.is_baked and cache.frame_end == 4
        with bpy.context.temp_override(point_cache=cache):
            assert bpy.ops.ptcache.bake(bake=True) == {'FINISHED'}
        assert cache.is_baked
    elif action == "write":
        directory.mkdir(parents=True, exist_ok=True)
        write_fixture(directory)
        np.save(directory / "points.npy", check_scene(directory / "legacy.blend"))
    elif action == "read":
        expected = np.load(directory / "points.npy")
        np.testing.assert_allclose(check_scene(directory / "legacy.blend"), expected, atol=1e-4)
        bpy.ops.wm.save_as_mainfile(filepath=str(directory / "upgraded.blend"))
        np.testing.assert_allclose(check_scene(directory / "upgraded.blend"), expected, atol=1e-4)
    else:
        raise ValueError(f"Unknown action {action!r}")
    print(f"Cross-version physics scene passed with Blender {bpy.app.version_string}")
