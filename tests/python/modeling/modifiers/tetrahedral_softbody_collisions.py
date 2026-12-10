# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Surface contacts through the evaluated tetrahedral modifier, with the built-in floor off."""

import math
import os
import tempfile

import bpy
import numpy as np


def points(obj):
    evaluated = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
    return np.array([tuple(evaluated.matrix_world @ v.co) for v in evaluated.data.vertices])


def reset():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.render.fps = 60
    return scene


def check_object_contacts():
    scene = reset()
    bpy.ops.mesh.primitive_plane_add(size=0.4, location=(0, 0, 0.01))
    platform = bpy.context.object
    platform.modifiers.new("Collider", 'COLLISION')
    platform.collision.thickness_outer = 0.0005
    bpy.ops.mesh.primitive_cube_add(size=0.01, location=(0.016, 0, 0.03))
    cube = bpy.context.object
    tet = cube.modifiers.new("Volume", 'TETRAHEDRALIZE')
    tet.target_size = 0.005
    mask = cube.vertex_groups.new(name="Exclude")
    mask.add(list(range(8)), 1.0, 'REPLACE')
    body = cube.modifiers.new("Simulation", 'TETRAHEDRAL_SOFT_BODY')
    assert body.use_collision and not body.use_self_collision and body.collision_quality == 2
    assert math.isclose(body.distance_min, 0.015, rel_tol=1e-6)
    body.use_floor = False
    body.distance_min = 0.001
    clearance = platform.location.z + platform.collision.thickness_outer + body.distance_min
    scene.frame_set(20)
    landed = points(cube)
    assert abs(landed[:, 2].min() - clearance) < 0.0001, landed
    assert np.ptp(landed[:, 2]) > 0.009
    scene.frame_set(35)
    np.testing.assert_allclose(points(cube), landed, atol=0.0001)
    scene.frame_set(20)
    np.testing.assert_allclose(points(cube), landed, atol=1e-7)
    body.distance_min += 0.002
    assert abs(points(cube)[:, 2].min() - clearance - 0.002) < 0.0001
    body.distance_min = 0.001
    body.impulse_clamp = 0.00001
    assert points(cube)[:, 2].max() < 0
    body.impulse_clamp = 0
    body.vertex_group_object_collisions = mask.name
    assert points(cube)[:, 2].max() < 0
    body.vertex_group_object_collisions = ""
    collection = bpy.data.collections.new("Collider Filter")
    scene.collection.children.link(collection)
    bpy.context.scene.physics_colliders = collection
    assert points(cube)[:, 2].max() < 0
    collection.objects.link(platform)
    np.testing.assert_allclose(points(cube), landed, atol=1e-7)
    platform.location.z += 0.001
    assert abs(points(cube)[:, 2].min() - clearance - 0.001) < 0.0001
    platform.location.z -= 0.001
    collection.objects.unlink(platform)
    assert points(cube)[:, 2].max() < 0
    collection.objects.link(platform)
    body.use_collision = False
    assert points(cube)[:, 2].max() < 0
    body.use_collision = True

    # Replay a translating collider, including backward seeks and a fractional evaluation.
    scene.frame_set(1)
    for frame, z in ((1, 0.01), (12, 0.01), (22, 0.02)):
        platform.location.z = z
        platform.keyframe_insert(data_path="location", frame=frame)
    saved = {}
    for frame in range(1, 25):
        scene.frame_set(frame)
        saved[frame] = points(cube)
    assert saved[24][:, 2].min() > 0.021
    for frame in (15, 22, 12):
        scene.frame_set(frame)
        np.testing.assert_allclose(points(cube), saved[frame], atol=1e-7)
    scene.frame_set(15, subframe=0.5)
    assert saved[15][:, 2].min() < points(cube)[:, 2].min() < saved[16][:, 2].min()
    scene.frame_set(22)
    np.testing.assert_allclose(points(cube), saved[22], atol=1e-7)

    # Save and reload the collection pointer and independent contact settings.
    scene.frame_set(1)
    body.collision_quality = 4
    body.vertex_group_self_collisions = mask.name
    with tempfile.TemporaryDirectory() as temp:
        path = os.path.join(temp, "contacts.blend")
        bpy.ops.wm.save_as_mainfile(filepath=path)
        bpy.ops.wm.open_mainfile(filepath=path)
        body = bpy.data.objects["Cube"].modifiers["Simulation"]
        assert bpy.context.scene.physics_colliders == bpy.data.collections["Collider Filter"]
        assert body.vertex_group_self_collisions == "Exclude" and body.collision_quality == 4
        assert body.use_collision and not body.use_self_collision and not body.use_floor


def check_self_contacts():
    scene = reset()
    # Two cells in a single modifier. A small free tetrahedron falls onto the broad top face
    # of a pinned cell. No vertices or edges of that face are near the landing point.
    verts = [(-0.08, -0.08, 0), (0, 0.08, 0), (0.08, -0.08, 0), (0, 0, -0.04),
             (-0.003, -0.003, 0.008), (0.003, -0.003, 0.008),
             (0, 0.003, 0.008), (0, 0, 0.014)]
    faces = [(0, 2, 1), (0, 1, 3), (0, 3, 2), (1, 2, 3)]
    mesh = bpy.data.meshes.new("Two Cells")
    mesh.from_pydata(verts, [], faces + [tuple(i + 4 for i in face) for face in faces])
    for name, pairs in (("ab", [(0, 1), (4, 5)]), ("cd", [(2, 3), (6, 7)])):
        attr = mesh.attributes.new(".blendphys_tet_" + name, 'INT32_2D', 'EDGE')
        attr.data.foreach_set("value", np.array(pairs + [(-1, -1)] * (len(mesh.edges) - 2), dtype=np.int32).ravel())
    obj = bpy.data.objects.new("Cells", mesh)
    scene.collection.objects.link(obj)
    pins = obj.vertex_groups.new(name="Support")
    pins.add([0, 1, 2, 3], 1.0, 'REPLACE')
    body = obj.modifiers.new("Simulation", 'TETRAHEDRAL_SOFT_BODY')
    body.use_floor = body.use_collision = False
    body.pin_vertex_group = pins.name
    body.use_self_collision = True
    body.self_distance_min = 0.0008
    scene.gravity = (0.3, 0, -9.81)
    scene.frame_set(20)
    landed = points(obj)
    np.testing.assert_allclose(landed[:4], verts[:4], atol=1e-8)
    assert abs(landed[4:, 2].min() - body.self_distance_min) < 0.0001, landed
    body.self_friction = 0
    assert points(obj)[4:, 0].mean() > landed[4:, 0].mean() + 0.003
    body.self_distance_min = 0.002
    assert abs(points(obj)[4:, 2].min() - 0.002) < 0.0001
    body.self_impulse_clamp = 0.00001
    assert points(obj)[4:, 2].max() < -0.05
    body.self_impulse_clamp = 0
    body.vertex_group_self_collisions = pins.name
    assert points(obj)[4:, 2].max() < -0.05
    body.vertex_group_self_collisions = ""
    body.use_self_collision = False
    assert points(obj)[4:, 2].max() < -0.05


def check_rest_clearance():
    scene = reset()
    scene.gravity = (0, 0, 0)
    bpy.ops.mesh.primitive_cube_add(size=0.01)
    cube = bpy.context.object
    volume = cube.modifiers.new("Volume", 'TETRAHEDRALIZE')
    volume.target_size = 0.003
    body = cube.modifiers.new("Simulation", 'TETRAHEDRAL_SOFT_BODY')
    body.use_floor = False
    body.use_self_collision = True
    assert body.self_distance_min > 0.01
    rest = points(cube)
    scene.frame_set(6)
    np.testing.assert_allclose(points(cube), rest, atol=1e-8)


def check_animated_clearance():
    scene = reset()
    bpy.ops.mesh.primitive_plane_add(size=0.2)
    plane = bpy.context.object
    plane.modifiers.new("Collision", 'COLLISION')
    plane.collision.thickness_outer = 0.001
    bpy.ops.mesh.primitive_cube_add(size=0.01, location=(0, 0, 0.03))
    cube = bpy.context.object
    cube.modifiers.new("Volume", 'TETRAHEDRALIZE').target_size = 0.005
    body = cube.modifiers.new("Simulation", 'TETRAHEDRAL_SOFT_BODY')
    body.use_floor = False
    for prop in ("collision_quality", "distance_min", "impulse_clamp",
                 "self_friction", "self_distance_min", "self_impulse_clamp"):
        assert body.bl_rna.properties[prop].is_animatable
    for frame, distance in ((1, 0.012), (18, 0.012), (19, 0.001)):
        body.distance_min = distance
        body.keyframe_insert(data_path="distance_min", frame=frame)
    heights = {}
    for frame in range(1, 36):
        scene.frame_set(frame)
        heights[frame] = points(cube)[:, 2].min()
    assert abs(heights[18] - 0.013) < 0.0001
    # Shrinking the margin releases the supported cube. It takes several frames to fall.
    assert 0.010 < heights[19] < heights[18]
    assert abs(heights[35] - 0.002) < 0.0001
    for frame in (18, 19, 35):
        scene.frame_set(frame)
        assert abs(points(cube)[:, 2].min() - heights[frame]) < 1e-7


def check_swept_wall():
    scene = reset()
    scene.gravity = (0, 0, 0)
    bpy.ops.mesh.primitive_plane_add(size=0.3, rotation=(0, math.pi / 2, 0))
    wall = bpy.context.object
    wall.modifiers.new("Wall", 'COLLISION')
    wall.collision.thickness_outer = 0.0005
    for frame, x in ((1, -0.03), (2, 0.03)):
        wall.location.x = x
        wall.keyframe_insert(data_path="location", frame=frame)
    bpy.ops.mesh.primitive_cube_add(size=0.01, location=(0, 0.02, 0.04))
    cube = bpy.context.object
    tet = cube.modifiers.new("Volume", 'TETRAHEDRALIZE')
    tet.target_size = 0.01
    body = cube.modifiers.new("Simulation", 'TETRAHEDRAL_SOFT_BODY')
    body.use_floor = False
    body.distance_min = 0.0005
    bpy.context.scene.physics_substeps = 1
    scene.frame_set(1)
    rest = points(cube)
    scene.frame_set(2)
    swept = points(cube)
    # Both endpoints of the wall's trajectory lie entirely outside the initial cube.
    surface = np.isclose(rest[:, 0], rest[:, 0].min())
    assert swept[surface, 0].min() >= 0.0309, swept
    # Limit each pass to a tiny correction. The same crossing then distinguishes one
    # contact pass from three, independently of the number of material iterations.
    scene.frame_set(1)
    body.impulse_clamp = 0.03
    body.collision_quality = 1
    points(cube)
    scene.frame_set(2)
    one_pass = points(cube)[surface, 0].mean()
    scene.frame_set(1)
    body.collision_quality = 3
    points(cube)
    scene.frame_set(2)
    assert points(cube)[surface, 0].mean() > one_pass + 0.0003
    scene.frame_set(1)
    cube.location.y = 0.3
    bpy.context.view_layer.update()  # Record the new start pose before stepping the world.
    scene.frame_set(2)
    np.testing.assert_allclose(points(cube)[:, 0], rest[:, 0], atol=1e-7)


def check_reflected_platform():
    scene = reset()
    bpy.ops.mesh.primitive_cube_add(size=0.2, location=(0, 0, -0.1))
    platform = bpy.context.object
    platform.modifiers.new("Contact", 'COLLISION')
    platform.collision.thickness_outer = 0.001
    platform.keyframe_insert(data_path="scale", frame=1)
    platform.scale.x = -1
    platform.keyframe_insert(data_path="scale", frame=2)
    bpy.ops.mesh.primitive_cube_add(size=0.01, location=(0.02, 0.01, 0.08))
    cube = bpy.context.object
    cube.modifiers.new("Volume", 'TETRAHEDRALIZE').target_size = 0.005
    body = cube.modifiers.new("Soft body", 'TETRAHEDRAL_SOFT_BODY')
    body.use_floor = False
    body.distance_min = 0.001
    for frame in range(1, 31):
        scene.frame_set(frame)
    bottom = points(cube)[:, 2].min()
    assert abs(bottom - 0.002) < 0.0002, bottom


check_reflected_platform()
check_object_contacts()
check_self_contacts()
check_rest_clearance()
check_animated_clearance()
check_swept_wall()
print("Tetrahedral object and self collision checks passed")
