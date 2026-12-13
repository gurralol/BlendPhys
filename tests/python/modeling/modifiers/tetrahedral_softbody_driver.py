# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Compare Armature pins on the body with saved, separately driven bodies."""

import tempfile

import bpy
import numpy as np


def world_coords(obj, frame):
    bpy.context.scene.frame_set(frame)
    evaluated = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
    mesh = evaluated.data
    local = np.empty((len(mesh.vertices), 3))
    mesh.vertices.foreach_get("co", local.ravel())
    matrix = np.array(evaluated.matrix_world)
    return local @ matrix[:3, :3].T + matrix[:3, 3]


def rigged_body(location):
    """A soft body cube bound to a one-bone armature that slides along X from frame 1 to 20."""
    bpy.ops.object.armature_add(location=location)
    rig = bpy.context.object
    bone = rig.pose.bones["Bone"]
    bone.keyframe_insert("location", frame=1)
    # The bone points along Z, so its local X is the world's X.
    bone.location.x = 0.1
    bone.keyframe_insert("location", frame=20)

    bpy.ops.mesh.primitive_cube_add(size=0.04, location=location)
    body = bpy.context.object
    body.modifiers.new("Volume", 'TETRAHEDRALIZE').target_size = 0.02
    bpy.ops.object.modifier_apply(modifier="Volume")
    group = body.vertex_groups.new(name="Bone")
    group.add(range(len(body.data.vertices)), 1.0, 'REPLACE')
    top = body.vertex_groups.new(name="Top")
    top.add([v.index for v in body.data.vertices if v.co.z > 0.019], 1.0, 'REPLACE')
    body.modifiers.new("Rig", 'ARMATURE').object = rig
    softbody = body.modifiers.new("Simulation", 'TETRAHEDRAL_SOFT_BODY')
    softbody.use_floor = False
    softbody.pin_groups.new().vertex_group = "Top"
    return rig, body, softbody


def create_driver(body):
    bpy.context.view_layer.objects.active = body
    with bpy.context.temp_override(object=body, active_object=body):
        assert bpy.ops.object.tetrahedral_softbody_driver_add() == {'FINISHED'}
    return body.modifiers["Simulation"].driver_object


def check_operator():
    """The rig moves to a hidden driver that shares the body's mesh."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    rig, body, softbody = rigged_body((0, 0, 0))
    driver = create_driver(body)
    assert driver is not None and softbody.driver_object == driver
    assert driver.data == body.data
    assert [mod.type for mod in driver.modifiers] == ['ARMATURE']
    assert [mod.type for mod in body.modifiers] == ['TETRAHEDRAL_SOFT_BODY']
    assert driver.hide_get() and driver.hide_render


def pinned(body):
    return [v.index for v in body.data.vertices if v.co.z > 0.019]


def check_follow(shared, legacy):
    """Pinned vertices follow the driver as the rig moves, alone or in another body's world."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    if shared:
        bpy.ops.mesh.primitive_cube_add(size=0.04, location=(0, 0.5, 0))
        host = bpy.context.object
        host.modifiers.new("Volume", 'TETRAHEDRALIZE').target_size = 0.02
        bpy.ops.object.modifier_apply(modifier="Volume")
        host.modifiers.new("Simulation", 'TETRAHEDRAL_SOFT_BODY').use_floor = False
    rig, body, softbody = rigged_body((0, 0, 0.3))
    if legacy:
        create_driver(body)
        name = body.name
        with tempfile.TemporaryDirectory() as directory:
            filepath = directory + "/driver.blend"
            bpy.ops.wm.save_as_mainfile(filepath=filepath)
            bpy.ops.wm.open_mainfile(filepath=filepath)
            body = bpy.data.objects[name]
            driver = body.modifiers["Simulation"].driver_object
            assert driver is not None and driver.hide_render
    else:
        assert softbody.driver_object is None
        assert body.modifiers[0].type == 'ARMATURE'
    # With collisions on by default, the two bodies share a world.
    top = pinned(body)
    samples = []
    for frame in range(1, 21):
        bpy.context.scene.frame_set(frame)
        samples.append(world_coords(body, frame))
        if legacy and frame in (1, 10, 20):
            np.testing.assert_allclose(world_coords(body, frame)[top],
                                       world_coords(driver, frame)[top],
                                       rtol=0, atol=1e-6)
    moved = world_coords(body, 20)[top] - world_coords(body, 1)[top]
    np.testing.assert_allclose(moved, [[0.1, 0, 0]] * len(top), atol=1e-6)
    # The rest of the body hangs below the pins.
    free = [i for i in range(len(body.data.vertices)) if i not in set(top)]
    assert world_coords(body, 20)[free, 2].min() < 0.3 - 0.02
    return np.array(samples)


def check_cloth_member():
    """A Cloth member pinned along one edge follows its own Armature while a soft body hosts the
    world, and drapes over that body."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.mesh.primitive_cube_add(size=0.04, location=(0, 0, 0.2))
    host = bpy.context.object
    host.scale = (2.0, 2.0, 1.0)
    bpy.ops.object.transform_apply(location=False, scale=True)
    host.modifiers.new("Volume", 'TETRAHEDRALIZE').target_size = 0.02
    bpy.ops.object.modifier_apply(modifier="Volume")
    host_body = host.modifiers.new("Simulation", 'TETRAHEDRAL_SOFT_BODY')
    host_body.use_floor = False
    host_body.use_collision = True
    held = host.vertex_groups.new(name="All")
    held.add(range(len(host.data.vertices)), 1.0, 'REPLACE')
    host_body.pin_groups.new().vertex_group = "All"

    bpy.ops.object.armature_add(location=(0, 0, 0.25))
    rig = bpy.context.object
    bone = rig.pose.bones["Bone"]
    bone.keyframe_insert("location", frame=1)
    bone.location.x = 0.02
    bone.keyframe_insert("location", frame=20)
    bpy.ops.mesh.primitive_grid_add(x_subdivisions=7, y_subdivisions=7, size=0.12,
                                    location=(0, 0, 0.25))
    cloth = bpy.context.object
    group = cloth.vertex_groups.new(name="Bone")
    group.add(range(len(cloth.data.vertices)), 1.0, 'REPLACE')
    edge = cloth.vertex_groups.new(name="Edge")
    top = [v.index for v in cloth.data.vertices if v.co.y > 0.059]
    edge.add(top, 1.0, 'REPLACE')
    cloth.modifiers.new("Rig", 'ARMATURE').object = rig
    # "Cube" sorts before "Grid", so the soft body hosts the world.
    cloth_body = cloth.modifiers.new("Cloth", 'CLOTH')
    cloth_body.settings.vertex_group_mass = "Edge"
    rest = world_coords(cloth, 1)
    for frame in range(1, 21):
        bpy.context.scene.frame_set(frame)
    sheet = world_coords(cloth, 20)
    np.testing.assert_allclose(sheet[top] - rest[top], [[0.02, 0, 0]] * len(top), atol=1e-6)
    # The free part rests on the held body instead of falling through it.
    host_top = world_coords(host, 20)[:, 2].max()
    middle = np.flatnonzero(np.linalg.norm(sheet[:, :2] - [0.02, 0], axis=1) < 0.02)
    assert (sheet[middle, 2] > host_top).all(), (sheet[middle, 2].min(), host_top)


check_operator()
for shared in (False, True):
    np.testing.assert_allclose(check_follow(shared, False), check_follow(shared, True),
                               rtol=0, atol=1e-6)
check_cloth_member()
print("Tetrahedral soft body driver checks passed")
