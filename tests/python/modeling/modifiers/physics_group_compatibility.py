# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Check render evaluation and the separate cloth cache that drives classic particle hair."""

import bpy
import numpy as np
from pathlib import Path
from tempfile import TemporaryDirectory


def bake(cache):
    with bpy.context.temp_override(point_cache=cache):
        assert bpy.ops.ptcache.bake(bake=True) == {'FINISHED'}
    assert cache.is_baked


def coords(obj, graph):
    mesh = obj.evaluated_get(graph).data
    return np.array([tuple(v.co) for v in mesh.vertices])


def check_render():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.physics_frame_end = 8
    bpy.ops.mesh.primitive_grid_add(x_subdivisions=3, y_subdivisions=3, size=0.1)
    sheet = bpy.context.object
    cloth = sheet.modifiers.new("Sheet", 'CLOTH')
    bake(scene.physics_groups[0].point_cache)
    scene.frame_set(8)
    graph = bpy.context.evaluated_depsgraph_get()
    expected = coords(sheet, graph)
    cloth.show_viewport = False
    graph.update()
    assert np.abs(coords(sheet, graph) - expected).max() > 0.01
    bpy.ops.object.camera_add(location=(0, 0, 1))
    scene.camera = bpy.context.object
    scene.render.resolution_x = scene.render.resolution_y = 16
    actual = []

    class GroupRenderTest(bpy.types.RenderEngine):
        bl_idname = 'GROUP_RENDER_TEST'
        bl_label = "Physics Group Test"

        def render(self, depsgraph):
            assert depsgraph.mode == 'RENDER'
            actual.append(coords(sheet, depsgraph))
            self.end_result(self.begin_result(0, 0, 16, 16))

    bpy.utils.register_class(GroupRenderTest)
    try:
        scene.render.engine = GroupRenderTest.bl_idname
        bpy.ops.render.render()
        assert len(actual) == 1
        np.testing.assert_array_equal(actual[0], expected)
    finally:
        scene.render.engine = 'BLENDER_WORKBENCH'
        bpy.utils.unregister_class(GroupRenderTest)


def check_particle_hair():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    bpy.ops.mesh.primitive_plane_add()
    emitter = bpy.context.object
    bpy.ops.object.particle_system_add()
    hair = emitter.particle_systems[0]
    hair.settings.type = 'HAIR'
    hair.settings.count = 8
    hair.use_hair_dynamics = True
    hair.cloth.settings.quality = 3
    hair.point_cache.frame_end = 4
    bake(hair.point_cache)
    scene.physics_substeps = 7
    group = scene.physics_groups.new("Coat")
    bpy.ops.mesh.primitive_grid_add(x_subdivisions=3, y_subdivisions=3)
    sheet = bpy.context.object
    sheet.modifiers.new("Coat", 'CLOTH')
    group.assign(sheet)
    scene.physics_frame_end = 4
    bake(group.point_cache)
    with bpy.context.temp_override(point_cache=group.point_cache):
        assert bpy.ops.ptcache.free_bake() == {'FINISHED'}
    assert hair.point_cache.is_baked and hair.cloth.settings.quality == 3
    assert hair.point_cache.frame_end == 4


def check_recorded_rigid_targets():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.physics_frame_end = 12
    source = scene.physics_groups[0]
    receiver = scene.physics_groups.new("Attached strips")
    bpy.ops.mesh.primitive_grid_add(x_subdivisions=3, y_subdivisions=3, location=(-2, 0, 0))
    bpy.context.object.modifiers.new("Flesh proxy", 'CLOTH')
    bpy.ops.mesh.primitive_cube_add(size=0.04, location=(0, 0, 0.1))
    holder = bpy.context.object
    bpy.ops.rigidbody.object_add(type='PASSIVE')
    holder.rigid_body.collision_shape = 'BOX'
    holder.rigid_body.kinematic = True
    bpy.ops.object.armature_add(location=(1, 0, 0))
    rig = bpy.context.object
    joint = rig.pose.bones[0].constraints.new('JIGGLE')
    joint.use_world = True
    joint.stiffness = 1.0
    joint.radius = 0.02
    for obj in (holder, rig):
        obj.keyframe_insert("location", frame=1)
        obj.location.x += 0.12
        obj.keyframe_insert("location", frame=12)
    bake(source.point_cache)

    strips = []
    for target, position in ((holder, (0, 0, 0.07)), (rig, (1.019, 0, 0.5))):
        bpy.ops.mesh.primitive_grid_add(x_subdivisions=3, y_subdivisions=3,
                                        size=0.01, location=position)
        strip = bpy.context.object
        receiver.assign(strip)
        cloth = strip.modifiers.new("Strip", 'CLOTH')
        cloth.collision_settings.use_collision = False
        seam = strip.vertex_groups.new(name="Seam")
        seam.add(range(len(strip.data.vertices)), 1.0, 'REPLACE')
        attachment = cloth.attachments.new()
        attachment.vertex_group = seam.name
        attachment.target = target
        attachment.max_distance = 0.03
        strips.append(strip)
    receiver.baked_source = source
    receiver.override_frame_range = True
    receiver.point_cache.frame_end = 8
    for f in range(1, 9):
        scene.frame_set(f)
    graph = bpy.context.evaluated_depsgraph_get()
    expected = [coords(strip, graph) for strip in strips]
    for shape in expected:
        assert shape[:, 0].mean() > 0.05, shape
    scene.frame_set(12)
    for strip, shape in zip(strips, expected):
        np.testing.assert_allclose(coords(strip, graph), shape, atol=1e-6)


def check_parallel_disk_bakes():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.physics_frame_end = 4
    bodies = []
    for label in ("Held", "Falling"):
        bpy.ops.mesh.primitive_grid_add(x_subdivisions=3, y_subdivisions=3)
        obj = bpy.context.object
        obj.name = label
        cloth = obj.modifiers.new(label, 'CLOTH')
        if label == "Held":
            seam = obj.vertex_groups.new(name="Pins")
            seam.add(range(len(obj.data.vertices)), 1.0, 'REPLACE')
            cloth.settings.vertex_group_mass = seam.name
        else:
            scene.physics_groups.new(label).assign(obj)
        bodies.append(obj)
    with TemporaryDirectory() as temp:
        path = Path(temp, "two_groups.blend")
        bpy.ops.wm.save_as_mainfile(filepath=str(path))
        for group in scene.physics_groups:
            group.point_cache.use_disk_cache = True
        bpy.ops.ptcache.bake_all(bake=True)
        scene.frame_set(4)
        graph = bpy.context.evaluated_depsgraph_get()
        held, falling = (coords(obj, graph) for obj in bodies)
        assert held[:, 2].mean() - falling[:, 2].mean() > 0.02
        assert len(list(Path(temp, "blendcache_two_groups").glob("*.bphys"))) == 8
        bpy.ops.wm.save_as_mainfile(filepath=str(path))
        bpy.ops.wm.open_mainfile(filepath=str(path))
        bpy.context.scene.frame_set(4)
        graph = bpy.context.evaluated_depsgraph_get()
        for name, result in (("Held", held), ("Falling", falling)):
            np.testing.assert_array_equal(coords(bpy.data.objects[name], graph), result)


check_parallel_disk_bakes()
check_recorded_rigid_targets()
check_render()
check_particle_hair()
