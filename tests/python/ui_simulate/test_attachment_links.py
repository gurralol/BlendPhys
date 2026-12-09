# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

import modules.ui_test_utils as ui


def bind_distance_preview():
    from datetime import timedelta
    from math import radians
    from pathlib import Path
    from tempfile import TemporaryDirectory

    import bpy
    from bpy_extras.view3d_utils import location_3d_to_region_2d
    from mathutils import Quaternion, Vector

    _, test, window = ui.test_window()
    area = ui.get_window_area_by_type(window, 'VIEW_3D')
    region = next(r for r in area.regions if r.type == 'WINDOW')
    space = area.spaces.active
    view = space.region_3d
    view.view_perspective = 'ORTHO'
    view.view_rotation = Quaternion()
    view.view_distance = 5
    view.view_location = (0, 0, 0)

    obj = bpy.data.objects["Cube"]
    obj.modifiers.new("Volume", 'TETRAHEDRALIZE').target_size = 1
    bpy.ops.object.modifier_apply(modifier="Volume")
    flesh = obj.modifiers.new("Flesh", 'TETRAHEDRAL_SOFT_BODY')
    bpy.ops.mesh.primitive_cube_add(size=2, location=(2.5, 0, 0))
    target = bpy.context.object
    triangles = target.modifiers.new("Fixed Triangles", 'TRIANGULATE')
    triangles.quad_method = 'FIXED'
    bpy.ops.object.modifier_apply(modifier=triangles.name)
    target.modifiers.new("Surface", 'COLLISION')

    links = []
    for y in (-1, 1):
        group = obj.vertex_groups.new(name="Corner")
        corner = min(obj.data.vertices, key=lambda v: (v.co - Vector((1, y, 1))).length)
        group.add([corner.index], 1, 'REPLACE')
        attachment = flesh.attachments.new()
        attachment.vertex_group = group.name
        attachment.target = target
        attachment.max_distance = 0.6
        links.append(attachment)

    def visible_links(offset_y=0.0, probe_x=1.25):
        with bpy.context.temp_override(window=window, area=area, region=region):
            with TemporaryDirectory() as temp:
                path = str(Path(temp) / "links.png")
                bpy.ops.screen.screenshot(filepath=path)
                image = bpy.data.images.load(path)
                try:
                    visible = []
                    for y in (-1, 1):
                        uv = location_3d_to_region_2d(region, view, Vector((probe_x, y + offset_y, 1)))
                        x, y = round(region.x + uv.x), round(region.y + uv.y)
                        found = False
                        for dy in range(-3, 4):
                            i = 4 * ((y + dy) * image.size[0] + x)
                            r, g, b = image.pixels[i:i + 3]
                            found |= g > 0.35 and b > 0.35 and min(g, b) > 1.4 * r
                        visible.append(found)
                    return visible
                finally:
                    bpy.data.images.remove(image)

    # Let the normal event loop present the viewport. Forcing a redraw here would hide
    # a missing notifier. Allow screenshot-related notifications to settle before each edit.
    settle = timedelta(seconds=0.3)
    yield settle
    test.assertEqual(visible_links(), [False, False])
    yield settle
    links[0].show_links = True
    yield settle
    test.assertEqual(visible_links(), [True, False])
    yield settle
    links[0].show_links = False
    yield settle
    test.assertEqual(visible_links(), [False, False])
    links[0].show_links = True
    links[1].show_links = True
    yield settle
    test.assertEqual(visible_links(), [True, True])
    links[0].max_distance = 0.4
    yield settle
    test.assertEqual(visible_links(), [False, True])
    links[0].max_distance = 0.6
    links[1].show_links = False
    yield settle
    test.assertEqual(visible_links(), [True, False])
    space.overlay.show_overlays = False
    yield settle
    test.assertEqual(visible_links(), [False, False])

    # Move the source and collider together. With every vertex pinned we know where
    # both the segment midpoint and the target dot should project on each frame.
    space.overlay.show_overlays = True
    scene = bpy.context.scene
    scene.physics_frame_end = 5
    pins = obj.vertex_groups.new(name="Pins")
    pins.add(list(range(len(obj.data.vertices))), 1, 'REPLACE')
    flesh.pin_groups.new().vertex_group = pins.name
    obj.keyframe_insert("location", frame=1)
    obj.location.y += 0.75
    obj.keyframe_insert("location", frame=5)
    target.shape_key_add(name="Basis")
    shift = target.shape_key_add(name="Move bound corners")
    for vertex in shift.data:
        if vertex.co.x < 0:
            vertex.co.y += 0.75
    shift.value = 0.0
    shift.keyframe_insert("value", frame=1)
    shift.value = 1.0
    shift.keyframe_insert("value", frame=5)
    scene.frame_set(1)
    yield settle
    test.assertEqual(visible_links(), [True, False])
    for frame in range(2, 6):
        scene.frame_set(frame)
    yield settle
    test.assertEqual(visible_links(), [False, False])
    test.assertEqual(visible_links(0.75), [True, False])
    test.assertEqual(visible_links(0.75, 1.5), [True, False])
    scene.frame_set(1)
    yield settle
    test.assertEqual(visible_links(), [True, False])
    scene.frame_set(5)
    yield settle
    test.assertEqual(visible_links(0.75), [True, False])

    # Bake with the overlay hidden and reload without a live solver.
    scene.frame_set(1)
    links[0].show_links = False
    cache = scene.physics_groups[0].point_cache
    with bpy.context.temp_override(point_cache=cache):
        test.assertEqual(bpy.ops.ptcache.bake(bake=True), {'FINISHED'})
    with TemporaryDirectory() as temp:
        path = str(Path(temp) / "moving_links.blend")
        bpy.ops.wm.save_as_mainfile(filepath=path)
        bpy.ops.wm.open_mainfile(filepath=path, load_ui=False)
        yield settle
        window = bpy.context.window_manager.windows[0]
        area = ui.get_window_area_by_type(window, 'VIEW_3D')
        region = next(r for r in area.regions if r.type == 'WINDOW')
        view = area.spaces.active.region_3d
        scene = bpy.context.scene
        test.assertTrue(scene.physics_groups[0].point_cache.is_baked)
        scene.frame_set(5)
        yield settle
        test.assertEqual(visible_links(0.75), [False, False])
        bpy.data.objects["Cube"].modifiers["Flesh"].attachments[0].show_links = True
        yield settle
        test.assertEqual(visible_links(0.75), [True, False])
        test.assertEqual(visible_links(), [False, False])
        scene.frame_set(1)
        yield settle
        test.assertEqual(visible_links(), [True, False])

        cache = scene.physics_groups[0].point_cache
        with bpy.context.temp_override(point_cache=cache):
            test.assertEqual(bpy.ops.ptcache.free_bake(), {'FINISHED'})
        obj = bpy.data.objects["Cube"]
        attachment = obj.modifiers["Flesh"].attachments[0]
        target = attachment.target
        target.shape_key_clear()
        # The pinned corner slides along a stationary face. A dot tracking the
        # original material point would stay behind at y = -1.
        attachment.mode = 'SURFACE_SLIDE'
        attachment.use_smooth_crossings = False
        attachment.slide_group = attachment.vertex_group
        for frame in range(1, 6):
            scene.frame_set(frame)
        yield settle
        test.assertEqual(visible_links(0.75, 1.5), [True, False])
        test.assertEqual(visible_links(0, 1.5), [False, False])

        # Rotate a kinematic box around its center. The visible surface point
        # is offset from the rigid constraint anchor by the original bind gap.
        scene.frame_set(1)
        attachment.mode = 'FIXED'
        target.modifiers.remove(target.modifiers["Surface"])
        bpy.context.view_layer.objects.active = target
        bpy.ops.rigidbody.object_add(type='PASSIVE')
        target.rigid_body.collision_shape = 'BOX'
        target.rigid_body.kinematic = True
        target.rotation_euler.z = 0
        target.keyframe_insert("rotation_euler", frame=1)
        target.rotation_euler.z = radians(-90)
        target.keyframe_insert("rotation_euler", frame=5)
        scene.frame_set(1)
        yield settle
        test.assertEqual(visible_links(), [True, False])
        for frame in range(2, 6):
            scene.frame_set(frame)
            yield settle
        test.assertEqual(visible_links(0, 1.5), [False, True])
        # A reopened disk bake should publish the same rotated endpoint.
        scene.frame_set(1)
        cache.use_disk_cache = True
        with bpy.context.temp_override(point_cache=cache):
            test.assertEqual(bpy.ops.ptcache.bake(bake=True), {'FINISHED'})
        bpy.ops.wm.save_as_mainfile(filepath=path)
        bpy.ops.wm.open_mainfile(filepath=path, load_ui=False)
        yield settle
        window = bpy.context.window_manager.windows[0]
        area = ui.get_window_area_by_type(window, 'VIEW_3D')
        region = next(r for r in area.regions if r.type == 'WINDOW')
        view = area.spaces.active.region_3d
        scene = bpy.context.scene
        test.assertTrue(scene.physics_groups[0].point_cache.is_baked)
        scene.frame_set(5)
        yield settle
        test.assertEqual(visible_links(0, 1.5), [False, True])
