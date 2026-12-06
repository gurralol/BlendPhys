# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

import modules.ui_test_utils as ui


def bind_distance_preview():
    from datetime import timedelta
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

    def visible_links():
        with bpy.context.temp_override(window=window, area=area, region=region):
            with TemporaryDirectory() as temp:
                path = str(Path(temp) / "links.png")
                bpy.ops.screen.screenshot(filepath=path)
                image = bpy.data.images.load(path)
                try:
                    visible = []
                    for y in (-1, 1):
                        uv = location_3d_to_region_2d(region, view, Vector((1.25, y, 1)))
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
