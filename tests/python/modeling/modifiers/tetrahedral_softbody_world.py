# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Deformable bodies in a scene physics group share a solver and a bake."""

import os
import tempfile
import bpy
import numpy as np


def coords(obj, frame):
    bpy.context.scene.frame_set(frame)
    mesh = obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data
    out = np.empty((len(mesh.vertices), 3))
    mesh.vertices.foreach_get("co", out.ravel())
    return out


def world_coords(obj, frame):
    local = coords(obj, frame)
    matrix = np.array(obj.matrix_world)
    return local @ matrix[:3, :3].T + matrix[:3, 3]


def play(objects, last):
    for frame in range(1, last):
        bpy.context.scene.frame_set(frame)
    return [world_coords(obj, last) for obj in objects]


def add_body(name, location, size=0.04):
    bpy.ops.mesh.primitive_cube_add(size=size)
    obj = bpy.context.object
    obj.name = name
    volume = obj.modifiers.new("Volume", 'TETRAHEDRALIZE')
    volume.allow_surface_modifications = True
    volume.target_size = size / 2
    bpy.ops.object.modifier_apply(modifier="Volume")
    obj.location = location
    body = obj.modifiers.new("Simulation", 'TETRAHEDRAL_SOFT_BODY')
    body.use_floor = True
    return obj, body


def two_bodies(shared):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    host, host_body = add_body("Host", (0, 0, 0.1))
    member, member_body = add_body("Member", (0.3, 0, 0.15))
    member_body.floor_height = 0.02
    if not shared:
        bpy.context.scene.physics_groups.new("Member").assign(member)
    member_body.use_collision = shared
    return host, member, host_body, member_body


def check_pass_through():
    """Bodies that don't touch move exactly as they would alone."""
    alone = play(two_bodies(False)[:2], 30)
    together = play(two_bodies(True)[:2], 30)
    for a, b in zip(alone, together):
        np.testing.assert_array_equal(a, b)
    # The member did fall onto its own floor.
    assert abs(together[1][:, 2].min() - 0.02) < 1e-4, together[1][:, 2].min()


def check_scrubbing():
    """Jumping back and forth replays the same run."""
    host, member, _, _ = two_bodies(True)
    first = play([host, member], 30)
    world_coords(member, 10)
    again = [world_coords(host, 30), world_coords(member, 30)]
    for a, b in zip(first, again):
        np.testing.assert_array_equal(a, b)


def check_edits():
    """Moving a member at the start frame and changing its settings later both update."""
    host, member, _, member_body = two_bodies(True)
    start = world_coords(member, 1)
    member.location.x += 0.1
    moved = world_coords(member, 1)
    np.testing.assert_allclose(moved - start, [[0.1, 0, 0]] * len(start), atol=1e-6)

    play([host, member], 30)
    member_body.floor_height = 0.05
    raised = world_coords(member, 30)
    assert abs(raised[:, 2].min() - 0.05) < 1e-4, raised[:, 2].min()


def check_leaving():
    """A body that leaves the world simulates on its own again."""
    alone = play(two_bodies(False)[:2], 20)[1]
    host, member, _, member_body = two_bodies(True)
    play([host, member], 20)
    member_body.use_collision = False
    bpy.context.scene.physics_groups.new("Member").assign(member)
    np.testing.assert_array_equal(play([member], 20)[0], alone)


def pad_host(edge_compliance=0.002):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    host, host_body = add_body("Pad", (0, 0, 0.02), size=0.04)
    host.scale = (3.0, 3.0, 1.0)
    bpy.ops.object.transform_apply(location=False, scale=True)
    host_body.edge_compliance = edge_compliance
    host_body.use_collision = True
    return host, host_body


def stack(member_density):
    """Drop a box member onto the host's soft pad. Return the pad's and the box's positions."""
    host, host_body = pad_host()
    box, box_body = add_body("Box", (0, 0, 0.08), size=0.03)
    box_body.use_collision = True
    box_body.density = member_density
    rest = world_coords(host, 1)
    pad, top = play([host, box], 40)
    return rest, pad, top, host_body


def check_stacking():
    """A member rests on its host instead of falling through, and pushes it down in turn."""
    rest, pad, box, host_body = stack(1000.0)
    gap = box[:, 2].min() - pad[:, 2].max()
    assert abs(gap - host_body.distance_min) < 0.004, gap

    top = np.flatnonzero((rest[:, 2] > 0.039) & (np.linalg.norm(rest[:, :2], axis=1) < 0.01))
    light = (rest[top, 2] - pad[top, 2]).mean()
    _, heavy_pad, _, _ = stack(8000.0)
    heavy = (rest[top, 2] - heavy_pad[top, 2]).mean()
    assert heavy - light > 0.001, (light, heavy)


def check_cloth_member():
    """A separate cloth object drapes over its host."""
    host, host_body = pad_host()
    bpy.ops.mesh.primitive_grid_add(x_subdivisions=9, y_subdivisions=9, size=0.2,
                                    location=(0, 0, 0.065))
    cloth = bpy.context.object
    cloth_body = cloth.modifiers.new("Cloth", 'CLOTH')
    # With Blender's default friction of 0.05, the draped sheet slowly slides off the pad.
    cloth_body.collision_settings.self_friction = 20.0
    pad, sheet = play([host, cloth], 30)
    center = sheet[np.argmin(np.linalg.norm(sheet[:, :2], axis=1))]
    distance = max(host_body.distance_min, cloth_body.collision_settings.distance_min)
    assert abs(center[2] - (pad[:, 2].max() + distance)) < 0.004, center
    # The 4 cm that hang over each side wrap the pad's rim at the contact distance and hang below
    # its top, without sliding off.
    assert sheet[:, 2].min() < pad[:, 2].max() - 0.008, sheet[:, 2].min()
    assert np.abs(sheet[:, :2]).max() < 0.105, np.abs(sheet[:, :2]).max()


def check_cache():
    """The host's point cache holds the whole world: cached frames and a bake give the members
    the positions they were simulated with."""
    host, member, host_body, _ = two_bodies(True)
    live = {}
    for frame in range(1, 31):
        bpy.context.scene.frame_set(frame)
        if frame in (10, 20, 30):
            live[frame] = (world_coords(host, frame), world_coords(member, frame))
    # Reading a cached frame instead of solving it.
    cached = world_coords(member, 10)
    np.testing.assert_allclose(cached, live[10][1], rtol=0, atol=1e-6)

    bpy.context.scene.physics_frame_end = 30
    with bpy.context.temp_override(scene=bpy.context.scene):
        bpy.ops.ptcache.bake_all(bake=True)
    assert bpy.context.scene.physics_groups[0].point_cache.is_baked
    for frame in (20, 30, 10):
        np.testing.assert_allclose(world_coords(host, frame), live[frame][0], rtol=0, atol=1e-6)
        np.testing.assert_allclose(world_coords(member, frame), live[frame][1], rtol=0, atol=1e-6)

    # Equal-sized meshes must keep their own cached points when ID order changes on load.
    host.name = "Zebra"
    member.name = "Ant"
    with tempfile.TemporaryDirectory() as directory:
        path = os.path.join(directory, "renamed.blend")
        bpy.ops.wm.save_as_mainfile(filepath=path)
        bpy.ops.wm.open_mainfile(filepath=path)
        for frame in (30, 10):
            for name, expected in zip(("Zebra", "Ant"), live[frame]):
                np.testing.assert_allclose(world_coords(bpy.data.objects[name], frame),
                                           expected, rtol=0, atol=1e-6)


def check_turned_off():
    """A body whose modifier is turned off takes no part in its world. When it's the host, the
    others simulate without it instead of waiting for it, also after the world was baked."""
    _, reference, reference_host_body, _ = two_bodies(True)
    # With the host's collisions off, the member has a world of its own.
    reference_host_body.use_collision = False
    alone = play([reference], 20)[0]

    host, member, host_body, member_body = two_bodies(True)
    host_body.show_viewport = False
    np.testing.assert_array_equal(play([member], 20)[0], alone)

    host_body.show_viewport = True
    bpy.context.scene.physics_frame_end = 20
    with bpy.context.temp_override(scene=bpy.context.scene):
        bpy.ops.ptcache.bake_all(bake=True)
    baked = [world_coords(host, 20), world_coords(member, 20)]
    # The bake marks the member's cache too, though only the host's cache holds frames.
    assert bpy.context.scene.physics_groups[0].point_cache.is_baked
    host_body.show_viewport = False
    np.testing.assert_array_equal(play([member], 20)[0], alone)

    host_body.show_viewport = True
    np.testing.assert_allclose(world_coords(member, 20), baked[1], rtol=0, atol=1e-6)
    # Without the member, the host still replays its own part of the bake.
    member_body.show_viewport = False
    np.testing.assert_allclose(world_coords(host, 20), baked[0], rtol=0, atol=1e-6)


def check_world_fields():
    """The host's force fields push every body of the world."""
    import math
    host, member, host_body, member_body = two_bodies(True)
    bpy.context.scene.use_gravity = False
    bpy.ops.object.effector_add(type='WIND', rotation=(0.0, math.pi / 2, 0.0))
    field = bpy.context.object.field
    field.strength = 2.0
    field.wind_factor = 0.0
    field.flow = 0.0
    host_body.damping = 0.0
    member_body.damping = 0.0
    rest = [world_coords(host, 1), world_coords(member, 1)]
    final = play([host, member], 25)
    t = 24 / bpy.context.scene.render.fps
    dt = 1 / (60 * bpy.context.scene.physics_substeps)
    for start, end in zip(rest, final):
        np.testing.assert_allclose(end[:, 0] - start[:, 0], 0.5 * 2.0 * t * (t + dt), atol=1e-6)


def check_world_collider():
    """A member rests on a Collision object that the host collides with."""
    host, member, host_body, member_body = two_bodies(True)
    bpy.ops.mesh.primitive_plane_add(size=0.3, location=(0.3, 0, 0.06))
    plane = bpy.context.object
    plane.modifiers.new("Collision", 'COLLISION')
    plane.collision.thickness_outer = 0.001
    host_body.use_collision = True
    member_body.use_collision = True
    member_body.use_floor = False
    final = play([host, member], 30)[1]
    expected = 0.06 + plane.collision.thickness_outer + member_body.distance_min
    assert abs(final[:, 2].min() - expected) < 0.003, final[:, 2].min()


def check_attached_without_collisions():
    """An attachment joins two bodies' worlds even with collisions off: a box hangs from a held
    pad by a few of its vertices."""
    host, host_body = pad_host()
    host_body.use_collision = False
    held = host.vertex_groups.new(name="All")
    held.add(range(len(host.data.vertices)), 1.0, 'REPLACE')
    host_body.pin_groups.new().vertex_group = "All"
    host_body.use_floor = False
    # The box's top is 5 mm below the pad.
    box, box_body = add_body("Box", (0, 0, -0.02), size=0.03)
    box_body.use_collision = False
    box_body.use_floor = False
    top = box.vertex_groups.new(name="Top")
    top.add([v.index for v in box.data.vertices if v.co.z > 0.0149], 1.0, 'REPLACE')
    attachment = box_body.attachments.new()
    attachment.vertex_group = "Top"
    attachment.target = host
    attachment.max_distance = 0.01
    rest = world_coords(box, 1)
    final = play([box], 30)[0]
    assert abs(final[:, 2].max() - rest[:, 2].max()) < 0.005, (final[:, 2].max(), rest[:, 2].max())
    attachment.target = None
    loose = play([box], 30)[0]
    assert loose[:, 2].max() < rest[:, 2].max() - 0.5, loose[:, 2].max()


def check_member_upstream():
    """A member's own modifiers above its body modifier still move it: its Armature carries its
    pinned vertices along, though another body hosts the world."""
    host, member, host_body, member_body = two_bodies(True)
    bpy.ops.object.armature_add(location=(0.3, 0, 0.15))
    rig = bpy.context.object
    bone = rig.pose.bones["Bone"]
    bone.keyframe_insert("location", frame=1)
    # The bone points along Z, so its local X is the world's X.
    bone.location = (0.1, 0, 0)
    bone.keyframe_insert("location", frame=20)
    weights = member.vertex_groups.new(name="Bone")
    weights.add(range(len(member.data.vertices)), 1.0, 'REPLACE')
    top = [v.index for v in member.data.vertices if v.co.z > 0.019]
    pins = member.vertex_groups.new(name="Top")
    pins.add(top, 1.0, 'REPLACE')
    member.modifiers.new("Rig", 'ARMATURE').object = rig
    with bpy.context.temp_override(object=member):
        bpy.ops.object.modifier_move_to_index(modifier="Rig", index=0)
    assert [md.type for md in member.modifiers] == ['ARMATURE', 'TETRAHEDRAL_SOFT_BODY']
    member_body.pin_groups.new().vertex_group = "Top"
    member_body.use_floor = False
    rest = world_coords(member, 1)
    final = play([member], 20)[0]
    np.testing.assert_allclose(final[top] - rest[top], [[0.1, 0, 0]] * len(top), atol=1e-5)


def three_materials(necklace_collides):
    """A held soft pad, a Cloth sheet over it and a Strand necklace over the sheet, with no
    setup beyond their own modifiers. Return their final world positions."""
    import math
    host, host_body = pad_host()
    held = host.vertex_groups.new(name="All")
    held.add(range(len(host.data.vertices)), 1.0, 'REPLACE')
    host_body.pin_groups.new().vertex_group = "All"
    bpy.ops.mesh.primitive_grid_add(x_subdivisions=11, y_subdivisions=11, size=0.2,
                                    location=(0, 0, 0.07))
    sheet = bpy.context.object
    sheet.modifiers.new("Cloth", 'CLOTH')
    ring = [(0.03 * math.cos(2 * math.pi * i / 24), 0.03 * math.sin(2 * math.pi * i / 24), 0.1)
            for i in range(24)]
    mesh = bpy.data.meshes.new("Necklace")
    mesh.from_pydata(ring, [(i, (i + 1) % 24) for i in range(24)], [])
    necklace = bpy.data.objects.new("Necklace", mesh)
    bpy.context.collection.objects.link(necklace)
    strand = necklace.modifiers.new("Strand", 'STRAND')
    strand.use_collision = necklace_collides
    return play([host, sheet, necklace], 36)


def check_three_materials():
    """Flesh, cloth and a necklace interact with no setup: the cloth drapes over the pad and the
    necklace rests on the cloth. With its collisions off, the necklace falls through both."""
    pad, sheet, necklace = three_materials(True)
    center = sheet[np.argmin(np.linalg.norm(sheet[:, :2], axis=1))]
    assert 0.0 < center[2] - pad[:, 2].max() < 0.03, center[2] - pad[:, 2].max()
    under = sheet[np.linalg.norm(sheet[:, :2], axis=1) < 0.05]
    assert necklace[:, 2].min() > under[:, 2].min(), (necklace[:, 2].min(), under[:, 2].min())
    _, _, loose = three_materials(False)
    assert loose[:, 2].max() < 0.0, loose[:, 2].max()
    # Each tab shows its own material's settings only.
    assert not hasattr(bpy.types, "PHYSICS_PT_tetrahedral_soft_body_cloth")
    assert not hasattr(bpy.types, "PHYSICS_PT_tetrahedral_soft_body_strands")
    assert hasattr(bpy.types, "PHYSICS_PT_strand") and hasattr(bpy.types, "PHYSICS_PT_cloth")


check_pass_through()
check_three_materials()
check_member_upstream()
check_attached_without_collisions()
check_world_fields()
check_world_collider()
check_cache()
check_stacking()
check_cloth_member()
check_scrubbing()
check_edits()
check_leaving()
check_turned_off()
print("Tetrahedral soft body world checks passed")
