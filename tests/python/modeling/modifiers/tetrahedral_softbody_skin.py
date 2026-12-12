# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Indent a centimeter-scale soft pad with a sphere and measure the surface response."""

import os
import tempfile

import bpy
import numpy as np


def points(obj):
    mesh = obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data
    coords = np.empty((len(mesh.vertices), 3), dtype=np.float32)
    mesh.vertices.foreach_get("co", coords.ravel())
    return coords.astype(np.float64)


def make_pad(press_height=0.0278):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.render.fps = 30
    scene.gravity = (0, 0, 0)
    bpy.ops.mesh.primitive_ico_sphere_add(subdivisions=3, radius=0.025)
    pad = bpy.context.object
    pad.name = "Soft Pad"
    for v in pad.data.vertices:
        v.co.z *= 0.4
    tet = pad.modifiers.new("Volume", 'TETRAHEDRALIZE')
    tet.target_size = 0.012
    bpy.ops.object.modifier_apply(modifier=tet.name)
    support = pad.vertex_groups.new(name="Base")
    support.add([v.index for v in pad.data.vertices if v.co.z < -0.007], 1, 'REPLACE')
    body = pad.modifiers.new("Simulation", 'TETRAHEDRAL_SOFT_BODY')
    body.pin_vertex_group = support.name
    body.use_floor = False
    body.edge_compliance = 0.008
    body.volume_compliance = 0.00001
    body.damping = 15
    body.distance_min = 0.0002
    body.collision_quality = 4

    bpy.ops.mesh.primitive_ico_sphere_add(subdivisions=2, radius=0.020)
    probe = bpy.context.object
    probe.name = "Indenter"
    probe.rotation_euler = (0.33, 0.7, 0.12)
    probe.location.x = 0.001
    probe.modifiers.new("Contact", 'COLLISION')
    probe.collision.thickness_outer = 0.00015
    for frame, z in ((1, 0.033), (12, press_height)):
        probe.location.z = z
        probe.keyframe_insert(data_path="location", frame=frame)
    scene.frame_set(1)
    return pad, body


def volume_cells(pad):
    attrs = pad.data.attributes
    return np.array([(*a.value, *b.value) for a, b in
                     zip(attrs[".blendphys_tet_ab"].data, attrs[".blendphys_tet_cd"].data)
                     if a.value[0] >= 0])


def signed_volumes(coords, cells):
    a, b, c, d = coords[cells].transpose(1, 0, 2)
    return np.einsum("ij,ij->i", b - a, np.cross(c - a, d - a)) / 6


def indent(pad, cells, rest_volumes):
    for frame in range(1, 18):
        bpy.context.scene.frame_set(frame)
        coords = points(pad)
        ratios = signed_volumes(coords, cells) / rest_volumes
        assert ratios.min() > 0, (frame, ratios.min())
    return coords


def hinge_angles(coords, hinges):
    a, b, c, d = coords[hinges].transpose(1, 0, 2)
    edge = b - a
    direction = edge / np.linalg.norm(edge, axis=1)[:, None]
    n1, n2 = np.cross(edge, c - a), np.cross(d - a, edge)
    return np.arctan2(np.sum(direction * np.cross(n1, n2), axis=1), np.sum(n1 * n2, axis=1))


def check_pad():
    pad, body = make_pad()
    assert not body.use_skin
    rest = points(pad)
    cells = volume_cells(pad)
    rest_volumes = signed_volumes(rest, cells)
    opposites = {}
    for face in pad.data.polygons:
        a, b, c = face.vertices
        for i, j, k in ((a, b, c), (b, c, a), (c, a, b)):
            opposites.setdefault(tuple(sorted((i, j))), []).append(k)
    hinges = np.array([(*edge, *pair) for edge, pair in opposites.items()])
    edges = hinges[:, :2]
    rest_lengths = np.linalg.norm(rest[edges[:, 0]] - rest[edges[:, 1]], axis=1)
    rest_angles = hinge_angles(rest, hinges)
    radius = np.linalg.norm(rest[:, :2], axis=1)
    crown = rest[:, 2].argmax()
    sides = radius > 0.022

    def measure(coords):
        volume = signed_volumes(coords, cells)
        volume_ratio = volume.sum() / rest_volumes.sum()
        assert 0.95 < volume_ratio < 1.05, volume_ratio
        np.testing.assert_allclose(coords[rest[:, 2] < -0.007], rest[rest[:, 2] < -0.007], atol=1e-8)
        depth = rest[crown, 2] - coords[crown, 2]
        bulge = np.max(np.linalg.norm(coords[sides, :2], axis=1) - radius[sides])
        lengths = np.linalg.norm(coords[edges[:, 0]] - coords[edges[:, 1]], axis=1)
        strain = np.sqrt(np.mean((lengths / rest_lengths - 1) ** 2))
        angle_delta = hinge_angles(coords, hinges) - rest_angles
        bend = np.sqrt(np.mean(np.arctan2(np.sin(angle_delta), np.cos(angle_delta)) ** 2))
        print(f"Indentation {depth * 1000:.2f} mm, bulge {bulge * 1000:.3f} mm, "
              f"RMS edge strain {strain:.2%}, RMS bend {bend:.3f} rad, volume {volume_ratio:.2%}", flush=True)
        assert depth > 0.0015 and bulge > 0.0001
        return strain, bend

    bare_pose = indent(pad, cells, rest_volumes)
    bare, _ = measure(bare_pose)
    bpy.context.scene.frame_set(1)
    body.use_skin = True
    skin_pose = indent(pad, cells, rest_volumes)
    skinned, flexible_bend = measure(skin_pose)
    assert skinned < 0.85 * bare
    assert body.skin_shear == 1
    body.skin_shear = 0.1
    flexible = points(pad)
    assert np.max(np.abs(flexible - skin_pose)) > 1e-5
    body.skin_shear = 1
    np.testing.assert_allclose(points(pad), skin_pose, atol=1e-7)
    # Toggling at the indented frame must replay the moving sphere from its initial pose.
    body.use_skin = False
    np.testing.assert_allclose(points(pad), bare_pose, atol=1e-7)
    body.use_skin = True
    np.testing.assert_allclose(points(pad), skin_pose, atol=1e-7)
    bpy.context.scene.frame_set(1)
    body.skin_stretch_compliance = 10.0
    loose, _ = measure(indent(pad, cells, rest_volumes))
    assert loose > 1.15 * skinned
    bpy.context.scene.frame_set(1)
    body.skin_stretch_compliance = 0.02
    body.skin_bending_compliance = 300.0
    _, stiff_bend = measure(indent(pad, cells, rest_volumes))
    assert stiff_bend < 0.85 * flexible_bend

    # The skin still acts when the contact system has no surface, and a static edit at the
    # current frame replaces the cached material response.
    bpy.context.scene.frame_set(1)
    body.use_collision = False
    bpy.context.scene.gravity = (0, 0, 0)
    bpy.context.scene.frame_set(7)
    np.testing.assert_allclose(points(pad), rest, atol=1e-8)
    bpy.context.scene.frame_set(1)
    bpy.context.scene.gravity = (5, 0, -9.81)
    bpy.context.scene.frame_set(7)
    supported = points(pad)
    assert np.abs(supported - rest).max() > 0.0001
    body.use_skin = False
    assert np.abs(points(pad) - supported).max() > 0.0002
    body.use_skin = True
    np.testing.assert_allclose(points(pad), supported, atol=1e-7)

    body.skin_stretch_compliance = 0
    with tempfile.TemporaryDirectory() as temp:
        path = os.path.join(temp, "skin.blend")
        bpy.context.scene.physics_frame_end = 7
        expected = points(pad)
        with bpy.context.temp_override(point_cache=bpy.context.scene.physics_groups[0].point_cache):
            assert bpy.ops.ptcache.bake(bake=True) == {'FINISHED'}
        bpy.ops.wm.save_as_mainfile(filepath=path)
        bpy.ops.wm.open_mainfile(filepath=path)
        pad = bpy.data.objects["Soft Pad"]
        saved = pad.modifiers["Simulation"]
        assert saved.use_skin and saved.skin_stretch_compliance == 0 and saved.skin_bending_compliance == 300
        assert bpy.context.scene.physics_groups[0].point_cache.is_baked
        np.testing.assert_allclose(points(pad), expected, atol=1e-7)


def check_deep_press():
    pad, body = make_pad(press_height=0.026)
    body.use_skin = True
    bpy.context.scene.physics_substeps = 4
    rest = points(pad)
    cells = volume_cells(pad)
    final = indent(pad, cells, signed_volumes(rest, cells))
    crown = rest[:, 2].argmax()
    assert rest[crown, 2] - final[crown, 2] > 0.003


def check_interior():
    # Fix the entire boundary and let internal nodes sag. Any skin constraints leaking
    # onto internal faces would resist that motion.
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    bpy.ops.mesh.primitive_cube_add(size=0.03)
    obj = bpy.context.object
    tet = obj.modifiers.new("Volume", 'TETRAHEDRALIZE')
    tet.method = 'RADIAL'
    tet.target_size = 0.012
    bpy.ops.object.modifier_apply(modifier=tet.name)
    boundary = sorted({i for face in obj.data.polygons for i in face.vertices})
    assert len(boundary) < len(obj.data.vertices)
    support = obj.vertex_groups.new(name="Surface")
    support.add(boundary, 1, 'REPLACE')
    body = obj.modifiers.new("Simulation", 'TETRAHEDRAL_SOFT_BODY')
    body.pin_vertex_group = support.name
    body.use_floor = body.use_collision = False
    body.edge_compliance = body.volume_compliance = 0.001
    rest = points(obj)
    scene.frame_set(4)
    bare = points(obj)
    assert np.max(rest[:, 2] - bare[:, 2]) > 0.0001
    body.use_skin = True
    body.skin_stretch_compliance = body.skin_bending_compliance = 0
    np.testing.assert_allclose(points(obj), bare, rtol=0, atol=1e-8)


check_pad()
check_deep_press()
check_interior()
