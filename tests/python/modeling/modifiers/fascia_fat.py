# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Exercise the same F3 operator used on a limb. Pass -- <path.blend> to save the example."""

import argparse
import sys
import bpy
import numpy as np
from mathutils.bvhtree import BVHTree

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--device", choices=("CPU", "CUDA"), default="CPU")
parser.add_argument("example", nargs="?")
args = parser.parse_args(sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else [])


def ellipsoid(name, radii, xyz, subdivisions=2):
    bpy.ops.mesh.primitive_ico_sphere_add(subdivisions=subdivisions, location=xyz)
    obj = bpy.context.object
    obj.name = name
    for v in obj.data.vertices:
        for i in range(3):
            v.co[i] *= radii[i]
    obj.data.update()
    return obj


def points(obj):
    ev = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
    return np.array([ev.matrix_world @ v.co for v in ev.data.vertices])


def material(obj, name, color):
    mat = bpy.data.materials.new(name)
    mat.diffuse_color = (*color, 1)
    obj.data.materials.append(mat)


def select(body, others):
    bpy.ops.object.select_all(action='DESELECT')
    for o in [body, *others]:
        o.select_set(True)
    bpy.context.view_layer.objects.active = body


def setup():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    s = bpy.context.scene
    s.physics_device = args.device
    s.use_gravity = False
    s.physics_substeps = 6
    s.frame_end = 58
    bone = ellipsoid("Bone", (.026, .024, .158), (0, -.014, 0))
    bone.modifiers.new("Contact", 'COLLISION')
    bone.collision.thickness_outer = .0005
    muscles = []
    for side in (-1, 1):
        m = ellipsoid("Muscle " + ("L" if side < 0 else "R"), (.023, .034, .13), (side * .024, .015, 0))
        volume = m.modifiers.new("Volume", 'TETRAHEDRALIZE')
        volume.target_size = .023
        bpy.ops.object.modifier_apply(modifier=volume.name)
        held = m.vertex_groups.new(name="Driven")
        held.add(range(len(m.data.vertices)), 1, 'REPLACE')
        sim = m.modifiers.new("Driven muscle", 'TETRAHEDRAL_SOFT_BODY')
        sim.pin_vertex_group = held.name
        sim.use_floor = False
        sim.distance_min = .0005
        for frame, x, y in ((1, 0, 0), (12, .008, .004 * side), (24, -.006, -.004 * side),
                            (36, 0, 0), (48, 0, 0)):
            m.location.x = side * .024 + x
            m.location.y = .015 + y
            m.keyframe_insert(data_path="location", frame=frame)
        muscles.append(m)
    body = ellipsoid("Upper arm", (.075, .080, .198), (0, 0, 0), 2)
    body.vertex_groups.new(name="Skin weights").add([0], 0.75, 'REPLACE')
    material(body, "Skin", (.78, .43, .28))
    s.frame_set(1)
    select(body, [bone, *muscles])
    return s, body, bone, muscles


def check_close_bone(offset, intersects, *, needs_adjustment=True):
    scene, source, bone, _ = setup()
    bone.location.z += offset
    bpy.context.view_layer.update()
    settings = dict(voxel_size=.013, bridge_distance=.024)
    sculpt, skeleton = points(source), points(bone)
    tree = BVHTree.FromPolygons(sculpt, [p.vertices[:] for p in source.data.polygons], all_triangles=True)

    def preview(**kwargs):
        assert bpy.ops.object.generate_fascia_fat(preview=True, **settings, **kwargs) == {'FINISHED'}
        return next(c.objects[0] for c in scene.collection.children if c.get("fascia_preview_body") == source)

    strict = preview(clearance_tolerance=0)
    faces = [p.vertices[:] for p in strict.data.polygons]
    count = max(max(face) for face in faces) + 1  # Ignore the preview's wire crosses.
    before = points(strict)[:count]
    assert "Envelope Issues" in strict.vertex_groups
    assert bool(tree.overlap(BVHTree.FromPolygons(before, faces, all_triangles=True))) == intersects
    if intersects:
        assert "Envelope Issues" in preview(clearance_tolerance=.01).vertex_groups
    fitted = preview()
    after = points(fitted)
    assert [p.vertices[:] for p in fitted.data.polygons] == faces
    assert not tree.overlap(BVHTree.FromPolygons(after, faces, all_triangles=True))
    displacement = np.linalg.norm(after - before, axis=1)
    if needs_adjustment:
        assert 0 < np.count_nonzero(displacement) < count // 4
        assert "Adjusted Clearance" in fitted.vertex_groups
    else:
        # A usable gap can fail the stricter half-voxel preview.
        assert min(tree.find_nearest(p)[3] for p in before) >= .1 * settings["voxel_size"]
        np.testing.assert_array_equal(before, after)
        assert "Adjusted Clearance" not in fitted.vertex_groups
    assert displacement.max() <= .75 * settings["voxel_size"] + 1e-7
    assert "Envelope Issues" not in fitted.vertex_groups
    assert bpy.ops.object.generate_fascia_fat(**settings) == {'FINISHED'}
    display = bpy.context.object
    np.testing.assert_allclose(points(display), sculpt, atol=1e-6)
    np.testing.assert_array_equal(points(bone), skeleton)
    fat = display.modifiers[0].target
    np.testing.assert_array_equal(points(fat.modifiers[-1].attachments[0].target), after)
    cells = np.array([(*a.value, *b.value) for a, b in zip(fat.data.attributes[".blendphys_tet_ab"].data,
                     fat.data.attributes[".blendphys_tet_cd"].data) if a.value[0] >= 0])
    for frame in range(1, 13):
        scene.frame_set(frame)
        a, b, c, d = points(fat)[cells].transpose(1, 0, 2)
        assert np.all(np.einsum("ij,ij->i", b - a, np.cross(c - a, d - a)) > 0), frame


def check_concave_fold():
    from bl_operators import fascia

    bpy.ops.wm.read_factory_settings(use_empty=True)
    # A thin V notch. A point below the tip can be inside while lying on
    # the exterior side of the nearest triangle's plane.
    contour = [(-2, -2), (2, -2), (2, 2), (.03, 2), (0, 0), (-.03, 2), (-2, 2)]
    n = len(contour)
    pts = [(x, y, z) for z in (-2, 2) for x, y in contour]
    faces = [list(reversed(range(n))), list(range(n, 2 * n))]
    faces.extend((i, (i + 1) % n, (i + 1) % n + n, i + n) for i in range(n))
    body = fascia.new_surface(bpy.context.collection, "Fold", pts, faces)
    outer = fascia.surface(body, bpy.context.evaluated_depsgraph_get())
    for x in (-.22, .22):
        sheet = ellipsoid("Near fold", (.02, .02, .02), (x, -.2, 0))
        bpy.ops.object.transform_apply(location=True)
        rest = points(sheet)
        assert fascia.issues(sheet, fascia.prepare_sheet(sheet), outer, .01, False, .75) is None
        np.testing.assert_array_equal(points(sheet), rest)


def check_preparation():
    import bmesh

    scene, body, bone, muscles = setup()
    bm = bmesh.new()
    bm.from_mesh(body.data)
    bm.faces.ensure_lookup_table()
    bm.faces[1].normal_flip()
    bm.faces.remove(bm.faces[0])
    # A collapsed flap and a remote component must not affect the physics wall.
    edge = next(iter(bm.edges))
    a, b = edge.verts
    bm.faces.new((a, b, bm.verts.new(a.co)))
    count = len(bm.verts)
    remote = bmesh.ops.create_icosphere(bm, subdivisions=1, radius=.01)
    bmesh.ops.translate(bm, verts=remote['verts'], vec=(0, 0, 2))
    bm.to_mesh(body.data)
    bm.free()
    select(body, [bone, *muscles])
    original = points(body)
    op = bpy.ops.object.generate_fascia_fat
    settings = dict(voxel_size=.013, bridge_distance=.024)
    try:
        op(auto_prepare=False, **settings)
    except RuntimeError as err:
        assert "closed manifold" in str(err)
    else:
        raise AssertionError("Strict mode accepted an open wall")
    assert op(**settings) == {'FINISHED'}
    display = bpy.context.object
    np.testing.assert_array_equal(points(body), original)
    np.testing.assert_allclose(points(display), original[:count], atol=1e-6)
    assert display.data.materials[0] == body.data.materials[0]
    assert display.vertex_groups["Skin weights"].weight(0) == .75
    assert not body.modifiers and not any(o.name.startswith("Prepare - ") for o in scene.objects)


def check_adaptive_settings():
    from bl_operators import fascia
    from unittest.mock import patch

    # Rachel's isolated hip wall. The 144-sample pass includes the 5-voxel bridge.
    choices = list(fascia.candidates(.72, 0, 0, True))
    np.testing.assert_allclose(choices[10], (.005, .0125))
    assert len(choices) == 15
    assert list(fascia.candidates(.72, .005, .025, True)) == [(.005, .0125)]
    assert len(list(fascia.candidates(.72, 0, 0, False))) == 1
    scene, body, _, _ = setup()
    # Run the Rachel manual settings through the complete preview, including
    # Conform, on this smaller fixture without depending on the artist's file.
    assert bpy.ops.object.generate_fascia_fat(preview=True, voxel_size=.005, bridge_distance=.025) == {'FINISHED'}
    preview = next(c for c in scene.collection.children if c.get("fascia_preview_body") == body)
    manual = preview.objects[0]
    assert "Envelope Issues" not in manual.vertex_groups and "Thinnest Regions" not in manual.vertex_groups
    np.testing.assert_allclose([manual["fascia_voxel_size"], manual["fascia_bridge_distance"]], [.005, .025])

    # Simulate unresolved thin anatomy through the first resolution and first
    # bridge of the next. Exercise the real meshing path for the winning pair.
    original = fascia.envelope
    calls = []

    def delayed(parts, voxel, radius):
        calls.append((voxel, radius))
        if len(calls) <= 4:
            raise ValueError("The anatomy is too thin for this voxel size")
        return original(parts, voxel, radius)

    with patch.object(fascia, "envelope", delayed):
        assert bpy.ops.object.generate_fascia_fat(preview=True) == {'FINISHED'}
    preview = next(c for c in scene.collection.children if c.get("fascia_preview_body") == body)
    assert len(preview.objects) == 1
    sheet = preview.objects[0]
    assert "Envelope Issues" not in sheet.vertex_groups
    np.testing.assert_allclose(calls[:5], list(fascia.candidates(.396, 0, 0, True))[:5], rtol=1e-5)
    np.testing.assert_allclose([sheet["fascia_voxel_size"], sheet["fascia_bridge_distance"]],
                               [calls[-1][0], 2 * calls[-1][1]])


def check_volume_retry():
    from bl_operators import fascia
    from unittest.mock import patch

    scene, body, _, _ = setup()
    group = scene.physics_groups[0]
    original = set(scene.objects), set(bpy.data.meshes), list(m.object for m in group.members)
    settings = dict(voxel_size=.013, bridge_distance=.024)
    op = bpy.ops.object.generate_fascia_fat
    # Fail after Conform created the volume. Both attempts must be disposable.
    with patch.object(fascia, "validate_volume", side_effect=ValueError("Invalid cells")):
        try:
            op(**settings)
        except RuntimeError as err:
            assert "Invalid cells" in str(err)
        else:
            raise AssertionError("Invalid volume accepted")
    assert original == (set(scene.objects), set(bpy.data.meshes), list(m.object for m in group.members))
    assert bpy.context.object == body and not body.hide_get() and not body.hide_render

    with patch.object(fascia, "validate_volume", side_effect=ValueError("Invalid cells")):
        assert op(preview=True, **settings) == {'FINISHED'}
    preview = next(c for c in scene.collection.children if c.get("fascia_preview_body") == body)
    assert len(preview.objects) == 1
    assert "Thinnest Regions" in preview.objects[0].vertex_groups
    assert bpy.context.object == body and not body.hide_get()

    validate = fascia.validate_volume
    calls = []

    def fail_once(fat, auto):
        calls.append(fat.name)
        if len(calls) == 1:
            raise ValueError("Invalid cells")
        return validate(fat, auto)

    with patch.object(fascia, "validate_volume", fail_once):
        assert op(**settings) == {'FINISHED'}
    assert len(calls) == 2
    assert bpy.context.object.modifiers[0].is_bound
    assert len(set(scene.objects) - original[0]) == 3
    fat = bpy.context.object.modifiers[0].target
    slide = fat.vertex_groups["Slide Freedom"]
    weights = {g.weight for v in fat.data.vertices for g in v.groups if g.group == slide.index}
    assert weights == {0, 1}, weights


def check_voxel_repair():
    from bl_operators import fascia

    bpy.ops.wm.read_factory_settings(use_empty=True)
    first = ellipsoid("Intersecting bone", (.03, .04, .13), (0, 0, 0))
    second = ellipsoid("Overlap", (.03, .04, .13), (.025, .001, 0))
    select(first, [second])
    bpy.ops.object.join()
    rest = points(first)
    notes = []
    repaired, _ = fascia.prepare_surface(bpy.context, bpy.context.collection, first, notes)
    assert any("voxel" in note for note in notes), notes
    assert not fascia.intersections(*repaired)
    np.testing.assert_array_equal(points(first), rest)


def check_fat_size():
    from bl_operators import fascia

    scene, body, _, _ = setup()
    op = bpy.ops.object
    assert op.generate_fascia_fat(voxel_size=.013, bridge_distance=.024, fat_tet_size=.04) == {'FINISHED'}
    skin = bpy.context.object
    deform, fat, sheet = fascia.fat_rig(skin)
    rest = points(skin)
    initial = fat.data
    original = fascia.tet_count(initial)
    initial_objects = set(scene.objects)
    sheet_points = points(sheet)
    inner = next(v for v in initial.vertices if any(g.group == fat.vertex_groups["Inner Shell"].index
                                                   for g in v.groups))
    bind_spot = inner.co.copy()
    fat.vertex_groups["Slide Freedom"].add([inner.index], 0, 'REPLACE')
    fat.vertex_groups.new(name="Paint").add([inner.index], .375, 'REPLACE')

    assert op.adjust_fat_tet_size() == {'FINISHED'}
    preview = bpy.context.object
    tet = preview.modifiers[0]
    assert abs(tet.target_size - .04) < 1e-6
    tet.target_size = .025
    fine = fascia.tet_count(preview.evaluated_get(bpy.context.evaluated_depsgraph_get()).data)
    assert fine > original and fat.data == initial and deform.is_bound
    assert op.cancel_fat_tet_size() == {'FINISHED'}
    assert bpy.context.object == skin and fat.data == initial and set(scene.objects) == initial_objects

    assert op.adjust_fat_tet_size() == {'FINISHED'}
    preview = bpy.context.object
    preview.modifiers[0].target_size = .00001
    try:
        op.apply_fat_tet_size()
    except RuntimeError as err:
        assert "larger size" in str(err)
    else:
        raise AssertionError("Invalid sizing replaced the working rig")
    assert bpy.context.object == preview and fat.data == initial and deform.is_bound
    preview.modifiers[0].target_size = .025
    assert op.apply_fat_tet_size() == {'FINISHED'}
    assert bpy.context.object == skin and set(scene.objects) == initial_objects
    assert fascia.tet_count(fat.data) == fine and deform.is_bound and deform.target == fat
    assert fat.modifiers[-1].attachments[0].target == sheet
    np.testing.assert_array_equal(points(sheet), sheet_points)
    np.testing.assert_allclose(points(skin), rest, atol=1e-6)
    same = min(fat.data.vertices, key=lambda v: (v.co - bind_spot).length)
    assert (same.co - bind_spot).length < 1e-6
    assert fat.vertex_groups["Slide Freedom"].weight(same.index) == 0
    assert fat.vertex_groups["Paint"].weight(same.index) == .375
    scene.frame_set(2)
    assert np.isfinite(points(skin)).all()
    try:
        op.adjust_fat_tet_size()
    except RuntimeError as err:
        assert "start frame" in str(err)
    else:
        raise AssertionError("Allowed a mid-simulation resize")
    scene.frame_set(1)
    assert op.adjust_fat_tet_size() == {'FINISHED'}
    bpy.context.object.modifiers[0].target_size = 0
    assert op.apply_fat_tet_size() == {'FINISHED'}
    assert fascia.tet_count(fat.data) < original
    # A rig saved before sizing support only has the applied boundary.
    del fat["fascia_rest_walls"]
    del fat["fascia_tet_size"]
    assert op.adjust_fat_tet_size() == {'FINISHED'}
    bpy.context.object.modifiers[0].target_size = .04
    assert op.apply_fat_tet_size() == {'FINISHED'}
    assert fat.get("fascia_rest_walls") and deform.is_bound


check_fat_size()
check_voxel_repair()
check_volume_retry()
check_adaptive_settings()
check_preparation()
check_concave_fold()
check_close_bone(.027, intersects=False, needs_adjustment=False)
check_close_bone(.030, intersects=False)
check_close_bone(.035, intersects=True)
scene, source, bone, muscles = setup()
start = points(source)
settings = dict(voxel_size=.013, bridge_distance=.024)
create = bpy.ops.object.generate_fascia_fat
original_objects = set(scene.objects)
source.scale.x = 0.4
bpy.context.view_layer.update()
try:
    create(**settings)
except RuntimeError as err:
    assert "Insufficient room" in str(err), err
else:
    raise AssertionError("Intersecting walls accepted")
assert set(scene.objects) == original_objects and not source.hide_get()
assert create(preview=True, **settings) == {'FINISHED'}
diagnostic = next(c for c in scene.collection.children if c.get("fascia_preview_body") == source)
assert "Envelope Issues" in diagnostic.objects[0].vertex_groups
source.scale.x = 1
bpy.context.view_layer.update()
assert create(preview=True, **settings) == {'FINISHED'}
preview = next(c for c in scene.collection.children if c.get("fascia_preview_body") == source)
assert len(preview.objects) == 1 and "Envelope Issues" not in preview.objects[0].vertex_groups
# The preview leaves the selection ready for generation.
assert create(**settings) == {'FINISHED'}
skin = bpy.context.object
assert list(skin.vertex_groups.keys()) == list(source.vertex_groups.keys())
assert skin.vertex_groups["Skin weights"].weight(0) == 0.75
assert skin.modifiers[0].is_bound
fat = skin.modifiers[0].target
link = fat.modifiers[-1].attachments[0]
sheet = link.target
assert link.mode == 'SURFACE_SLIDE' and sheet.modifiers[-1].attachments[0].target == bone
assert set(scene.objects).issuperset([source, bone, *muscles])
assert not source.modifiers and not any(c.get("fascia_preview_body") for c in scene.collection.children)
np.testing.assert_allclose(points(skin), start, atol=1e-6)
inner = np.array([v.index for v in fat.data.vertices if any(
    g.group == fat.vertex_groups[link.vertex_group].index for g in v.groups)])
assert all(fat.vertex_groups[link.slide_group].weight(int(i)) == 1 for i in inner)
material(sheet, "Over left muscle", (.10, .45, .85))
material(sheet, "Over right muscle", (.90, .32, .12))
faces = [p.vertices[:] for p in sheet.data.polygons]
for p in sheet.data.polygons:
    p.material_index = int(p.center.x > 0)
rest = points(sheet)
initial = points(fat)
# One nearby tether and an otherwise freely sliding interface.
tether = min(inner, key=lambda i: np.linalg.norm(initial[i] - [.012, .04, 0]))
fat.vertex_groups[link.slide_group].add([int(tether)], 0, 'REPLACE')
cells = np.array([(*a.value, *b.value) for a, b in zip(fat.data.attributes[".blendphys_tet_ab"].data,
                 fat.data.attributes[".blendphys_tet_cd"].data) if a.value[0] >= 0])


def volumes(pos):
    a, b, c, d = pos[cells].transpose(1, 0, 2)
    return np.einsum("ij,ij->i", b - a, np.cross(c - a, d - a))


def sample():
    # Project onto the moving cloth and map the closest point back to its rest
    # triangle. X in that material coordinate system distinguishes the muscles.
    from mathutils.geometry import barycentric_transform
    from mathutils import Vector
    cloth = points(sheet)
    tree = BVHTree.FromPolygons(cloth, faces, all_triangles=True)
    current = points(fat)
    data = []
    for i in inner:
        p, _, f, gap = tree.find_nearest(current[i])
        tri = faces[f]
        r = barycentric_transform(p, *(Vector(cloth[j]) for j in tri), *(Vector(rest[j]) for j in tri))
        data.append([*r, gap, sheet.data.polygons[f].material_index])
    return np.array(data), (volumes(current) / volumes(initial)).min()


# Fixture controls. A supported back and ends represent the continuation of
# this limb. Pull an outer skin patch sideways, then return it and observe the
# free inner wall. No individual sliding vertex is given a motion path.
support = sheet.vertex_groups.new(name="Demo - supported back and ends")
support.add([v.index for v in sheet.data.vertices if v.co.y < -.01 or abs(v.co.z) > .1], 1, 'REPLACE')
sheet.modifiers[-1].settings.vertex_group_mass = support.name
link.return_time = 1.5
outer = fat.vertex_groups["Outer Shell"]
grip = fat.vertex_groups.new(name="Demo - skin pull")
grip.add([v.index for v in fat.data.vertices if v.co.y > .048 and abs(v.co.z) < .11
          and any(g.group == outer.index for g in v.groups)], 1, 'REPLACE')
fat.modifiers[-1].pin_groups.new().vertex_group = grip.name
for fr, x in [(1, 0), (13, .012), (22, .012), (36, 0), (58, 0)]:
    fat.location.x = x
    fat.keyframe_insert(data_path="location", frame=fr)
scene.frame_set(1)
samples = []
ratios = []
for frame in range(1, scene.frame_end + 1):
    scene.frame_set(frame)
    data, ratio = sample()
    samples.append(data)
    ratios.append(ratio)
evaluated_fat = fat.evaluated_get(bpy.context.evaluated_depsgraph_get())
assert evaluated_fat.modifiers[-1].active_physics_device == args.device
samples = np.array(samples)
cross = np.minimum(-samples[0, :, 0], samples[:, :, 0].max(axis=0))
cross[samples[0, :, 1] < .025] = -1
cross[(samples[0, :, 4] != 0) | (samples[:, :, 4].max(axis=0) == 0)] = -1
index = cross.argmax()
track = samples[:, index]
tether_track = samples[:, inner == tether, :3]
assert cross[index] > .001, cross[index]
assert track[:, 3].max() < .0005
assert np.linalg.norm(np.diff(track[:, :3], axis=0), axis=1).max() < .002
assert np.linalg.norm(track[-1, :3] - track[0, :3]) < .0005
assert np.linalg.norm(tether_track - tether_track[0], axis=2).max() < .0001
assert min(ratios) > 0, min(ratios)
print("Fascia glide %.2f mm, maximum gap %.2f mm, recovery error %.2f mm, minimum volume ratio %.3f" %
      (1000 * (track[:, 0].max() - track[0, 0]), 1000 * track[:, 3].max(),
       1000 * np.linalg.norm(track[-1, :3] - track[0, :3]), min(ratios)))


def save_example(path):
    from mathutils import Vector

    scene.frame_set(1)
    sheet.hide_set(False)
    sheet.display_type = 'SOLID'
    sheet.hide_render = False
    for obj in [sheet, skin, *muscles, bone]:
        for face in obj.data.polygons:
            face.use_smooth = True
    # Open a window in the display copy only. Disable this modifier to see
    # the complete sculpt with the dark skin mark on its outer surface.
    visible = skin.vertex_groups.new(name="Demo - cutaway")
    visible.add([v.index for v in skin.data.vertices if v.co.y < .015 or abs(v.co.z) > .10], 1, 'REPLACE')
    window = skin.modifiers.new("Inspection window (disable for full skin)", 'MASK')
    window.vertex_group = visible.name
    material(skin, "Skin landmark", (.15, .043, .020))
    nearest = min(skin.data.polygons, key=lambda p: (p.center - Vector((0, .08, .10))).length)
    nearest.material_index = 1
    for name, point, color in (("Fat landmark - slides", initial[inner[index]], (.96, .83, .06)),
                               ("Fat landmark - tethered", initial[tether], (.14, .90, .43))):
        dot = ellipsoid(name, (.002, .002, .002), point, 2)
        material(dot, name, color)
        dot.show_in_front = True
        follow = dot.modifiers.new("Follow fat", 'DEFORM_POINTS')
        follow.target = fat
        bpy.ops.object.deform_points_bind(modifier=follow.name)
        assert follow.is_bound
    for frame, label in ((1, "Rest"), (13, "Skin pull"), (22, "Hold"), (36, "Release"), (58, "Recovered")):
        scene.timeline_markers.new(label, frame=frame)
    select(skin, [])
    for area in bpy.context.screen.areas:
        if area.type == 'VIEW_3D':
            space = area.spaces.active
            space.shading.color_type = 'MATERIAL'
            space.overlay.show_overlays = False
            space.region_3d.view_rotation = Vector((0, -1, 0)).to_track_quat('-Z', 'Y')
            space.region_3d.view_distance = .63
            space.region_3d.view_location = (0, 0, 0)
            space.region_3d.view_perspective = 'ORTHO'
    bpy.ops.wm.save_as_mainfile(filepath=path)


if args.example:
    save_example(args.example)
