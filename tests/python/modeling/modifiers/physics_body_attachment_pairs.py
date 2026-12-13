# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Move each kind of attachment target and measure the bound point on every source."""

import os
import sys
import tempfile

import bpy


TYPES = ('CLOTH', 'TETRAHEDRAL_SOFT_BODY', 'STRAND', 'HAIR', 'RIGID', 'JIGGLE')
DEVICE = sys.argv[sys.argv.index("--") + 1] if "--" in sys.argv else 'CPU'


def vertex_group(obj, name, indices):
    group = obj.vertex_groups.new(name=name)
    group.add(list(indices), 1.0, 'REPLACE')
    return group


def body(kind, source):
    name = "Source" if source else "Target"
    if kind == 'JIGGLE':
        armature = bpy.data.armatures.new(name)
        obj = bpy.data.objects.new(name, armature)
        bpy.context.collection.objects.link(obj)
        bpy.context.view_layer.objects.active = obj
        bpy.ops.object.mode_set(mode='EDIT')
        bone = armature.edit_bones.new("Joint")
        bone.head, bone.tail = (0, 0, -0.10), (0, 0, 0)
        bpy.ops.object.mode_set(mode='OBJECT')
        holder = obj.pose.bones["Joint"].constraints.new('JIGGLE')
        holder.use_world = True
        holder.stiffness = 0.0 if source else 1.0
        holder.radius = 0.002
        holder.gravity = 0.0
        holder.use_collision = False
        return obj, holder, 0
    if kind == 'HAIR':
        curves = bpy.data.hair_curves.new(name)
        points = [(0, 0, -0.10), (0, 0, -0.05), (0, 0, 0)] if source else [(0, 0, -0.05), (0, 0, 0)]
        curves.add_curves([len(points)])
        for point, co in zip(curves.points, points):
            point.position = co
        obj = bpy.data.objects.new(name, curves)
        bpy.context.collection.objects.link(obj)
        holder = obj.modifiers.new("Guides", 'STRAND')
        holder.use_collision = False
        holder.bending_compliance = 100000.0
        return obj, holder, len(points) - 1
    if kind in {'TETRAHEDRAL_SOFT_BODY', 'RIGID'}:
        bpy.ops.mesh.primitive_cube_add(size=0.02, location=(0.01, 0.01, -0.01))
        obj = bpy.context.object
        if kind == 'TETRAHEDRAL_SOFT_BODY':
            bpy.ops.object.transform_apply(location=True)
            obj.modifiers.new("Volume", 'TETRAHEDRALIZE').target_size = 0.015
            bpy.ops.object.modifier_apply(modifier="Volume")
    else:
        mesh = bpy.data.meshes.new(name)
        if kind == 'STRAND':
            mesh.from_pydata([(0, 0, 0), (0, 0, -0.04)], [(0, 1)], [])
        else:
            mesh.from_pydata([(0, 0, 0), (0.08, 0, 0), (0, 0.08, 0)], [], [(0, 1, 2)])
        mesh.update()
        obj = bpy.data.objects.new(name, mesh)
        bpy.context.collection.objects.link(obj)
        bpy.context.view_layer.objects.active = obj
    obj.name = name
    nearest = min(obj.data.vertices, key=lambda v: (obj.matrix_world @ v.co).length_squared).index
    group = vertex_group(obj, "Points", [nearest] if source else range(len(obj.data.vertices)))
    if kind == 'RIGID':
        bpy.ops.rigidbody.object_add(type='ACTIVE' if source else 'PASSIVE')
        holder = obj.rigid_body
        holder.collision_shape = 'BOX'
        holder.kinematic = not source
        holder.use_collision = False
    else:
        holder = obj.modifiers.new(kind, kind)
        if kind == 'CLOTH':
            holder.collision_settings.use_collision = False
            if not source:
                holder.settings.vertex_group_mass = group.name
        elif kind != 'COLLISION':
            holder.use_collision = False
            if kind == 'TETRAHEDRAL_SOFT_BODY':
                holder.use_floor = False
            if not source:
                pin = holder.pin_groups[0] if holder.pin_groups else holder.pin_groups.new()
                pin.vertex_group = group.name
    return obj, holder, nearest


def measured_point(obj, kind, index, fraction):
    evaluated = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
    if kind == 'JIGGLE':
        bone = evaluated.pose.bones["Joint"]
        point = bone.head.lerp(bone.tail, fraction)
    elif kind == 'HAIR':
        point = evaluated.data.points[index].position
    else:
        point = evaluated.data.vertices[index].co
    return evaluated.matrix_world @ point


def check_pair(source_kind, target_kind, fraction=1.0, roundtrip=False, dual_role=False):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.use_gravity = False
    scene.physics_device = DEVICE
    scene.physics_colliders = bpy.data.collections.new("Other colliders")
    source, holder, index = body(source_kind, True)
    target, target_holder, _ = body(target_kind, False)
    if dual_role:
        target.modifiers.new("Also Collision", 'COLLISION')
        target_holder.collision_settings.use_collision = True
        holder.collision_settings.use_collision = True
        scene.physics_colliders = None
    if source_kind == 'JIGGLE' and fraction != 1.0:
        target.location.z = -0.10 * (1.0 - fraction)
    target.keyframe_insert("location", frame=1)
    target.location.x += 0.01
    target.keyframe_insert("location", frame=11)
    attachment = holder.new_attachment() if source_kind in {'RIGID', 'JIGGLE'} else holder.attachments.new()
    attachment.target = target
    assert attachment.target == target
    if source_kind == 'JIGGLE':
        attachment.bone_position = fraction
    elif source_kind != 'HAIR':
        attachment.vertex_group = "Points"
    elif roundtrip:
        mask = source.data.attributes.new("Tip", 'BOOLEAN', 'POINT')
        mask.data[index].value = True
        attachment.point_attribute = mask.name
    attachment.max_distance = 0.006
    scene.frame_set(1)
    if roundtrip:
        duplicate = source.copy()
        if source_kind == 'JIGGLE':
            copied = duplicate.pose.bones["Joint"].constraints[0]
            assert copied.attachments[0].target == target
            copied.remove_attachment(copied.attachments[0])
        else:
            copied = duplicate.modifiers[0].attachments
            assert copied[0].point_attribute == "Tip"
            copied.remove(copied[0])
        bpy.data.objects.remove(duplicate)
        assert len(holder.attachments) == 1
        scene.physics_frame_end = 14
        cache = scene.physics_groups[0].point_cache
        with bpy.context.temp_override(point_cache=cache):
            assert bpy.ops.ptcache.bake(bake=True) == {'FINISHED'}
        assert cache.is_baked
        scene.frame_set(14)
        baked = measured_point(source, source_kind, index, fraction)
        scene.frame_set(1)
        with tempfile.TemporaryDirectory() as directory:
            filepath = os.path.join(directory, "attachments.blend")
            bpy.ops.wm.save_as_mainfile(filepath=filepath)
            bpy.ops.wm.open_mainfile(filepath=filepath)
        source = bpy.data.objects["Source"]
        scene = bpy.context.scene
        if source_kind == 'JIGGLE':
            saved = source.pose.bones["Joint"].constraints[0].attachments[0]
            assert saved.bone_position == fraction
        else:
            saved = source.modifiers[0].attachments[0]
            assert saved.point_attribute == "Tip"
        assert saved.target == bpy.data.objects["Target"]
    if dual_role:
        # The target's final mesh depends on the group that produces its simulated cloth.
        # Reading it back as an external collider introduces a dependency cycle.
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, "relations.dot")
            bpy.context.evaluated_depsgraph_get().debug_relations_graphviz(filepath=path)
            with open(path, encoding="utf-8") as graph:
                assert "Physics Body Collision" not in graph.read()
    start = measured_point(source, source_kind, index, fraction)
    for frame in range(2, 15):
        scene.frame_set(frame)
    end = measured_point(source, source_kind, index, fraction)
    if roundtrip:
        assert (end - baked).length < 1e-6
    else:
        group = bpy.context.evaluated_depsgraph_get().scene_eval.physics_groups[0]
        rigid_only = source_kind in {'RIGID', 'JIGGLE'} and target_kind in {'RIGID', 'JIGGLE'}
        assert group.active_device == ('CPU' if rigid_only else DEVICE), (
            source_kind, target_kind, group.active_device)
    delta = end - start
    assert abs(delta.x - 0.01) < 0.003, (source_kind, target_kind, fraction, delta[:])
    return delta


def check_head_anchor():
    # A bone's head already follows its rig. Its attachment must carry the cloth there.
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.use_gravity = False
    scene.physics_device = DEVICE
    cloth, _, index = body('CLOTH', True)
    rig, constraint, _ = body('JIGGLE', True)
    cloth.location.z = -0.10
    with bpy.context.temp_override(object=rig, active_object=rig, attachment_constraint=constraint):
        assert bpy.ops.object.physics_attachment_add() == {'FINISHED'}
        assert bpy.ops.object.physics_attachment_remove(index=0) == {'FINISHED'}
        assert bpy.ops.object.physics_attachment_add() == {'FINISHED'}
    attachment = constraint.attachments[0]
    attachment.bone_position = 0.0
    attachment.target = cloth
    attachment.max_distance = 0.003
    rig.keyframe_insert("location", frame=1)
    rig.location.x = 0.015
    rig.keyframe_insert("location", frame=11)
    scene.frame_set(1)
    before = measured_point(cloth, 'CLOTH', index, 0)
    for frame in range(2, 15):
        scene.frame_set(frame)
    after = measured_point(cloth, 'CLOTH', index, 0)
    assert abs((after - before).x - 0.015) < 0.002, (before[:], after[:])


def check_changed_collider_topology():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.physics_device = DEVICE
    target, _, _ = body('COLLISION', False)
    source, holder, index = body('CLOTH', True)
    attachment = holder.attachments.new()
    attachment.vertex_group = "Points"
    attachment.max_distance = 0.001
    attachment.target = target
    for frame in range(1, 5):
        scene.frame_set(frame)
    rest = measured_point(source, 'CLOTH', index, 0)
    # Replace the triangle with two triangles during playback. Its old face index is invalid.
    mesh = bpy.data.meshes.new("Changed")
    mesh.from_pydata([(0, 0, 0), (0.08, 0, 0), (0.08, 0.08, 0), (0, 0.08, 0)],
                     [], [(0, 1, 2), (0, 2, 3)])
    mesh.update()
    target.data = mesh
    for frame in range(5, 14):
        scene.frame_set(frame)
    assert measured_point(source, 'CLOTH', index, 0).z < rest.z - 0.02
    for frame in range(1, 14):
        scene.frame_set(frame)
    assert (measured_point(source, 'CLOTH', index, 0) - rest).length < 0.001


def check_distance_filter():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.physics_device = DEVICE
    scene.physics_colliders = bpy.data.collections.new("Other colliders")
    target, _, _ = body('COLLISION', False)
    mesh = bpy.data.meshes.new("Two patches")
    vertices = [(0.01 + x + dx, 0.01 + y, 0) for dx in (0, 0.3)
                for x, y in ((0, 0), (0.01, 0), (0, 0.01))]
    mesh.from_pydata(vertices, [], [(0, 1, 2), (3, 4, 5)])
    mesh.update()
    obj = bpy.data.objects.new("Cloth", mesh)
    scene.collection.objects.link(obj)
    group = vertex_group(obj, "All", range(6))
    cloth = obj.modifiers.new("Cloth", 'CLOTH')
    attachment = cloth.attachments.new()
    attachment.vertex_group = group.name
    attachment.target = target
    attachment.max_distance = 0.001
    for frame in range(1, 12):
        scene.frame_set(frame)
    assert abs(measured_point(obj, 'CLOTH', 0, 0).z) < 0.0001
    assert measured_point(obj, 'CLOTH', 3, 0).z < -0.1


def patch_drop(kind, capacity, duration=0, sample=False, slide=False):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.physics_device = DEVICE
    scene.render.fps = 60
    source, holder, index = body(kind, True)
    target, _, _ = body('CLOTH', False)
    attachment = holder.new_attachment() if kind == 'RIGID' else holder.attachments.new()
    attachment.vertex_group = 'Points'
    attachment.target = target
    attachment.max_distance = 0.001
    if slide:
        attachment.mode = 'SURFACE_SLIDE'
    attachment.break_force = capacity
    attachment.release_time = duration
    measure_force = kind == 'STRAND' and capacity == 100 and not slide
    scene.physics_groups[0].show_diagnostics = measure_force

    def drop(f):
        scene.frame_set(f)
        return -measured_point(source, kind, index, 1).z

    start = drop(1)
    for frame in range(2, 31):
        drop(frame)
        if sample:
            scene.frame_set(frame, subframe=0.5)
            measured_point(source, kind, index, 1)
    final = drop(31)
    if measure_force:
        group = bpy.context.evaluated_depsgraph_get().scene_eval.physics_groups[0]
        assert 0 < group.attachment_force < capacity, group.attachment_force
    drop(1)
    assert abs(drop(31) - final) < 1e-5
    return final - start


def patch_sag(count, falloff=0):
    """Hang the same length of cord from a distributed spring."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.physics_device = DEVICE
    scene.render.fps = 60
    mesh = bpy.data.meshes.new("Cord")
    mesh.from_pydata([(i * 0.06 / count, 0.005, 0) for i in range(count + 1)],
                     [(i, i + 1) for i in range(count)], [])
    obj = bpy.data.objects.new("Cord", mesh)
    scene.collection.objects.link(obj)
    holder = obj.modifiers.new("Cord", 'STRAND')
    holder.use_collision = False
    holder.density = 0.1
    holder.damping = 20
    attachment = holder.attachments.new()
    attachment.vertex_group = vertex_group(obj, "Points", range(count + 1)).name
    target, _, _ = body('COLLISION', False)
    attachment.target = target
    attachment.patch_stiffness = 10
    attachment.patch_falloff = falloff
    for frame in range(1, 49):
        scene.frame_set(frame)
    return [-measured_point(obj, 'STRAND', i, 1).z for i in range(count + 1)]


def check_patches():
    # Weight of 6 grams divided by total stiffness of 10 N/m.
    expected = 0.006 * 9.81 / 10
    for count in (3, 6, 12):
        sag = patch_sag(count)
        assert max(abs(value - expected) for value in sag) < 0.00001, sag
    weighted = patch_sag(6, 0.9)
    assert weighted[0] > weighted[3] + 0.0002, weighted
    for kind, slide in [('STRAND', False), ('STRAND', True), ('CLOTH', False), ('RIGID', False)]:
        held = patch_drop(kind, 100, slide=slide)
        free = patch_drop(kind, 1e-6, slide=slide)
        gradual = patch_drop(kind, 1e-6, 0.2, slide=slide)
        assert abs(held) < 1e-5 and 0.2 < gradual < free - 0.1, (kind, held, gradual, free)
        assert abs(patch_drop(kind, 1e-6, 0.2, sample=True, slide=slide) - gradual) < 1e-5


check_patches()
check_head_anchor()
check_changed_collider_topology()
check_distance_filter()
check_pair('CLOTH', 'CLOTH', dual_role=True)
for source_type in TYPES:
    for target_type in (*TYPES, 'COLLISION'):
        check_pair(source_type, target_type)
check_pair('JIGGLE', 'COLLISION', fraction=0.5, roundtrip=True)
check_pair('JIGGLE', 'RIGID', fraction=0.5, roundtrip=True)
check_pair('HAIR', 'COLLISION', roundtrip=True)
print("All directed physics attachment pairings passed")
