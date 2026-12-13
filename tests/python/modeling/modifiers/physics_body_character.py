# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""A character's accessories in one world: a jiggle bone inside flesh that a rigid body hits,
and a gun in a cloth holster while the character runs. (The pendant on a necklace is in
physics_body_rigid_attachments.py.)"""

import math

import bpy
import numpy as np


def coords(obj, frame):
    bpy.context.scene.frame_set(frame)
    depsgraph = bpy.context.evaluated_depsgraph_get()
    evaluated = obj.evaluated_get(depsgraph)
    mesh = evaluated.data
    out = np.empty((len(mesh.vertices), 3))
    mesh.vertices.foreach_get("co", out.ravel())
    matrix = np.array(evaluated.matrix_world)
    return out @ matrix[:3, :3].T + matrix[:3, 3]


def transform(obj, frame):
    bpy.context.scene.frame_set(frame)
    return np.array(obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).matrix_world)


def group(obj, name, indices):
    vertex_group = obj.vertex_groups.new(name=name)
    vertex_group.add([int(i) for i in indices], 1.0, 'REPLACE')


def build_jiggle_scene(hit, *, single_rig=None, curved=False):
    """Build the flesh, its attached jiggle bone and a ball that can strike it.

    Leave single_rig unset for unskinned flesh, or choose one shared rig or two separate rigs.
    """
    bpy.ops.wm.read_factory_settings(use_empty=True)
    armature = bpy.data.armatures.new("Rig")
    rig = bpy.data.objects.new("Rig", armature)
    bpy.context.collection.objects.link(rig)
    bpy.context.view_layer.objects.active = rig
    bpy.ops.object.mode_set(mode='EDIT')
    root = armature.edit_bones.new("Root")
    root.head, root.tail = (0, 0, 0), (0, 0, 0.1)
    bone = armature.edit_bones.new("Jiggle")
    bone.head, bone.tail = (0, 0, 0.1), (0, 0, 0.2)
    bone.parent = root
    bpy.ops.object.mode_set(mode='OBJECT')
    con = rig.pose.bones["Jiggle"].constraints.new('JIGGLE')
    con.stiffness = 0.2
    con.gravity = 0.0
    con.mass = 0.05
    con.radius = 0.01
    con.use_world = True

    bpy.ops.mesh.primitive_cube_add(size=0.06, location=(0, 0, 0.15))
    flesh = bpy.context.object
    flesh.name = "Flesh"
    flesh.modifiers.new("Volume", 'TETRAHEDRALIZE').target_size = 0.015
    bpy.ops.object.modifier_apply(modifier="Volume")
    if single_rig is not None:
        rig.scale = (1.2, 0.9, 1)
        if curved:
            armature.bones["Jiggle"].bbone_segments = 3
        root = rig.pose.bones["Root"]
        for frame, x in ((1, 0), (12, -0.003), (24, 0)):
            root.location.x = x
            root.keyframe_insert("location", frame=frame)
        # Keep the same world-space constraint conversion on the control bone after removing
        # Jiggle. With nonuniform scale its rounding alone can change the contact trajectory.
        rig.pose.bones["Jiggle"].constraints.new('LIMIT_LOCATION')
        if curved:
            goal = bpy.data.objects.new("IK goal", None)
            bpy.context.scene.collection.objects.link(goal)
            for frame, x in ((1, 0), (12, -0.003), (24, 0)):
                goal.location = (x, 0, 0.1)
                goal.keyframe_insert("location", frame=frame)
            ik = root.constraints.new('IK')
            ik.target = goal
            ik.chain_count = 1
        target = rig
        if not single_rig:
            target = rig.copy()
            target.name = "Control"
            bpy.context.collection.objects.link(target)
            constraints = target.pose.bones["Jiggle"].constraints
            constraints.remove(constraints[0])
        group(flesh, "Jiggle", range(len(flesh.data.vertices)))
        skin = flesh.modifiers.new("Animated input", 'ARMATURE')
        skin.object = target
        skin.use_deform_preserve_volume = curved
    body = flesh.modifiers.new("Simulation", 'TETRAHEDRAL_SOFT_BODY')
    body.use_collision = True
    positions = np.array([v.co for v in flesh.data.vertices]) + np.array([0, 0, 0.15])
    group(flesh, "Base", np.flatnonzero(positions[:, 2] < 0.121))
    body.pin_groups.new().vertex_group = "Base"
    group(flesh, "Core", np.flatnonzero(np.linalg.norm(positions[:, :2], axis=1) < 0.012))
    attachment = body.attachments.new()
    attachment.vertex_group = "Core"
    attachment.target = rig
    attachment.max_distance = 0.02

    bpy.ops.mesh.primitive_uv_sphere_add(radius=0.02, location=(0.12, 0 if hit else 0.5, 0.17))
    ball = bpy.context.object
    ball.name = "Ball"
    bpy.ops.rigidbody.object_add(type='PASSIVE')
    ball.rigid_body.collision_shape = 'SPHERE'
    ball.rigid_body.kinematic = True
    ball.keyframe_insert("location", frame=1)
    ball.location.x = 0.03
    ball.keyframe_insert("location", frame=12)

    return rig, flesh


def jiggle_in_flesh(hit, *, single_rig=None, curved=False):
    """Record the bone motion and, for skinned flesh, the deformed vertices over 24 frames."""
    rig, flesh = build_jiggle_scene(hit, single_rig=single_rig, curved=curved)
    tilts, tips, samples = [], [], []
    for frame in range(1, 25):
        bpy.context.scene.frame_set(frame)
        pose = rig.evaluated_get(bpy.context.evaluated_depsgraph_get()).pose.bones["Jiggle"]
        axis = np.array(pose.matrix)[:3, 1]
        axis /= np.linalg.norm(axis)
        tilts.append(math.degrees(math.acos(np.clip(axis[2], -1.0, 1.0))))
        tips.append(axis[0])
        if single_rig is not None:
            graph = bpy.context.evaluated_depsgraph_get()
            mesh = flesh.evaluated_get(graph).data
            samples.append(np.concatenate((np.array(pose.matrix).ravel(),
                                           np.array([v.co[:] for v in mesh.vertices]).ravel())))
    if single_rig is not None:
        assert max(tilts) > 1
        samples = np.array(samples)
        assert np.isfinite(samples).all()
        return samples
    if hit:
        scene = bpy.context.scene
        scene.frame_set(1 + int(np.argmax(tilts)))
        graph = bpy.context.evaluated_depsgraph_get()
        expected = np.array(rig.evaluated_get(graph).pose.bones["Jiggle"].matrix)
        scene.physics_enabled = False
        graph.update()
        pose = rig.evaluated_get(graph).pose.bones["Jiggle"]
        np.testing.assert_allclose(np.array(pose.matrix), np.array(pose.bone.matrix_local), atol=1e-6)
        scene.physics_enabled = True
        graph.update()
        np.testing.assert_allclose(np.array(rig.evaluated_get(graph).pose.bones["Jiggle"].matrix),
                                   expected, atol=1e-5)
    return np.array(tilts), np.array(tips)


def check_hit_swings_jiggle_bone():
    """A rigid body hitting flesh swings the jiggle bone inside it, away from the hit."""
    tilts, tips = jiggle_in_flesh(hit=True)
    calm, _ = jiggle_in_flesh(hit=False)
    assert calm.max() < 0.5, calm.max()
    assert tilts.max() > 3.0, tilts.max()
    swung = int(np.argmax(tilts))
    assert tips[swung] < 0.0, tips[swung]


def check_gun_in_holster():
    """A gun settles in a cloth holster held at its rim, and rattles without falling out while
    the holster jerks back and forth like a running character's."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.mesh.primitive_grid_add(x_subdivisions=13, y_subdivisions=13, size=0.1,
                                    location=(0, 0, 0.1))
    holster = bpy.context.object
    holster.name = "Holster"
    cloth = holster.modifiers.new("Cloth", 'CLOTH')
    # A light holster carrying a body a hundred times heavier needs more substeps to hold it.
    bpy.context.scene.physics_substeps = 10
    rim = [v.index for v in holster.data.vertices if max(abs(v.co.x), abs(v.co.y)) > 0.049]
    group(holster, "Rim", rim)
    cloth.settings.vertex_group_mass = "Rim"
    holster.keyframe_insert("location", frame=1)
    holster.keyframe_insert("location", frame=30)
    for i, frame in enumerate(range(33, 73, 3)):
        holster.location.x = 0.015 if i % 2 == 0 else -0.015
        holster.keyframe_insert("location", frame=frame)

    bpy.ops.mesh.primitive_cube_add(size=0.03, location=(0, 0, 0.13))
    gun = bpy.context.object
    gun.name = "Gun"
    bpy.ops.rigidbody.object_add(type='ACTIVE')
    gun.rigid_body.collision_shape = 'BOX'
    gun.rigid_body.mass = 0.1

    relative = []
    for frame in range(1, 73):
        bpy.context.scene.frame_set(frame)
        depsgraph = bpy.context.evaluated_depsgraph_get()
        gun_location = np.array(gun.evaluated_get(depsgraph).matrix_world)[:3, 3]
        holster_location = np.array(holster.evaluated_get(depsgraph).matrix_world)[:3, 3]
        relative.append(gun_location - holster_location)
        if frame == 30:
            settled = gun_location
            cloth_points = coords(holster, 30)
    relative = np.array(relative)
    # Settled in the holster: on the sagging cloth, below where the cloth started.
    under = cloth_points[np.linalg.norm(cloth_points[:, :2] - settled[:2], axis=1) < 0.01]
    assert settled[2] - 0.015 > under[:, 2].min() - 0.005, (settled, under[:, 2].min())
    assert settled[2] < 0.1 + 0.015, settled
    assert np.linalg.norm(settled[:2]) < 0.01, settled
    # While running it rattles in the holster without leaving it.
    running = relative[30:]
    assert running[:, 0].std() > 0.001, running[:, 0].std()
    assert np.abs(running[:, :2]).max() < 0.04, np.abs(running[:, :2]).max()
    assert running[:, 2].min() > -0.1, running[:, 2].min()


def check_animated_input():
    for curved in (False, True):
        control = jiggle_in_flesh(True, single_rig=False, curved=curved)
        combined = jiggle_in_flesh(True, single_rig=True, curved=curved)
        np.testing.assert_allclose(combined, control, atol=1e-6, rtol=0)


def check_one_rig_replay():
    """The input skin sees animation. A strand downstream of the group sees jiggle."""
    rig, flesh = build_jiggle_scene(True, single_rig=True)
    scene = bpy.context.scene
    scene.physics_frame_end = 24
    mesh = bpy.data.meshes.new("Cord")
    mesh.from_pydata([(0, 0.045 + i * 0.004, 0.2) for i in range(6)],
                     [(i, i + 1) for i in range(5)], [])
    cord = bpy.data.objects.new("Cord", mesh)
    scene.collection.objects.link(cord)
    group(cord, "Root pin", [0])
    group(cord, "Jiggle", range(6))
    strand = cord.modifiers.new("Simulate", 'STRAND')
    strand.use_collision = False
    strand.pin_groups[0].vertex_group = "Root pin"
    cord.modifiers.new("Follow final pose", 'ARMATURE').object = rig
    assert len([ob for ob in scene.objects if ob.type == 'ARMATURE']) == 1

    def sample(frame):
        scene.frame_set(frame)
        graph = bpy.context.evaluated_depsgraph_get()
        skeleton = rig.evaluated_get(graph)
        bone = skeleton.pose.bones["Jiggle"]
        transform = skeleton.matrix_world @ bone.matrix @ bone.bone.matrix_local.inverted()
        root = transform @ skeleton.matrix_world.inverted() @ mesh.vertices[0].co
        points = np.array([v.co[:] for v in cord.evaluated_get(graph).data.vertices])
        np.testing.assert_allclose(points[0], root[:], rtol=0, atol=1e-6)
        body = np.array([v.co[:] for v in flesh.evaluated_get(graph).data.vertices])
        return np.concatenate((points.ravel(), body.ravel(), np.array(bone.matrix).ravel()))

    live = [sample(f) for f in range(1, 25)]
    assert np.isfinite(live).all()
    assert np.ptp(np.array(live)[:, 0]) > 0.001
    cache = scene.physics_groups[0].point_cache
    with bpy.context.temp_override(point_cache=cache):
        assert bpy.ops.ptcache.bake(bake=True) == {'FINISHED'}
    assert cache.is_baked
    # Rebuild graph relations at the same frame before scrubbing the bake.
    marker = bpy.data.objects.new("Graph rebuild", None)
    scene.collection.objects.link(marker)
    bpy.context.view_layer.update()
    for frame in (1, 12, 24, 7, 18, 2):
        np.testing.assert_allclose(sample(frame), live[frame - 1], atol=1e-5, rtol=0)


if __name__ == "__main__":
    check_one_rig_replay()
    check_animated_input()
    check_hit_swings_jiggle_bone()
    check_gun_in_holster()
    print("Character checks passed")
