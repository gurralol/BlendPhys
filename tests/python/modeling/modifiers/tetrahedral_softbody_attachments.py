# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Attachments between physics bodies, and soft body pin groups that follow a bone."""

import math
from pathlib import Path
import runpy

import bpy
import numpy as np


def coords(obj, frame):
    bpy.context.scene.frame_set(frame)
    mesh = obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data
    out = np.empty((len(mesh.vertices), 3))
    mesh.vertices.foreach_get("co", out.ravel())
    return out


def play(obj, last):
    for frame in range(1, last):
        bpy.context.scene.frame_set(frame)
    return coords(obj, last)


def sheet(size, cuts, location):
    bpy.ops.mesh.primitive_grid_add(x_subdivisions=cuts + 1, y_subdivisions=cuts + 1, size=size,
                                    location=location, rotation=(math.pi / 2, 0, 0))
    obj = bpy.context.object
    bpy.ops.object.transform_apply(location=True, rotation=True)
    return obj


def join(objects):
    for obj in objects:
        obj.select_set(True)
    bpy.context.view_layer.objects.active = objects[0]
    bpy.ops.object.join()
    return bpy.context.object


def stitched(strength):
    """A hanging sheet below another one, joined into one object and stitched along the seam.
    Return the seam's drop after a second."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    upper = sheet(0.1, 6, (0, 0, 0.5))
    lower = sheet(0.1, 6, (0, 0, 0.402))
    obj = join([upper, lower])
    held = obj.vertex_groups.new(name="Held")
    held.add([v.index for v in obj.data.vertices if v.co.z > 0.549], 1.0, 'REPLACE')
    seam = [v.index for v in obj.data.vertices if 0.44 < v.co.z < 0.46]
    group = obj.vertex_groups.new(name="Seam")
    group.add(seam, 1.0, 'REPLACE')
    cloth = obj.modifiers.new("Cloth", 'CLOTH')
    cloth.settings.vertex_group_mass = "Held"
    if strength > 0.0:
        attachment = cloth.attachments.new()
        attachment.vertex_group = "Seam"
        attachment.strength = strength
        attachment.max_distance = 0.005
    rest = coords(obj, 1)
    final = play(obj, 25)
    return (rest[seam, 2] - final[seam, 2]).mean()


def check_stitch():
    """A stitched sheet hangs from the other one. Without the stitch it falls."""
    assert stitched(0.0) > 0.5
    assert stitched(1.0) < 0.005


def check_strength():
    """The seam holds more firmly as strength rises from loose to rigid."""
    drops = [stitched(strength) for strength in (0.02, 0.2, 1.0)]
    assert drops[0] > drops[1] > drops[2], drops
    # Even a loose seam is a spring that holds the sheet, which would fall 4.9 m in a second.
    assert drops[0] < 2.0, drops


def add_rig(location, offset, end_frame=20):
    """A one-bone armature whose bone moves by \a offset (in bone space) from frame 1 to end_frame."""
    bpy.ops.object.armature_add(location=location)
    rig = bpy.context.object
    bone = rig.pose.bones["Bone"]
    bone.keyframe_insert("location", frame=1)
    bone.location = offset
    bone.keyframe_insert("location", frame=end_frame)
    return rig


def pad_lift(strength, substeps=8, *, size=0.02, high_quality=True, fps=24, sample=None):
    """A cloth strip lying on a soft pad, attached to it, with its ends carried up by its
    Armature. Return how far the middle of the pad's top rises."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.mesh.primitive_cube_add(size=1, location=(0, 0, 0.02))
    pad = bpy.context.object
    pad.scale = (0.1, 0.1, 0.04)
    bpy.ops.object.transform_apply(location=True, scale=True)
    volume = pad.modifiers.new("Volume", 'TETRAHEDRALIZE')
    volume.allow_surface_modifications = True
    volume.target_size = size
    volume.use_high_quality = high_quality
    bpy.context.scene.render.fps = fps
    bpy.ops.object.modifier_apply(modifier="Volume")
    bpy.ops.mesh.primitive_grid_add(x_subdivisions=11, y_subdivisions=3, size=1,
                                    location=(0, 0, 0.04))
    strip = bpy.context.object
    strip.scale = (0.14, 0.02, 1)
    bpy.ops.object.transform_apply(location=True, scale=True)
    ends = strip.vertex_groups.new(name="Ends")
    ends.add([v.index for v in strip.data.vertices if abs(v.co.x) > 0.069], 1.0, 'REPLACE')
    band = strip.vertex_groups.new(name="Band")
    band.add([v.index for v in strip.data.vertices if abs(v.co.x) < 0.05], 1.0, 'REPLACE')
    # The bone points along Z, so its local Y is the world's Z.
    rig = add_rig((0, 0, 0), (0, 0.01, 0), 1 + round(19 * fps / 24))
    bone_group = strip.vertex_groups.new(name="Bone")
    bone_group.add([v.index for v in strip.data.vertices if abs(v.co.x) > 0.069], 1.0, 'REPLACE')
    strip.modifiers.new("Rig", 'ARMATURE').object = rig
    body = pad.modifiers.new("Simulation", 'TETRAHEDRAL_SOFT_BODY')
    body.use_floor = True
    body.edge_compliance = 0.002
    bpy.context.scene.physics_substeps = substeps
    cloth = strip.modifiers.new("Cloth", 'CLOTH')
    cloth.settings.vertex_group_mass = "Ends"
    # The strip lies on the pad, held by the attachment rather than by contact. The attachment
    # puts both in one world.
    body.use_collision = False
    cloth.collision_settings.use_collision = False
    attachment = cloth.attachments.new()
    attachment.vertex_group = "Band"
    attachment.target = pad
    attachment.strength = strength
    attachment.max_distance = 0.002
    rest = coords(pad, 1)
    final = play(pad, 1 + round(29 * fps / 24))
    if sample is not None:
        return sample(pad.data, rest, final)
    top = np.flatnonzero((rest[:, 2] > 0.039) & (np.linalg.norm(rest[:, :2], axis=1) < 0.02))
    return (final[top, 2] - rest[top, 2]).mean()


def check_two_way_pull():
    """An attached strip pulled up by its ends lifts the soft pad it is attached to. Embedded in
    the pad, the light strip passes on its whole pull at the default 8 substeps, as much as at 32.
    As an attachment it passed on a tenth of it, 0.13 mm."""
    attached = pad_lift(1.0)
    loose = pad_lift(0.0)
    converged = pad_lift(1.0, 32) - pad_lift(0.0, 32)
    assert attached - loose > 0.0014, (attached, loose)
    assert abs((attached - loose) - converged) < 0.05 * converged, (attached - loose, converged)


def check_pad_convergence():
    """Compare the same material disk across mesh sizes, triangulations and time steps."""
    benchmark = runpy.run_path(str(Path(__file__).with_name("physics_solver_benchmark.py")))["benchmark"]
    meshes = ((0.02, False), (0.02, True), (0.015, True), (0.01, True))
    lifts = np.array([[benchmark(pad_lift, size, quality, 24, steps) for size, quality in meshes]
                      for steps in (8, 32)])
    assert np.isfinite(lifts).all() and (lifts > 0.0014).all(), lifts
    for axis, tolerance in ((1, 0.10), (0, 0.05)):
        variation = np.ptp(lifts, axis=axis) / np.min(lifts, axis=axis)
        assert np.all(variation < tolerance), (lifts, variation)


def check_collision_target():
    """Bind the flesh to the middle of a moving triangle, outside the contact collection."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    bpy.ops.mesh.primitive_cube_add(size=0.04)
    obj = bpy.context.object
    volume = obj.modifiers.new("Volume", 'TETRAHEDRALIZE')
    volume.allow_surface_modifications = True
    volume.target_size = 0.02
    bpy.ops.object.modifier_apply(modifier="Volume")
    top = [v.index for v in obj.data.vertices if v.co.z > 0.019]
    group = obj.vertex_groups.new(name="Top")
    group.add(top, 1.0, 'REPLACE')
    body = obj.modifiers.new("Flesh", 'TETRAHEDRAL_SOFT_BODY')
    body.use_collision = False
    body.use_floor = False
    bpy.ops.mesh.primitive_plane_add(size=1, location=(0, 0, 0.02))
    collider = bpy.context.object
    collider.modifiers.new("Anchor", 'COLLISION')
    collider.shape_key_add(name="Basis")
    lift = collider.shape_key_add(name="Lift")
    for point in lift.data:
        point.co.z += 0.05
    lift.value = 0.0
    lift.keyframe_insert("value", frame=1)
    lift.value = 1.0
    lift.keyframe_insert("value", frame=13)
    collider.keyframe_insert("location", frame=1)
    collider.location.x = 0.08
    collider.keyframe_insert("location", frame=13)
    attachment = body.attachments.new()
    attachment.vertex_group = group.name
    attachment.target = collider
    attachment.max_distance = 0.001
    rest = coords(obj, 1)
    final = play(obj, 13)
    expected = rest[top] + [0.08, 0.0, 0.05]
    np.testing.assert_allclose(final[top], expected, atol=2e-5)
    np.testing.assert_allclose(play(obj, 13), final, atol=1e-7)
    assert not hasattr(collider.modifiers["Anchor"], "attachments")


def check_bone_pins():
    """Pinned vertices follow a bone exactly, without an Armature modifier on the body."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    rig = add_rig((0, 0, 0.3), (0.1, 0, 0))
    bpy.ops.mesh.primitive_cube_add(size=0.04, location=(0, 0, 0.3))
    obj = bpy.context.object
    volume = obj.modifiers.new("Volume", 'TETRAHEDRALIZE')
    volume.allow_surface_modifications = True
    volume.target_size = 0.02
    bpy.ops.object.modifier_apply(modifier="Volume")
    top = [v.index for v in obj.data.vertices if v.co.z > 0.019]
    group = obj.vertex_groups.new(name="Top")
    group.add(top, 1.0, 'REPLACE')
    body = obj.modifiers.new("Simulation", 'TETRAHEDRAL_SOFT_BODY')
    body.use_floor = False
    body.pin_groups.new().vertex_group = "Top"
    body.pin_groups[0].object = rig
    body.pin_groups[0].bone = "Bone"
    rest = coords(obj, 1)
    final = play(obj, 20)
    np.testing.assert_allclose(final[top] - rest[top], [[0.1, 0, 0]] * len(top), atol=1e-6)


if __name__ == "__main__":
    check_stitch()
    check_strength()
    check_two_way_pull()
    check_pad_convergence()
    check_collision_target()
    check_bone_pins()
    print("Tetrahedral soft body attachment checks passed")
