# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Push tetrahedral soft bodies with force fields, and replay recorded fields."""

import math

import bpy
import numpy as np


def sample(obj, frame):
    bpy.context.scene.frame_set(frame)
    mesh = obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data
    coords = np.empty((len(mesh.vertices), 3), dtype=np.float32)
    mesh.vertices.foreach_get("co", coords.ravel())
    return coords.astype(np.float64)


def make_scene(unit_scale=1.0):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.use_gravity = False
    scene.unit_settings.scale_length = unit_scale
    return scene


def add_body(primitive='CUBE', density=1000.0, rotation=(0.0, 0.0, 0.0)):
    if primitive == 'CUBE':
        bpy.ops.mesh.primitive_cube_add(size=0.04, rotation=rotation)
        target_size = 0.02
    else:
        bpy.ops.mesh.primitive_cone_add(vertices=16, radius1=0.03, depth=0.06, rotation=rotation)
        target_size = 0.015
    obj = bpy.context.object
    obj.modifiers.new("Volume", 'TETRAHEDRALIZE').target_size = target_size
    bpy.ops.object.modifier_apply(modifier="Volume")
    # Bake the rotation into the mesh, so the body's local and world axes agree.
    bpy.ops.object.transform_apply(location=False, rotation=True, scale=False)
    body = obj.modifiers.new("Simulation", 'TETRAHEDRAL_SOFT_BODY')
    body.use_floor = False
    body.use_collision = False
    body.damping = 0.0
    body.density = density
    return obj, body


def add_wind(strength, wind_factor=0.0, flow=0.0):
    """A uniform field that pushes along +X."""
    bpy.ops.object.effector_add(type='WIND', rotation=(0.0, math.pi / 2, 0.0))
    field_object = bpy.context.object
    field = field_object.field
    field.shape = 'PLANE'
    # The default falloff has power 0, so the field is the same everywhere.
    assert field.falloff_power == 0.0 and not field.use_max_distance
    field.strength = strength
    field.wind_factor = wind_factor
    field.flow = flow
    return field_object


def elapsed(frame, start=1):
    return (frame - start) / bpy.context.scene.render.fps


def check_uniform_push():
    """With Wind Factor 0, a field accelerates every vertex like gravity, whatever the mass."""
    for unit_scale in (1.0, 0.01):
        results = []
        for density in (1000.0, 4000.0):
            make_scene(unit_scale)
            obj, body = add_body(density=density)
            add_wind(2.0)
            rest = sample(obj, 1)
            displacement = sample(obj, 25) - rest
            dt = 1 / (60 * body.substeps)
            t = elapsed(25)
            # Closed-form sum of the fixed semi-implicit Euler steps under constant acceleration.
            expected = 0.5 * 2.0 * t * (t + dt)
            np.testing.assert_allclose(displacement[:, 0], expected, rtol=0, atol=1e-6)
            np.testing.assert_allclose(displacement[:, 1:], 0.0, rtol=0, atol=1e-6)
            results.append(displacement)
        np.testing.assert_allclose(results[0], results[1], rtol=0, atol=1e-7)


def wind_drift(primitive='CUBE', density=1000.0, rotation=(0.0, 0.0, 0.0), frame=25):
    make_scene()
    obj, _body = add_body(primitive, density, rotation)
    add_wind(4.0, wind_factor=1.0)
    rest = sample(obj, 1)
    displacement = sample(obj, frame) - rest
    return displacement[:, 0].mean(), displacement


def check_surface_wind():
    """Wind pushes the faces that meet it, so lighter and broader bodies move more."""
    drift, displacement = wind_drift()
    assert (displacement[:, 0] > 0).all()
    # 4 m/s^2 on one 0.04 m face of a 1000 kg/m^3 cube gives 0.1 m/s^2.
    t = elapsed(25)
    expected = 0.5 * 0.1 * t * t
    assert abs(drift / expected - 1) < 0.1, (drift, expected)
    heavy, _ = wind_drift(density=2000.0)
    assert abs(heavy / drift - 0.5) < 0.05, (heavy, drift)

    # A cone with its flat base facing the wind catches it fully. With the tip facing the wind,
    # its sloped faces deflect most of it. The cone's axis is along Z before rotation.
    base_first, _ = wind_drift('CONE', rotation=(0.0, math.pi / 2, 0.0))
    tip_first, _ = wind_drift('CONE', rotation=(0.0, -math.pi / 2, 0.0))
    assert 1.6 < base_first / tip_first < 3.0, (base_first, tip_first)


def check_flow():
    """Flow turns the field into air moving at strength / flow, which the body catches up with."""
    make_scene()
    obj, _body = add_body()
    add_wind(1.0, flow=2.0)
    fps = bpy.context.scene.render.fps
    velocity = (sample(obj, 73) - sample(obj, 72))[:, 0] * fps
    np.testing.assert_allclose(velocity, 0.5, rtol=0.01)


def animated_run(rate_round_trip):
    scene = make_scene()
    obj, _body = add_body()
    field_object = add_wind(0.0)
    field_object.keyframe_insert("field.strength", frame=1)
    field_object.field.strength = 4.0
    field_object.keyframe_insert("field.strength", frame=12)
    # Play every frame, so each one records its own field. A jump would give the skipped
    # frames the field of the frame jumped to.
    rest = sample(obj, 1)
    ticks = 60 * scene.physics_substeps // scene.render.fps
    dt = 1.0 / (60 * scene.physics_substeps)
    velocity = displacement = 0.0
    for frame in range(2, 25):
        result = sample(obj, frame)
        # Compare with the evaluated field at each frame. A stale dependency can
        # otherwise make the initial run and its replay agree on the wrong force.
        strength = field_object.evaluated_get(bpy.context.evaluated_depsgraph_get()).field.strength
        for _ in range(ticks):
            velocity += strength * dt
            displacement += velocity * dt
        np.testing.assert_allclose(result[:, 0] - rest[:, 0], displacement, rtol=0, atol=1e-6)
    if rate_round_trip:
        # A frame rate edit replays the recorded frames from the start, with their fields.
        scene.render.fps = 30
        changed = sample(obj, 24)
        assert np.abs(changed - result).max() > 1e-3
        scene.render.fps = 24
        result = sample(obj, 24)
    return result


def check_replay():
    """A replay uses each frame's recorded field, not the field at the current frame."""
    first = animated_run(False)
    replayed = animated_run(True)
    np.testing.assert_allclose(replayed, first, rtol=0, atol=1e-7)

    make_scene()
    obj, _body = add_body()
    add_wind(4.0)
    rest = sample(obj, 1)
    constant = sample(obj, 24)
    assert (constant - rest)[:, 0].mean() > 1.5 * (first - rest)[:, 0].mean()


def check_static_edit():
    """Changing an unanimated field while paused re-solves the whole run with the new value."""
    make_scene()
    obj, _body = add_body()
    field_object = add_wind(2.0)
    sample(obj, 1)
    sample(obj, 20)
    field_object.field.strength = 4.0
    edited = sample(obj, 20)

    make_scene()
    obj, _body = add_body()
    add_wind(4.0)
    sample(obj, 1)
    fresh = sample(obj, 20)
    np.testing.assert_allclose(edited, fresh, rtol=0, atol=1e-7)


check_uniform_push()
check_surface_wind()
check_flow()
check_replay()
check_static_edit()
print("Tetrahedral soft body force field checks passed")
