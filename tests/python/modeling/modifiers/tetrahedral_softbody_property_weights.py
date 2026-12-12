# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Compare painted material properties to uniform-material reference simulations."""

from pathlib import Path
from tempfile import TemporaryDirectory

import bpy
import numpy as np


def positions(obj):
    mesh = obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data
    return np.array([tuple(v.co) for v in mesh.vertices])


def make_body():
    # Three identical disconnected tetrahedra hang from their top faces. Gravity also
    # pulls sideways, so the free vertex loads both the shear and volume constraints.
    vertices = []
    faces = []
    for i in range(3):
        vertices.extend(((i, 0, 0), (i + 0.125, 0, 0), (i, 0.125, 0), (i, 0, -0.125)))
        faces.append((4 * i, 4 * i + 1, 4 * i + 2))
    mesh = bpy.data.meshes.new("Cells")
    mesh.from_pydata(vertices, [], faces)
    centers = mesh.attributes.new(".blendphys_tet_center", 'INT', 'FACE')
    centers.data.foreach_set("value", [3, 7, 11])
    obj = bpy.data.objects.new("Material Test", mesh)
    bpy.context.scene.collection.objects.link(obj)
    pins = obj.vertex_groups.new(name="Top Faces")
    pins.add([v for face in faces for v in face], 1.0, 'REPLACE')
    paint = obj.vertex_groups.new(name="Material")
    paint.add([3], 0.0, 'REPLACE')
    paint.add([7], 0.5, 'REPLACE')
    paint.add([8, 9, 10, 11], 1.0, 'REPLACE')
    body = obj.modifiers.new("Simulation", 'TETRAHEDRAL_SOFT_BODY')
    body.pin_vertex_group = pins.name
    body.use_floor = False
    body.use_collision = False
    return obj, body, paint


def check_channel(obj, body, paint, base_prop, group_prop, full_prop, full, cell_property):
    base = getattr(body, base_prop)
    assert getattr(body, group_prop) == ""
    setattr(body, full_prop, full)
    # On the middle cell only one corner has weight 0.5. Compliance uses the
    # four-corner average. Density and damping act directly on the free corner.
    factor = 0.125 if cell_property else 0.5
    references = []
    for value in (base, base + factor * (full - base), full):
        setattr(body, base_prop, value)
        references.append(positions(obj))
    assert np.max(abs(references[0][3] - references[2][3])) > 1e-5, base_prop
    setattr(body, base_prop, base)
    setattr(body, group_prop, paint.name)
    painted = positions(obj)
    for i, reference in enumerate(references):
        cell = slice(4 * i, 4 * i + 4)
        np.testing.assert_allclose(painted[cell], reference[cell], atol=2e-7, rtol=0)

    # Repaint the middle cell at the already evaluated frame, then clear the selector.
    paint.add([4, 5, 6, 7], 1.0, 'REPLACE')
    np.testing.assert_allclose(positions(obj)[4:8], references[2][4:8], atol=2e-7, rtol=0)
    setattr(body, group_prop, "")
    np.testing.assert_allclose(positions(obj), references[0], atol=2e-7, rtol=0)
    paint.remove([4, 5, 6])
    paint.add([7], 0.5, 'REPLACE')


bpy.ops.wm.read_factory_settings(use_empty=True)
assert hasattr(bpy.types, "PHYSICS_PT_tetrahedral_soft_body_property_weights")
bpy.context.scene.gravity = (4, 0, -9.81)
obj, body, paint = make_body()
# Physical and advanced controls edit a single isotropic material. The two
# weighted endpoints remain independent when the base material changes.
initial = body.edge_compliance, body.volume_compliance
weighted = body.shear_compliance_max, body.volume_compliance_max
for modulus, ratio in ((10000, 0.3), (25000, 0.49), (3000, -0.2), (40000, 0.5)):
    body.young_modulus = modulus
    body.poisson_ratio = ratio
    np.testing.assert_allclose((body.young_modulus, body.poisson_ratio), (modulus, ratio), rtol=2e-6)
    np.testing.assert_allclose((body.edge_compliance, body.volume_compliance),
                               (2 * (1 + ratio) / modulus, 3 * (1 - 2 * ratio) / modulus), rtol=2e-6)
    assert (body.shear_compliance_max, body.volume_compliance_max) == weighted
body.edge_compliance, body.volume_compliance = initial
np.testing.assert_allclose(body.young_modulus, 9 / (3 * initial[0] + initial[1]), rtol=1e-6)
bpy.context.scene.frame_set(4)
channels = (
    ("density", "vertex_group_density", "density_max", 250.0, False),
    ("edge_compliance", "vertex_group_shear", "shear_compliance_max", 0.001, True),
    ("volume_compliance", "vertex_group_volume", "volume_compliance_max", 0.0003, True),
    ("damping", "vertex_group_damping", "damping_max", 40.0, False),
)
for channel in channels:
    check_channel(obj, body, paint, *channel)

# Repainting past the end of an editable cache also updates the held final pose.
bpy.context.scene.physics_frame_end = 6
body.vertex_group_density = paint.name
bpy.context.scene.frame_set(6)
before = positions(obj)
bpy.context.scene.frame_set(8)
np.testing.assert_array_equal(positions(obj), before)
paint.add([7], 1.0, 'REPLACE')
after = positions(obj)
assert np.max(abs(after - before)) > 1e-5
bpy.context.scene.frame_set(1)
bpy.context.scene.frame_set(6)
np.testing.assert_allclose(positions(obj), after, atol=2e-7, rtol=0)

# All four selectors and their endpoints survive a save, and replay the painted material.
for _, group, _, _, _ in channels:
    setattr(body, group, paint.name)
bpy.context.scene.frame_set(4, subframe=0.3)
expected = positions(obj)
with TemporaryDirectory() as temp:
    path = str(Path(temp) / "paint.blend")
    bpy.ops.wm.save_as_mainfile(filepath=path)
    bpy.ops.wm.open_mainfile(filepath=path)
    obj = bpy.data.objects["Material Test"]
    body = obj.modifiers["Simulation"]
    for _, group, value, full, _ in channels:
        assert getattr(body, group) == "Material"
        assert np.isclose(getattr(body, value), full)
    bpy.context.scene.frame_set(1)
    bpy.context.scene.frame_set(4, subframe=0.3)
    np.testing.assert_allclose(positions(obj), expected, atol=2e-7, rtol=0)

# Painted surface weights on a live Conform modifier should have the same effect as
# applying Conform first. No pin or collision group requests the deform data here.
bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.mesh.primitive_cube_add(size=0.02)
applied = bpy.context.object
paint = applied.vertex_groups.new(name="Upper Half")
paint.add([v.index for v in applied.data.vertices if v.co.z > 0], 1.0, 'REPLACE')
volume = applied.modifiers.new("Conform", 'TETRAHEDRALIZE')
volume.target_size = 0.008
live = applied.copy()
live.data = applied.data.copy()
bpy.context.scene.collection.objects.link(live)
bpy.ops.object.modifier_apply(modifier=volume.name)
assert len(applied.data.vertices) > 8
for obj in (applied, live):
    body = obj.modifiers.new("Simulation", 'TETRAHEDRAL_SOFT_BODY')
    body.use_floor = False
    body.use_collision = False
    body.vertex_group_damping = "Upper Half"
    body.damping_max = 60.0
bpy.context.scene.frame_set(5, subframe=0.3)
painted = positions(live)
np.testing.assert_allclose(painted, positions(applied), atol=1e-7)
live.modifiers["Simulation"].vertex_group_damping = ""
uniform = positions(live)
assert np.max(abs(uniform - painted)) > 0.001
live.modifiers["Simulation"].vertex_group_damping = "Upper Half"
live.vertex_groups.remove(live.vertex_groups["Upper Half"])
np.testing.assert_allclose(positions(live), uniform, atol=1e-7)


def fiber_motion(axis, rotation, modulus):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.use_gravity = False
    scene.render.fps = 60
    obj, body, _ = make_body()
    assert body.fiber_modulus == 0.0 and body.fiber_contraction == 0.0
    obj.rotation_euler.y = rotation
    body.volume_compliance = 0.0001
    body.fiber_direction = axis
    body.fiber_modulus = modulus
    for frame, value in ((1, 0), (12, 0.25), (24, 0.25), (36, 0), (48, 0)):
        body.fiber_contraction = value
        body.keyframe_insert('fiber_contraction', frame=frame)
    samples = []
    for frame in range(1, 49):
        scene.frame_set(frame)
        samples.append(-positions(obj)[3, 2] / 0.125)
    for frame in (1, 6, 12, 24, 36, 48):
        scene.frame_set(frame)
        np.testing.assert_allclose(-positions(obj)[3, 2] / 0.125, samples[frame - 1], atol=2e-6)
    return np.array(samples)


# The three fixed vertices lie in the XY plane. Only a fiber with an axial
# component along Z can pull the fourth vertex toward them.
shortened = fiber_motion((0, 0, 1), 0, 100000)
assert 0.75 < shortened[23] < 0.85
assert abs(shortened[-1] - 1.0) < 0.01
np.testing.assert_allclose(fiber_motion((0, 0, 1), 1.2, 100000), shortened, atol=2e-6)
np.testing.assert_allclose(fiber_motion((1, 0, 0), 0, 100000), 1.0, atol=2e-6)
np.testing.assert_allclose(fiber_motion((0, 0, 1), 0, 0), 1.0, atol=2e-6)


def preset_load(name):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.render.fps = 60
    scene.gravity = (0, 0, 9.81)
    obj, body, _ = make_body()
    bpy.context.view_layer.objects.active = obj
    path = Path(__file__).resolve().parents[4] / "scripts/presets/tetrahedral_soft_body" / (name + ".py")
    exec(compile(path.read_text(), str(path), "exec"), {"bpy": bpy})
    scene.frame_set(1)
    scene.frame_set(121)
    ratio = -positions(obj)[3, 2] / 0.125
    # The free corner carries one quarter of the cell mass. For axial
    # deformation F = diag(1, 1, ratio), differentiate the three rest-volume
    # energies with respect to the height ratio to get the opposing stress.
    pressure = body.density * 0.125 * 9.81 / 4
    predicted = ((1 - ratio) / body.volume_compliance +
                 2 / 3 * ratio * (1 - ratio ** 2) / body.edge_compliance +
                 (1 - body.fiber_contraction - ratio) * body.fiber_modulus)
    np.testing.assert_allclose(predicted, pressure, rtol=0.005, err_msg=name)


for name in ("Fat", "Flesh", "Muscle", "Relaxed_Muscle", "Contracted_Muscle", "Gelatin", "Foam", "Silicone", "Rubber"):
    preset_load(name)


def dent_test(yield_strain, recovery, sample=False, steps=8):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.render.fps = 60
    scene.physics_substeps = steps
    scene.use_gravity = False
    bpy.ops.object.effector_add(type='WIND')
    field = bpy.context.object.field
    field.shape = 'PLANE'
    field.wind_factor = field.flow = 0.0
    for frame, value in ((1, 9.81), (31, 9.81), (32, 0)):
        field.strength = value
        field.keyframe_insert('strength', frame=frame)
    obj, body, paint = make_body()
    body.damping = 12.0
    body.edge_compliance = body.volume_compliance = 0.001
    body.yield_strain = yield_strain
    body.recovery_rate = recovery
    body.vertex_group_plasticity = paint.name
    body.plastic_rate_max = 4
    for frame in range(1, 122):
        scene.frame_set(frame)
        if sample and frame in (2, 12, 24, 31, 35, 40, 50):
            scene.frame_set(frame, subframe=0.5)
            positions(obj)
    ratios = -positions(obj)[3::4, 2] / 0.125
    scene.frame_set(1)
    scene.frame_set(121)
    np.testing.assert_allclose(-positions(obj)[3::4, 2] / 0.125, ratios, atol=1e-6)
    return ratios



# Vertex painting gives the three cells zero, one eighth and full flow.
dented = dent_test(0.03, 0)
assert abs(dented[0] - 1) < 0.001 and 0.94 < dented[1] < 0.99 and 0.7 < dented[2] < 0.85, dented
np.testing.assert_allclose(dent_test(0.03, 0, sample=True), dented, atol=1e-6)
np.testing.assert_allclose(dent_test(0.03, 0, steps=16), dented, atol=0.002)
np.testing.assert_allclose(dent_test(1, 0), 1.0, atol=0.001)
np.testing.assert_allclose(dent_test(0.03, 5), 1.0, atol=0.001)
