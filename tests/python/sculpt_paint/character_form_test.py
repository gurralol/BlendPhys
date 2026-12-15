# SPDX-License-Identifier: GPL-2.0-or-later
"""Run in background BlendPhys with factory startup."""
import bpy
import numpy as np
from bl_operators import character_form as form


class Session:
    pass


for name, method in vars(form.SCULPT_OT_character_form).items():
    if callable(method) and not name.startswith('_'):
        setattr(Session, name, method)

bpy.ops.mesh.primitive_grid_add(x_subdivisions=65, y_subdivisions=65, size=2)
ctx = bpy.context
obj = ctx.object
obj.use_mesh_mirror_x = False
cfg = ctx.scene.character_form
cfg.radius = .35
session = Session()
point = np.array([0., 0., 0., 0., 0., 1., 1., 0., 0., 0.])
for sculpt in (False, True):
    if sculpt:
        bpy.ops.object.mode_set(mode='SCULPT')
    session.begin(ctx)
    session.stroke(point)
    session.stroke(point + np.array([.5] + [0.] * 9))
    session.end_stroke()
    assert session.result[:, 2].max() > .01
    session.adjust(.5)
    np.testing.assert_allclose(session.surface.xyz[:, 2], session.result[:, 2] * .5)
    session.finish(False)
    assert obj.mode == ('SCULPT' if sculpt else 'OBJECT')
    np.testing.assert_array_equal(form.read(obj.data.vertices, 'co'), session.base)
bpy.ops.object.mode_set(mode='OBJECT')
print('Character sculpt session passed')

assert bpy.ops.sculpt.character_layer() == {'FINISHED'}
first = obj.active_shape_key
session.begin(ctx)
session.stroke(point)
session.end_stroke()
session.finish(True)
first_coords = form.read(first.data, 'co')
assert first_coords[:, 2].max() > 0
first.value = .5
assert not form.editable_layer(obj)
bpy.ops.object.mode_set(mode='SCULPT')
assert bpy.ops.sculpt.character_layer() == {'FINISHED'}
assert form.editable_layer(obj)
session.begin(ctx)
np.testing.assert_allclose(session.original[:, 2], .5 * first_coords[:, 2], atol=1e-6)
session.stroke(point)
session.end_stroke()
session.finish(True)
bpy.ops.object.mode_set(mode='OBJECT')
np.testing.assert_array_equal(form.read(first.data, 'co'), first_coords)
assert form.read(obj.active_shape_key.data, 'co')[:, 2].max() > 0
assert not form.read(obj.data.vertices, 'co')[:, 2].any()
print('Independent sculpt layers passed')
mask = np.zeros(len(obj.data.vertices), dtype=np.float32)
mask[100] = 1
form.write_mask(obj.data, mask)
for op in ('Save', 'Grow', 'Feather', 'Shrink', 'Cavity', 'Ridges', 'Clear', 'Load'):
    assert bpy.ops.sculpt.character_mask(action=op) == {'FINISHED'}
    if op == 'Grow':
        assert form.protection(obj.data).sum() == 5
np.testing.assert_array_equal(form.protection(obj.data), mask)
print("Named protection masks passed")
mat = bpy.data.materials.new("Test")
obj.data.materials.append(mat)
stack = mat.paint_stack
stack.resolution = 256
bpy.ops.material.paint_stack_setup()
stack.active.fill = True
stack.active.height = -.5
assert bpy.ops.sculpt.character_paint(action='Height to Layer') == {'FINISHED'}
np.testing.assert_allclose(form.read(obj.active_shape_key.data, 'co')[0, 2], -.01, atol=1e-5)
form.write_mask(obj.data, np.ones_like(mask) * .75)
assert bpy.ops.sculpt.character_paint(action='Mask to Paint') == {'FINISHED'}
assert stack.active.mask.packed_file
bpy.ops.sculpt.character_mask(action='Clear')
assert bpy.ops.sculpt.character_paint(action='Paint to Mask') == {'FINISHED'}
np.testing.assert_allclose(form.protection(obj.data), .75, atol=.005)
print("Paint and sculpt transfer passed")
mask = (form.read(obj.data.vertices, 'co')[:, 0] > 0).astype(np.float32)
form.write_mask(obj.data, mask)
old_count = len(obj.data.vertices)
assert bpy.ops.sculpt.character_refine() == {'FINISHED'}
refined = ctx.object
assert refined != obj and len(obj.data.vertices) == old_count
assert old_count < len(refined.data.vertices) < 3 * old_count
assert refined.data.uv_layers.active
assert refined.data.shape_keys != obj.data.shape_keys
assert len(refined.data.shape_keys.key_blocks) == len(obj.data.shape_keys.key_blocks)
assert len(refined.active_shape_key.data) == len(refined.data.vertices)
np.testing.assert_allclose(form.read(refined.active_shape_key.data, 'co')[:, 2], -.01, atol=.0001)
assert np.all(form.protection(refined.data)[old_count:] < .5)
print("Local refinement passed")
bpy.ops.mesh.primitive_cube_add()
source = ctx.object
bpy.ops.sculpt.character_layer()
key = source.active_shape_key
coords = form.read(key.points, 'co')
coords[:, 2] += .2
key.points.foreach_set('co', coords.ravel())
key.value = .4
form.write_mask(source.data, np.full(8, .42))
cfg.voxel_size = .15
assert bpy.ops.sculpt.character_remesh() == {'FINISHED'}
copy = ctx.object
assert copy != source and len(copy.data.vertices) > 8
assert len(source.data.vertices) == 8
assert abs(copy.active_shape_key.value - .4) < 1e-5
np.testing.assert_allclose(form.protection(copy.data), .42, atol=.0001)
delta = form.read(copy.active_shape_key.points, 'co') - form.read(copy.data.vertices, 'co')
np.testing.assert_allclose(delta[:, 2], .2, atol=.0001)
print("Voxel layer projection passed")
bpy.ops.mesh.primitive_grid_add(x_subdivisions=65, y_subdivisions=65, size=2)
ctx.object.use_mesh_mirror_x = True
cfg.exit_taper = .75
cfg.stabilize = .1
cfg.radius = .2
session.begin(ctx)
for y in np.linspace(-.5, .5, 15):
    session.stroke(point + np.array([.5, y] + [0.] * 8))
session.end_stroke()
original = session.result.copy()
assert original[:, 2].max() > 0
np.testing.assert_allclose(original[:, 2].reshape(66, 66), original[:, 2].reshape(66, 66)[:, ::-1], atol=1e-5)
session.replay(1.6)
assert np.count_nonzero(session.result[:, 2]) > np.count_nonzero(original[:, 2])
session.replay(1.)
np.testing.assert_array_equal(session.result, original)
session.finish(False)
print("Mirrored width replay and exit taper passed")
