# SPDX-License-Identifier: GPL-2.0-or-later
"""Numerical fixtures for native Sculpt Dev."""
import sys
from pathlib import Path
import bpy
import numpy as np
from mathutils import Vector
from bpy_extras.view3d_utils import location_3d_to_region_2d

sys.path.insert(0, str(Path(__file__).parent))
from native_sculpt import activate, positions, clay_compare, line, set_view3d_context_override


def replay(name='Ribbon', surface='flat', path='line', dt=1/120, pen=False, pen_tilt=(0., 0.),
           mode='NORMAL', size=97, **settings):
    mesh, basis, _, ctx = clay_compare.setup("Clay", surface, size)
    obj = bpy.context.object
    brush = activate(name)
    for key, value in settings.items():
        setattr(brush.sculpt_settings, key, value)
    brush.use_unified_size = False
    with bpy.context.temp_override(**ctx):
        def project(p):
            return location_3d_to_region_2d(ctx["region"], bpy.context.region_data, obj.matrix_world @ Vector(p))
        brush.size = round(2 * (project((.35, 0, 0)) - project((0, 0, 0))).length)
        points = [(x, 0., 0.) for x in np.linspace(-1., 1., 51)]
        if path == 'cross':
            points += [(0., y, 0.) for y in np.linspace(-1., 1., 51)]
        elif path == 'reverse':
            points += points[-2::-1]
        elif path == 'jitter':
            points = [(x, .06*(-1)**i, z) for i,(x,y,z) in enumerate(points)]
        elif path == 'jump':
            points = points[:7]+points[-7:]
        elif path == 'edge':
            points = [(x, 1.94, z) for x,y,z in points]
        elif path == 'tap':
            points = [(0., 0., 0.)]
        elif path == 'hold':
            points = [(0., 0., 0.)]*20
        events = [dict(name="dab", mouse_event=project(p), mouse=project(p), location=p,
                       is_start=i == 0, pressure=.55 if pen else 1., size=brush.size,
                       time=i*dt, x_tilt=pen_tilt[0], y_tilt=pen_tilt[1]) for i,p in enumerate(points)]
        result = bpy.ops.sculpt.brush_stroke(stroke=events, override_location=True, **({'brush_toggle': 'SMOOTH'} if mode == 'SMOOTH' else {'mode': mode}))
        assert result == {'FINISHED'}
    delta = (positions(mesh)-basis.reshape(-1,3)).reshape(size,size,3)
    assert np.isfinite(delta).all(), name
    return delta


def test_dynamics():
    ordinary = replay()
    assert np.any(ordinary)
    np.testing.assert_array_equal(ordinary,replay(guide=1.))
    np.testing.assert_array_equal(replay(path='tap'), replay(path='hold'))
    assert np.any(replay(path='tap'))
    assert not replay(path='jump')[:,40:57].any()
    assert abs(replay(exit_taper=1.5)[:,70:].sum()) < abs(ordinary[:,70:].sum())
    assert abs(replay(entry_taper=1.8)[:,:27].sum()) < abs(ordinary[:,:27].sum())
    fast = replay(dt=.0005, speed_attenuation=1.)
    slow = replay(dt=.03, speed_attenuation=1.)
    assert fast.sum() < slow.sum(), (fast.sum(),slow.sum())
    pen = replay(pen=True)
    for key in ('width_pressure', 'depth_pressure'):
        assert replay(pen=True, **{key:1.}).sum() < pen.sum(), key
    assert replay(pen_tilt=(.45,.3), tilt_aspect=.8).sum() < ordinary.sum()
    assert not np.allclose(replay(pen_tilt=(.1,.8), tilt=.8), ordinary)
    assert not np.allclose(replay(path='jitter', position_smoothing=.9), replay(path='jitter'))
    assert not np.allclose(replay(path='jitter', heading_smoothing=.9), replay(path='jitter'))
    for pattern in ('RAKE','BRISTLE','BROKEN'):
        assert 0 < replay(tip_pattern=pattern, tip_grain=.95).sum() < ordinary.sum()
    assert not np.allclose(replay('Wrinkle', branching=.9), replay('Wrinkle', branching=0))
    assert not np.allclose(replay('Sculpt Crease', shoulder=1), replay('Sculpt Crease', shoulder=0))
    print("Dynamics, taper, spacing, heading, holds and alphas passed", flush=True)


def test_forms():
    for name in ('Soft Clay','Clay Buildup','Crisp Strips','Thumb Smear','Round Draw','Fine Incision',
                 'Pinch Edge','Form Inflate','Surface Flatten','Plane Scrape','Hollow Fill','Form Grab',
                 'Elastic Move','Surface Move','Surface Relax','Skin Tension','Chisel Cut','Soft Bevel',
                 'Edge Define','Hair Clump','Hair Groove','Ribbon','Stylized Fold','Fine Grain'):
        delta = replay(name, 'relief')
        assert np.any(delta), name
        print("Form",name,float(abs(delta).max()),flush=True)
    a = replay('Ribbon', path='cross')
    b = replay('Ribbon', path='reverse')
    assert a.max() < .5 and b.max() < .5 and a.max() > .001 and b.max() > .001
    one = replay('Volume Smooth', 'relief')
    many = replay('Volume Smooth', 'relief', smoothing_passes=4)
    detail = replay('Volume Smooth', 'relief', smoothing_passes=4, detail=1)
    assert not np.allclose(one,many) and not np.allclose(many,detail)
    np.testing.assert_allclose(one, replay('Volume Smooth', 'relief'), atol=1e-6)
    assert np.any(replay('Volume Smooth','relief',path='edge')[-1])
    assert not np.any(replay('Volume Smooth','relief',path='edge',boundary=1)[-1])
    for shift in ('EDGE', 'DIRECTIONAL', 'RELAX', 'VOLUME', 'GENTLE', 'MICRO'):
        delta = replay('Ribbon','relief',mode='SMOOTH',shift_mode=shift)
        assert np.any(delta) and bpy.context.tool_settings.sculpt.brush.name == 'Ribbon', shift
    assert not np.allclose(replay("Stretch", anisotropy=1),replay("Stretch", anisotropy=0))
    assert np.any(replay("Fold", self_contact=.03, size=49))
    print("Crossings, multiscale filtering, boundary and Shift passed",flush=True)


def test_surface():
    mesh, basis, _, ctx = clay_compare.setup("Clay", "flat", 33)
    obj = bpy.context.object
    def read(source, **options):
        assert bpy.ops.sculpt.surface_mask(source=source, **options) == {'FINISHED'}
        values = np.empty(33*33,np.float32)
        mesh.attributes[".sculpt_mask"].data.foreach_get("value",values)
        return values.reshape(33,33)
    assert read('FACING', direction=(0,0,-1)).max() == 0
    assert read('FACING', direction=(0,0,1)).min() == 1
    assert read('MATERIAL').min() == 1
    sets = mesh.attributes.get(".sculpt_face_set") or mesh.attributes.new(".sculpt_face_set",'INT','FACE')
    sets.data[0].value = 7
    assert read('FACE_SET',face_set=7).sum() == 4
    attr = mesh.attributes.new("Compliance",'FLOAT','POINT')
    attr.data[544].value = 1.
    assert read('ATTRIBUTE',name="Compliance").sum() == 1
    assert read('GROW').sum() == 5
    assert read('SHRINK').sum() == 1
    assert read('GEODESIC',distance=.5)[16,17] == .75
    assert read('CONNECTED').min() == 1
    read('ATTRIBUTE',name="Compliance")
    assert 0 < read('FEATHER')[16,16] < 1
    np.testing.assert_allclose(read('DENSITY',distance=.25),.5,atol=1e-5)
    other = obj.copy()
    other.data = mesh.copy()
    bpy.context.collection.objects.link(other)
    other.location = obj.matrix_world.to_3x3() @ Vector((0,0,-.08))
    other.select_set(True)
    bpy.context.view_layer.update()
    np.testing.assert_allclose(read("PROXIMITY",distance=.16),.5,atol=1e-4)
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.ed.undo_push()
    bpy.ops.mesh.primitive_uv_sphere_add(radius=.1)
    bpy.ops.sculpt.sculptmode_toggle()
    bpy.ops.sculpt.surface_mask(source='THIN',distance=.4)
    mask = bpy.context.object.data.attributes[".sculpt_mask"]
    assert .45 < np.median([v.value for v in mask.data]) < .55
    print("Surface masks passed",flush=True)


def test_maps():
    from bl_operators.paint_export import export_maps
    from bl_operators.paint_maps import pad_sculpt_map
    from bl_operators.paint_stack import tile_buffer
    import tempfile
    mesh, basis, _, ctx = clay_compare.setup("Clay", "flat", 17)
    mat = bpy.data.materials.new("Tile test")
    mesh.materials.append(mat)
    mesh.materials.append(bpy.data.materials.new("Other"))
    for face in mesh.polygons:
        if face.center.y < 0:
            face.material_index = 1
        if face.center.x > 0:
            for loop in face.loop_indices:
                mesh.uv_layers.active.uv[loop].vector.x += 1
    mesh.update()
    stack = mat.paint_stack
    stack.resolution = 64
    stack.tile_count = 2
    assert bpy.ops.material.paint_stack_setup() == {'FINISHED'}
    stack.active.height = .5
    for i, tile in enumerate(stack.active.coverage.tiles):
        rgba = np.ones((64,64,4), np.float32)
        rgba[:,:,3] = i
        tile.pixels.foreach_set(rgba.ravel())
    stack.active.coverage.update()
    transfer = bpy.ops.material.paint_sculpt_transfer
    assert transfer(mode='HEIGHT', scale=.2) == {'FINISHED'}
    xyz = positions(mesh)
    assert np.max(xyz[xyz[:,0] < -.25,2]) == 0
    assert np.max(xyz[xyz[:,1] < -.25,2]) == 0
    assert abs(xyz[:,2].max()-.1) < 1e-5
    for mode in ('RELIEF','TANGENT','CAVITY','WEAR'):
        assert transfer(mode=mode) == {'FINISHED'}
    assert len(stack.sculpt_maps) == 4
    for entry in stack.sculpt_maps:
        assert len(entry.image.packed_files) == 2
    normal = stack.sculpt_maps["Sculpt Tangent"].image
    rgba = np.empty((64,64,4),np.float32)
    tile_buffer(normal,1002).pixels.foreach_get(rgba.ravel())
    vectors = rgba[rgba[:,:,3] > 0,:3]*2-1
    np.testing.assert_allclose(np.linalg.norm(vectors,axis=1),1,atol=1e-4)
    assert np.any(abs(vectors[:,0]) > .01)
    assert transfer(mode='CHECK') == {'FINISHED'}
    assert not any(e.stale for e in stack.sculpt_maps)
    bpy.ops.sculpt.layer_edit(action='VISIBILITY')
    with tempfile.TemporaryDirectory() as folder:
        try:
            export_maps(mat,folder)
            raise AssertionError("export accepted stale maps")
        except ValueError as ex:
            assert "Refresh" in str(ex)
        assert all(e.stale for e in stack.sculpt_maps)
        bpy.ops.sculpt.layer_edit(action='VISIBILITY')
        stack.sculpt_padding = 2
        assert transfer(mode='REFRESH') == {'FINISHED'}
        assert stack.sculpt_maps["Sculpt Tangent"].image == normal
        assert not any(e.stale for e in stack.sculpt_maps)
        path = export_maps(mat, folder)
        assert len(list(path.glob('sculpt_*.exr'))) == 8
    test = np.zeros((8,8,4),np.float32)
    test[0,0] = 1
    pad_sculpt_map(test,2)
    assert test[2,0,3] == 1 and test[-1,0,3] == 0
    print("Sculpt paint maps, UDIM, slots, padding and export passed",flush=True)


def test_grid_refine():
    from native_sculpt import generate_monkey, BackendType, AttributeType, get_attribute_data
    import tempfile
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.ed.undo_push()
    generate_monkey(BackendType.MULTIRES)
    toggle = bpy.ops.sculpt.sculptmode_toggle
    edit = bpy.ops.sculpt.layer_edit

    def snapshot():
        return get_attribute_data(BackendType.MULTIRES, AttributeType.POSITION)

    def stack():
        return bpy.context.object.data["_bp_sculpt_layers"]

    toggle()
    ctx = bpy.context.copy()
    set_view3d_context_override(ctx)
    edit(action='ADD')
    line(activate("Soft Clay"), ctx, scale=.6)
    def subdivided_reference():
        toggle()
        original = bpy.context.object
        bpy.ops.object.select_all(action='DESELECT')
        original.select_set(True)
        bpy.ops.object.duplicate()
        duplicate = bpy.context.object
        del duplicate.data["_bp_sculpt_layers"]
        bpy.ops.object.multires_subdivide(modifier="Multires")
        duplicate.modifiers["Multires"].levels = 1
        bpy.ops.object.modifier_apply(modifier="Multires")
        coords = positions(duplicate.data).ravel()
        bpy.context.view_layer.objects.active = original
        toggle()
        return coords
    first = snapshot()
    new_first = subdivided_reference()
    edit(action='ADD')
    line(activate("Soft Tissue"), ctx, scale=.55)
    both = snapshot()
    new_both = subdivided_reference()
    assert np.max(abs(first-both)) > 1e-5
    bpy.ops.paint.mask_flood_fill(mode='VALUE', value=.5)
    edit(action='MASK')
    masked = snapshot()
    new_masked = subdivided_reference()
    np.testing.assert_allclose(masked, (first+both)*.5, atol=3e-5)
    toggle()
    assert bpy.ops.object.multires_subdivide(modifier="Multires") == {'FINISHED'}
    assert stack()["grid_area"] == 25
    toggle()
    refined = snapshot()
    np.testing.assert_allclose(refined, new_masked, atol=2e-4)
    edit(action='VISIBILITY')
    np.testing.assert_allclose(snapshot(), new_first, atol=2e-4)
    edit(action='VISIBILITY')
    with tempfile.TemporaryDirectory() as folder:
        filename = str(Path(folder)/"grids.blend")
        bpy.ops.wm.save_as_mainfile(filepath=filename)
        bpy.ops.wm.open_mainfile(filepath=filename)
        bpy.ops.ed.undo_push()
        np.testing.assert_allclose(snapshot(), refined, atol=2e-5)
        edit(action='UNMASK')
        np.testing.assert_allclose(snapshot(), new_both, atol=5e-4)
        def offsets():
            item = stack()["layer_2"]
            d = np.zeros((len(stack()["basis"])//3,3), np.float32)
            d[np.asarray(item["indices"],dtype=int)] = np.asarray(item["offsets"]).reshape(-1,3)
            return d.reshape(-1,5,5,3)

        def evaluate(level):
            toggle()
            ob = bpy.context.object
            ob.modifiers["Multires"].levels = level
            bpy.context.view_layer.update()
            xyz = positions(ob.evaluated_get(bpy.context.evaluated_depsgraph_get()).data)
            toggle()
            return xyz
        high = evaluate(3)
        bpy.context.object.modifiers["Multires"].sculpt_levels = 1
        bpy.context.view_layer.update()
        edit(action='VISIBILITY')
        lower = evaluate(3)
        assert np.any(abs(high-lower) > 1e-5)
        edit(action='VISIBILITY')
        bpy.context.object.modifiers["Multires"].sculpt_levels = 3
        bpy.context.view_layer.update()
        np.testing.assert_allclose(evaluate(3),high,atol=2e-5)
        bpy.ops.paint.mask_flood_fill(mode='VALUE', value=0.)
        edit(action='SELECT',layer=2)
        before = offsets()
        edit(action='SMOOTH')
        after = offsets()
        assert np.any(abs(after-before) > 1e-6)
        np.testing.assert_array_equal(before[:,[0,-1]],after[:,[0,-1]])
        np.testing.assert_array_equal(before[:,:,[0,-1]],after[:,:,[0,-1]])
        bpy.ops.paint.mask_flood_fill(mode='VALUE', value=1.)
        edit(action='ERASE')
        np.testing.assert_allclose(snapshot(), new_first, atol=2e-4)
    print("Multires refinement, independent layers, masks and reopen passed", flush=True)


def test_topology():
    from native_sculpt import test_copies
    test_copies()
    assert bpy.ops.sculpt.layer_edit(action='UNIFORM') == {'FINISHED'}
    triangle = bpy.data.objects["Triangle Layers"]
    assert triangle.data != bpy.context.object.data
    assert len(triangle.data.polygons) and all(len(f.vertices) == 3 for f in triangle.data.polygons)
    assert 'Sample' in triangle.data.attributes
    assert "Sculpt Transfer Error" in triangle.data.attributes
    assert len(triangle.data["_bp_sculpt_layers"]["order"]) == 1
    print("Uniform copy triangles",len(triangle.data.polygons),flush=True)
    result = bpy.data.objects["Remeshed Layers"].data
    values = np.empty(len(result.vertices), np.float32)
    result.attributes["Sculpt Transfer Error"].data.foreach_get("value", values)
    assert np.isfinite(values).all() and 0 < values.max() <= 1 and values.min() >= 0
    assert "Sample" in result.attributes
    assert result["_bp_sculpt_layers"]["topology"] != bpy.context.object.data["_bp_sculpt_layers"]["topology"]
    print("Maximum projection error in voxels", 2*values.max(), flush=True)

    def rejected(operation):
        try:
            operation()
        except RuntimeError as err:
            assert "topology" in str(err), err
        else:
            raise AssertionError("Invalid topology accepted")

    rejected(bpy.ops.sculpt.symmetrize)
    mesh = bpy.context.object.data
    before = positions(mesh)
    bpy.ops.sculpt.sculptmode_toggle()
    mesh.flip_normals()
    mesh.update()
    bpy.ops.sculpt.sculptmode_toggle()
    rejected(lambda: bpy.ops.sculpt.layer_edit(action='VISIBILITY'))
    np.testing.assert_array_equal(before, positions(mesh))
    assert bpy.ops.sculpt.layer_edit(action='BAKE') == {'FINISHED'}
    print("Topology mismatch rejected, visible mesh preserved", flush=True)


def test_closed():
    def measure(name, volume):
        bpy.ops.wm.read_factory_settings(use_empty=True)
        bpy.ops.ed.undo_push()
        bpy.ops.mesh.primitive_ico_sphere_add(subdivisions=6, radius=1.6)
        obj = bpy.context.object
        obj.use_mesh_mirror_x = False
        mesh = obj.data
        xyz = positions(mesh)
        xyz *= (1 + .012 * np.cos(xyz[:,0]*47) * np.sin(xyz[:,1]*31))[:,None]
        xyz[:,2] -= 1.48
        mesh.vertices.foreach_set('co', xyz.ravel())
        mask = mesh.attributes.new('.sculpt_mask', 'FLOAT', 'POINT')
        protection = np.clip((-xyz[:,0]-.25)*5,0,1)
        mask.data.foreach_set("value", protection)
        mesh.update()
        ctx = bpy.context.copy()
        set_view3d_context_override(ctx)
        obj.rotation_mode = 'QUATERNION'
        obj.rotation_quaternion = ctx['area'].spaces.active.region_3d.view_rotation
        bpy.context.view_layer.update()
        bpy.ops.sculpt.sculptmode_toggle()
        faces = np.array([face.vertices[:] for face in mesh.polygons])
        edges = np.array([edge.vertices[:] for edge in mesh.edges])
        active = (abs(xyz[:,1]) < .23) & (xyz[:,2] > -.15) & (xyz[:,0] > 0) & (xyz[:,0] < .65)
        def metrics(vertices):
            a,b,c = vertices[faces.T].astype(np.float64)
            signed = (a*np.cross(b,c)).sum()/6
            adjacent = np.zeros_like(vertices)
            counts = np.zeros(len(vertices))
            for i,j in (edges.T, edges.T[::-1]):
                np.add.at(adjacent, i, vertices[j])
                np.add.at(counts, i, 1)
            laplace = vertices-adjacent/counts[:,None]
            rough = np.linalg.norm(laplace[active],axis=1).mean()
            outline = np.full(64,-np.inf)
            np.maximum.at(outline, np.clip(((vertices[:,0]+1.7)*18).astype(int),0,63), vertices[:,2])
            return signed, rough, outline
        brush = activate(name)
        brush.sculpt_settings.volume = volume
        for _ in range(3):
            line(brush, ctx, scale=.48, spacing=.16)
        result = positions(mesh)
        np.testing.assert_array_equal(result[protection==1],xyz[protection==1])
        v0,r0,o0 = metrics(xyz)
        v,r,o = metrics(result)
        valid = np.isfinite(o0) & np.isfinite(o)
        peak = np.linalg.norm(result-xyz, axis=1).max()
        drift = abs(v/v0-1)
        print(name,volume,"peak",peak,"volume drift",drift,"roughness ratio",r/r0,
              "profile change",abs(o[valid]-o0[valid]).max(),flush=True)
        assert np.isfinite(result).all() and 0 < peak < .5 and drift < .02
        if name == 'Volume Smooth':
            assert r < r0
        return drift
    uncorrected = measure('Volume Smooth',0)
    assert measure('Volume Smooth',1) < uncorrected
    measure('Soft Tissue',1)


def test_repeat():
    def repeat(width=1., strength=1.):
        mesh, basis, _, ctx = clay_compare.setup("Clay","flat",97)
        brush = activate('Ribbon')
        line(brush,ctx,pen=True)
        initial = positions(mesh)
        with bpy.context.temp_override(**ctx):
            assert bpy.ops.sculpt.replay_form(width=width,strength=strength) == {'FINISHED'}
            result = positions(mesh)
            assert np.any(result != initial) and np.isfinite(result).all()
            obj = bpy.context.object
            obj.location.x += .2
            bpy.context.view_layer.update()
            assert bpy.ops.sculpt.replay_form() == {'CANCELLED'}
            obj.location.x -= .2
            bpy.context.view_layer.update()
            activate("Hair Clump")
            assert bpy.ops.sculpt.replay_form() == {'CANCELLED'}
            np.testing.assert_array_equal(result,positions(mesh))
        return np.linalg.norm(result-initial,axis=1).sum()
    default = repeat()
    narrow = repeat(width=.5)
    wide = repeat(width=1.5)
    light = repeat(strength=.25)
    print("Repeat pass",default,narrow,wide,light,flush=True)
    assert 0 < light < default and 0 < narrow < wide


def test_stack_controls():
    mesh, basis, _, ctx = clay_compare.setup("Clay","relief",65)
    edit = bpy.ops.sculpt.layer_edit
    original = positions(mesh)
    edit(action='ADD',name="A")
    line(activate("Ribbon"),ctx)
    first = positions(mesh)
    edit(action='EDIT',group="Pair")
    edit(action='ADD',name="B")
    line(activate("Hair Clump"),ctx,y=.5)
    both = positions(mesh)
    edit(action='EDIT',group="Pair")
    edit(action='SOLO',layer=1)
    np.testing.assert_allclose(positions(mesh),first,atol=1e-6)
    edit(action='SOLO',layer=1)
    edit(action='DOWN',layer=2)
    stack = mesh["_bp_sculpt_layers"]
    assert list(stack["order"]) == [2,1]
    np.testing.assert_allclose(positions(mesh),both,atol=1e-6)
    edit(action='GROUP')
    np.testing.assert_allclose(positions(mesh),original,atol=1e-6)
    edit(action='GROUP')
    edit(action='LOCK',layer=2)
    assert stack["layer_2"]["locked"]
    edit(action='LOCK',layer=2)
    np.testing.assert_allclose(positions(mesh),both,atol=1e-6)
    size = 4*len(stack['basis'])
    for i in stack["order"]:
        item = stack["layer_%d" % i]
        assert len(item['offsets']) == len(item['indices'])*3
        assert np.all(np.diff(item["indices"]) > 0)
        size += 4*(len(item["indices"])+len(item["offsets"]))
    assert size < 3*original.nbytes
    edit(action="SMOOTH")
    assert np.any(positions(mesh) != both)
    edit(action="VISIBILITY",layer=1)
    np.testing.assert_allclose(positions(mesh)-original,both-first,atol=2e-6)
    print("Layer groups, solo, order and sparse payload bytes",size,flush=True)


def test_thin():
    mesh, basis, _, ctx = clay_compare.setup("Clay","flat",33)
    obj = bpy.context.object
    bpy.ops.sculpt.sculptmode_toggle()
    rear = obj.copy()
    rear.data = mesh.copy()
    bpy.context.collection.objects.link(rear)
    rear.location = obj.matrix_world.to_3x3() @ Vector((0,0,-.04))
    rear.select_set(True)
    bpy.context.view_layer.update()
    bpy.ops.object.join()
    mesh = obj.data
    before = positions(mesh)
    back = before[:,2] < -.02
    group = obj.vertex_groups.new(name="Stiffness")
    group.add(np.flatnonzero(back).tolist(), .75, 'REPLACE')
    bpy.ops.sculpt.sculptmode_toggle()

    def mask(source,**kwargs):
        assert bpy.ops.sculpt.surface_mask(source=source, **kwargs) == {'FINISHED'}
        result = np.empty(len(mesh.vertices), np.float32)
        mesh.attributes[".sculpt_mask"].data.foreach_get("value", result)
        return result

    np.testing.assert_allclose(mask('DENSITY',distance=.25),.5,atol=2e-6)
    np.testing.assert_allclose(mask('ATTRIBUTE',name="Stiffness"),.75*back,atol=1e-6)
    thin = mask('THIN',distance=.1)
    assert np.median(thin[back]) == 0
    np.testing.assert_allclose(np.median(thin[~back]),.6,atol=.001)
    assert not mask('THIN',distance=.02).any()
    line(activate("Pinch Edge"),ctx,scale=.3)
    after = positions(mesh)
    np.testing.assert_array_equal(after[back],before[back])
    assert np.any(after[~back] != before[~back])
    print("Thin surface rays, edge density, vertex weights and isolated pinch passed",flush=True)


def test_combined():
    mesh, basis, _, ctx = clay_compare.setup("Clay","flat",65)
    mat = bpy.data.materials.new("Sculpt gradient")
    mesh.materials.append(mat)
    mesh.materials.append(bpy.data.materials.new("Isolated"))
    for face in mesh.polygons:
        if face.center.y < 0:
            face.material_index = 1
        if face.center.x >= 0:
            for loop in face.loop_indices:
                mesh.uv_layers.active.uv[loop].vector.x += 1
    stack = mat.paint_stack
    stack.resolution = 128
    stack.tile_count = 2
    assert bpy.ops.material.paint_stack_setup() == {'FINISHED'}
    layer = stack.active

    def coverage(tile):
        rgba = np.empty((128,128,4),np.float32)
        tile.pixels.foreach_get(rgba.ravel())
        return rgba[:,:,3].copy()

    brush = activate("Ribbon")
    line(brush,ctx,y=.75)
    for tile in layer.coverage.tiles:
        assert not coverage(tile).any()
    layer.sculpt_flow = .85
    line(brush,ctx)
    for i,tile in enumerate(layer.coverage.tiles):
        alpha = coverage(tile)
        print("Stroke paint",i,np.count_nonzero(alpha),alpha.max(),flush=True)
        assert np.any(alpha[64:])
        assert not np.any(alpha[:64])
        assert not np.any(alpha[:,:64] if i else alpha[:,64:])
    import tempfile
    expected=[coverage(tile) for tile in layer.coverage.tiles]
    expected_xyz=positions(mesh)
    assert bpy.ops.material.paint_stack_pack()=={'FINISHED'}
    with tempfile.TemporaryDirectory() as folder:
        path=str(Path(folder)/"combined.blend")
        bpy.ops.wm.save_as_mainfile(filepath=path)
        bpy.ops.wm.open_mainfile(filepath=path)
        bpy.ops.ed.undo_push()
        obj=bpy.context.object
        np.testing.assert_array_equal(expected_xyz,positions(obj.data))
        active=obj.active_material.paint_stack.active
        assert abs(active.sculpt_flow-.85)<1e-5
        assert len(active.coverage.tiles)==2
        for i,tile in enumerate(active.coverage.tiles):
            np.testing.assert_allclose(coverage(tile),expected[i],atol=1/255)
    print("Combined paint slots and tiles passed", flush=True)


def test_adaptive():
    mesh, basis, _, ctx = clay_compare.setup("Clay","flat",17)
    obj = bpy.context.object
    obj.use_mesh_mirror_x=True
    protect=mesh.attributes.new(".sculpt_mask",'FLOAT','POINT')
    before=positions(mesh)
    protect.data.foreach_set("value",(before[:,0] > .7).astype(np.float32))
    mesh.remesh_voxel_size=.2
    edit=bpy.ops.sculpt.layer_edit
    edit(action="ADD")
    line(activate("Ribbon"),ctx)
    original=positions(mesh)
    assert edit(action="ADAPTIVE")=={'FINISHED'}
    dest=bpy.data.objects["Refined Layers"]
    rest=np.array(dest.data["_bp_sculpt_layers"]["basis"]).reshape(-1,3)
    known=set(map(tuple,before))
    added=set(map(tuple,rest))-known
    assert len(added) and known.issubset(set(map(tuple,rest)))
    assert all(abs(x)<.7 and abs(y)<2 and (-x,y,z) in added for x,y,z in added)
    np.testing.assert_array_equal(original,positions(mesh))
    assert np.max(positions(dest.data)[:,2])>0
    bpy.ops.sculpt.sculptmode_toggle()
    bpy.ops.object.select_all(action='DESELECT')
    bpy.context.view_layer.objects.active=dest
    dest.select_set(True)
    bpy.ops.sculpt.sculptmode_toggle()
    assert bpy.ops.sculpt.surface_mask(source="ATTRIBUTE",name="Sculpt Transfer Error")=={'FINISHED'}
    assert bpy.ops.sculpt.layer_edit(action="VISIBILITY")=={'FINISHED'}
    np.testing.assert_allclose(positions(dest.data),rest,atol=1e-6)
    print("Refinement with mirrored mask and boundary protection",len(added),flush=True)


def test_frames():
    mesh, basis, _, ctx = clay_compare.setup("Clay","flat",129)
    obj=bpy.context.object
    bpy.ops.sculpt.sculptmode_toggle()
    xyz=positions(mesh)
    xyz[xyz[:,1]<0,2]=.04
    mesh.vertices.foreach_set("co",xyz.ravel())
    mesh.update()
    obj.use_mesh_mirror_y=True
    bpy.ops.sculpt.sculptmode_toggle()
    line(activate("Ribbon"),ctx,scale=.24,y=.55)
    delta=(positions(mesh)-xyz).reshape(129,129,3)[:,:,2]
    print("Independent mirrored planes",delta[:64].max(),delta[65:].max(),flush=True)
    assert delta[:64].max()>.01 and delta[65:].max()>.01
    assert abs(delta[:64].max()/delta[65:].max()-1)<.25

    mesh,basis,_,ctx=clay_compare.setup("Clay","flat",97)
    bpy.ops.sculpt.sculptmode_toggle()
    sets=mesh.attributes.new(".sculpt_face_set",'INT','FACE')
    sets.data.foreach_set("value",np.array([1 if f.center.x<0 else 2 for f in mesh.polygons],np.int32))
    bpy.ops.sculpt.sculptmode_toggle()
    brush=activate("Ribbon")
    brush.mesh_automasking_settings.use_automasking_face_sets=True
    line(brush,ctx)
    xyz=positions(mesh)
    assert np.max(xyz[:,2])>.01 and not np.any(xyz[xyz[:,0]>.1,2])
    bpy.context.tool_settings.sculpt.lock_z=True
    line(brush,ctx,y=.6)
    np.testing.assert_array_equal(xyz[:,2],positions(mesh)[:,2])
    print("Face set and locked axis passed",flush=True)


def test_self_contact():
    def indent(gap):
        mesh,basis,_,ctx=clay_compare.setup("Clay","flat",49)
        obj=bpy.context.object
        bpy.ops.sculpt.sculptmode_toggle()
        rear=obj.copy()
        rear.data=mesh.copy()
        bpy.context.collection.objects.link(rear)
        rear.location=obj.matrix_world.to_3x3()@Vector((0,0,-.035))
        rear.select_set(True)
        bpy.context.view_layer.update()
        bpy.ops.object.join()
        before=positions(obj.data)
        fixed=before[:,2]<-.02
        bpy.ops.sculpt.sculptmode_toggle()
        brush=activate("Soft Tissue")
        brush.sculpt_settings.self_contact=gap
        line(brush,ctx,scale=.47,spacing=.15)
        result=positions(obj.data)
        np.testing.assert_array_equal(result[fixed],before[fixed])
        return result[~fixed,2].min()
    free=indent(0.)
    collision=indent(.1)
    print("Self contact minimum",free,collision,flush=True)
    assert free<collision<0


def test_transport():
    mesh,basis,_,ctx=clay_compare.setup("Clay","relief",129)
    xyz=positions(mesh)
    line(activate("Form Grab"),ctx,scale=.68)
    moved=positions(mesh)
    assert np.max(moved[:,0]-xyz[:,0])>.1
    np.testing.assert_allclose(moved[:,2],xyz[:,2],atol=2e-6)
    assert np.any(abs(moved[xyz[:,2]>.06,0]-xyz[xyz[:,2]>.06,0])>.01)
    print("Lateral grab carried relief",flush=True)


def test_rest():
    mesh,basis,_,ctx=clay_compare.setup("Clay","relief",97)
    obj=bpy.context.object
    bpy.ops.sculpt.sculptmode_toggle()
    modifier=obj.modifiers.new("Twist","SIMPLE_DEFORM")
    modifier.deform_method='TWIST'
    modifier.deform_axis='Y'
    modifier.angle=1.2
    bpy.context.view_layer.update()
    bpy.ops.sculpt.sculptmode_toggle()
    edit=bpy.ops.sculpt.layer_edit

    def evaluated():
        bpy.context.view_layer.update()
        return positions(obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data)

    rest=positions(mesh)
    deformed=evaluated()
    assert np.max(abs(deformed-rest))>.1
    edit(action="ADD")
    line(activate("Ribbon"),ctx,scale=.35,y=.55)
    shaped=positions(mesh)
    final=evaluated()
    assert np.any(shaped!=rest) and np.any(final!=deformed)
    assert np.max(abs((shaped-rest)-(final-deformed)))>1e-4
    edit(action="VISIBILITY")
    np.testing.assert_allclose(positions(mesh),rest,atol=2e-6)
    np.testing.assert_allclose(evaluated(),deformed,atol=2e-6)
    edit(action="VISIBILITY")
    np.testing.assert_allclose(positions(mesh),shaped,atol=2e-6)
    np.testing.assert_allclose(evaluated(),final,atol=2e-6)
    print("Inverse deformation and rest layers passed",flush=True)


def test_large_form():
    from native_sculpt import generate_monkey, BackendType
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.ed.undo_push()
    generate_monkey(BackendType.MULTIRES)
    obj=bpy.context.object
    modifier=obj.modifiers["Multires"]
    bpy.ops.object.multires_subdivide(modifier=modifier.name)
    modifier.levels=modifier.sculpt_levels=3
    toggle=bpy.ops.sculpt.sculptmode_toggle
    edit=bpy.ops.sculpt.layer_edit

    def high():
        toggle()
        bpy.context.view_layer.update()
        xyz=positions(obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data)
        toggle()
        return xyz

    toggle()
    ctx=bpy.context.copy()
    set_view3d_context_override(ctx)
    edit(action='ADD',name="Detail")
    line(activate("Wrinkle"),ctx,scale=.29)
    fine=high()
    edit(action='ADD',name="Primary")
    modifier.sculpt_levels=1
    bpy.context.view_layer.update()
    line(activate("Soft Clay"),ctx,scale=.65)
    modifier.sculpt_levels=3
    bpy.context.view_layer.update()
    changed=high()
    assert np.max(abs(changed-fine))>.001
    edit(action="VISIBILITY")
    np.testing.assert_allclose(high(),fine,atol=3e-5)
    edit(action="VISIBILITY")
    np.testing.assert_allclose(high(),changed,atol=3e-5)
    print("Coarse shaping and independent fine detail passed",flush=True)


def test_clipping():
    def move(enabled):
        mesh,basis,_,ctx=clay_compare.setup("Clay","flat",65)
        obj=bpy.context.object
        bpy.ops.sculpt.sculptmode_toggle()
        mod=obj.modifiers.new("Symmetry","MIRROR")
        mod.use_clip=enabled
        mod.merge_threshold=.001
        bpy.context.view_layer.update()
        bpy.ops.sculpt.sculptmode_toggle()
        before=positions(mesh)
        line(activate("Form Grab"),ctx,scale=1.35)
        after=positions(mesh)
        seam=abs(before[:,0])<1e-6
        assert np.any(after[~seam]!=before[~seam])
        return np.max(abs(after[seam,0]))
    free=move(False)
    locked=move(True)
    print("Mirror seam",free,locked,flush=True)
    assert free>.01 and locked<1e-6


if __name__ == '__main__':
    test_dynamics()
    test_forms()
    test_surface()
    test_maps()
    test_grid_refine()
    test_topology()
    test_closed()
    test_repeat()
    test_stack_controls()
    test_thin()
    test_combined()
    test_adaptive()
    test_frames()
    test_transport()
    test_self_contact()
    test_rest()
    test_large_form()
    test_clipping()
