# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Thread a coarse strand through an animated guide. Measure the continuous edge contact."""

import os
import sys
import tempfile

import bpy
import numpy as np


DEVICE = sys.argv[sys.argv.index("--") + 1] if "--" in sys.argv else 'CPU'


def setup(points, edges, origin, hair=False):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.physics_device = DEVICE
    scene.physics_substeps = 1
    scene.use_gravity = False
    if hair:
        data = bpy.data.hair_curves.new("Cord")
        data.add_curves([len(points)])
        for p, co in zip(data.points, points):
            p.position = co
    else:
        data = bpy.data.meshes.new("Cord")
        data.from_pydata(points, edges, [])
        data.update()
    cord = bpy.data.objects.new("Cord", data)
    guide = bpy.data.objects.new("Guide", None)
    for obj in (cord, guide):
        scene.collection.objects.link(obj)
    guide.location = origin
    body = cord.modifiers.new("Cord", 'STRAND')
    body.use_collision = False
    body.bending_compliance = 100000
    a = body.attachments.new()
    a.mode = 'SLIDING_EYELET'
    assert a.eyelet_smoothness == 0.5
    a.target = guide
    a.max_distance = 0.015
    return scene, cord, guide, a


def key(guide, frame, location):
    guide.location = location
    guide.keyframe_insert(data_path="location", frame=frame)


def sample(cord):
    data = cord.evaluated_get(bpy.context.evaluated_depsgraph_get()).data
    if cord.type == 'CURVES':
        return np.array([p.position[:] for p in data.points])
    return np.array([p.co[:] for p in data.vertices])


def closest(points, guide):
    ab = np.diff(points, axis=0)
    t = np.clip(np.sum((guide - points[:-1]) * ab, axis=1) /
                np.maximum(np.sum(ab * ab, axis=1), 1e-20), 0, 1)
    distances = np.linalg.norm(points[:-1] + t[:, None] * ab - guide, axis=1)
    edge = distances.argmin()
    return distances[edge], edge + t[edge]


xs = np.arange(9) * 0.1
line = [(x, 0, 0) for x in xs]
edges = [(i, i + 1) for i in range(len(xs) - 1)]


def feed():
    scene, cord, guide, a = setup(line, edges, (0.155, 0, 0))
    a.eyelet_smoothness = 0.75
    for f, x in [(1, 0.155), (2, 0.665), (9, 0.12), (18, 0.734)]:
        key(guide, f, (x, 0, 0))
    # Move over several edges in a tick, reverse, then lift. A frictionless guide
    # cannot drag a straight resting strand along its tangent.
    key(guide, 19, (0.734, 0, 0.01))
    for f in range(1, 20):
        scene.frame_set(f)
        p = sample(cord)
        distance, coordinate = closest(p, np.array(guide.location))
        assert distance < 2e-5, (f, distance)
        if f < 19:
            np.testing.assert_allclose(p, line, atol=2e-5)
            assert abs(coordinate - 10 * guide.location.x) < 3e-4
    assert bpy.context.evaluated_depsgraph_get().scene_eval.physics_groups[0].active_device == DEVICE
    final = p.copy()
    for f in range(1, 20):
        scene.frame_set(f)
        if f < 19:
            scene.frame_set(f, subframe=0.37)
    np.testing.assert_allclose(sample(cord), final, atol=2e-5)
    scene.physics_frame_end = 19
    scene.frame_set(1)
    cache = scene.physics_groups[0].point_cache
    with bpy.context.temp_override(point_cache=cache):
        assert bpy.ops.ptcache.bake(bake=True) == {'FINISHED'}
    with tempfile.TemporaryDirectory() as directory:
        path = os.path.join(directory, "eyelet.blend")
        bpy.ops.wm.save_as_mainfile(filepath=path)
        bpy.ops.wm.open_mainfile(filepath=path)
    cord = bpy.data.objects["Cord"]
    assert cord.modifiers[0].attachments[0].target == bpy.data.objects["Guide"]
    assert cord.modifiers[0].attachments[0].mode == 'SLIDING_EYELET'
    assert cord.modifiers[0].attachments[0].eyelet_smoothness == 0.75
    bpy.context.scene.frame_set(19)
    np.testing.assert_allclose(sample(cord), final, atol=2e-5)


def capture(routed=False):
    scene, cord, guide, a = setup(line, edges, (0.75, 0, 0))
    a.use_eyelet_bend = routed
    for f, x in [(1, 0.75), (2, 0.85), (3, 0.74)]:
        key(guide, f, (x, 0, 0))
    for f in range(1, 3):
        scene.frame_set(f)
    np.testing.assert_allclose(sample(cord)[len(line) - 1], guide.location, atol=2e-5)
    scene.frame_set(3)
    d, coordinate = closest(sample(cord)[:len(line)], np.array(guide.location))
    assert d < 2e-5 and coordinate < 7.99, (d, coordinate)


def pull(threaded):
    scene, cord, guide, attachment = setup(line, edges, (0.25, 0, 0))
    body = cord.modifiers[0]
    if not threaded:
        body.attachments.remove(attachment)
    ends = cord.vertex_groups.new(name="Pull")
    ends.add([0, len(line) - 1], 1, 'REPLACE')
    body.pin_groups[0].vertex_group = ends.name
    body.pin_groups[0].strength = 1
    for frame, x in [(1, 0), (12, -0.31), (24, 0.1)]:
        cord.location.x = x
        cord.keyframe_insert(data_path="location", frame=frame)
    coordinates = []
    for frame in range(1, 25):
        scene.frame_set(frame)
        p = sample(cord) + np.array(cord.location)
        distance, coordinate = closest(p, np.array(guide.location))
        assert distance < 2e-5
        coordinates.append(coordinate)
    assert coordinates[11] > coordinates[0] + 2
    assert coordinates[-1] < coordinates[11] - 3
    return coordinates


def folded(hair=False):
    # The guide is closer to the return leg. Bind the outgoing leg and lift across
    # the return leg. Only the initially selected leg should be threaded.
    points = line + [(x, 0.009, 0) for x in reversed(xs)]
    scene, cord, guide, a = setup(points, [(i, i + 1) for i in range(len(points) - 1)],
                                  (0.455, 0.008, 0), hair)
    if hair:
        attr = cord.data.attributes.new("Seed", 'FLOAT', 'POINT')
        attr.data[4].value = 1
        a.point_attribute = attr.name
    else:
        group = cord.vertex_groups.new(name="Seed")
        group.add([4], 1, 'REPLACE')
        a.vertex_group = group.name
    key(guide, 1, guide.location)
    key(guide, 8, (0.565, 0.011, 0.02))
    for f in range(1, 9):
        scene.frame_set(f)
    p = sample(cord)
    assert closest(p[:len(xs)], np.array(guide.location))[0] < 2e-5
    assert closest(p[len(xs):], np.array(guide.location))[0] > 0.003


def invalid(points, edges, origin):
    scene, cord, guide, _ = setup(points, edges, origin)
    key(guide, 1, origin)
    key(guide, 3, (0.15, 0, 0.2))
    for f in range(1, 4):
        scene.frame_set(f)
    np.testing.assert_allclose(sample(cord), points, atol=2e-5)


def loop():
    points = [(0, 0, 0), (0.1, 0, 0), (0.1, 0.1, 0), (0, 0.1, 0)]
    scene, cord, guide, _ = setup(points, [(0, 1), (1, 2), (2, 3), (3, 0)], (0.03, 0, 0))
    for f, co in enumerate([(0.03, 0, 0), (0, 0, 0), (0, 0.03, 0), (0, 0.04, 0.01)], 1):
        key(guide, f, co)
    for f in range(1, 5):
        scene.frame_set(f)
    assert closest(sample(cord)[[3, 0]], np.array(guide.location))[0] < 2e-5


def rebind():
    points = line + [(x, 0.1, 0) for x in xs]
    both = edges + [(a + len(xs), b + len(xs)) for a, b in edges]
    scene, cord, guide, _ = setup(points, both, (0.25, 0, 0.01))
    for y, start in [(0, 0), (0.1, len(xs))]:
        scene.frame_set(1)
        guide.location.y = y
        scene.frame_set(1)
        scene.frame_set(2)
        pos = sample(cord)
        assert closest(pos[start:start + len(xs)], np.array(guide.location))[0] < 2e-5
        other = len(xs) - start
        np.testing.assert_allclose(pos[other:other + len(xs)], points[other:other + len(xs)], atol=2e-5)


def corner_pull(smoothness, routed=False):
    # Both legs point to the same side of the eyelet. Pull one and pay out
    # the other. The central vertex must start feeding before either edge flips.
    points = [(-0.1, 0, 0), (0, 0, 0), (-0.06, 0.08, 0)]
    scene, cord, guide, a = setup(points, [(0, 1), (1, 2)], (0, 0, 0))
    a.eyelet_smoothness = smoothness
    a.use_eyelet_bend = routed
    cord.shape_key_add(name="Basis")
    pull = cord.shape_key_add(name="Pull")
    pull.data[0].co *= 1.15
    pull.data[2].co *= 0.85
    pull.value = 0
    pull.keyframe_insert(data_path="value", frame=1)
    pull.value = 1
    pull.keyframe_insert(data_path="value", frame=12)
    pull.value = 0
    pull.keyframe_insert(data_path="value", frame=23)
    ends = cord.vertex_groups.new(name="Ends")
    ends.add([0, 2], 1, 'REPLACE')
    pin = cord.modifiers[0].pin_groups[0]
    pin.vertex_group = ends.name
    pin.strength = 1
    coordinates = []
    for frame in range(1, 24):
        scene.frame_set(frame)
        p = sample(cord)
        if routed:
            np.testing.assert_allclose(p[-1], guide.location, atol=2e-5)
            if frame == 12:
                np.testing.assert_allclose(p[0], (-0.115, 0, 0), atol=2e-5)
            data = cord.evaluated_get(bpy.context.evaluated_depsgraph_get()).data
            a, b = sorted(v for edge in data.edges if 3 in edge.vertices[:] for v in edge.vertices if v != 3)
            left, right = np.linalg.norm(p[[a, b]] - p[3], axis=1)
            coordinate = a + left / (left + right)
        else:
            distance, coordinate = closest(p, np.array(guide.location))
            assert distance < 2e-5
        coordinates.append(coordinate)
    assert coordinates[6] > 1.01, coordinates
    assert coordinates[11] > 1.06, coordinates
    assert coordinates[12] < coordinates[11], coordinates
    assert abs(coordinates[-1] - 1) < 0.01, coordinates


def routed_bend():
    # A single authored edge hangs around a guide. Its free leg can swing
    # downward while its other end stays nailed in place.
    pts = [(-0.055, 0, 0), (0.045, 0, 0)]
    scene, cord, guide, a = setup(pts, [(0, 1)], (0, 0, 0))
    assert not a.use_eyelet_bend
    a.use_eyelet_bend = True
    scene.use_gravity = True
    scene.gravity = (0, 0, -9.81)
    scene.physics_substeps = 4
    body = cord.modifiers[0]
    body.stretch_compliance = 1e-8
    fixed = cord.vertex_groups.new(name="Anchor")
    fixed.add([0], 1, 'REPLACE')
    body.pin_groups[0].vertex_group = fixed.name
    body.pin_groups[0].strength = 1
    attr = cord.data.attributes.new("material", 'FLOAT', 'POINT')
    attr.data[0].value, attr.data[1].value = 0, 1
    scene.physics_frame_end = 24
    def check(obj):
        data = obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data
        assert len(obj.data.vertices) == 2 and len(data.vertices) == 3
        assert {frozenset(e.vertices) for e in data.edges} == {frozenset((0, 2)), frozenset((2, 1))}
        p = sample(obj)
        np.testing.assert_allclose(p[0], pts[0], atol=2e-6)
        np.testing.assert_allclose(p[2], (0, 0, 0), atol=2e-6)
        np.testing.assert_allclose(np.linalg.norm(p[1] - p[2]), 0.045, atol=4e-4)
        assert abs(data.attributes["material"].data[2].value - 0.55) < 0.01
        return p
    history = []
    for frame in range(1, 25):
        scene.frame_set(frame)
        history.append(check(cord))
    assert min(p[1, 2] for p in history) < -0.035
    scene.frame_set(1)
    cache = scene.physics_groups[0].point_cache
    with bpy.context.temp_override(point_cache=cache):
        assert bpy.ops.ptcache.bake(bake=True) == {'FINISHED'}
    with tempfile.TemporaryDirectory() as directory:
        path = os.path.join(directory, "bent.blend")
        bpy.ops.wm.save_as_mainfile(filepath=path)
        bpy.ops.wm.open_mainfile(filepath=path)
        cord = bpy.data.objects["Cord"]
        assert cord.modifiers[0].attachments[0].use_eyelet_bend
        for frame in (24, 7, 18, 1):
            bpy.context.scene.frame_set(frame)
            np.testing.assert_allclose(check(cord), history[frame - 1], atol=2e-5)


def routed_crossings():
    scene, cord, guide, a = setup(line, edges, (0.155, 0, 0))
    a.use_eyelet_bend = True
    scene.render.fps = 60
    for f, x in [(1, 0.155), (2, 0.675), (10, 0.225)]:
        key(guide, f, (x, 0, 0))
    for f in range(1, 11):
        scene.frame_set(f)
        p = sample(cord)
        np.testing.assert_allclose(p[:-1], line, atol=2e-5)
        np.testing.assert_allclose(p[-1], guide.location, atol=2e-5)
        data = cord.evaluated_get(bpy.context.evaluated_depsgraph_get()).data
        adjacent = sorted(v for edge in data.edges if len(line) in edge.vertices[:] for v in edge.vertices
                          if v != len(line))
        assert adjacent == [int(guide.location.x * 10), int(guide.location.x * 10) + 1], (f, adjacent)


def several_eyelets(shared):
    # Add rings out of material order, with some source edges stored backwards.
    points = [(0, 0, 0), (0.4, 0, 0)] if shared else line
    segments = [(i + 1, i) if i % 2 == 0 else (i, i + 1) for i in range(len(points) - 1)]
    xs = (0.18, 0.12, 0.24) if shared else (0.345, 0.325, 0.515)
    scene, cord, first, a = setup(points, segments, (xs[0], 0, 0))
    body = cord.modifiers[0]
    guides = [first]
    a.use_eyelet_bend = True
    for x in xs[1:]:
        g = bpy.data.objects.new("Other guide", None)
        scene.collection.objects.link(g)
        g.location.x = x
        a = body.attachments.new()
        a.mode = 'SLIDING_EYELET'
        a.target = g
        a.max_distance = 0.015
        a.use_eyelet_bend = True
        guides.append(g)
    attr = cord.data.attributes.new("material", 'FLOAT', 'POINT')
    for i, v in enumerate(points):
        attr.data[i].value = v[0]
    scene.physics_substeps = 4
    scene.physics_frame_end = 17
    if shared:
        # Lift the middle guide off the chord. The free tip must pay out the
        # material consumed by both interior spans.
        fixed = cord.vertex_groups.new(name="Anchor")
        fixed.add([0], 1, 'REPLACE')
        body.pin_groups[0].vertex_group = fixed.name
        body.pin_groups[0].strength = 1
        body.stretch_compliance = 1e-8
        for f, z in ((1, 0), (9, 0.03), (17, 0)):
            key(first, f, (xs[0], 0, z))
    else:
        for x, g in zip(xs, guides):
            for f, dx in ((1, 0), (9, 0.24), (17, -0.12)):
                key(g, f, (x + dx, 0, 0))

    def checked():
        data = cord.evaluated_get(bpy.context.evaluated_depsgraph_get()).data
        p = sample(cord)
        n = len(points)
        assert len(p) == n + 3 and len(data.edges) == n + 2
        np.testing.assert_allclose(p[n:], [g.location[:] for g in guides], atol=2e-6)
        material = [v.value for v in data.attributes["material"].data]
        order = sorted(range(len(p)), key=lambda i: material[i])
        actual = {frozenset(e.vertices) for e in data.edges}
        assert actual == {frozenset(edge) for edge in zip(order, order[1:])}
        assert [i - n for i in order if i >= n] == [1, 0, 2]
        if shared:
            length = np.linalg.norm(np.diff(p[order], axis=0), axis=1).sum()
            assert abs(length - 0.4) < 3e-4, length
        else:
            np.testing.assert_allclose(material[n:], [g.location.x for g in guides], atol=2e-4)
        return p

    history = []
    for frame in range(1, 18):
        scene.frame_set(frame)
        history.append(checked())
    if shared:
        assert history[8][1, 0] < 0.39
    scene.frame_set(1)
    cache = scene.physics_groups[0].point_cache
    with bpy.context.temp_override(point_cache=cache):
        assert bpy.ops.ptcache.bake(bake=True) == {'FINISHED'}
    with tempfile.TemporaryDirectory() as directory:
        path = os.path.join(directory, "three_eyelets.blend")
        names = [g.name for g in guides]
        bpy.ops.wm.save_as_mainfile(filepath=path)
        bpy.ops.wm.open_mainfile(filepath=path)
        scene, cord = bpy.context.scene, bpy.data.objects["Cord"]
        guides = [bpy.data.objects[name] for name in names]
        for frame in (17, 3, 9):
            scene.frame_set(frame)
            np.testing.assert_allclose(checked(), history[frame - 1], atol=2e-5)


several_eyelets(True)
several_eyelets(False)
routed_bend()
routed_crossings()
corner_pull(1, routed=True)
feed()
capture()
capture(routed=True)
np.testing.assert_allclose(pull(True), pull(False), atol=2e-4)
folded()
folded(hair=True)
invalid(line, edges, (0.15, 0.1, 0))
invalid(line + [(0.4, 0.1, 0)], edges + [(4, 9)], (0.15, 0, 0))
loop()
rebind()
for smoothness in (0, 0.5, 1):
    corner_pull(smoothness)

# Unstretched unequal edges at a sharp bend must remain at rest. Slide the
# guide slowly along the polyline, including a crossing of the short edge.
points = [(-0.25, 0, 0), (-0.08, 0, 0), (0, 0, 0), (-0.024, 0.032, 0), (-0.12, 0.16, 0)]
scene, cord, guide, a = setup(points, [(i, i + 1) for i in range(4)], (-0.04, 0, 0))
a.eyelet_smoothness = 1
for f, co in [(1, (-0.04, 0, 0)), (8, (-0.04, 0, 0)), (20, (0, 0, 0)),
              (32, points[3]), (40, (-0.048, 0.064, 0))]:
    key(guide, f, co)
for frame in range(1, 41):
    scene.frame_set(frame)
    np.testing.assert_allclose(sample(cord), points, atol=3e-5)
