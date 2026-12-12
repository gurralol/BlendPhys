# SPDX-FileCopyrightText: 2026 Blender Authors
# SPDX-License-Identifier: GPL-2.0-or-later
"""Run blender -b --factory-startup -noaudio -P clay_compare.py -- OUTPUT_DIR [brush ...].

Replay explicit dabs. The modal event sampler needs a separate UI test.
"""
import json
import statistics
import sys
import time
from pathlib import Path

import bpy
import numpy as np
from bpy_extras.view3d_utils import location_3d_to_region_2d
from mathutils import Vector

sys.path.append(str(Path(__file__).parent))
from modules.test_helpers import set_view3d_context_override


def setup(name, surface, n):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.ed.undo_push()
    bpy.ops.mesh.primitive_grid_add(x_subdivisions=n - 1, y_subdivisions=n - 1, size=4)
    obj = bpy.context.object
    obj.use_mesh_mirror_x = False
    mesh = obj.data
    xyz = np.empty((n, n, 3), dtype=np.float32)
    mesh.vertices.foreach_get("co", xyz.ravel())
    x, y, z = xyz.transpose(2, 0, 1)
    if surface == 'uneven':
        x[:] += 0.15 * np.sin(4 * x)
    if surface == 'sphere':
        z[:] = np.sqrt(9 - x * x - y * y) - 3
    if surface == 'relief':
        z[:] = 0.085 * (np.exp(-100 * (x + .4)**2) - np.exp(-100 * (x - .4)**2))
    mesh.vertices.foreach_set("co", xyz.ravel())
    if surface == 'masked':
        mask = mesh.attributes.new('.sculpt_mask', 'FLOAT', 'POINT')
        mask.data.foreach_set("value", (x < 0).astype(np.float32).ravel())
    mesh.update()
    # Align local Z to the saved viewport. Background mode has no redraw to refresh its matrices.
    ctx = bpy.context.copy()
    set_view3d_context_override(ctx)
    obj.rotation_mode = 'QUATERNION'
    obj.rotation_quaternion = ctx['area'].spaces.active.region_3d.view_rotation
    bpy.context.view_layer.update()
    bpy.ops.sculpt.sculptmode_toggle()
    bpy.ops.brush.asset_activate(asset_library_type='ESSENTIALS',
                                 relative_asset_identifier='brushes/essentials_brushes-mesh_sculpt.blend/Brush/' + name)
    brush = bpy.context.tool_settings.sculpt.brush
    assert brush.name == name
    ctx = bpy.context.copy()
    set_view3d_context_override(ctx)
    return mesh, xyz, brush, ctx


def run(name, surface='flat', path='cross', n=193, spacing=None, strength=None, invert=False,
        projected=False):
    mesh, xyz, brush, ctx = setup(name, surface, n)
    if projected:
        brush.falloff_shape = 'PROJECTED'
    if strength is not None:
        brush.strength = strength
    if spacing is not None:
        brush.spacing = spacing
    with bpy.context.temp_override(**ctx):
        view = bpy.context.region_data
        matrix = bpy.context.object.matrix_world

        def project(p):
            return location_3d_to_region_2d(ctx['region'], view, matrix @ Vector((*p, 0)))

        radius = .32
        brush.use_unified_size = False
        brush.size = round(2 * (project((radius, 0)) - project((0, 0))).length)
        lines = [[(-1.2, 0), (1.2, 0)]]
        if path == 'mirror':
            bpy.context.object.use_mesh_mirror_x = True
            lines = [[(.8, -1), (.8, 1)]]
        elif path == 'preview':
            lines = [[(-1.3, -.65), (-.75, -.64), (-.34, -.45), (.27, .45), (.7, .64), (1.3, .65)]]
        elif path == 'cross':
            lines += [[(0, -1.2), (0, 1.2)]]
        elif path == 'parallel':
            lines += [[(-1.2, .24), (1.2, .24)]]
        elif path == 'reverse':
            lines[0].append((-1.2, 0))
        elif path == 'repeat':
            lines *= 3
        elapsed = 0
        for line in lines:
            points = [line[0]]
            for a, b in zip(line, line[1:]):
                count = round((Vector(b) - Vector(a)).length / (radius * brush.spacing / 50))
                points.extend(np.linspace(a, b, count + 1)[1:])
            if path == 'hold':
                points = [(-.3, 0)] * 12
            elif path == 'tap':
                points = [(-.3, 0)]
            stroke = [dict(name="dab", mouse_event=project(p), mouse=project(p), is_start=i == 0,
                           location=(*p, 0), pressure=i / (len(points) - 1) if path == 'ramp' else 1.,
                           size=brush.size, time=i / 100, x_tilt=0., y_tilt=0.) for i, p in enumerate(points)]
            start = time.perf_counter()
            bpy.ops.sculpt.brush_stroke(stroke=stroke, override_location=True, mode='INVERT' if invert else 'NORMAL')
            elapsed += time.perf_counter() - start
    result = np.empty_like(xyz)
    mesh.vertices.foreach_get('co', result.ravel())
    height = result[:, :, 2] - xyz[:, :, 2]
    assert np.isfinite(result).all() and np.any(height), (name, surface, path, brush.size)
    area = np.gradient(xyz[:, :, 0], axis=1) * np.gradient(xyz[:, :, 1], axis=0)
    mid = n // 2
    curvature = np.diff(height, 2, axis=1)[1:-1] + np.diff(height, 2, axis=0)[:, 1:-1]
    metrics = dict(brush=name, surface=surface, path=path, spacing=brush.spacing, strength=brush.strength,
                   volume=float((height * area).sum()), peak=float(height.max()), trough=float(height.min()),
                   crossing=float(height[mid, mid]), ridge=float(height[mid, round(.4 * (n - 1))]),
                   valley=float(height[mid, round(.6 * (n - 1))]), roughness=float(np.sqrt(np.mean(curvature**2))),
                   milliseconds=elapsed * 1000)
    return metrics, height


def main(directory, *names):
    out = Path(directory)
    out.mkdir(exist_ok=True, parents=True)
    names = names or ('Clay', 'Clay Strips', 'Soft Clay', 'Clay Buildup')
    for name in names:
        for surface, path in [('flat', p) for p in ('cross', 'parallel', 'reverse', 'repeat', 'ramp')] + [
                ('sphere', 'cross'), ('uneven', 'parallel'), ('relief', 'single')]:
            metrics, height = run(name, surface, path)
            base = out / f"{name}-{surface}-{path}"
            base.with_suffix('.json').write_text(json.dumps(metrics, indent=2))
            np.savetxt(base.with_suffix('.csv'), height[len(height) // 2])
            dy, dx = np.gradient(height * ((len(height) - 1) / 4))
            shade = (.72 - .55 * dx + .42 * dy) / np.sqrt(1 + dx * dx + dy * dy)
            image = bpy.data.images.new("Relief", len(height), len(height))
            image.pixels.foreach_set(np.stack((shade, shade, shade, np.ones_like(shade)), axis=-1).ravel())
            image.filepath_raw = str(base.with_suffix('.png'))
            image.save()
            print(metrics, flush=True)

    # Time the same number of dabs on a denser grid. Interleave brushes to limit drift.
    timings = {name: [] for name in names}
    for _ in range(5):
        for name in names:
            metrics, _ = run(name, n=513, spacing=4)
            timings[name].append(metrics['milliseconds'])
    medians = {name: statistics.median(times) for name, times in timings.items()}
    (out / 'median_ms.json').write_text(json.dumps(medians, indent=2))


if __name__ == "__main__":
    main(*sys.argv[sys.argv.index('--') + 1:])
