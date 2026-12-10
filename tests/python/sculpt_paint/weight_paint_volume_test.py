# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later */
"""
Weight paint's Volume falloff shape on an applied tetrahedral cube: one dab paints the points
inside the mesh, with the brush falloff, and nothing outside the ball.

blender -b --factory-startup --python tests/python/sculpt_paint/weight_paint_volume_test.py
"""

__all__ = (
    "main",
)

import os
import sys
import unittest

import bpy
import numpy as np

sys.path.append(os.path.dirname(os.path.realpath(__file__)))
from modules.test_helpers import set_view3d_context_override

# The dab sits on the middle of the cube's front face, the surface point under the cursor.
CENTER = np.array((0.0, -1.0, 0.0))
# Large enough to reach the first layers of inside points, small enough to stay on the front.
BALL_RADIUS = 0.7


def get_weights(obj, group):
    weights = np.zeros(len(obj.data.vertices))
    for i, v in enumerate(obj.data.vertices):
        for g in v.groups:
            if g.group == group.index:
                weights[i] = g.weight
    return weights


class VolumeWeightPaintTest(unittest.TestCase):

    def setUp(self):
        bpy.ops.wm.read_factory_settings()
        cube = bpy.context.object
        self.assertEqual(cube.name, "Cube")
        volume = cube.modifiers.new("Volume", 'TETRAHEDRALIZE')
        volume.allow_surface_modifications = True
        volume.target_size = 0.25
        bpy.ops.object.modifier_apply(modifier=volume.name)
        mesh = cube.data

        on_face = np.zeros(len(mesh.vertices), dtype=bool)
        for face in mesh.polygons:
            on_face[list(face.vertices)] = True
        self.inside = ~on_face
        self.assertGreater(self.inside.sum(), 50, "Tetrahedralize should add inside points")

        self.positions = np.array([v.co for v in mesh.vertices])
        self.distances = np.linalg.norm(self.positions - CENTER, axis=1)
        self.cube = cube

        self.context_override = bpy.context.copy()
        set_view3d_context_override(self.context_override)
        with bpy.context.temp_override(**self.context_override):
            bpy.ops.view3d.view_axis(type='FRONT')
            bpy.ops.view3d.view_selected()

        bpy.ops.ed.undo_push()
        bpy.ops.paint.weight_paint_toggle()

        # One throwaway dab measures the ball's size per pixel, to size the brush for a ball of
        # BALL_RADIUS. (The view matrices Python sees aren't updated in background mode.)
        self.brush_size = 100
        brush = self._brush("Paint", 'SPHERE')
        calibrate = self._group("Calibrate")
        radius = self._dab(brush, check_radius=False)
        self.cube.vertex_groups.remove(calibrate)
        self.brush_size = round(100 * BALL_RADIUS / radius)

    def _brush(self, name, falloff_shape):
        if name == "Paint" and bpy.app.version >= (5, 3, 0):
            name = "Set Weight"
        result = bpy.ops.brush.asset_activate(
            asset_library_type='ESSENTIALS',
            relative_asset_identifier='brushes/essentials_brushes-mesh_weight.blend/Brush/{}'.format(name))
        self.assertEqual({'FINISHED'}, result)
        brush = bpy.context.tool_settings.weight_paint.brush
        settings = (brush if hasattr(brush, "use_unified_size") else
                    bpy.context.tool_settings.weight_paint.unified_paint_settings)
        settings.use_unified_size = False
        settings.use_unified_strength = False
        settings.use_unified_weight = False
        brush.falloff_shape = falloff_shape
        # Volume ignores which way the points face, so this must not hide the inside.
        brush.use_frontface = True
        brush.size = self.brush_size
        brush.strength = 1.0
        brush.weight = 1.0
        return brush

    def _group(self, name, surface_weight=None):
        group = self.cube.vertex_groups.new(name=name)
        self.cube.vertex_groups.active_index = group.index
        if surface_weight is not None:
            surface = np.flatnonzero(~self.inside).tolist()
            group.add(surface, surface_weight, 'REPLACE')
        return group

    def _dab(self, brush, check_radius=True, locations=(CENTER,)):
        """One stroke with a dab at each location, in object space."""
        region = self.context_override["region"]
        stroke = [{
            "name": "dab",
            "mouse": (0.0, 0.0),
            "mouse_event": (region.width / 2, region.height / 2),
            "is_start": i == 0,
            "location": tuple(location),
            "pressure": 1.0,
            "time": 1.0 + i,
            "size": 1.0,
            "x_tilt": 0,
            "y_tilt": 0,
        } for i, location in enumerate(locations)]
        with bpy.context.temp_override(**self.context_override):
            result = bpy.ops.paint.weight_paint(stroke=stroke, override_location=False)
        self.assertEqual({'FINISHED'}, result)
        radius = brush.unprojected_size / 2.0
        if check_radius:
            self.assertAlmostEqual(radius, BALL_RADIUS, delta=0.05 * BALL_RADIUS)
        return radius

    def test_volume_paints_inside(self):
        brush = self._brush("Paint", 'VOLUME')
        group = self._group("Volume")
        radius = self._dab(brush)
        weights = get_weights(self.cube, group)
        self.assertTrue(np.isfinite(weights).all())

        near_inside = self.inside & (self.distances < 0.9 * radius)
        self.assertGreater(near_inside.sum(), 3, "Test setup: the ball should hold inside points")
        self.assertTrue((weights[near_inside] > 0.0).all(), "Inside points in the ball get weight")

        outside_ball = self.distances > radius * 1.001
        self.assertTrue((weights[outside_ball] == 0.0).all(), "Nothing outside the ball changes")

        # One dab with no accumulation paints the falloff curve: never more weight further out.
        order = np.argsort(self.distances)
        painted = order[weights[order] > 0.0]
        self.assertTrue((np.diff(weights[painted]) <= 1e-5).all(), "Weight falls off with distance")
        self.assertGreater(weights[painted[0]], 0.8, "Nearly full weight near the center")

    def test_sphere_leaves_inside(self):
        brush = self._brush("Paint", 'SPHERE')
        group = self._group("Sphere")
        radius = self._dab(brush)
        weights = get_weights(self.cube, group)
        self.assertTrue((weights[self.inside] == 0.0).all(), "Sphere can't reach the inside")
        near_surface = ~self.inside & (self.distances < 0.5 * radius)
        self.assertTrue((weights[near_surface] > 0.0).all(), "Sphere still paints the surface")

    def test_volume_average_reaches_inside(self):
        brush = self._brush("Average", 'VOLUME')
        group = self._group("Average", surface_weight=1.0)
        radius = self._dab(brush)
        weights = get_weights(self.cube, group)
        near_inside = self.inside & (self.distances < 0.5 * radius)
        self.assertGreater(near_inside.sum(), 0)
        self.assertTrue((weights[near_inside] > 0.0).all(), "Average carries weight inside")
        self.assertTrue((weights[near_inside] < 1.0).all(), "The inside's zeros count too")

    def _set_weights(self, group, weights):
        for value in np.unique(weights):
            group.add(np.flatnonzero(weights == value).tolist(), float(value), 'REPLACE')

    def test_volume_blur_evens_inside(self):
        brush = self._brush("Blur", 'VOLUME')
        group = self._group("Blur")
        rng = np.random.default_rng(7)
        before = rng.integers(0, 2, len(self.positions)).astype(float)
        self._set_weights(group, before)
        radius = self._dab(brush)
        after = get_weights(self.cube, group)
        self.assertTrue(np.isfinite(after).all())
        near_inside = self.inside & (self.distances < 0.5 * radius)
        self.assertGreater(near_inside.sum(), 0)
        self.assertLess(after[near_inside].var(), 0.7 * before[near_inside].var(),
                        "Blur evens out the inside")
        outside_ball = self.distances > radius * 1.001
        self.assertTrue((after[outside_ball] == before[outside_ball]).all())

    def _smear(self, falloff_shape):
        """Weight 1 left of the middle, 0 right of it, then a stroke to the right."""
        brush = self._brush("Smear", falloff_shape)
        group = self._group("Smear " + falloff_shape)
        before = (self.positions[:, 0] < -0.05).astype(float)
        self._set_weights(group, before)
        step = np.array((0.1, 0.0, 0.0))
        self._dab(brush, locations=[CENTER + step * i for i in range(-3, 4)])
        after = get_weights(self.cube, group)
        self.assertTrue(np.isfinite(after).all())
        return before, after

    def test_volume_smear_carries_inside(self):
        before, after = self._smear('VOLUME')
        right_inside = self.inside & (before == 0.0) & (self.distances < 0.5 * BALL_RADIUS)
        self.assertGreater(right_inside.sum(), 0)
        self.assertTrue((after[right_inside] > 0.0).any(), "Smear carries weight into the inside")

    def test_sphere_smear_leaves_inside(self):
        before, after = self._smear('SPHERE')
        self.assertTrue((after[self.inside] == before[self.inside]).all())


def main():
    argv = [sys.argv[0]]
    if '--' in sys.argv:
        argv += sys.argv[sys.argv.index('--') + 1:]
    unittest.main(argv=argv)


if __name__ == "__main__":
    main()
