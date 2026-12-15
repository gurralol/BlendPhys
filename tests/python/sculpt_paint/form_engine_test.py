# SPDX-License-Identifier: GPL-2.0-or-later
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "scripts/startup/bl_operators"))
import form_engine as engine


class TestForm(unittest.TestCase):
    def test_detail(self):
        for mode in ('Muscle', 'Fat Pad', 'Skin Tension', 'Wrinkle', 'Pores'):
            s = self.surface()
            before = s.xyz.copy()
            self.dab(s, mode)
            self.assertTrue(np.any(s.xyz != before), mode)
            if mode == 'Pores':
                self.assertTrue(np.all(s.xyz[:, 2] <= before[:, 2]))
                duplicate = self.surface()
                self.dab(duplicate, mode)
                np.testing.assert_array_equal(s.xyz, duplicate.xyz)

    def test_styles(self):
        for mode in ('Chisel', 'Ribbon', 'Hair Clump', 'Hair Groove', 'Edge Define', 'Stylized Fold'):
            s = self.surface()
            s.xyz[:, 2] = 0.
            self.dab(s, mode)
            self.assertEqual(s.xyz[40, 2] < 0., mode in {'Chisel', 'Hair Groove'})
            self.assertNotEqual(s.xyz[40, 2], 0.)

    def test_patch(self):
        for mode in ('Tissue', 'Compress', 'Gather', 'Fold', 'Stretch', 'Flesh Grab'):
            s = self.surface()
            s.xyz[:, 2] = 0.
            s.protection[41] = 1.
            old = s.xyz.copy()
            self.dab(s, mode)
            self.assertTrue(np.isfinite(s.xyz).all() and np.any(old != s.xyz), mode)
            np.testing.assert_array_equal(s.xyz[[0, 41]], old[[0, 41]])
            if mode == 'Tissue':
                self.assertLess(s.xyz[40, 2], 0.)
                self.assertGreater(s.xyz[:, 2].max(), 0.)

    def test_form(self):
        for mode in ('Grab', 'Inflate', 'Flatten', 'Pinch', 'Crease', 'Clay'):
            s = self.surface()
            original = s.xyz.copy()
            s.protection[41] = 1.
            self.dab(s, mode)
            self.assertTrue(np.isfinite(s.xyz).all() and np.any(s.xyz != original), mode)
            np.testing.assert_array_equal(s.xyz[[0, 41]], original[[0, 41]])
        s = self.surface()
        self.dab(s, 'Crease')
        self.assertLess(s.xyz[40, 2], .1)
        self.assertGreater(s.xyz[41, 2], 0.)

    def surface(self):
        points = np.array([[x, y, .1 if x == y == 0 else 0.] for x in range(-4, 5)
                           for y in range(-4, 5)])
        edges = np.array([(i, i + k) for i in range(81) for k in (1, 9)
                          if i + k < 81 and (k == 9 or i % 9 != 8)])
        normals = np.tile([0., 0., 1.], (81, 1))
        return engine.Surface(points, normals, edges, np.zeros(81))

    def dab(self, surface, mode, strength=.5):
        surface.dab(np.arange(81), np.zeros(3), np.array([0., 0., 1.]), np.array([1., 0., 0.]),
                    4., 1., strength, mode)

    def test_smooth(self):
        for mode in ('Smooth', 'Volume', 'Gentle', 'Polish', 'Directional'):
            s = self.surface()
            self.dab(s, mode)
            self.assertLess(s.xyz[40, 2], .1)
            if mode == 'Volume':
                self.assertAlmostEqual(s.xyz[:, 2].sum(), .1)
        s = self.surface()
        s.normals[[39, 41, 31, 49]] = [0., 1., 0.]
        self.dab(s, 'Smooth')
        self.assertEqual(s.xyz[40, 2], .1)
        np.testing.assert_array_equal(engine.component(4, np.array([1, 0]), np.array([3, 2]), 2),
                                      [True, False, True, False])

    def test_pen(self):
        for count in (3, 10, 123):
            path = np.linspace(np.zeros(4), [2., 0, 0, 1], count)
            dabs, carry = [], 0
            for a, b in zip(path, path[1:]):
                carry = yield_from(engine.samples(a, b, 1, .2, carry), dabs)
            np.testing.assert_allclose(np.array(dabs)[:, 3], np.linspace(.1, 1, 10), atol=1e-6)
        self.assertEqual(engine.dynamics(1, .5, .5, 1, 1, .2, 0, 1), (.75, 1., .75))
        f, _ = engine.footprint(np.eye(3), np.array([0, 0, 1]), np.array([1, 0, 0]), 2, .5)
        np.testing.assert_allclose(f, [.5, 0, .5])


def yield_from(iterator, values):
    while True:
        try:
            values.append(next(iterator))
        except StopIteration as stop:
            return stop.value


if __name__ == "__main__":
    unittest.main()
