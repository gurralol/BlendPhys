# SPDX-License-Identifier: GPL-2.0-or-later
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "scripts/startup/bl_operators"))
import form_engine as engine


class TestForm(unittest.TestCase):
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
