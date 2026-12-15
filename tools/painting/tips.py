# SPDX-License-Identifier: GPL-2.0-or-later
"""Original normalized brush footprints. Generate with Blender's bundled NumPy."""
import numpy as np


def tips(n=256):
    rng = np.random.default_rng(59104)
    axis = np.linspace(-1, 1, n)
    x, y = np.meshgrid(axis, axis)

    def smooth(k):
        source = rng.normal(size=(k, k))
        knots = np.linspace(-1, 1, k)
        rows = [np.interp(axis, knots, row) for row in source]
        return np.array([np.interp(axis, knots, col) for col in np.transpose(rows)]).T

    def edge(distance, width=.026):
        return np.clip(.5-distance/width, 0, 1)

    def scatter(count, lo, hi):
        mask = np.zeros_like(x)
        for i in range(count):
            angle = rng.uniform(0, 2*np.pi)
            r = .82*np.sqrt(rng.random())
            u, v = r*np.cos(angle), r*np.sin(angle)
            radius = rng.uniform(lo, hi)
            dot = edge(np.hypot(x-u, (y-v)*rng.uniform(.8, 1.4))-radius, .012)
            mask = np.maximum(mask, dot*rng.uniform(.4, 1))
        return mask

    grain = smooth(92)
    noise = .041*smooth(12) + .019*smooth(36) + .012*grain
    lines = np.interp(y + .012*np.sin(6*x+4*y), np.linspace(-1, 1, 129), rng.random(129))
    radius = np.hypot(x, y)
    oval = np.hypot(1.6*x, y)
    fibers = edge(np.abs(x)-.27-.18*lines+noise)*edge(np.abs(y)-.81+noise)
    block = (x**4 + y**4)**.25
    return {
        'Gouache': edge(block-.74+noise, .065)*(.91+.08*grain),
        'Flat Bristle': fibers*(.32+.68*lines),
        'Dry Brush': fibers*edge(.65-lines+.12*grain, .19),
        'Filbert': edge(oval-.89+noise*.32, .19)*(.84+.16*lines),
        'Chalk': edge(radius-.79+noise, .31)*(.58+.48*grain),
        'Palette Knife': edge(np.maximum(abs(y)-.74, abs(x-.28*y)-.33+.21*y)+.29*noise),
        'Oil Paint': edge(oval-.83+noise, .09)*(.32+.45*lines+.21*smooth(9)),
        'Watercolor': edge(radius-.79+noise, .13)*(.53+.2*smooth(7)+.4*radius**6),
        'Soft Glaze': np.maximum(1-radius**2, 0)**3,
        'Chisel': edge(np.maximum(abs(x+.44*y)-.155, abs(y)-.75)),
        'Tapered Ink': edge(radius-.89, .055),
        'Edge Highlight': edge(np.hypot(.84*x, 3*y)-.69+noise, .12),
        'Crosshatch': edge(block-.77)*edge(abs(np.sin(10*(x+.48*y)))-.26, .12),
        'Stipple': scatter(93, .018, .078),
        'Speckle': scatter(37, .007, .054),
        'Soft Blender': edge(radius-.7, .55)*(.98-.15*radius),
        'Wet Filbert': edge(oval-.85+noise*.3, .15)*(.72+.28*lines),
        'Loaded Bristle': fibers*(.24+.76*lines),
        'Dry Scumble': edge(block-.74+noise, .09)*(.51+.31*grain+.2*lines),
        'Textured Smudge': edge(oval-.86+noise, .22)*(.28+.72*lines),
    }


def masks():
    for name, tip in tips().items():
        tip = np.clip(tip, 0, 1).astype(np.float32)
        assert np.isfinite(tip).all() and tip.max() > .75 and .001 < tip.mean() < .9, name
        yield name, tip


if __name__ == '__main__':
    assert len({tip.tobytes() for _, tip in masks()}) == 20
