# SPDX-License-Identifier: GPL-2.0-or-later
"""Render a consistent curved swatch and isolated tip from each source mask."""
import numpy as np


def thumbnail(brush, mask):
    y, x = np.mgrid[:256, :256]
    rng = np.random.default_rng(42)
    coverage = np.zeros(x.shape)
    slot = brush.mask_texture_slot
    dep = brush.texture_paint_settings

    def stamp(cx, cy, radius, angle, pressure):
        u, v = (x-cx)/radius, (y-cy)/radius
        a = u*np.cos(angle) + v*np.sin(angle)
        b = v*np.cos(angle) - u*np.sin(angle)
        i = np.clip(np.rint((a+1)*127.5).astype(int), 0, 255)
        j = np.clip(np.rint((b+1)*127.5).astype(int), 0, 255)
        dab = mask[j, i]*(a*a+b*b <= 1)*pressure
        if dep.use_deposition:
            if dep.use_build_up:
                coverage[:] += (dep.opacity-coverage)*dab
            else:
                np.maximum(coverage, dep.opacity*dab, out=coverage)
        elif brush.use_accumulate:
            coverage[:] += (1-coverage)*dab
        else:
            np.maximum(coverage, dab, out=coverage)

    # A sweeping S with pressure rising through the curve and a tapered tail.
    t = np.linspace(0, 1, 512)
    xs = 34 + 184*t
    ys = 64 + 106*t + 39*np.sin(t*np.pi*2)
    distance = 0
    for i, f in enumerate(t):
        dx, dy = xs[i]-xs[max(0, i-1)], ys[i]-ys[max(0, i-1)]
        distance -= np.hypot(dx, dy)
        if distance > 0:
            continue
        pressure = .15 + .85*np.sin(np.pi*f)**.65
        radius = np.clip(brush.size, 14, 42)*(pressure if brush.use_pressure_size else 1)
        angle = np.arctan2(dy, dx) if slot.use_rake else 0
        if slot.use_random:
            angle += rng.uniform(-.5, .5)*slot.random_angle
        offset = brush.jitter*radius*rng.uniform(-1, 1, 2)
        if dep.use_deposition:
            amount = dep.flow*(pressure if dep.use_flow_pressure else 1)
            if dep.use_spacing_compensation and i:
                amount = 1-(1-amount)**(brush.spacing/10)
        else:
            amount = brush.strength*(pressure if brush.use_pressure_strength else 1)
        stamp(xs[i]+offset[0], ys[i]+offset[1], radius, angle, amount)
        distance = max(1, radius*brush.spacing/50)
    stamp(49, 201, 39, 0, 1)
    rgba = np.ones((256, 256, 4), dtype=np.float32)
    paper = np.array([.095, .125, .17])
    pigment = np.array([.99, .70, .38]) if brush.image_brush_type == 'SMEAR' else np.array([.49, .88, .91])
    rgba[:, :, :3] = paper + coverage[:, :, None]*(pigment-paper)
    return rgba
