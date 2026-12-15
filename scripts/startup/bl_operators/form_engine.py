# SPDX-License-Identifier: GPL-2.0-or-later
"""Local sculpt operations in object coordinates. No Blender state is retained here."""

import numpy as np


def length(v):
    return np.linalg.norm(v, axis=-1)


def unit(v):
    return v / np.maximum(length(v)[..., None], 1e-12)


def samples(start, end, radius, spacing, carry):
    """Emit evenly spaced samples including interpolated pen data across event boundaries."""
    distance = length(end[:3] - start[:3])
    step = radius * spacing
    if distance > 0:
        for d in np.arange(step - carry, distance + 1e-10, step):
            yield start + (end - start) * (d / distance)
    return (carry + distance + 1e-10) % step


def dynamics(pressure, previous, smoothing, distance, radius, taper, size_power, force_power):
    p = pressure if previous is None else previous + (pressure - previous) * (1 - smoothing)
    fade = min(1., (distance / radius + .05) / taper) if taper else 1.
    return p, radius * (.15 + .85 * p ** size_power), fade * p ** force_power


def footprint(offset, normal, direction, radius, aspect):
    along = unit(direction - normal * np.dot(direction, normal))
    cross = np.cross(normal, along)
    sideways = offset @ cross
    r = np.sqrt(np.maximum(0., np.sum(offset**2, axis=1) + (aspect**-2 - 1.) * sideways**2)) / radius
    t = np.clip(1 - r, 0, 1)
    return t * t * (3 - 2 * t), sideways / radius
