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


def scatter(index, values, n):
    return np.column_stack([np.bincount(index, v, minlength=n) for v in values.T])


def component(n, a, b, seed):
    """Connected component in the brush footprint, via parallel union and path compression."""
    parent = np.arange(n)
    while True:
        u, v = parent[a], parent[b]
        if np.array_equal(u, v):
            return parent == parent[seed]
        np.minimum.at(parent, np.maximum(u, v), np.minimum(u, v))
        while not np.array_equal(parent[parent], parent):
            parent = parent[parent]


class Surface:
    def __init__(self, vertices, normals, edges, protection):
        self.xyz = vertices.copy()
        self.normals = normals
        self.protection = protection
        a, b = np.concatenate((edges, edges[:, ::-1])).T
        order = np.argsort(a, kind='stable')
        self.neighbors = b[order]
        self.starts = np.r_[0, np.cumsum(np.bincount(a, minlength=len(vertices)))]
        self.lookup = np.full(len(vertices), -1, dtype=np.int32)

    def links(self, ids):
        starts = self.starts[ids]
        counts = self.starts[ids + 1] - starts
        i = np.repeat(np.arange(len(ids)), counts)
        j = self.neighbors[np.arange(len(i)) + (starts - np.cumsum(counts) + counts)[i]]
        return i, j

    def dab(self, ids, center, normal, direction, radius, aspect, strength, mode,
            connected=True, material='Clay', seed=None):
        if not len(ids):
            return
        xyz = self.xyz[ids]
        normals = self.normals[ids]
        offset = xyz - center
        weights, side = footprint(offset, normal, direction, radius, aspect)
        weights *= (1 - self.protection[ids]) * ((normals @ normal) > .05)
        i, j = self.links(ids)
        self.lookup[ids] = np.arange(len(ids))
        local = self.lookup[j]
        root = self.lookup[seed] if seed is not None else -1
        self.lookup[ids] = -1
        if connected:
            valid = local >= 0
            root = root if root >= 0 else np.argmin(length(offset))
            weights *= component(len(ids), i[valid], local[valid], root)
        if not weights.any():
            return
        height = offset @ normal
        if mode in {'Smooth', 'Volume', 'Polish', 'Relax', 'Directional', 'Gentle'}:
            diff = self.xyz[j] - xyz[i]
            w = np.maximum(0., np.sum(normals[i] * self.normals[j], axis=1))**12
            if mode == 'Directional':
                w *= (unit(diff) @ unit(direction))**2
            mean = scatter(i, diff * w[:, None], len(ids))
            mean /= np.maximum(1e-8, np.bincount(i, w, minlength=len(ids)))[:, None]
            h = np.sum(mean * normals, axis=1)
            if mode == 'Relax':
                delta = mean - h[:, None] * normals
            else:
                if mode == 'Volume':
                    h -= np.average(h, weights=weights)
                if mode == 'Gentle':
                    h *= .25
                if mode == 'Polish':
                    h = np.clip(-height, -.08 * radius, .08 * radius)
                    weights *= np.maximum(0., normals @ normal)**12
                delta = h[:, None] * normals
            self.xyz[ids] += delta * (weights * abs(strength))[:, None]
            return
        lateral = offset - height[:, None] * normal
        across = np.cross(normal, unit(direction))
        if mode in {'Tissue', 'Compress', 'Gather', 'Fold', 'Stretch', 'Flesh Grab'}:
            if mode == 'Flesh Grab':
                push = direction
            elif mode == 'Gather':
                push = -.25 * lateral
            elif mode == 'Stretch':
                push = .25 * lateral
            elif mode == 'Fold':
                push = radius * (.15 * np.exp(-24 * side**2)[:, None] * normal
                                 - .35 * side[:, None] * across)
            elif mode == 'Compress':
                push = -.13 * radius * normal + .18 * lateral
            else:
                push = -.22 * radius * weights[:, None] * normal
            edges = (local >= 0) & (i < local)
            self.xyz[ids] = solve_patch(xyz, normals, i[edges], local[edges], weights,
                                        push * (strength * weights)[:, None], material)
            return
        if mode == 'Grab':
            delta = direction
        elif mode == 'Inflate':
            delta = normals * (.09 * radius)
        elif mode == 'Flatten':
            delta = -height[:, None] * normal
        elif mode == 'Pinch':
            delta = -.25 * lateral
        elif mode in {'Muscle', 'Fat Pad', 'Skin Tension', 'Wrinkle', 'Pores'}:
            if mode == 'Skin Tension':
                delta = lateral * .12 - height[:, None] * normals * .7
            elif mode == 'Muscle':
                delta = radius * (.15 * np.exp(-6 * side**2))[:, None] * normals
            elif mode == 'Fat Pad':
                delta = .13 * radius * normals + .08 * lateral
            elif mode == 'Wrinkle':
                line = side + .045 * np.sin(7 * (offset @ unit(direction)) / radius)
                profile = .025 * np.exp(-120 * (abs(line) - .15)**2) - .055 * np.exp(-250 * line**2)
                delta = radius * profile[:, None] * normal
            else:
                # A stable per-vertex hash avoids flickering when strokes overlap.
                noise = np.mod(np.sin((ids + 1.) * 12.9898) * 43758.5453, 1.)
                delta = -radius * .02 * np.maximum(0., noise * 10 - 9)[:, None] * normals
        elif mode in {'Chisel', 'Ribbon', 'Hair Clump', 'Hair Groove', 'Edge Define', 'Stylized Fold'}:
            if mode == 'Chisel':
                profile = -.19 * np.maximum(0., 1 - 2 * abs(side))
            elif mode == 'Ribbon':
                profile = .13 * np.clip((.55 - abs(side)) * 14, 0, 1)
            elif mode == 'Hair Clump':
                profile = .22 * np.sqrt(np.maximum(0., 1 - side**2)) - .08 * np.cos(14 * side)
            elif mode == 'Hair Groove':
                profile = -.12 * np.exp(-100 * side**2)
            elif mode == 'Edge Define':
                profile = .12 * np.maximum(0., 1 - 4 * abs(side))
            else:
                profile = .16 * np.exp(-18 * side**2) - .11 * np.exp(-40 * (abs(side) - .42)**2)
            delta = (radius * profile - height * np.sign(strength))[:, None] * normal
        elif mode == 'Crease':
            groove = np.exp(-50 * side**2)
            ridge = .26 * np.exp(-32 * (np.abs(side) - .33)**2)
            delta = radius * (.15 * (ridge - groove)[:, None] * normal - .22 * side[:, None] * across)
        elif mode == 'Clay':
            target = .18 * radius - np.sign(strength) * height
            delta = np.clip(target, 0, .12 * radius)[:, None] * normal
        else:
            raise ValueError(mode)
        self.xyz[ids] += delta * (strength * weights)[:, None]


# Edge compliance, displaced volume fraction and deformation response for a unit dab.
MATERIALS = {
    'Wax': (.12, .55, .65), 'Wet Clay': (.6, .75, .9), 'Clay': (.28, .65, .75),
    'Skin': (.07, .85, .8), 'Fat': (.45, .95, 1.), 'Muscle': (.03, .9, .55),
    'Rubber': (.02, 1., .8), 'Fabric': (.015, .05, 1.),
}


def solve_patch(xyz, normals, i, j, weights, delta, material):
    """Jacobi XPBD distance constraints with unit time step and a local volume correction."""
    compliance, volume, response = MATERIALS[material]
    n = len(xyz)
    a, b = i, j
    rest = length(xyz[a] - xyz[b])
    points = xyz + delta * response
    multipliers = np.zeros(len(a))
    degree = np.maximum(1, np.bincount(np.r_[a, b], minlength=n))
    ring = weights * (1 - weights)**2
    for _ in range(5):
        edge = points[a] - points[b]
        error = length(edge) - rest
        dl = (-error - compliance * multipliers) / (weights[a] + weights[b] + compliance)
        multipliers += dl
        impulse = unit(edge) * dl[:, None]
        correction = scatter(a, impulse, n) - scatter(b, impulse, n)
        points += correction * (weights / degree)[:, None]
        # Bound local compensation on sparse or nearly fully protected patches.
        signed = np.sum((points - xyz) * normals)
        denom = max(ring.sum(), .1 * weights.sum(), 1e-8)
        points -= (.5 * volume * signed / denom) * ring[:, None] * normals
    return points
