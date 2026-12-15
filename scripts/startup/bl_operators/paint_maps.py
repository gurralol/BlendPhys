# SPDX-License-Identifier: GPL-2.0-or-later
"""Object-space mesh maps for a single material and the active UV tile."""

import bpy


def fragments(mesh, slots, size):
    """Yield texel centers, triangle indices and barycentric coordinates in bounded blocks."""
    import numpy as np
    uv = mesh.uv_layers.active
    if not uv:
        raise ValueError("The mesh needs an active UV map")
    for tri in mesh.loop_triangles:
        if tri.material_index not in slots:
            continue
        coords = np.array([uv.uv[i].vector[:] for i in tri.loops]) * size - .5
        a, b, c = coords
        u, v = b - a, c - a
        det = u[0]*v[1] - u[1]*v[0]
        if abs(det) < 1e-10:
            continue
        x0, y0 = np.maximum(0, np.ceil(coords.min(axis=0)).astype(int))
        x1, y1 = np.minimum(size, np.floor(coords.max(axis=0)).astype(int)+1)
        if x1 <= x0 or y1 <= y0:
            continue
        for row in range(y0, y1, 64):
            y, x = np.mgrid[row:min(row+64, y1), x0:x1]
            dx, dy = x-a[0], y-a[1]
            w1 = (dx*v[1] - dy*v[0])/det
            w2 = (dy*u[0] - dx*u[1])/det
            w0 = 1 - w1 - w2
            inside = np.minimum(np.minimum(w0, w1), w2) >= -1e-7
            if inside.any():
                yield y[inside], x[inside], tri, np.stack((w0[inside], w1[inside], w2[inside]), axis=1)


def rasterize(mesh, slots, size, mode):
    import numpy as np
    rgba = np.zeros((size, size, 4), dtype=np.float32)
    for y, x, tri, weights in fragments(mesh, slots, size):
        rgba[y, x, :3] = 1
        rgba[y, x, 3] = 1
    if not rgba[:, :, 3].any():
        raise ValueError("No UV area for this material in tile 1001")
    return rgba


def packed_map(name, rgba):
    height, width = rgba.shape[:2]
    image = bpy.data.images.new(name, width, height, alpha=True, float_buffer=True)
    image.colorspace_settings.name = 'Non-Color'
    image.pixels.foreach_set(rgba.ravel())
    image.update()
    image.pack()
    return image
