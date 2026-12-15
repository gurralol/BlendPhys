# SPDX-License-Identifier: GPL-2.0-or-later
"""Object-space mesh maps for a single material and the active UV tile."""

import bpy


def fragments(mesh, slots, size, tile=1001):
    """Yield texel centers, triangle indices and barycentric coordinates in bounded blocks."""
    import numpy as np
    uv = mesh.uv_layers.active
    if not uv:
        raise ValueError("The mesh needs an active UV map")
    for tri in mesh.loop_triangles:
        if tri.material_index not in slots:
            continue
        coords = np.array([uv.uv[i].vector[:] for i in tri.loops]) * size - .5
        if tile != 1001:
            coords -= np.array([(tile-1001) % 10, (tile-1001) // 10]) * size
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


def vertex_curvature(mesh):
    """Signed normal displacement averaged over normalized neighboring edge directions."""
    import numpy as np
    coords = np.array([v.co[:] for v in mesh.vertices])
    normals = np.array([v.normal[:] for v in mesh.vertices])
    pairs = np.array([e.vertices[:] for e in mesh.edges], dtype=int).reshape(-1, 2)
    a, b = pairs.T
    edge = coords[b] - coords[a]
    edge /= np.maximum(np.linalg.norm(edge, axis=1, keepdims=True), 1e-10)
    total = np.zeros(len(coords))
    np.add.at(total, a, -np.sum(edge*normals[a], axis=1))
    np.add.at(total, b, np.sum(edge*normals[b], axis=1))
    count = np.bincount(pairs.ravel(), minlength=len(coords))
    return np.clip(total / np.maximum(count, 1), -1, 1)


def vertex_ao(mesh, count=24):
    """Deterministic cosine-weighted visibility against the evaluated mesh."""
    import math
    import numpy as np
    from mathutils import Vector
    from mathutils.bvhtree import BVHTree
    coords = [v.co.copy() for v in mesh.vertices]
    bvh = BVHTree.FromPolygons(coords, [t.vertices[:] for t in mesh.loop_triangles], all_triangles=True)
    diagonal = float(np.linalg.norm(np.ptp(np.array(coords), axis=0)))
    epsilon = max(1e-7, diagonal*1e-5)
    directions = []
    for i in range(count):
        radius = math.sqrt((i+.5)/count)
        angle = i*math.pi*(3-math.sqrt(5))
        directions.append(Vector((radius*math.cos(angle), radius*math.sin(angle), math.sqrt(1-radius**2))))
    values = np.ones(len(coords))
    for vertex in mesh.vertices:
        normal = vertex.normal
        if not normal.length_squared:
            continue
        origin = vertex.co + normal*epsilon
        rotation = Vector((0, 0, 1)).rotation_difference(normal)
        hits = sum(bvh.ray_cast(origin, rotation @ ray, diagonal*.3)[0] is not None for ray in directions)
        values[vertex.index] -= hits/count
    return values


def rasterize(mesh, slots, size, mode):
    import numpy as np
    rgba = np.zeros((size, size, 4), dtype=np.float32)
    if mode in {'CURVATURE', 'CAVITY'}:
        bend = vertex_curvature(mesh)
    elif mode == 'POSITION':
        points = np.array([v.co[:] for v in mesh.vertices])
        points = (points - points.min(axis=0)) / np.maximum(np.ptp(points, axis=0), 1e-9)
    elif mode == 'AO':
        visibility = vertex_ao(mesh)
    for y, x, tri, weights in fragments(mesh, slots, size):
        if mode in {'CURVATURE', 'CAVITY'}:
            signed = weights @ bend[list(tri.vertices)]
            value = .5 + .5*signed if mode == 'CURVATURE' else np.maximum(-signed, 0)
            rgba[y, x, :3] = value[:, None]
        elif mode == 'POSITION':
            rgba[y, x, :3] = weights @ points[list(tri.vertices)]
        elif mode == 'NORMAL':
            normals = weights @ np.array([mesh.corner_normals[i].vector[:] for i in tri.loops])
            normals /= np.maximum(np.linalg.norm(normals, axis=1, keepdims=True), 1e-9)
            rgba[y, x, :3] = normals*.5 + .5
        elif mode == 'AO':
            rgba[y, x, :3] = (weights @ visibility[list(tri.vertices)])[:, None]
        else:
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


def fingerprint(mesh, slots, size):
    """Include actual geometry, UVs and shading normals, independent of object transforms."""
    from hashlib import blake2b
    import numpy as np
    digest = blake2b(digest_size=24)
    digest.update(str((size, sorted(slots))).encode())

    def add(collection, key, width, dtype=np.float32):
        data = np.empty(len(collection)*width, dtype=dtype)
        collection.foreach_get(key, data)
        digest.update(data.tobytes())

    add(mesh.vertices, "co", 3)
    add(mesh.edges, "vertices", 2, np.int32)
    add(mesh.loops, "vertex_index", 1, np.int32)
    add(mesh.polygons, "loop_start", 1, np.int32)
    add(mesh.polygons, "material_index", 1, np.int32)
    add(mesh.corner_normals, "vector", 3)
    if mesh.uv_layers.active:
        add(mesh.uv_layers.active.uv, "vector", 2)
    return digest.hexdigest()


def validate_maps(context):
    mat = context.object.active_material
    stack = mat.paint_stack
    obj = context.object.evaluated_get(context.evaluated_depsgraph_get())
    slots = {i for i, slot in enumerate(obj.material_slots) if slot.material and slot.material.original == mat}
    mesh = obj.to_mesh()
    try:
        current = fingerprint(mesh, slots, stack.resolution)
    finally:
        obj.to_mesh_clear()
    for entry in stack.maps:
        entry.stale = not entry.image or entry.signature != current


def map_values(stack, kind):
    import numpy as np
    entry = stack.maps.get(kind)
    if not entry or entry.stale or not entry.image:
        raise ValueError("Bake a current " + kind.title() + " map first")
    values = np.empty(len(entry.image.pixels), dtype=np.float32)
    entry.image.pixels.foreach_get(values)
    return values.reshape(stack.resolution, stack.resolution, 4)


def mask_values(stack):
    import numpy as np
    data = map_values(stack, stack.map_type)
    index = 'XYZ'.index(stack.map_axis) if stack.map_type in {'POSITION', 'NORMAL'} else 0
    source = data[:, :, index]
    t = np.clip((source-stack.map_threshold) / max(stack.map_width, 1e-5) + .5, 0, 1)
    mask = t*t*(3-2*t)
    return data[:, :, 3] * (1-mask if stack.map_inverse else mask)


def lighting(stack):
    """Directional diffuse and wrapped fill modulated by baked self-visibility."""
    import numpy as np
    normals = map_values(stack, 'NORMAL')
    ao = map_values(stack, 'AO')
    direction = np.array(stack.light_direction)
    magnitude = np.linalg.norm(direction)
    if magnitude < 1e-6:
        raise ValueError("Choose a nonzero light direction")
    facing = (2*normals[:, :, :3]-1) @ (direction / magnitude)
    diffuse = np.clip((facing + stack.light_wrap)/(1 + stack.light_wrap), 0, 1)
    shade = (stack.light_fill + (1-stack.light_fill)*diffuse)*ao[:, :, 0]
    result = np.zeros_like(normals)
    result[:, :, :3] = shade[:, :, None]
    result[:, :, 3] = normals[:, :, 3]
    return result


def pad_sculpt_map(rgba, pixels):
    """Extend colors without wrapping opposite image boundaries or blending across islands."""
    import numpy as np
    valid = rgba[:, :, 3] > 0
    for _ in range(pixels):
        if valid.all():
            break
        expanded = valid.copy()
        for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            dst = np.s_[max(dy, 0):valid.shape[0]+min(dy, 0), max(dx, 0):valid.shape[1]+min(dx, 0)]
            src = np.s_[max(-dy, 0):valid.shape[0]-max(dy, 0), max(-dx, 0):valid.shape[1]-max(dx, 0)]
            take = valid[src] & ~expanded[dst]
            rgba[dst][take] = rgba[src][take]
            expanded[dst][take] = True
        valid = expanded


def sculpt_signature(mesh, slots, stack):
    from hashlib import blake2b
    import numpy as np
    sig = blake2b(digest_size=24)
    sig.update(fingerprint(mesh, slots, stack.resolution).encode())
    sig.update(str((stack.tile_count, stack.normal_convention, stack.sculpt_padding)).encode())
    sig.update(np.asarray(mesh.get("_bp_sculpt_layers", {}).get("basis", ()), dtype=np.float32).tobytes())
    return sig.hexdigest()


def sculpt_field(mesh, stack, mode):
    """Sample current normals in the MikkTSpace frame of the rest mesh."""
    import numpy as np
    if mode in {'CAVITY', 'WEAR'}:
        bend = vertex_curvature(mesh)
        return np.clip(bend * (-12 if mode == 'CAVITY' else 12), 0, 1)[:, None]
    layers = mesh.get("_bp_sculpt_layers", {})
    if layers.get("grid_area") or len(layers.get("basis", ())) != 3*len(mesh.vertices):
        raise ValueError("Requires a matching Mesh sculpt stack")
    basis = np.asarray(layers["basis"], dtype=np.float32).reshape(-1, 3)
    if mode == 'RELIEF':
        xyz = np.empty_like(basis)
        normals = np.empty_like(xyz)
        mesh.vertices.foreach_get("co", xyz.ravel())
        mesh.vertices.foreach_get("normal", normals.ravel())
        return np.sum((xyz-basis)*normals, axis=1, keepdims=True)
    rest = mesh.copy()
    try:
        rest.vertices.foreach_set("co", basis.ravel())
        rest.update()
        rest.calc_tangents(uvmap=mesh.uv_layers.active.name)
        def vectors(collection, prop):
            data = np.empty((len(collection), 3), np.float32)
            collection.foreach_get(prop, data.ravel())
            return data
        current = vectors(mesh.corner_normals, "vector")
        frame = [vectors(rest.loops, field) for field in ("tangent", "bitangent", "normal")]
        result = np.stack([np.sum(current * axis, axis=1) for axis in frame], axis=1)
        if stack.normal_convention == 'DIRECTX':
            result[:, 1] *= -1
        return result
    finally:
        bpy.data.meshes.remove(rest)


def sculpt_bake(mesh, slots, stack, mode):
    import numpy as np
    from .paint_stack import new_canvas, tile_buffer, tile_numbers
    values = sculpt_field(mesh, stack, mode)
    n = stack.resolution
    key = "Sculpt " + mode.title()
    entry = stack.sculpt_maps.get(key)
    image = entry.image if entry else None
    if image and (image.size[0] != n or len(image.tiles) != stack.tile_count):
        raise ValueError("Resolution or tile count changed. Restore the original paint stack layout")
    # Keep one tile in memory. An invalid refresh must never be marked as current.
    if entry:
        entry.stale = True
    if not image:
        image = new_canvas(stack, stack.id_data.name + " " + key, floating=True)
    covered = False
    for number in tile_numbers(stack):
        rgba = np.zeros((n, n, 4), np.float32)
        for y, x, tri, weights in fragments(mesh, slots, n, tile=number):
            samples = weights @ values[list(tri.loops if mode == 'TANGENT' else tri.vertices)]
            if mode == 'TANGENT':
                samples /= np.maximum(np.linalg.norm(samples, axis=1, keepdims=True), 1e-8)
                samples = samples * .5 + .5
            rgba[y, x, :3] = samples
            rgba[y, x, 3] = 1
            covered = True
        pad_sculpt_map(rgba, stack.sculpt_padding)
        tile_buffer(image, number).pixels.foreach_set(rgba.ravel())
    if not covered:
        if not entry:
            bpy.data.images.remove(image)
        raise ValueError("No UV area for this material in the paint tiles")
    image.update()
    image.pack()
    if not entry:
        entry = stack.sculpt_maps.add()
        entry.name = key
    entry.image = image
    entry.signature = sculpt_signature(mesh, slots, stack)
    entry.stale = False
    return image


def sculpt_refresh(mesh, slots, stack, refresh):
    signature = sculpt_signature(mesh, slots, stack)
    stale = []
    for entry in stack.sculpt_maps:
        entry.stale = not entry.image or entry.signature != signature
        if entry.stale:
            stale.append(entry.name.removeprefix("Sculpt ").upper())
    if refresh:
        for mode in stale:
            sculpt_bake(mesh, slots, stack, mode)
    return len(stale)
