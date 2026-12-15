# SPDX-License-Identifier: GPL-2.0-or-later
"""Build native sculpt assets and shaded previews using the installed Sculpt Dev executable."""
from pathlib import Path
import sys
import uuid

import bpy
import numpy as np
from bpy_extras.view3d_utils import location_3d_to_region_2d
from mathutils import Vector

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tests/python/sculpt_paint"))
import clay_compare

ASSETS = ROOT / "assets"
OUTPUT = ASSETS / "brushes/blendphys_sculpt.blend"
# Name, shelf, Essentials source, strength, spacing, native settings.
BRUSHES = [
    ("Soft Clay", "Clay", "Clay", .38, 4, {}),
    ("Clay Buildup", "Clay", "Clay Strips", .52, 4, {}),
    ("Crisp Strips", "Clay", "Clay Strips", .39, 3, {}),
    ("Thumb Smear", "Clay", "Clay Thumb", .42, 5, {}),
    ("Round Draw", "Form", "Draw", .35, 6, {}),
    ("Form Inflate", "Form", "Inflate/Deflate", .38, 7, {}),
    ("Surface Flatten", "Form", "Flatten/Contrast", .52, 6, {}),
    ("Plane Scrape", "Form", "Scrape/Fill", .49, 5, {}),
    ("Hollow Fill", "Form", "Fill/Deepen", .46, 6, {}),
    ("Gentle Smooth", "Smooth and Polish", "Smooth", .28, 7, dict(edge=.16)),
    ("Volume Smooth", "Smooth and Polish", "Smooth", .68, 6, dict(volume=1., edge=.16)),
    ("Edge Aware", "Smooth and Polish", "Smooth", .7, 5, dict(edge=.93)),
    ("Directional Smooth", "Smooth and Polish", "Smooth", .7, 5, dict(profile='DIRECTIONAL', edge=.24)),
    ("Surface Relax", "Smooth and Polish", "Smooth", .55, 6, dict(profile='RELAX')),
    ("Planar Polish", "Smooth and Polish", "Clay", .49, 4, dict(profile='PLANAR_POLISH', depth=.09)),
    ("Fine Incision", "Carve", "Draw Sharp", .39, 4, {}),
    ("Sculpt Crease", "Carve", "Clay", .49, 3, dict(profile='SCULPT_CREASE', width=.36, depth=.2)),
    ("Pinch Edge", "Carve", "Pinch/Magnify", .46, 6, {}),
    ("Form Grab", "Deform", "Grab", .5, 6, {}),
    ("Elastic Move", "Deform", "Elastic Grab", .56, 6, {}),
    ("Silhouette Grab", "Deform", "Grab Silhouette", .45, 6, {}),
    ("Surface Move", "Deform", "Nudge", .54, 6, {}),
    ("Soft Tissue", "Physics", "Clay", .48, 5, dict(profile='TISSUE', material='FAT', depth=.14)),
    ("Flesh Grab", "Physics", "Clay", .8, 5, dict(profile='FLESH_GRAB', material='SKIN', depth=.27)),
    ("Compress", "Physics", "Clay", .46, 5, dict(profile='COMPRESS', material='MUSCLE')),
    ("Gather", "Physics", "Clay", .5, 5, dict(profile='GATHER', material='WET_CLAY')),
    ("Fold", "Physics", "Clay", .55, 5, dict(profile='FOLD', material='FABRIC')),
    ("Stretch", "Physics", "Clay", .47, 5, dict(profile='STRETCH', material='RUBBER')),
    ("Settle", "Physics", "Clay", .4, 5, dict(profile='SETTLE', material='WAX')),
    ("Contact", "Physics", "Clay", .6, 5, dict(profile='CONTACT', material='SKIN')),
    ("Chisel Cut", "Stylized", "Clay", .62, 3, dict(profile='CHISEL', width=.65)),
    ("Soft Bevel", "Stylized", "Clay", .43, 4, dict(profile='SOFT_BEVEL', width=.84, depth=.09)),
    ("Edge Define", "Stylized", "Clay", .53, 3, dict(profile='EDGE_DEFINE', width=.34)),
    ("Hair Clump", "Stylized", "Clay", .58, 4, dict(profile='HAIR_CLUMP', width=.82, depth=.3)),
    ("Hair Groove", "Stylized", "Clay", .47, 3, dict(profile='HAIR_GROOVE', width=.4, depth=.16)),
    ("Ribbon", "Stylized", "Clay", .64, 3, dict(profile='RIBBON', width=.53, depth=.14)),
    ("Stylized Fold", "Stylized", "Clay", .56, 4, dict(profile='STYLIZED_FOLD', width=.51, shoulder=.58)),
    ("Muscle", "Anatomy", "Clay", .58, 4, dict(profile='MUSCLE', width=.8, depth=.23)),
    ("Fat Pad", "Anatomy", "Clay", .43, 4, dict(profile='FAT_PAD', width=.96, depth=.21)),
    ("Skin Tension", "Anatomy", "Clay", .42, 4, dict(profile='SKIN_TENSION', depth=.12)),
    ("Wrinkle", "Detail", "Clay", .5, 3, dict(profile='WRINKLE', width=.23, depth=.08, shoulder=.33)),
    ("Skin Pores", "Detail", "Clay", .5, 4, dict(profile='PORES', grain=.21, seed=18, depth=.045)),
    ("Fine Grain", "Detail", "Clay", .38, 4, dict(profile='PORES', grain=.13, seed=65, depth=.029)),
    ("Lid Fold", "Anatomy", "Clay", .32, 3,
     dict(profile='WRINKLE', width=.32, depth=.047, shoulder=.44, exit_taper=.8)),
    ("Palm Crease", "Anatomy", "Clay", .46, 3,
     dict(profile='WRINKLE', width=.30, depth=.095, branching=.42, shoulder=.22)),
    ("Hand Tendon", "Anatomy", "Clay", .39, 3,
     dict(profile='MUSCLE', width=.36, depth=.13, entry_taper=.9, exit_taper=1.1)),
    ("Cheek Plane", "Anatomy", "Clay", .31, 4,
     dict(profile='PLANAR_POLISH', depth=.052, position_smoothing=.3)),
    ("Micro Polish", "Detail", "Smooth", .29, 4,
     dict(smoothing_passes=2, edge=.79, volume=.93, boundary=1.)),
    ("Hair Rake", "Stylized", "Clay", .49, 3,
     dict(profile='HAIR_CLUMP', tip_pattern='RAKE', tip_grain=.61, width=.87, depth=.21)),
    ("Soft Mask", "Masks", "Mask", .51, 5, {}),
]


def configure(brush, preset):
    name, category, source, strength, spacing, settings = preset
    brush.use_unified_strength = False
    brush.strength = strength
    brush.spacing = spacing
    brush.mesh_automasking_settings.use_automasking_topology = True
    if source in {'Clay', 'Clay Strips'}:
        brush.stabilize_normal = .56
        brush.stabilize_plane = .43
        brush.clay_pressure_smoothing = .23
        brush.clay_normal_limit = 1.14
        if settings:
            brush.sculpt_settings.pressure_smoothing = .18
            brush.sculpt_settings.heading_smoothing = .17
            brush.sculpt_settings.entry_taper = .28
    if name == "Crisp Strips":
        brush.tip_roundness = .055
    if name == "Sculpt Crease":
        brush.crease_pinch_factor = .22
    if source == "Smooth":
        brush.smooth_deform_type = 'LAPLACIAN'
    for field, value in settings.items():
        setattr(brush.sculpt_settings, field, value)


def catalog(name):
    return str(uuid.uuid5(uuid.NAMESPACE_URL, "blendphys/sculpt/" + name))


def preview(preset):
    name, group, source, _, _, _ = preset
    n = 256
    shaped = source not in {'Clay', 'Clay Strips', 'Draw', 'Draw Sharp', 'Mask'} or name in {
        "Planar Polish", "Skin Tension", "Compress", "Flesh Grab", "Settle", "Stretch", "Gather"}
    surface = 'sphere' if group == 'Deform' else ('relief' if shaped or name == "Cheek Plane" else 'flat')
    mesh, xyz, brush, override = clay_compare.setup(source, surface, n)
    configure(brush, preset)
    ob = bpy.context.object
    if name == 'Contact':
        other = ob.copy()
        other.data = mesh.copy()
        bpy.context.collection.objects.link(other)
        other.location = ob.matrix_world.to_3x3() @ Vector((0, 0, -.09))
        other.select_set(True)
        bpy.context.view_layer.update()
    with bpy.context.temp_override(**override):
        view = bpy.context.region_data

        def project(p):
            return location_3d_to_region_2d(override['region'], view, ob.matrix_world @ Vector(p))

        brush.use_unified_size = False
        brush.size = round(2 * (project((.69, 0, 0)) - project((0, 0, 0))).length)
        count = 14 if group == 'Physics' else 42
        line = [(1.26*t, .46*np.sin(t * 2.45), 0.) for t in np.linspace(-1, 1, count)]
        if group == 'Deform':
            line = [(.15+.93*t,.21*t,0.) for t in np.linspace(0,1,count)]
        stroke = [dict(name="dab", mouse_event=project(p), mouse=project(p), location=p,
                       is_start=i == 0, pressure=.86, size=brush.size, time=i/120, x_tilt=0., y_tilt=0.)
                  for i, p in enumerate(line)]
        assert bpy.ops.sculpt.brush_stroke(stroke=stroke, override_location=True) == {'FINISHED'}
    result = np.empty_like(xyz)
    mesh.vertices.foreach_get("co", result.ravel())
    assert np.isfinite(result).all(), name
    if source != 'Mask':
        assert np.any(result != xyz), name
    height = result[:, :, 2].copy()
    if source == 'Mask':
        mesh.attributes[".sculpt_mask"].data.foreach_get("value", height.ravel())
        height *= .12
    dy, dx = np.gradient(height * ((n - 1) / 4))
    shade = (.67 + .43*dx - .6*dy) / np.sqrt(1 + dx*dx + dy*dy)
    if group == 'Deform':
        # Shade the displaced surface using both tangents so lateral pull is visible.
        normals = np.cross(np.gradient(result,axis=1),np.gradient(result,axis=0))
        normals /= np.maximum(np.linalg.norm(normals,axis=2,keepdims=True),1e-8)
        shade = normals @ np.array([-.62,.48,.7])
        shade += .55*np.linalg.norm(result-xyz,axis=2)
    y, x = np.mgrid[-1:1:complex(n), -1:1:complex(n)]
    shade = np.clip(shade + .22 * height, .025, 1.) * np.clip(1 - .24*(x*x+y*y), .5, 1.)
    color = {'Physics': (.45, .8, .83), 'Stylized': (.93, .64, .37), 'Anatomy': (.92, .54, .38),
             'Detail': (.89, .64, .53), 'Smooth and Polish': (.55, .72, .9)}.get(group, (.85, .79, .69))
    rgba = np.ones((n, n, 4), dtype=np.float32)
    rgba[:, :, :3] = shade[:, :, None] * np.array(color)
    print("Sculpt preview", name, float(np.max(np.abs(result - xyz))), flush=True)
    return rgba


def write():
    from bl_ui.sculpt_families import FAMILIES
    assert sorted(row[0] for row in BRUSHES) == sorted(name for group in FAMILIES.values() for name in group)
    previews = {preset[0]: preview(preset) for preset in BRUSHES}
    bpy.ops.wm.read_factory_settings(use_empty=True)
    with bpy.data.libraries.load(str(ASSETS / 'brushes/essentials_brushes-mesh_sculpt.blend'),
                                 assets_only=True) as (source, target):
        target.brushes = sorted({preset[2] for preset in BRUSHES})
    brushes = set()
    for preset in BRUSHES:
        name, category, origin = preset[:3]
        brush = bpy.data.brushes[origin].copy()
        brush.name = name
        assert brush.name == name
        configure(brush, preset)
        if not brush.asset_data:
            brush.asset_mark()
        purpose = {
            "Lid Fold": "Taper a shallow crease along the eyelid",
            "Palm Crease": "Cut branching creases into the palm",
            "Hand Tendon": "Raise a tapered tendon along the back of the hand",
            "Cheek Plane": "Flatten broad cheek transitions with a stabilized stroke",
            "Micro Polish": "Soften grain while protecting edges and open borders",
            "Hair Rake": "Build a lock of hair with parallel ridges",
            "Silhouette Grab": "Pull the outline from a grazing angle",
            "Soft Tissue": "Press into a soft surface and redistribute volume around the rim",
            "Ribbon": "Lay down a flat band aligned to the stroke direction",
            "Contact": "Conform to another selected surface within the brush",
            "Skin Pores": "Stipple deterministic pores in object space",
        }
        brush.asset_data.description = purpose.get(name, f"{category} · {name} with topology masking")
        brush.asset_data.catalog_id = catalog(category)
        brush.asset_data.tags.new("BlendPhys Sculpt")
        thumb = brush.preview_ensure()
        thumb.image_size = (256, 256)
        thumb.image_pixels_float[:] = previews[name].ravel()
        brushes.add(brush)
    bpy.data.libraries.write(str(OUTPUT), brushes, fake_user=True, compress=True)
    bpy.ops.wm.read_factory_settings(use_empty=True)
    with bpy.data.libraries.load(str(OUTPUT), assets_only=True) as (source, target):
        assert set(source.brushes) == set(previews), source.brushes
        target.brushes = source.brushes
    for brush in target.brushes:
        assert brush.preview.image_size[:] == (256, 256)
        assert brush.asset_data.catalog_id == catalog(next(row[1] for row in BRUSHES if row[0] == brush.name))


if __name__ == "__main__":
    write()
