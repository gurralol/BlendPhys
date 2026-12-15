# SPDX-License-Identifier: GPL-2.0-or-later
"""Run inside the extracted application with --background --factory-startup."""
from pathlib import Path
import tempfile

import bpy
import _cycles
import numpy as np

assert bpy.app.version == (5, 3, 1)
assert _cycles.with_dlss
assert bpy.app.build_options.cycles
root = Path(bpy.app.binary_path).resolve().parent
if bpy.app.binary_path.lower().endswith(".exe"):
    assert Path(bpy.utils.user_resource("CONFIG", create=True)).resolve().is_relative_to(root / "portable")
for name in ("blendphys_sculpt", "blendphys_stylized"):
    path = root / "5.3/datafiles/assets/brushes" / (name + ".blend")
    with bpy.data.libraries.load(str(path)) as (data, _):
        assert data.brushes, path

cube = bpy.context.active_object
for kind in ("TETRAHEDRALIZE", "TETRAHEDRAL_SOFT_BODY", "DEFORM_POINTS"):
    modifier = cube.modifiers.new(kind, kind)
    assert modifier.type == kind
    cube.modifiers.remove(modifier)
scene = bpy.context.scene
scene.render.engine = "CYCLES"
scene.cycles.device = "CPU"
scene.cycles.samples = 1
scene.cycles.use_denoising = False
scene.render.resolution_x = scene.render.resolution_y = 32
scene.render.resolution_percentage = 100
with tempfile.TemporaryDirectory() as tmp:
    scene.render.filepath = str(Path(tmp) / "cpu.png")
    assert bpy.ops.render.render(write_still=True) == {"FINISHED"}
    pixels = np.array(bpy.data.images.load(scene.render.filepath).pixels).reshape(-1, 4)
    assert np.isfinite(pixels).all() and np.ptp(pixels[:, :3]) > 0
print("BlendPhys portable smoke passed", flush=True)
