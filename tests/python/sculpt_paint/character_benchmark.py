# SPDX-License-Identifier: GPL-2.0-or-later
"""Background benchmark. Time data publication and dependency graph updates, excluding GPU drawing."""
import statistics
import sys
import time
import bpy
import numpy as np
from bl_operators.character_form import SCULPT_OT_character_form


class Session:
    begin = SCULPT_OT_character_form.begin
    stroke = SCULPT_OT_character_form.stroke
    stamp = SCULPT_OT_character_form.stamp
    publish = SCULPT_OT_character_form.publish
    finish = SCULPT_OT_character_form.finish


bpy.ops.mesh.primitive_grid_add(x_subdivisions=513, y_subdivisions=513, size=4)
ctx = bpy.context
ctx.object.use_mesh_mirror_x = False
if "layer" in sys.argv:
    bpy.ops.sculpt.character_layer()
cfg = ctx.scene.character_form
cfg.radius = .1
for tool in ('Clay', 'Volume', 'Tissue'):
    cfg.tool = tool
    session = Session()
    session.begin(ctx)
    timing = []
    for x in np.linspace(-.75, .75, 101):
        start = time.perf_counter()
        session.stroke(np.array([x, 0., 0., 0., 0., 1., 1., 0., 0., 0.]))
        ctx.view_layer.update()
        timing.append((time.perf_counter() - start) * 1000)
    print(tool, len(ctx.object.data.vertices), "ms per event median/p95",
          round(statistics.median(timing), 2), round(np.percentile(timing, 95), 2))
    session.finish(False)
