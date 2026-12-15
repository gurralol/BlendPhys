# SPDX-License-Identifier: GPL-2.0-or-later
"""Background timings include ray casts, PBVH updates and operator overhead, exclude display."""
import json
from pathlib import Path
import resource
import sys
import time

import bpy
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tests/python/sculpt_paint"))
from native_sculpt import activate, clay_compare, line, positions


def run(n):
    mesh, basis, _, ctx = clay_compare.setup("Clay", "flat", n)
    edit = bpy.ops.sculpt.layer_edit
    edit(action='ADD')
    for name in ("Soft Clay", "Ribbon", "Soft Tissue"):
        brush = activate(name)
        radius = .11
        spacing = .35
        count = round(1.6/(radius*spacing))+1
        line(brush, ctx, scale=radius, spacing=spacing, y=-.6)
        start = time.perf_counter()
        line(brush, ctx, scale=radius, spacing=spacing, y=.55)
        ms = 1000*(time.perf_counter()-start)
        start = time.perf_counter()
        edit(action='VISIBILITY')
        hide = 1000*(time.perf_counter()-start)
        start = time.perf_counter()
        edit(action='VISIBILITY')
        show = 1000*(time.perf_counter()-start)
        xyz = positions(mesh)
        assert np.isfinite(xyz).all() and np.max(xyz[:, 2]) > 0
        print("BENCH", json.dumps(dict(brush=name, points=n*n, samples=count, ms_per_sample=round(ms/count, 3),
                                       hide_ms=round(hide, 2), show_ms=round(show, 2),
                                       peak_MiB=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss//1024)), flush=True)
        edit(action='ADD')


for n in sys.argv[sys.argv.index('--')+1:]:
    run(int(n))

