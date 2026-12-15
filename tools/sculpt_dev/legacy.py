# SPDX-License-Identifier: GPL-2.0-or-later
"""Compare identical factory brushes across isolated launchers. Excludes display."""
import json
from pathlib import Path
import statistics
import sys
import bpy
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/"tests/python/sculpt_paint"))
import clay_compare

for name in ("Clay","Draw","Inflate/Deflate"):
    times=[]
    for i in range(10):
        metrics,height=clay_compare.run(name,n=513,spacing=4)
        if i:
            times.append(metrics['milliseconds'])
    print("LEGACY",json.dumps(dict(brush=name,ms=statistics.median(times),peak=metrics["peak"],
                                  volume=metrics["volume"],hash=bpy.app.build_hash.decode())),flush=True)
