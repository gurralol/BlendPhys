# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Run an existing physics scene on a specified backend and verify the live world host."""

import runpy
import sys

import bpy
from bpy.app.handlers import persistent

device, script = sys.argv[sys.argv.index("--") + 1:]
observed = set()


@persistent
def select_device(*_args):
    bpy.context.scene.physics_device = device


@persistent
def record_device(scene, depsgraph):
    if depsgraph is None:
        return
    for obj in scene.objects:
        evaluated = obj.evaluated_get(depsgraph)
        for md in evaluated.modifiers:
            active = getattr(md, "active_physics_device", 'NONE')
            if active != 'NONE':
                observed.add(active)


bpy.app.handlers.load_factory_startup_post.append(select_device)
bpy.app.handlers.load_post.append(select_device)
bpy.app.handlers.frame_change_post.append(record_device)
select_device()
runpy.run_path(script, run_name="__main__")
assert observed == {device}, (script, device, observed)
print("Verified live physics backend", device)
