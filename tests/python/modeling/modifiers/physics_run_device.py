# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""Run a physics scene on a specified backend and verify the evaluated groups."""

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
    if script.endswith(("physics_rigid_body.py", "physics_rigid_constraints.py")):
        world = depsgraph.scene_eval.rigidbody_world
        # The standalone world can be allocated before its first dynamic tick.
        if world and world.active_physics_device == device:
            observed.add(device)
        return
    for group in depsgraph.scene_eval.physics_groups:
        if group.active_device != 'NONE':
            observed.add(group.active_device)


bpy.app.handlers.load_factory_startup_post.append(select_device)
bpy.app.handlers.load_post.append(select_device)
bpy.app.handlers.frame_change_post.append(record_device)
select_device()
runpy.run_path(script, run_name="__main__")
assert observed == {device}, (script, device, observed)
print("Verified live physics backend", device)
