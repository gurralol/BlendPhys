#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
"""Build a separate UBSan executable using the installed Dev tree's ABI and release libraries."""
import json
from pathlib import Path
import shlex
import subprocess

root = Path(__file__).resolve().parents[2]
build = Path.home() / "Projects/build_blendphys_sculpt"
assert (build / 'bin/blender').is_file()
folder = build / 'diagnostics'
folder.mkdir(exist_ok=True)
units = [
    'mesh/sculpt_layers.cc', 'mesh/sculpt_surface_mask.cc', 'mesh/brushes/material.cc',
    'mesh/brushes/clay.cc', 'mesh/brushes/clay_surface.cc', 'mesh/sculpt.cc',
    'paint_stroke.cc', 'mesh/paint_cursor.cc', 'mesh/sculpt_undo.cc',
]
objects = []
db = json.loads((build/'compile_commands.json').read_text())
flags = ['-fsanitize=undefined', '-fno-sanitize-recover=undefined', '-fno-sanitize=vptr']
for unit in units:
    path = root / 'source/blender/editors/sculpt_paint' / unit
    entry = next(item for item in db if Path(item['file']) == path)
    cmd = shlex.split(entry['command'])
    output = folder / (path.name + '.o')
    cmd[cmd.index('-o')+1] = str(output)
    print('Instrumenting', unit, flush=True)
    subprocess.run(cmd + ['-g1', '-O1', *flags], cwd=build, check=True)
    objects.append(str(output))
link = subprocess.check_output(['ninja', '-t', 'commands', 'bin/blender'], cwd=build, text=True)
cmd = shlex.split(link.splitlines()[-1].split(' && ')[1].replace('\\$ORIGIN', '$ORIGIN'))
assert cmd[cmd.index('-o')+1] == 'bin/blender'
cmd[cmd.index('-o')+1] = 'bin/blender-ubsan'
cmd[1:1] = flags + objects
subprocess.run(cmd, cwd=build, check=True)
print('Built', build/'bin/blender-ubsan')
