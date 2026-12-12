# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

import bpy

settings = next(md for md in bpy.context.object.modifiers if md.type == 'SOFT_BODY').settings
settings.mass = 0.5
settings.friction = 0.2
settings.use_edges = True
settings.pull = 0.9
settings.push = 0.9
settings.damping = 1
settings.plastic = 0
settings.bend = 2
