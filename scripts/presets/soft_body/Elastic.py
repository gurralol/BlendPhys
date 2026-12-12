# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

import bpy

settings = next(md for md in bpy.context.object.modifiers if md.type == 'SOFT_BODY').settings
settings.mass = 1
settings.friction = 0.5
settings.use_edges = True
settings.pull = 0.8
settings.push = 0.8
settings.damping = 4
settings.plastic = 0
settings.bend = 1.5
