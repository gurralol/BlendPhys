# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

import bpy

settings = next(md for md in bpy.context.object.modifiers if md.type == 'SOFT_BODY').settings
settings.mass = 1
settings.friction = 1
settings.use_edges = True
settings.pull = 0.35
settings.push = 0.35
settings.damping = 8
settings.plastic = 0
settings.bend = 0.2
