# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

import bpy

modifier = next(md for md in bpy.context.object.modifiers if md.type == 'STRAND')
modifier.density = 0.005
modifier.radius = 0.0015
modifier.damping = 2
modifier.stretch_compliance = 0.0002
modifier.bending_compliance = 8000
modifier.use_rods = True
modifier.tip_radius_ratio = 1
modifier.root_stiffness = 1
modifier.cross_stiffness = 8
modifier.twist_compliance = 4000
modifier.clump_strength = 0
modifier.clump_size = 4
