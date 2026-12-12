# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

import bpy

modifier = next(md for md in bpy.context.object.modifiers if md.type == 'STRAND')
modifier.density = 0.01
modifier.radius = 0.002
modifier.damping = 0.5
modifier.stretch_compliance = 0.0001
modifier.bending_compliance = 1000
modifier.use_rods = False
modifier.tip_radius_ratio = 1
modifier.root_stiffness = 1
modifier.cross_stiffness = 1
modifier.twist_compliance = 1000
modifier.clump_strength = 0
modifier.clump_size = 4
