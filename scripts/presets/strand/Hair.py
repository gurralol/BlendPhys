# SPDX-FileCopyrightText: 2026 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

import bpy

modifier = next(md for md in bpy.context.object.modifiers if md.type == 'STRAND')
modifier.density = 0.001
modifier.radius = 0.0005
modifier.damping = 5
modifier.stretch_compliance = 0.0001
modifier.bending_compliance = 100000
modifier.use_rods = True
modifier.tip_radius_ratio = 0.4
modifier.root_stiffness = 2
modifier.cross_stiffness = 1
modifier.twist_compliance = 25000
modifier.clump_strength = 0
modifier.clump_size = 4
