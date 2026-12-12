import bpy
modifier = next(md for md in bpy.context.object.modifiers if md.type == 'TETRAHEDRAL_SOFT_BODY')
modifier.density = 1100
modifier.edge_compliance = 3e-06
modifier.volume_compliance = 3e-07
modifier.damping = 0.5
modifier.self_friction = 80
modifier.fiber_modulus = 0
modifier.fiber_contraction = 0.0
