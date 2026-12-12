import bpy
modifier = next(md for md in bpy.context.object.modifiers if md.type == 'TETRAHEDRAL_SOFT_BODY')
modifier.density = 900
modifier.edge_compliance = 0.001
modifier.volume_compliance = 0.0001
modifier.damping = 2.0
modifier.self_friction = 50
modifier.fiber_modulus = 0
modifier.fiber_contraction = 0.0
