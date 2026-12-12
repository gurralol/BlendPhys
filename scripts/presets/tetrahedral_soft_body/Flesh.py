import bpy
modifier = next(md for md in bpy.context.object.modifiers if md.type == 'TETRAHEDRAL_SOFT_BODY')
modifier.density = 1000
modifier.edge_compliance = 0.0002
modifier.volume_compliance = 2e-05
modifier.damping = 3.0
modifier.self_friction = 50
modifier.fiber_modulus = 0
modifier.fiber_contraction = 0.0
