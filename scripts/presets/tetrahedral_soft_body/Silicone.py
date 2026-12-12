import bpy
modifier = next(md for md in bpy.context.object.modifiers if md.type == 'TETRAHEDRAL_SOFT_BODY')
modifier.density = 1100
modifier.young_modulus = 250000
modifier.poisson_ratio = 0.49
modifier.damping = 2.0
modifier.self_friction = 80
modifier.fiber_modulus = 0
modifier.fiber_contraction = 0.0
