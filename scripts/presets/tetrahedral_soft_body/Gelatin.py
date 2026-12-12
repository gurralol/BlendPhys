import bpy
modifier = next(md for md in bpy.context.object.modifiers if md.type == 'TETRAHEDRAL_SOFT_BODY')
modifier.density = 1000
modifier.young_modulus = 3000
modifier.poisson_ratio = 0.49
modifier.damping = 1.0
modifier.self_friction = 45
modifier.fiber_modulus = 0
modifier.fiber_contraction = 0.0
