import bpy
modifier = next(md for md in bpy.context.object.modifiers if md.type == 'TETRAHEDRAL_SOFT_BODY')
modifier.density = 1060
modifier.young_modulus = 95000
modifier.poisson_ratio = 0.48
modifier.damping = 1.8
modifier.self_friction = 50
modifier.fiber_modulus = 80000
modifier.fiber_contraction = 0.25
