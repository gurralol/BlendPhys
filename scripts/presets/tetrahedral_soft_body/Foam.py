import bpy
modifier = next(md for md in bpy.context.object.modifiers if md.type == 'TETRAHEDRAL_SOFT_BODY')
modifier.density = 75
modifier.young_modulus = 35000
modifier.poisson_ratio = 0.2
modifier.damping = 6.0
modifier.self_friction = 60
modifier.fiber_modulus = 0
modifier.fiber_contraction = 0.0
