import bpy
modifier = next(md for md in bpy.context.object.modifiers if md.type == 'TETRAHEDRAL_SOFT_BODY')
modifier.density = 1060
modifier.edge_compliance = 5e-05
modifier.volume_compliance = 5e-06
modifier.damping = 1.0
modifier.self_friction = 50
