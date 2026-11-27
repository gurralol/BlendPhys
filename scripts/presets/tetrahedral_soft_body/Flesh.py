import bpy
modifier = next(md for md in bpy.context.object.modifiers if md.type == 'TETRAHEDRAL_SOFT_BODY')
modifier.density = 1000
modifier.edge_compliance = 0.0002
modifier.volume_compliance = 2e-05
modifier.damping = 1.5
modifier.self_friction = 50
