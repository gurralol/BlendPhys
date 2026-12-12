import bpy
cloth = bpy.context.cloth
cloth.settings.density = 0.08
cloth.settings.air_damping = 1.0
cloth.settings.tension_stiffness = 5
cloth.settings.bending_stiffness = 0.05
cloth.collision_settings.self_friction = 20
cloth.settings.weft_stiffness = 4
cloth.settings.weft_bending = 0.04
cloth.settings.compression_stiffness = 2
cloth.settings.shear_stiffness = 0.6
cloth.settings.tension_damping = 3
cloth.settings.compression_damping = 3
cloth.settings.shear_damping = 3
cloth.settings.bending_damping = 0.5
