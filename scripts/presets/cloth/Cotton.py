import bpy
cloth = bpy.context.cloth
cloth.settings.density = 0.15
cloth.settings.air_damping = 1.0
cloth.settings.tension_stiffness = 15
cloth.settings.bending_stiffness = 0.5
cloth.collision_settings.self_friction = 50
cloth.settings.weft_stiffness = 11
cloth.settings.weft_bending = 0.35
cloth.settings.compression_stiffness = 7
cloth.settings.shear_stiffness = 3
cloth.settings.tension_damping = 5
cloth.settings.compression_damping = 5
cloth.settings.shear_damping = 5
cloth.settings.bending_damping = 0.5
