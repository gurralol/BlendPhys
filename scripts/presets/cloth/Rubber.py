import bpy
cloth = bpy.context.cloth
cloth.settings.density = 1.0
cloth.settings.air_damping = 1.0
cloth.settings.tension_stiffness = 15
cloth.settings.bending_stiffness = 25
cloth.collision_settings.self_friction = 80
cloth.settings.weft_stiffness = 15
cloth.settings.weft_bending = 25
cloth.settings.compression_stiffness = 15
cloth.settings.shear_stiffness = 7.5
cloth.settings.tension_damping = 12
cloth.settings.compression_damping = 12
cloth.settings.shear_damping = 12
cloth.settings.bending_damping = 0.5
