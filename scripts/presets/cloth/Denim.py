import bpy
cloth = bpy.context.cloth
cloth.settings.density = 0.4
cloth.settings.air_damping = 1.0
cloth.settings.tension_stiffness = 40
cloth.settings.bending_stiffness = 10
cloth.collision_settings.self_friction = 60
cloth.settings.weft_stiffness = 30
cloth.settings.weft_bending = 7
cloth.settings.compression_stiffness = 25
cloth.settings.shear_stiffness = 10
cloth.settings.tension_damping = 7
cloth.settings.compression_damping = 7
cloth.settings.shear_damping = 7
cloth.settings.bending_damping = 0.5
