import bpy
cloth = bpy.context.cloth
cloth.settings.density = 0.8
cloth.settings.air_damping = 1.0
cloth.settings.tension_stiffness = 80
cloth.settings.bending_stiffness = 150
cloth.collision_settings.self_friction = 50
cloth.settings.weft_stiffness = 65
cloth.settings.weft_bending = 110
cloth.settings.compression_stiffness = 55
cloth.settings.shear_stiffness = 35
cloth.settings.tension_damping = 10
cloth.settings.compression_damping = 10
cloth.settings.shear_damping = 10
cloth.settings.bending_damping = 0.5
