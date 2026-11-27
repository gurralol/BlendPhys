import bpy
cloth = bpy.context.cloth
cloth.settings.quality = 8
cloth.settings.density = 1.0
cloth.settings.air_damping = 1.0
cloth.settings.tension_stiffness = 15
cloth.settings.bending_stiffness = 25
cloth.collision_settings.self_friction = 80
