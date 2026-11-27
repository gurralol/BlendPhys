import bpy
cloth = bpy.context.cloth
cloth.settings.quality = 8
cloth.settings.density = 0.8
cloth.settings.air_damping = 1.0
cloth.settings.tension_stiffness = 80
cloth.settings.bending_stiffness = 150
cloth.collision_settings.self_friction = 50
