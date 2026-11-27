import bpy
cloth = bpy.context.cloth
cloth.settings.quality = 8
cloth.settings.density = 0.15
cloth.settings.air_damping = 1.0
cloth.settings.tension_stiffness = 15
cloth.settings.bending_stiffness = 0.5
cloth.collision_settings.self_friction = 50
