import bpy
cloth = bpy.context.cloth
cloth.settings.quality = 8
cloth.settings.density = 0.4
cloth.settings.air_damping = 1.0
cloth.settings.tension_stiffness = 40
cloth.settings.bending_stiffness = 10
cloth.collision_settings.self_friction = 60
