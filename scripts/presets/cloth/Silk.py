import bpy
cloth = bpy.context.cloth
cloth.settings.quality = 8
cloth.settings.density = 0.08
cloth.settings.air_damping = 1.0
cloth.settings.tension_stiffness = 5
cloth.settings.bending_stiffness = 0.05
cloth.collision_settings.self_friction = 20
