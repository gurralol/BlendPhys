# SPDX-License-Identifier: GPL-2.0-or-later
"""Material paint data. Images belong to the blend file and remain directly paintable."""

import bpy
from bpy.props import (
    BoolProperty, CollectionProperty, FloatProperty, FloatVectorProperty, IntProperty,
    PointerProperty, StringProperty,
)
from bpy.types import PropertyGroup


class MaterialPaintLayer(PropertyGroup):
    uid: StringProperty(options={'HIDDEN'})
    coverage: PointerProperty(type=bpy.types.Image)
    color: FloatVectorProperty(name="Base Color", subtype='COLOR', size=3, min=0, max=1,
                               default=(.32, .12, .04))
    roughness: FloatProperty(name="Roughness", min=0, max=1, default=.6)
    metallic: FloatProperty(name="Metallic", min=0, max=1)
    height: FloatProperty(name="Height", min=-1, max=1)
    opacity: FloatProperty(name="Opacity", min=0, max=1, default=1)
    visible: BoolProperty(name="Visible", default=True)


class MaterialPaintStack(PropertyGroup):
    version: IntProperty(default=0, options={'HIDDEN'})
    resolution: IntProperty(name="Resolution", default=2048, min=32, max=8192)
    layers: CollectionProperty(type=MaterialPaintLayer)
    active_index: IntProperty(default=0, min=0)

    @property
    def active(self):
        return self.layers[self.active_index] if self.active_index < len(self.layers) else None


classes = (
    MaterialPaintLayer,
    MaterialPaintStack,
)


def register():
    bpy.types.Material.paint_stack = PointerProperty(type=MaterialPaintStack)


def unregister():
    del bpy.types.Material.paint_stack
