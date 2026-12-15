# SPDX-License-Identifier: GPL-2.0-or-later
"""Material ownership, save/reload and paint stack regression checks."""
from pathlib import Path
import tempfile

import bpy


def ownership():
    first = bpy.data.materials.new("First")
    first.use_fake_user = True
    second = bpy.data.materials.new("Second")
    second.use_fake_user = True
    stack = first.paint_stack
    assert stack.active is None
    item = stack.layers.add()
    item.uid = 'test'
    item.name = "Leather"
    item.roughness = .4
    item.coverage = bpy.data.images.new("Coverage", 64, 64)
    item.coverage.colorspace_settings.name = 'Non-Color'
    item.coverage.pixels[0] = 1.0
    item.coverage.update()
    item.coverage.pack()
    assert second.paint_stack.active is None
    with tempfile.TemporaryDirectory() as folder:
        path = str(Path(folder) / "stack.blend")
        bpy.ops.wm.save_as_mainfile(filepath=path)
        bpy.ops.wm.open_mainfile(filepath=path)
        loaded = bpy.data.materials["First"].paint_stack.active
        assert loaded.name == "Leather" and loaded.uid == "test"
        assert abs(loaded.roughness - .4) < 1e-6
        assert loaded.coverage.packed_file and loaded.coverage.size[:] == (64, 64)
        assert loaded.coverage.pixels[0] == 1
        assert bpy.data.materials["Second"].paint_stack.active is None


def setup():
    mat = bpy.context.object.active_material
    tree = mat.node_tree
    shader = tree.nodes.get("Principled BSDF")
    tex = tree.nodes.new("ShaderNodeRGB")
    tree.links.new(tex.outputs[0], shader.inputs["Base Color"])
    mat.paint_stack.resolution = 64
    assert bpy.ops.material.paint_stack_setup() == {'FINISHED'}
    assert not bpy.ops.material.paint_stack_setup.poll()
    assert mat.paint_stack.active.coverage.packed_file
    assert tree.nodes.active.image == mat.paint_stack.active.coverage
    assert shader.inputs["Base Color"].links[0].from_node == tex
    tree.nodes.active = tex
    assert bpy.ops.material.paint_stack_select() == {'FINISHED'}
    assert tree.nodes.active.image == mat.paint_stack.active.coverage


if __name__ == '__main__':
    ownership()
    setup()
