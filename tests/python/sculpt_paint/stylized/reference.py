# SPDX-License-Identifier: GPL-2.0-or-later
"""Run in background Blender with -- <new output directory> to regenerate visual references."""
from pathlib import Path
import sys

import bpy

sys.path.insert(0, str(Path(__file__).parent))
from scenes import generate, geometry, bust, chest, satchel
from strokes import setup, paint, samples, pixels


def capture(folder):
    folder.mkdir(parents=True)
    for build, width in [(geometry, 8), (bust, 5), (chest, 4.5), (satchel, 4.3)]:
        generate(folder, build, width)
        scene = bpy.context.scene
        scene.render.resolution_percentage = 50
        scene.cycles.samples = 32
        for mode in ('studio', 'flat'):
            if mode == 'flat':
                for ob in scene.objects:
                    if ob.type != 'MESH':
                        continue
                    mat = ob.active_material
                    tree = mat.node_tree
                    node = tree.nodes.new("ShaderNodeEmission")
                    node.inputs['Color'].default_value = mat.diffuse_color
                    tree.links.new(node.outputs[0], tree.nodes['Material Output'].inputs['Surface'])
            scene.render.filepath = str(folder / (build.__name__ + '-' + mode + '.png'))
            bpy.ops.render.render(write_still=True)
    for brush in ('Paint Hard', 'Paint Soft', 'Paint Hard Pressure', 'Paint Soft Pressure', 'Paint Pixel Art',
                  'Airbrush'):
        ctx, image, transform = setup(512, False, True, 96, brush)
        original = pixels(image)
        paint(ctx, samples(transform, 'ramp', 96))
        paint(ctx, samples(transform, 'curve', 96))
        assert (pixels(image) != original).any(), brush
        image.filepath_raw = str(folder / (brush.replace(' ', '_') + '.png'))
        image.file_format = 'PNG'
        image.save()


if __name__ == '__main__':
    capture(Path(sys.argv[sys.argv.index('--')+1]).resolve())
