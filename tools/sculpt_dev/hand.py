# SPDX-License-Identifier: GPL-2.0-or-later
"""Build a closed hand fixture with native operators and actual sculpt dabs."""
from pathlib import Path
import sys
import bpy
import numpy as np
from mathutils import Vector

sys.path.insert(0,str(Path(__file__).parent))
from gallery import sculpt, positions


def hand():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.ed.undo_push()
    parts=[]

    def pad(p, scale, angle=0):
        bpy.ops.mesh.primitive_uv_sphere_add(segments=32,ring_count=20,location=p)
        obj = bpy.context.object
        obj.scale=scale
        obj.rotation_euler.y=angle
        bpy.ops.object.transform_apply(location=True,rotation=True,scale=True)
        parts.append(obj)

    pad((0,0,-.31),(.626,.213,.79))
    pad((.045,.025,-.97),(.415,.189,.62))
    pad((-.31,-.098,-.48),(.288,.177,.48),-.28)
    pad((.33,-.042,-.42),(.234,.158,.468),.22)
    pad((0,0,.068),(.61,.188,.35))
    for x,z,length,radius,tilt in ((-.409,.22,1.15,.146,-.113),(-.113,.29,1.255,.151,-.015),
                                    (.186,.263,1.148,.142,.08),(.45,.14,.922,.123,.179)):
        for t,span,width in ((.17,.34,1),(.545,.265,.94),(.81,.196,.86)):
            pad((x+tilt*length*t,-.045*t*t,z+length*t),(radius*width,radius*width,length*span),tilt)
    pad((-.584,-.10,-.31),(.193,.167,.417),-.77)
    pad((-.861,-.098,-.012),(.154,.141,.306),-.638)
    pad((-1.054,-.074,.243),(.137,.135,.216),-.564)
    bpy.ops.object.select_all(action='SELECT')
    bpy.context.view_layer.objects.active=parts[0]
    bpy.ops.object.join()
    obj=bpy.context.object
    obj.name="Palm"
    obj.data.remesh_voxel_size=.013
    bpy.ops.object.voxel_remesh()
    smooth=obj.modifiers.new("Blend joints",'SMOOTH')
    smooth.factor=.85
    smooth.iterations=18
    bpy.ops.object.modifier_apply(modifier=smooth.name)
    bpy.ops.object.shade_smooth()
    sculpt(obj,[
        ("Thenar mass","Fat Pad",[(-.22,-.72),(-.31,-.54),(-.38,-.31)],.22,.37),
        ("Life line","Palm Crease",[(-.44,.015),(-.212,-.226),(-.132,-.52),(-.215,-.805)],.096,.64),
        ("Distal crease","Palm Crease",[(.468,.028),(.25,-.062),(-.048,-.033),(-.28,.071)],.076,.55),
        ("Proximal crease","Palm Crease",[(-.41,-.09),(-.18,-.15),(.135,-.288),(.382,-.273)],.083,.56),
        ("Flexor","Hand Tendon",[(.025,-1.23),(-.012,-.98),(.018,-.63)],.116,.36),
        ("Heel","Soft Tissue",[(.254,-.67),(.19,-.74)],.154,.18),
        ("Knuckle","Micro Polish",[(-.175,.37),(-.09,.425)],.105,.3),
    ])
    return obj


if __name__ == '__main__':
    dest=Path(sys.argv[-1])
    obj=hand()
    expected=positions(obj.data)
    scene=bpy.context.scene
    bpy.ops.object.camera_add(location=(0,-7,0))
    camera=bpy.context.object
    camera.rotation_euler=Vector((0,1,0)).to_track_quat('-Z','Y').to_euler()
    camera.data.type='ORTHO'
    camera.data.ortho_scale=3.55
    scene.camera=camera
    scene.render.engine='BLENDER_WORKBENCH'
    scene.display.shading.light='STUDIO'
    scene.display.shading.color_type='SINGLE'
    scene.display.shading.single_color=(.66,.47,.35)
    scene.display.shading.show_cavity=True
    scene.display.shading.cavity_type='BOTH'
    scene.render.resolution_x=560
    scene.render.resolution_y=664
    scene.render.resolution_percentage=100
    scene.render.filepath=str(dest/"Palm.png")
    bpy.ops.object.select_all(action='DESELECT')
    obj.select_set(True)
    bpy.context.view_layer.objects.active=obj
    bpy.context.preferences.filepaths.save_version=0
    path=str(dest/"Palm.blend")
    bpy.ops.wm.save_as_mainfile(filepath=path,compress=True)
    bpy.ops.wm.open_mainfile(filepath=path)
    assert len(bpy.context.object.data["_bp_sculpt_layers"]["order"])==7
    np.testing.assert_array_equal(expected,positions(bpy.context.object.data))
    bpy.ops.render.render(write_still=True)
    print("Hand fixture passed",flush=True)
