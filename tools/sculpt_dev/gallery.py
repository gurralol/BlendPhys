# SPDX-License-Identifier: GPL-2.0-or-later
"""Build a separate turnaround gallery from the two editable native studies."""
import sys
import math
from pathlib import Path
import bpy
import numpy as np
from mathutils import Vector, Quaternion

sys.path.insert(0,str(Path(__file__).parent))
from studies import stroke, positions, set_view3d_context_override


def select(obj):
    bpy.ops.object.select_all(action='DESELECT')
    bpy.context.view_layer.objects.active = obj
    obj.select_set(True)


def sculpt(obj, jobs, refine=0):
    select(obj)
    if refine:
        modifier = obj.modifiers.new("Study detail", 'SUBSURF') if not obj.modifiers else obj.modifiers[0]
        modifier.levels = refine
        bpy.ops.object.modifier_apply(modifier=modifier.name)
    transform = obj.matrix_world.copy()
    ctx = bpy.context.copy()
    set_view3d_context_override(ctx)
    obj.location = (0,0,0)
    obj.rotation_mode='QUATERNION'
    obj.rotation_quaternion=ctx["area"].spaces.active.region_3d.view_rotation @ Quaternion((1,0,0),-math.pi/2)
    obj.use_mesh_mirror_x=False
    bpy.context.view_layer.update()
    bpy.ops.sculpt.sculptmode_toggle()
    for name, brush, path, radius, strength in jobs:
        assert bpy.ops.sculpt.layer_edit(action='ADD', name=name) == {'FINISHED'}
        before=positions(obj.data)
        stroke(obj,brush,path,radius,strength)
        delta=np.linalg.norm(positions(obj.data)-before,axis=1)
        print(obj.name,brush,np.count_nonzero(delta),delta.max(),flush=True)
        assert np.isfinite(delta).all() and np.any(delta)
        bpy.ops.sculpt.layer_edit(action='EDIT',group="Finish")
    bpy.ops.sculpt.sculptmode_toggle()
    obj.matrix_world=transform
    bpy.context.view_layer.update()


def portrait(root,output,name):
    bpy.ops.wm.open_mainfile(filepath=str(root/(name+'.blend')))
    bpy.ops.ed.undo_push(message="Study source")
    bpy.context.preferences.filepaths.save_version=0
    face=bpy.context.object
    if name=="Sunstone":
        for part in ("Bangs","Bangs.001"):
            sculpt(bpy.data.objects[part],[
                ("Lock","Hair Clump",[(-.36,.018),(-.1,.103),(.18,.11),(.39,.025)],.116,.41),
                ("Part","Hair Groove",[(-.36,-.012),(-.14,-.07),(.17,-.07),(.38,-.105)],.073,.4),
                ("Strands","Hair Rake",[(-.29,.061),(-.02,.16),(.23,.144)],.071,.35)],4)
        sculpt(bpy.data.objects["Cape"],[
            ("Drape "+str(sign),"Stylized Fold",[(sign*x,z) for x,z in [(.22,.15),(.47,.185),(.74,.145),(.99,.06)]],.095,.4)
            for sign in (-1,1)],4)
        sculpt(bpy.data.objects["Brooch"],[
            ("Engraving","Chisel Cut",[(-.1,.095),(.015,.096),(.095,.095)],.034,.23)],4)
    else:
        sculpt(face,[("Cheek polish","Cheek Plane",[(.36,-.03),(.48,.04),(.56,.08)],.19,.25),
                     ("Outer eyelid","Lid Fold",[(.25,.25),(.37,.26),(.46,.22)],.059,.22)])
    select(face)
    scene=bpy.context.scene
    path=output/(name+'.blend')
    bpy.ops.wm.save_as_mainfile(filepath=str(path),compress=True)
    bpy.ops.wm.open_mainfile(filepath=str(path))
    scene=bpy.context.scene
    assert len(bpy.context.object.active_material.paint_stack.layers)>=3
    camera=scene.camera
    scene.render.image_settings.file_format='PNG'
    scene.cycles.samples=12
    scene.render.resolution_percentage=100
    scene.render.resolution_x=560
    scene.render.resolution_y=664
    for angle,view in [(0,'Front'),(38,'Three Quarter'),(90,'Profile')]:
        direction=Vector((math.sin(math.radians(angle)),-math.cos(math.radians(angle)),.065))
        camera.location=direction*11+Vector((0,0,-.31 if name == "Sienna" else 0))
        camera.rotation_euler=(-direction).to_track_quat('-Z','Y').to_euler()
        scene.render.filepath=str(output/(name+' '+view+'.png'))
        bpy.ops.render.render(write_still=True)


if __name__ == '__main__':
    source,dest=(Path(arg).resolve() for arg in sys.argv[-2:])
    assert source!=dest
    dest.mkdir(exist_ok=True,parents=True)
    for title in ('Sunstone','Sienna'):
        portrait(source,dest,title)
    page = "<!doctype html>\n<html lang=\"en\"><meta charset=\"utf-8\"><meta name=\"viewport\" content=\"width=device-width\">\n<title>BlendPhys · Sculpt studies</title>\n<style>\n*{box-sizing:border-box}body{background:#181b1e;color:#edf0f2;font:16px/1.5 system-ui;margin:auto;max-width:1440px;padding:4vw}\nh1{font-size:clamp(35px,5vw,68px);font-weight:550;letter-spacing:-.05em;margin:.2em 0}\nh2{font-weight:500;letter-spacing:-.03em;font-size:32px;margin:0}p,figcaption{color:#bdc6cc}\narticle{border-top:1px solid #485058;margin-top:3em;padding-top:1.6em}\nsection{display:grid;grid-template-columns:repeat(3,1fr);gap:14px}\nfigure{margin:0}img{width:100%;border-radius:8px}a{color:#91dcd0;text-underline-offset:4px}small{color:#91dcd0;letter-spacing:.13em}\n@media(max-width:720px){section{grid-template-columns:1fr}}\n</style>\n<small>BLENDPHYS / SCULPT DEV</small><h1>Character studies</h1>\n<p><a href=\"Brushes.html\">Browse the ten brushes</a> · Choose a view to inspect it at full resolution. Open the project in BlendPhys to edit individual layers.</p>\n"
    for name,caption in (
        ("Sunstone","Select either fringe piece to compare Hair Clump, Hair Groove and Hair Rake. The cape and brooch have independent layers."),
        ("Sienna","Compare the cheek, brow, lower lid and temple grain. Toggle the Finish group for the cheek plane and outer eyelid."),
        ("Palm","Seven layers isolate the thenar mass, flexor tendon, three creases, heel compression and knuckle polish.")):
        page += f'<article><h2>{name}</h2><p>{caption} <a href="{name}.blend">Open {name}.blend</a></p><section>'
        for view in (["Front","Three Quarter","Profile"] if name != "Palm" else [""]):
            file = (name+" "+view).strip()+".png"
            page += f'<figure><a href="{file}"><img src="{file}" alt="{name} {view}"></a><figcaption>{view}</figcaption></figure>'
        page += "</section></article>"
    (dest/"index.html").write_text(page,encoding="utf-8")
