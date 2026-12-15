# SPDX-License-Identifier: GPL-2.0-or-later
"""Validate the installed library and publish its embedded thumbnails as an offline guide."""
import base64
import html
from pathlib import Path
import sys
import tempfile
import bpy
import numpy as np

sys.path.insert(0,str(Path(__file__).parent))
from brushes import BRUSHES, catalog, clay_compare
from native_sculpt import activate
from bl_ui.sculpt_families import PRIMARY

folder=Path(sys.argv[-1])
page="""<!doctype html><html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width">
<title>BlendPhys · Brush library</title>
<style>body{background:#181b1e;color:#edf0f2;font:16px/1.5 system-ui;margin:auto;max-width:1260px;padding:4vw}
section{display:grid;grid-template-columns:repeat(auto-fill,minmax(168px,1fr));gap:16px}
h1{font-size:clamp(35px,5vw,62px);font-weight:550;letter-spacing:-.05em;margin:.2em 0}
h2{font-weight:500;margin:2em 0 .7em;border-bottom:1px solid #485058;padding-bottom:.4em}
img{width:100%;border-radius:8px}a,small{color:#91dcd0}figure{margin:0}p{color:#bdc6cc}
input{width:min(360px,90%);padding:12px;border:1px solid #556168;border-radius:8px;background:#22282c;color:white;font:inherit}
</style><a href="index.html">Character studies</a><h1>Brush library</h1>
<p>Find these ten thumbnails in the BlendPhys catalog in Sculpt Mode. Open Variants for additional stroke profiles.</p>
<input type="search" aria-label="Filter brushes" placeholder="Search brushes or groups" oninput="filter(this.value)">
<script>function filter(term){for(let group of document.querySelectorAll('article')){
let visible=false;for(let item of group.querySelectorAll('figure')){
item.hidden=!(group.querySelector('h2').textContent+' '+item.textContent).toLowerCase().includes(term.toLowerCase());visible ||= !item.hidden}
group.hidden=!visible}}</script>"""

clay_compare.setup("Clay","flat",33)
seen=set()
groups={}
with tempfile.TemporaryDirectory() as tmp:
    presets = {row[0]: row for row in BRUSHES}
    group = "BlendPhys"
    for name, variants in PRIMARY.items():
        _, _, source, strength, spacing, settings = presets[variants[0]]
        brush=activate(name)
        assert brush.asset_data.catalog_id==catalog(group)
        assert brush.mesh_automasking_settings.use_automasking_topology
        assert abs(brush.strength-strength)<1e-5 and brush.spacing==spacing
        for key,value in settings.items():
            actual=getattr(brush.sculpt_settings,key)
            assert actual==value if isinstance(value,str) else abs(actual-value)<1e-5, (name,key,actual,value)
        assert name not in seen and brush.asset_data.description
        seen.add(name)
        pixels=np.array(brush.preview.image_pixels_float[:],np.float32)
        assert np.isfinite(pixels).all() and pixels.std()>.01 and pixels[3::4].min()>.99
        image=bpy.data.images.new("Preview",256,256,alpha=True)
        image.pixels.foreach_set(pixels)
        image.filepath_raw=str(Path(tmp)/'tip.png')
        image.file_format='PNG'
        image.save()
        png=base64.b64encode(Path(image.filepath_raw).read_bytes()).decode()
        bpy.data.images.remove(image)
        groups.setdefault(group,[]).append(f'<figure><img alt="{html.escape(name)}" src="data:image/png;base64,{png}"><figcaption>{html.escape(name)}<br><small>Strength {strength:.2f} · Spacing {spacing}%</small></figcaption></figure>')
for group,items in groups.items():
    page+=f'<article><h2>{html.escape(group)}</h2><section>{"".join(items)}</section></article>'
assert seen == set(PRIMARY)
(folder/'Brushes.html').write_text(page,encoding='utf-8')
print("Library review passed",len(seen),len(groups),flush=True)
