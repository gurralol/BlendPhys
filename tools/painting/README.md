# Stylized Painting

In Texture Paint, open the brush shelf and select **Mesh Texture Paint → Stylized Painting**.
Choose **Shape** for broad strokes, **Texture** for grain and marks, **Detail** for linework,
or **Blend** for washes and smudging.
The shelf can filter by active tool. Switch to Smear or clear **By Active Tool** to find
Textured Smudge. The same assets are available in the Image Editor in Paint mode.
Use Duplicate Asset to keep a custom version in your own asset library.

## Choosing a brush

| Task | Start with | Try next |
| --- | --- | --- |
| Block out planes | Gouache | Turn Palette Knife across the edge for angular shapes |
| Paint skin | Filbert | Build thin passes of Soft Glaze over cheeks and eyelids |
| Indicate grain | Flat Bristle | Drag Dry Brush along the fibers with a lighter color |
| Vary a smooth area | Watercolor | Add small Chalk patches where the light turns |
| Blend edges | Textured Smudge | Restore directional highlights with Oil Paint |
| Draw folds | Chisel | Add fine lines with Tapered Ink |
| Describe a bevel | Edge Highlight | Break up the shadow side with Crosshatch |
| Wear a surface | Stipple | Add isolated flecks with Speckle |

A mask controls where color lands. The color swatch still determines the pigment.
Raked tips follow a stroke, so drag them to see their shape. The small mark at the
top of each thumbnail shows the isolated tip. The curve illustrates the preset using
a synthetic pressure ramp. Smudge moves existing paint and needs a color boundary.

## Rebuilding the library

Use a factory-startup BlendPhys binary. From the repository root run

```sh
blender -b --factory-startup --python-exit-code 1 -P tools/painting/brushes.py -- /tmp/stylized.blend
```

This generates the tips, packs them into the brushes, renders swatches, writes a
standalone library and reloads it to check the data. Install the verified file as
`assets/brushes/blendphys_stylized.blend`. The catalog UUID must match the entry
in `assets/blender_assets.cats.txt`. Use the normal Blender install target to copy
both into the versioned datafiles directory. Restart Blender after replacing assets.

## Evaluation

The scripts under `tests/python/sculpt_paint/stylized` use factory settings.
Use disposable processes. Never run these scripts inside a working project.
The foreground benchmark and studies exit Blender automatically.

- Run `scenes.py` or `reference.py` with `-b --factory-startup -P SCRIPT -- NEW_DIRECTORY`.
  The former creates the geometry and three models. The latter also captures unlit and
  studio views plus the unwrapped results of Essentials strokes.
- Run `studies.py` with `--factory-startup -p 0 0 960 720 -P SCRIPT -- NEW_DIRECTORY`.
  This paints through a live viewport and saves packed copies and PNG renders.
- Run `benchmark.py` with `--factory-startup -t 4 -noaudio` and either `-b` for CPU
  measurements or `-p 0 0 960 720` for display measurements on Linux.
- Run the CTest selection in the repository painting plan after installing the assets.

## Flow and opacity

For solid-color Draw brushes, open Brush Settings → Advanced and enable
**Advanced Deposition**. Use **Texture Mask** for the tip. Choosing a gradient
or a color Texture switches back to Strength and Accumulate.

**Flow** controls the contribution per dab. **Stroke Opacity** limits how much one
continuous stroke contributes. Lifting the pen starts a new stroke. Disable
**Build Up** for an even pass. Pressure can control the flow curve and the
opacity ceiling independently. Reducing pressure preserves paint already applied.

With spaced strokes and buildup enabled, **Spacing Compensation** adjusts flow for
the distance between dabs relative to 10% of brush diameter. Turn this off for
intentional stamp patterns.

## Repeatable variation

With Advanced Deposition enabled, **Size Jitter** and **Flow Jitter** randomly
reduce each dab's diameter and paint load. A minimum of 0.8 keeps at least 80%
of the pressure-adjusted value. The pressure buttons beside the jitter sliders
reduce randomness as pen pressure increases. Try 0.25 size jitter and 0.15 flow
jitter for slight variations in a line of dabs.

For automated tests, pass an integer `stroke_seed` to `bpy.ops.paint.image_paint`.
The same samples, settings and seed reproduce the same texture coordinates, scatter
and random tip rotation. The default of -1 generates a new seed.

Under Advanced Deposition, expand **Brush Tip** for view-plane masks to follow
the stroke, smooth the angle or compress the tip with pressure and tilt. **Scatter**
places extra stamps along or across the path. **Grain** anchors procedural texture to
a moving tip, image pixels or the evaluated mesh. Object grain uses canvas coordinates
in the Image Editor. The existing Randomize Color controls support stroke-level and
dab-level HSV variation. Non-Color images keep their original data values.

On spaced strokes, speed can reduce size and flow. Taper distances are fractions
of five brush diameters. End taper waits until pen release to draw the final section.
Keep End Taper at zero for immediate feedback all the way to the cursor.

### Try a stroke before painting

In Texture Paint or the Image Editor's Paint mode, use Preview Brush beside Size
for a solid-color Draw brush. Drag inside the lower-left pad to replace its
pressure sample. Hover over the pad and press C to clear or R to restore.
Esc closes the pad. Edits to size, flow, opacity, mask angle and grain refresh
the sample. The pad is an approximation with a 42 px radius cap, one stroke,
and a flat surface. Scatter, taper, speed, color variation and surface projection
are best judged on the test meshes. Reopen after editing a mask image in place.

Run the foreground check in a disposable process with
`blender --factory-startup --enable-event-simulate -p 0 0 960 720 -P tests/python/sculpt_paint/stylized/preview.py`
and check for `PASS preview isolation`.

For advanced view-mapped masks, enable **Brush Tip → Show Tip Silhouette**
to display the positive mask inside the usual radius ring. Adjust Silhouette
Opacity separately from paint opacity. The cursor follows rake and tip compression.

## Mixing on a painted surface

Choose **Blend** and switch to Smear. Try **Soft Blender** on a hard color
boundary, **Wet Filbert** to pull color along a curve, **Loaded Bristle** to
introduce a new hue, or **Dry Scumble** for a broken top coat. The original
**Textured Smudge** still uses ordinary Smear.

In Advanced, **Mix Pigment** enables the following controls.

- **Pickup** blends a sample of the surrounding paint into the dragged pixels.
- **Persistence** keeps a fraction of the previous sample until the stroke ends.
- **Sample Radius** spreads nine sample positions over a wider area.
- **Dry Paint** replaces part of the wet mix with the selected paint color.
  At full strength the brush carries only the chosen color.
- **Smudge Grain** breaks up the mark independently of pigment pickup.

The mixer works on existing color. To fill a transparent area, start with Draw.
Non-Color images skip pigment mixing. In 2D each image tile has its own paint
load. In projected painting, near triangle boundaries the closest valid texel
in the sampling footprint is used. A triangle with no texel center in the
footprint can leave a gap. These are color mixing controls, without a drying timer.

## Material painting

On a UV-mapped mesh with an editable material, connect a Principled BSDF directly
to the main Material Output. In Material Properties → Material Painting choose a
resolution and **Set Up Material Painting**. The setup preserves incoming shader
links and creates a packed transparent coverage image. Choose a material preset
or set the layer values, then enter Texture Paint in Material mode. Click
**Select Paint Canvas** if another paint slot is active.

Use a Draw brush with alpha painting enabled. Check the result in Material Preview
or Rendered mode. The layer supplies color, roughness, metallic and signed height.
The brush writes alpha coverage, so its RGB color does not change the material.
Erase Alpha reveals the material underneath. One undo restores every channel.
Positive height raises the apparent surface and negative height recesses it.
A Bump node derives shading normals without displacing geometry.

The lock beside a channel bypasses its contribution across the layer and prevents
preset changes to that value. Unlocking restores the contribution, including
coverage painted while locked. Inspect isolates channels using a temporary unlit
output. Choose Material to return to the original shader before rendering.
Save painted images along with the blend file.

## Layers and saving

The top row is the top coat. Use + to add a transparent coat. A duplicate
gets its own coverage and mask. **Fill Layer** temporarily ignores painted
coverage. **Add Layer Mask** starts with a white mask. Switch on **Paint Mask**
and use Erase Alpha to hide parts, or Draw to restore them. Disable Paint Mask
to return to the original coverage. Exposure, saturation and roughness offset
change the layer values without overwriting the preset.

Enter the same **Group** name on multiple layers for shared visibility and
opacity. Groups pass opacity through to each member. **Clip to Layer Below**
multiplies by the lower layer's effective coverage. Return to Material inspection
before structural changes. Keep the generated node chains intact.

**Merge with Below** and **Flatten All Paint** each create four new packed
float images in the Image Editor. The maps contain only the paint contribution
as premultiplied linear values with independent channel alpha. The original
shader is excluded. Source layers remain editable. **Pack Paint Images** refreshes
the packed copies before saving and restores deleted image nodes if their
source images and processing nodes still exist. Save the blend file afterwards.

## Mesh maps

In **Mesh Maps**, select the active UV map and bake the selected material on
one evaluated object. Use tile 1001 with non-overlapping islands. **Check Mesh Maps**
compares the current geometry, shading normals, UVs and material assignments against
the bake. Generators also check before use. Rebake Lighting after changing its controls.

Curvature measures signed bending along neighboring edges. Cavity isolates concave
bends. Ambient Occlusion estimates vertex visibility with 24 rays against the same
mesh. These approximations depend on mesh density. Position and normals use object
space. Bake Object Normal and Ambient Occlusion before Lighting.

Choose a threshold and transition, then **New Masked Fill** to create an independent
layer. **Restrict Projected Painting** applies a snapshot as the scene stencil.
Use the same stencil UV map as the bake and restore the previous stencil after painting.

## Style layers

**New Style Layer** samples the composited paint below it. A fill or painted
area is required. The underlying Principled shader is not sampled. The style
takes a copy of the input alpha as its editable coverage. Refreshing recomputes
color from the lower layers while preserving this coverage.

Choose Gouache, Bristle Oil, Cel Shading, Pastel, Blue Ink or Parchment for a
quarter-size preview. The direction field follows local edges and uses Flat
Area Direction elsewhere. Edge Light and Cavity Shadow require Curvature.
Baked Light uses the Lighting map. Preview after changing settings, then use
**Refine Full Size**. Esc cancels between stages or stroke blocks. Preview
changes the displayed texture. Packed composites and **Convert Full Size to
Paint** use the last refined result. Duplicate before converting to keep an
editable style. With Paint Color Image on, RGB strokes edit the color image
directly. Turn it off to paint layer coverage.

## Tiles, materials and export

Set **UDIM Tiles** before setup. A count of one creates regular images. Larger
counts allocate consecutive equal-resolution tiles beginning at 1001. Every
coverage image and mask uses the same range. One 4K RGBA byte image takes
64 MiB per tile before undo buffers. Four float RGBA outputs at 4K need 1 GiB
per tile. Start with a low resolution and a small tile count. Mesh-map baking
and style generation are available on single-image stacks.

For projected strokes spanning materials, create a stack in each slot, select
the desired layer and target in each material, then click **Select Canvases in
All Slots**. This switches to Material mode. A projected stroke can affect
ordinary paint slots on the same object too. Undo operates on the whole stroke.

**Export** creates a fresh subdirectory and never overwrites source maps.

| Preset | Files |
| --- | --- |
| Separate Maps | color, roughness, metallic, signed height and derived normal |
| Base Color + ORM | color, normal, height and packed RGB occlusion, roughness, metallic |
| Unlit Color | color only |

Each tiled file includes its UDIM number. Exports represent paint above the
original shader. Bake arbitrary upstream shader nodes separately when needed.
ORM uses white for absent AO, 0.5 for unpainted roughness and zero for unpainted
metallic. Normals come from UV-space derivatives of painted height, with +Y
for OpenGL and -Y for DirectX. They exclude the underlying normal input.

- EXR uses 32-bit linear floats with premultiplied channel coverage. Height
  stays signed. Normal and ORM are encoded as opaque data.
- PNG uses 16-bit straight RGBA. Base color assumes linear Rec.709 primaries
  and applies the sRGB transfer curve. Data maps are linear. Decode height as
  twice the stored value minus one. Values outside the encoded range are clipped.
- **Save Material Asset** writes an editable copy into a new folder. Pack all
  referenced images first, use local dependencies and exit inspection mode.
  The asset can be appended from its blend file or placed in a Blender asset
  library. Use this BlendPhys build for stack editing.

## Maintenance and performance

Use **Check Paint Sources** to find missing or mismatched nodes and uncommitted
image changes. **Refresh Paint Nodes** updates labels, values, clip connections
and the selected canvas. Preserve the generated node chains. Individual image
nodes can be recovered while the material still owns their image references.

**Preview Cache** limits retained source composite arrays. Set it to zero to
disable reuse. Working arrays, image buffers, shader textures and undo history
are additional. Source pixels are read as whole images even when recomputing
only changed 128-pixel regions. GPU Brushwork is optional and applies to
directional marks in foreground Blender. If it is unavailable the CPU computes
the marks. Larger images can take time to prepare before Esc is handled.

## Reproducing the demos and tests

Run the following from the source checkout using your updated BlendPhys build.
The example directories must be new. Use only in disposable processes.

```sh
tests=tests/python/sculpt_paint/stylized
blender --factory-startup -p 0 0 960 720 -P "$tests/studies.py" -- /tmp/paint-studies
blender -b --factory-startup --python-exit-code 1 -P "$tests/showcase.py" -- /tmp/paint-studies /tmp/paint-showcase
ctest --test-dir ../build_blendphys -R '^bl_(texture_paint|stylized_paint|paint_stack)' --output-on-failure
```

For foreground checks, run preview.py, refine.py, panel.py and gpu_test.py
individually with `--factory-startup --enable-event-simulate -p 0 0 960 720`.
Check each log for its PASS marker and tracebacks. The GPU test needs a working
compute device. The scripted input checks use synthetic pressure and tilt.
Run stack_benchmark.py in background mode to profile the material path.
