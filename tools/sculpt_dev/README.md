# BlendPhys Native Sculpting

Launch **BlendPhys** with `~/Projects/build_blendphys/bin/blender`. The daily build includes native sculpting. The separate Sculpt Dev installation still uses an isolated profile.

## First stroke

Choose the Sculpting workspace and select a dense mesh. A low-poly cube needs subdivision before small forms can appear. Factory workspaces open with ten primary brushes. Clay starts on Soft Clay.

**Switching views.** In an existing workspace click the brush shelf icon beside the brush name in the tool header, or choose **Primary Brushes** in the shelf display settings. **Full Library** restores the ordinary catalog view, including Essentials, custom assets and all 50 originals under **Brushes → Mesh Sculpt → BlendPhys**. The view and variant choices belong to the workspace and are saved with the file.

**Picking a variant.** Select a primary, then click the current brush name in the tool header. For example, choose **Grab → Flesh Grab** to pull soft material. Switch away and click Grab again to recall Flesh Grab. The curved arrow selects the family default without erasing any settings. The magnifying glass in the shelf header searches all 50 original names. A star beside a name means the brush has unsaved edits. Save edited brushes as local assets to keep them in the file.

| Primary | Starts with | Examples |
| --- | --- | --- |
| Clay | Soft Clay | Fat Pad, Muscle, Thumb Smear |
| Clay Buildup | Clay Buildup | Crisp Strips |
| Draw | Round Draw | Fine Incision, Skin Pores, Fine Grain |
| Crease | Sculpt Crease | Wrinkle, Hair Groove, Stylized Fold, simulated Fold |
| Pinch | Pinch Edge | Edge Define |
| Grab | Form Grab | Elastic Move, Flesh Grab, Stretch |
| Inflate | Form Inflate | Use Ctrl to deflate |
| Polish | Planar Polish | Surface Flatten, Plane Scrape, Hollow Fill |
| Chisel | Chisel Cut | Soft Bevel, Hair Clump, Hair Rake, Ribbon |
| Soft Tissue | Soft Tissue | Compress, Gather, Settle, Contact |

**Shared tools.** Click Smooth to start with Edge Aware and use its menu for the other five filters. Set **Shift Smooth** in Brush Settings separately for each brush. Shift retains Blender's standard smoothing unless changed. While masking, Shift smooths mask weights. Click Mask or press M in the default keymap to toggle Soft Mask and return to your previous brush. Full Library uses the usual Essentials Mask. Ctrl inverts brushes that support it.

- **Soft Clay**, **Crisp Strips** and **Clay Buildup** shape broad forms. The ordinary brush controls for radius, strength, pressure, symmetry, masks, face sets and falloff still apply.
- **Chisel Cut**, **Ribbon**, **Hair Clump** and **Sculpt Crease** follow the stroke direction. Change width, depth, shoulder where available, heading smoothing and tilt response in Brush Settings. The moving ellipse shows working width and the cross ticks show the transverse axis. The larger falloff can still affect the surrounding surface.
- Try **Edge Aware**, **Volume Smooth** and **Directional Smooth** across a sharp ridge. **Surface Relax** redistributes points tangentially. **Planar Polish** flattens relief locally.
- **Soft Tissue** indents with a soft rim. **Flesh Grab** follows the drag. **Gather**, **Compress**, **Fold**, **Stretch** and **Settle** use temporary local XPBD constraints. **Contact** uses other selected visible mesh objects as ray targets. Select the target and then the sculpt mesh last before entering Sculpt Mode. Choose Custom for stiffness, bending and volume controls. These brushes do not advance the timeline or write a simulation cache.
- **Muscle**, **Fat Pad**, **Skin Tension**, **Wrinkle** and **Skin Pores** are detail brushes. Small pores need dense geometry. Adjust grain and seed for the pattern.

## Stroke controls

For a pressure-sensitive ribbon, turn up width pressure, depth pressure and tilt aspect in Brush Settings. Try entry and exit taper on one long stroke. Shift smoothing can temporarily switch to Edge Aware, Directional Smooth, Volume Smooth, Surface Relax, Gentle Smooth or Micro Polish. Stroke Guides draws the working tip and target depth. For relief brushes it also samples a cross-section of the dab on a flat plane. Masks, textures, existing relief and physical constraints can change the final shape.

**Shift Alt R** adds another pass along the most recent mesh form stroke. Under **Sculpt**, choose Repeat Narrow, Repeat Wide or Repeat Lightly for alternate passes. Undo removes just that pass. Keep the same view, active object and brush. Replay retains up to 4096 samples with the undo history and is unavailable after reopening a file. Replay uses the current brush settings. Narrow and wide work best on profile brushes such as Ribbon.

The new anatomy presets include Lid Fold, Cheek Plane, Hand Tendon and Palm Crease. Micro Polish smooths small bumps with boundary protection. Hair Rake builds parallel ridges. Physics brushes offer optional Self Contact, measured as a fraction of brush radius. Start with a low value and a small footprint. It uses full-resolution local collision triangles, which can be expensive.

## Sculpt layers

Press **Ctrl Shift L** or click **Layers** in the Sculpt tool header. Once a layer is active its name replaces that label. The same controls appear in Tool properties. Start with **New Layer** on a single-user mesh without shape keys. Ordinary strokes before the first layer become the rest surface.

Each percentage opens a dialog for name, group, signed influence and Replace. Enter the same group name on several layers to toggle visibility together. Negative influence reverses a relief. Replace suppresses underlying relief where the layer has offsets. Solo isolates a layer. Merge Down combines the visible result of two additive layers. Bake keeps the current visible shape and removes the stack.

A brush stroke changes the mesh directly for real-time drawing. When you change the stack, the editor captures any residual in the active layer and recomposes the visible mesh. This also preserves strokes saved before a layer change. Use a visible unlocked layer with nonzero influence for new strokes. **Use Mask** copies sculpt-mask values as coverage, **Erase Masked** attenuates offsets and **Smooth Layer** filters only the active displacement. Clear the layer mask before sculpting further. On regular meshes, **Flip X** reflects offsets using nearest rest points and is approximate on asymmetric meshes.

Multires stores highest-level tangent displacements. Use the same Multires modifier to add subdivisions with additive layers. Switch Replace layers to additive first. Grid smoothing protects shared borders. Avoid applying modifiers, changing shape keys or editing topology under a stack. On a topology mismatch, undo the edit or bake the currently visible shape.

### Copies

Use a regular single-user mesh. Copies appear beside the source without its rig or modifier stack.

- **Baked Copy** creates an independent mesh for Dyntopo. **Shape Keys** converts additive layers on a new object.
- **Voxel Copy** rebuilds the rest surface and projects offsets and masks. **Uniform Copy** creates more even triangles with feature preservation.
- **Refine Unmasked Copy** splits long edges in one pass. Curvature reduces target spacing. Masked endpoints, hidden points, open borders, seams and face set transitions are protected. Matching mirrored points share protection.
- **Show Transfer Error** loads the projection distance as a mask. A value of one corresponds to two target lengths. Check closely spaced surfaces by eye, since the nearest triangle can belong to a different sheet.

## Masks and painting

Use **Mask → Surface and Saved Masks** on a regular mesh. Generate cavity, ridge, local up, direction, thickness, selected-object proximity, density, material, face set or scalar attribute masks. Grow, shrink or feather the result. Connected and Surface Distance spread from existing masked points. Combine with Add, Subtract or Intersect. Saved masks are point attributes. They can be used again after reopening the file.

Set up the active material with the texture painting project and an active UV map. **Paint Transfer** in Sculpt Layers reads composite height into a separate layer or reads coverage, roughness or metallic into a sculpt mask. Height uses local units and respects protected points. Shared UV corners are averaged. Transfer a sculpt mask to a paint layer that has no mask, or pack signed visible relief relative to the rest mesh as a floating-point image. These are snapshots. Repeat the transfer after changing the source. Keep faces inside a single UDIM tile.

For a **combined stroke**, choose a non-fill paint layer on a regular UV mesh with no shape keys. In Sculpt Layers increase the Paint slider beside the active paint layer name. The default is zero. On release the stroke adds coverage according to displacement on the active material slot and its UDIM tiles. One undo restores both the mesh and the image alpha. This uses the layer material values and the ordinary byte coverage canvas. Hiding a sculpt layer later affects geometry only. Use **Pack Paint Images** before saving.

Bake cavity, wear, signed relief and tangent normals from Paint Transfer. Check for stale images and use Refresh to update existing references before export. Set edge padding to suit the space between UV charts.

## Gallery and verification

Open **Sculpt Gallery/index.html** to compare the character views, or **Brushes.html** to search the installed previews. Use BlendPhys to open the corresponding blend files. Select the face, fringe, cape, brooch or palm and enter Sculpt Mode to edit its layers.



Run `ninja -C ~/Projects/build_blendphys -j 10 install` from the daily checkout. Reserve `tools/sculpt_dev/build` for the separate development worktree. Run `tools/sculpt_dev/test` for the background suite. The foreground test uses `~/Projects/build_blendphys/bin/blender --factory-startup --enable-event-simulate -P tests/python/sculpt_paint/native_sculpt_ui.py`. Check the log for PASS. The dense benchmark uses `~/Projects/build_blendphys/bin/blender -b --factory-startup --python-exit-code 1 -P tools/sculpt_dev/benchmark.py -- 317 1000 2236 3162`. Large runs require substantial RAM.

The studies are adaptations of the two existing project files. Use the original **Studies** folder as input and a new folder for output with `~/Projects/build_blendphys/bin/blender -b --factory-startup --python-exit-code 1 -P tools/sculpt_dev/studies.py -- INPUT OUTPUT`. This replaces same-named study outputs in that folder.

To reproduce the gallery, run gallery.py with the native study directory and a separate output directory. Run hand.py and review.py with the gallery output directory. Pass paths after the Blender double dash. The gallery scripts write same-named outputs. Use a fresh directory for each run.

The remaining hardware check is a light-to-heavy pen stroke, a tilted stroke in both directions and a Shift smoothing stroke at normal and high UI scale. Compare pressure and tilt with a mouse control and check that lifting the pen ends the stroke cleanly.
