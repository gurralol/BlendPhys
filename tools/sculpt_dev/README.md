# BlendPhys Sculpt Dev

Launch **BlendPhys Sculpt Dev** from the Linux application menu or run
`~/Projects/build_blendphys_sculpt/BlendPhys-Sculpt-Dev`. Use the launcher to keep preferences, assets, extensions, cache and temporary files separate. The daily executable stays in `~/Projects/build_blendphys/bin`. Save development work to separate files. The daily build can display the materialized mesh but has no native sculpt stack controls.

## First stroke

Start a fresh file, choose the Sculpting workspace and select a dense mesh. A low-poly cube needs subdivision before small forms can appear. Soft Clay is the factory brush. The shelf under **Brushes → Mesh Sculpt → BlendPhys** has ten catalogs and 44 assets. Search by brush name in the shelf. Existing Essentials remain available.

- **Soft Clay**, **Crisp Strips** and **Clay Buildup** shape broad forms. The ordinary brush controls for radius, strength, pressure, symmetry, masks, face sets and falloff still apply.
- **Chisel Cut**, **Ribbon**, **Hair Clump** and **Sculpt Crease** follow the stroke direction. Change width, depth, shoulder where available, heading smoothing and tilt response in Brush Settings. The moving ellipse shows working width and the cross ticks show the transverse axis. The larger falloff can still affect the surrounding surface.
- Try **Edge Aware**, **Volume Smooth** and **Directional Smooth** across a sharp ridge. **Surface Relax** redistributes points tangentially. **Planar Polish** flattens relief locally.
- **Soft Tissue** indents with a soft rim. **Flesh Grab** follows the drag. **Gather**, **Compress**, **Fold**, **Stretch** and **Settle** use temporary local XPBD constraints. **Contact** uses other selected visible mesh objects as ray targets. Select the target and then the sculpt mesh last before entering Sculpt Mode. Choose Custom for stiffness, bending and volume controls. These brushes do not advance the timeline or write a simulation cache.
- **Muscle**, **Fat Pad**, **Skin Tension**, **Wrinkle** and **Skin Pores** are detail brushes. Small pores need dense geometry. Adjust grain and seed for the pattern.

## Sculpt layers

Click **Layers** in the Sculpt tool header. Once a layer is active its name replaces that label. The same controls appear in Tool properties. Start with **New Layer** on a single-user mesh without shape keys. Ordinary strokes before the first layer become the rest surface.

Each percentage opens a dialog for name, group, signed influence and Replace. Enter the same group name on several layers to toggle visibility together. Negative influence reverses a relief. Replace suppresses underlying relief where the layer has offsets. Solo isolates a layer. Merge Down combines the visible result of two additive layers. Bake keeps the current visible shape and removes the stack.

A brush stroke changes the mesh directly for real-time drawing. When you change the stack, the editor captures any residual in the active layer and recomposes the visible mesh. This also preserves strokes saved before a layer change. Use a visible unlocked layer with nonzero influence for new strokes. On Mesh, **Use Mask** copies sculpt-mask values as coverage, **Erase Masked** attenuates offsets, and **Flip X** reflects offsets using nearest rest points. Clear the layer mask before sculpting further on it. Flip X is approximate on asymmetric meshes.

Keep topology and vertex order stable. Multires stores highest-level tangent displacements. Set up subdivisions before starting the stack. Avoid changing the subdivision count, applying modifiers, editing topology or changing shape keys underneath a stack. Ordinary voxel remeshing and Dyntopo are guarded. On Mesh, **Baked Copy** creates an independent object for Dyntopo. **Shape Keys** makes a new object with additive layers converted to relative keys. **Voxel Copy** remeshes the rest surface and reprojects offsets and masks. Check closely spaced surfaces by eye. Copies appear beside the source and do not duplicate its rig or modifier stack.

## Masks and painting

Use **Mask → Surface and Saved Masks** on a regular mesh. Generate cavity, ridge, local up, thickness, material, face set or scalar attribute masks. Combine with Add, Subtract or Intersect. Saved masks are point attributes. They can be used again after reopening the file.

Set up the active material with the texture painting project and an active UV map. **Paint Transfer** in Sculpt Layers reads composite height into a separate layer or reads coverage, roughness or metallic into a sculpt mask. Height uses local units and respects protected points. Shared UV corners are averaged. Transfer a sculpt mask to a paint layer that has no mask, or pack signed visible relief relative to the rest mesh as a floating-point image. These are snapshots. Repeat the transfer after changing the source. Keep faces inside a single UDIM tile.

## Build and verification

Run `tools/sculpt_dev/build` from the attached worktree. It reuses the daily SDKs and Linux libraries and installs into the separate build directory. Run `tools/sculpt_dev/test` for the background suite. The foreground test uses `BlendPhys-Sculpt-Dev --factory-startup --enable-event-simulate -P tests/python/sculpt_paint/native_sculpt_ui.py`. Check the log for PASS. The dense benchmark uses `BlendPhys-Sculpt-Dev -b --factory-startup --python-exit-code 1 -P tools/sculpt_dev/benchmark.py -- 317 1000 2236 3162`. Large runs require substantial RAM.

The studies are adaptations of the two existing project files. Use the original **Studies** folder as input and a new folder for output with `BlendPhys-Sculpt-Dev -b --factory-startup --python-exit-code 1 -P tools/sculpt_dev/studies.py -- INPUT OUTPUT`. This replaces same-named study outputs in that folder.

