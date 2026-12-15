# Sculpt Dev validation · 15 December 2026

This is a development branch. The checklist tracks verified work. Some tools cover a subset of longer term goals.

## Installation

The Release build uses the pinned Linux libraries and the existing developer SDKs, with Cycles, sm_89 CUDA binaries, OptiX, XPBD CUDA and DLSS enabled. Both processes ran concurrently in background mode. Daily used ~/.config/blender/5.3/config and Sculpt Dev used the build's profile/config and profile/temp. The foreground development window loaded Soft Clay on factory startup. The old prototype was removed separately. Existing daily binaries and the original studies remain unchanged.

## Measurements

The benchmark uses a regular grid, a 0.11 radius on a four-unit surface and 43 explicit ray-cast samples per measured stroke after warmup. These are elapsed operator times per sample, and separate layer hide and show times in milliseconds. Visibility measurements include delta capture and the sculpt undo record. Timings exclude viewport display and real tablet input. Peak resident memory is process-wide. The benchmark must not be interpreted as viewport FPS.

| Points | Brush | ms/sample | Hide ms | Show ms | Peak MiB |
|---:|---|---:|---:|---:|---:|
| 100,489 | Soft Clay | 0.279 | 1.1 | 0.99 | 394 |
| 100,489 | Ribbon | 0.28 | 1.36 | 1.07 | 394 |
| 100,489 | Soft Tissue | 0.962 | 1.12 | 1.22 | 394 |
| 1,000,000 | Soft Clay | 0.437 | 14.06 | 7.48 | 1,340 |
| 1,000,000 | Ribbon | 0.441 | 10.44 | 8.0 | 1,340 |
| 1,000,000 | Soft Tissue | 6.675 | 18.42 | 14.15 | 1,340 |
| 4,999,696 | Soft Clay | 0.791 | 80.17 | 59.29 | 4,975 |
| 4,999,696 | Ribbon | 0.788 | 84.62 | 60.34 | 4,975 |
| 4,999,696 | Soft Tissue | 16.662 | 88.89 | 67.08 | 4,975 |
| 9,998,244 | Soft Clay | 0.984 | 160.9 | 124.28 | 9,580 |
| 9,998,244 | Ribbon | 0.858 | 161.12 | 131.85 | 9,580 |
| 9,998,244 | Soft Tissue | 27.413 | 172.83 | 146.2 | 9,580 |

These stress numbers come from the background run before dense connected clustering. The ten-million-point case is beyond the interactive acceptance range. It used swap on this workstation. Visibility includes residual capture, connectivity checks and undo. Normal mesh edits reuse the existing PBVH and tag changed leaves. Multires and deformed meshes can require a full refresh.

## Foreground measurements

The foreground probe sends a 30-event stroke through the window manager and records the next draw callback for the test region. It verifies the geometry changed. These measurements include event handling, picking and redraw submission. They exclude hardware input sampling, GPU completion and display scanout. They are latency samples, not sustained FPS guarantees. The wide brush run below followed the dense local constraint change.

| Points | Brush | Median ms | P95 ms | Undo ms | Redo ms |
|---:|---|---:|---:|---:|---:|
| 1,000,000 | Clay | 6.28 | 7.4 | 69.39 | 2.47 |
| 1,000,000 | Soft Clay | 2.79 | 3.34 | 58.6 | 2.34 |
| 1,000,000 | Ribbon | 6.07 | 7.05 | 55.04 | 2.37 |
| 1,000,000 | Soft Tissue | 18.22 | 25.1 | 58.1 | 2.55 |
| 4,999,696 | Clay | 10.48 | 11.35 | 400.83 | 12.48 |
| 4,999,696 | Soft Clay | 9.28 | 10.51 | 309.09 | 13.23 |
| 4,999,696 | Ribbon | 9.97 | 10.85 | 307.51 | 13.18 |
| 4,999,696 | Soft Tissue | 60.32 | 85.24 | 309.51 | 13.01 |

Legacy factory comparison used nine timed strokes per brush after warmup. Daily and Dev had matching peak height and integrated displacement on Clay, Draw and Inflate. The median time difference was under 1.2% on this fixture. The script is in legacy.py.

## Limits

- **Physical tablet verification is pending.** Scripted tilt, pressure and timing tests passed. Foreground mouse simulation at 100% and 165% UI scale exercised guides, Escape, replay, coordinated paint undo, layer visibility and Multires.
- The guide models one cross-section on a flat sampled plane. Actual masked surface displacement, texture and local physics can differ. The replay buffer is tied to a single native undo entry and a matching view.
- CPU constraints are local to the footprint. A dense patch can use a reduced surface of connected clusters. Self-contact uses full-resolution triangles. Five-million-point physics and large undo operations can exceed a frame budget.
- Mesh array payload displayed by the layer controls excludes undo storage and allocator overhead. Visibility is a discrete change. A new stack records connectivity. Older projects acquire a signature on first edit. Changes outside supported paths can still invalidate correspondence.
- Subdivision of additive Multires stacks transports each channel separately. The full-strength comparison against an independently subdivided control differed by at most 0.00035 model units on the test fixture. Transfer onto arbitrary unrelated Multires layouts is outside this workflow.
- Combined paint uses non-fill byte coverage on regular meshes and commits at stroke end. Pack dirty images before saving. UV overlap shares pixels. Guide, stroke and transfer tests do not guarantee that all user materials, rigs or meshes will behave identically.
- Sunstone and Sienna adapt the original portraits and preserve separate editable copies. Palm is a brush fixture. Visual review of individual strokes still benefits from artist feedback.

## Verified cases

- **1.4** Scripted mouse and pressure ramps produced different Ribbon strokes. The same ramp repeated within 1e-5.

- **1.5** Flat, masked, ridged, separated sheet and sphere fixtures exercised deposition, smoothing, protection and transfer.

- **1.10** Mesh and Multires monkey fixtures changed under Crease and Tissue. Dyntopo retained a finite displaced surface after returning to Mesh.

- **2.6** Halving the Ribbon replay spacing changed its integrated relief by less than ten percent.

- **3.12** Inverted Chisel Cut produced positive relief on the flat fixture.

- **3.13** Synthetic stroke events carry pressure, time and tilt. The pressure ramp changed output, with physical tilt validation still open.

- **4.2** Edge Aware softened the relief fixture with smaller normal shifts than Volume Smooth at their shipped settings.

- **4.6** Directional Smooth modified both positive and negative relief on the test ridges.

- **4.7** Planar Polish reduced the ridged fixture in the replay.

- **7.1** The mesh stack persisted with no shape keys. The first regular mesh layer captured its rest coordinates.

- **7.3** Hiding every layer restored the starting points exactly. Showing both restored the sculpted composite.

- **7.5** Successive native strokes on separate active layers survived visibility changes and reopening.

- **7.6** Duplicating and replacing preserved the shape, then negative additive influence canceled the original relief.

- **7.7** A point mask restricted relief to the right half of the grid. Clearing coverage restored both halves.

- **7.9** Merge Down preserved the visible result. Baking removed the stack and retained the composite.

- **7.10** Erase Masked removed the right half of the relief and left the left side intact.

- **7.11** Two X reflections on a symmetric UV sphere restored the original stroke within 1e-6.

- **7.12** The converted mesh had a basis and one relative key with value one. The source retained its independent stack.

- **7.14** The fast path reused the sculpt tree. Visibility on the five-million-point fixture took less than 80 ms with undo.

- **7.16** The stack test saved, reopened, merged and baked the visible composite within 1e-6.

- **8.1** The two-level Multires fixture stored tangent grid displacements. Hiding and restoring a layer matched evaluated samples within 2e-5.

- **9.4** Soft Tissue on the protected plane formed both an indentation and a raised rim.

- **9.5** Flesh Grab produced lateral motion without moving protected points.

- **9.6** Compress produced finite signed displacement and respected the protected half.

- **9.7** Gather moved points in-plane and preserved the mask.

- **9.8** Fold raised a crease while keeping the masked region fixed.

- **9.9** Stretch changed the surface tangentially and preserved the mask.

- **9.10** Settle moved the unmasked surface under the projected down direction.

- **9.11** Contact ignored the unselected target, responded to the selected target and left that target unchanged.

- **10.1** Ribbon produced matching Y-mirror passes on the grid within 2e-5.

- **11.1** Muscle changed 3,430 points on the Sienna brow stroke.

- **11.2** Fat Pad changed 2,100 points on the Sunstone cheek stroke.

- **11.4** Wrinkle produced signed relief on the masked grid and changed 911 points on Sienna.

- **12.1** Ridge and cavity masks selected separate regions on the relief fixture.

- **12.10** Combining the saved ridge mask by maximum retained the ridges. Replacing with the saved mask recovered the original values exactly.

- **13.3** The packed floating-point relief image retained a 0.1-unit test displacement.

- **13.6** The sculpt mask transferred into the active paint layer mask with expected alpha.

- **13.7** Composite paint coverage produced full sculpt protection on the test grid.

- **15.5** Legacy Clay retained its standard profile and remained available alongside the custom assets.

- **17.3** Each study has independent Original forms and Native strokes groups. Toggling the latter twice restored the saved mesh within 1e-6.

- **17.8** Sunstone reopened with three editable paint layers and Sienna with four.

- **17.9** Both study copies rendered as textured portraits and separate clay inspection images.

- **18.1** The integrated native sculpt test passed alongside the existing sculpt suite.

- **18.2** The 31-case selection passed, including texture, paint stack, remesh and eight tetrahedral soft-body cases.

- **18.6** Neither installation exposed the retired prototype in its startup scripts.

- **18.8** Logged the benchmark method, measured times, implementation limits and verification coverage.

- **3.4** Fast Ribbon samples attenuated more than the same path at 30 ms per step in test_dynamics.

- **3.5** Entry and exit taper reduced displacement at their respective ends of the same line.

- **3.6** Alternating jitter produced different geometry with heading smoothing at 0.9.

- **3.7** Simulated tilt changed orientation and reduced footprint area with tilt aspect enabled.

- **3.9** test_dynamics checked stationary taps and repeated holds.

- **3.10** Skipping the middle of a path left the central strip untouched.

- **3.11** All four Shift overrides modified relief and returned to Ribbon.

- **4.1** test_forms compared one and four weighted passes and full detail protection.

- **4.5** Surface Relax changed relief and worked as a temporary Shift brush.

- **4.8** Boundary protection left the open edge stationary. The unrestricted control moved it.

- **4.9** Edge, directional, relax and volume presets each passed the Shift replay.

- **4.10** Two independent Volume Smooth replays matched within 1e-6.

- **5.1** Soft Clay, Clay Buildup, Crisp Strips and Thumb Smear each displaced the relief fixture.

- **5.2** Round Draw and Fine Incision changed relief with peak displacement 0.262 and 0.152.

- **5.3** Changing Sculpt Crease shoulder from zero to one changed the displacement field.

- **5.5** Form Inflate displaced relief by up to 0.110 units.

- **5.6** Surface Flatten, Plane Scrape and Hollow Fill each changed the relief geometry.

- **5.8** Elastic Move and Surface Move each displaced the native replay surface.

- **8.3** Subdivided basis and per-layer grids using Multires tangent conversions. Masked composition matched a native control within 0.0002 units and full strength within 0.0005.

- **8.8** Grid transfer carried two displacement channels and a half-strength mask from level two to three.

- **9.13** Stretch differed between zero and full anisotropy on the same stroke.

- **9.14** Soft Tissue on the second Multires layer could be hidden separately after subdivision and restored after reopening.

- **10.3** Chisel Cut, Soft Bevel and Edge Define displaced relief in test_forms.

- **10.4** Hair Clump, Hair Groove and Ribbon each produced distinct peak displacement on the relief fixture.

- **10.5** Stylized Fold produced a 0.126 peak in test_forms.

- **10.7** Rake, bristle and broken footprints each reduced integrated Ribbon displacement without erasing it.

- **11.3** Skin Tension modified the relief fixture with a 0.038 peak.

- **11.5** Wrinkle branching at 0.9 differed from the unbranched control.

- **11.7** Fine Grain produced shallow measurable displacement on relief.

- **12.2** Reversing the facing vector switched the entire planar mask from one to zero.

- **12.4** A selected offset surface produced median proximity between 0.45 and 0.55.

- **12.5** test_surface checked material, four face-set points, connectivity and geodesic distance.

- **12.8** Growth expanded a seed to five points, erosion restored one and feathering softened it.

- **13.1** test_maps generated four geometry maps on the paint stack.

- **13.5** Cavity and wear were included in packed two-tile map generation.

- **13.8** Height only displaced vertices in the intended tile and material slot.

- **13.9** Padding expanded two pixels without wrapping to the opposite border.

- **13.10** Stale map export was rejected after geometry changed.

- **13.11** Refreshing kept the existing image references.

- **13.14** Four packed maps with two tiles each exported eight EXRs.

- **15.3** Three procedural tip patterns were exercised with native brush strokes.

- **1.1** SculptPaintStroke::test_start begins the native undo step. update_step dispatches symmetry and PBVH work before flush_update_step. done restores canceled tetrahedral edits, closes completed undo and refreshes the viewport. The foreground tests exercise Escape, undo and redo.

- **1.2** clay_surface.cc integrates front-facing face areas for plane height and normal with separate radii. Its angular ramp suppresses back surfaces. clay.cc applies the transformed brush on Mesh, Grids and BMesh nodes.

- **1.3** BrushSculptSettings is stored on the brush. The factory library generator copies Essentials and assigns profiles. test_library activates every added asset and checks that original Clay uses STANDARD.

- **2.3** Triangle and quad area accumulation in clay_surface.cc was exercised by native mesh, grid and BMesh strokes.

- **2.5** test_grids and test_dyntopo exercised separate grid and BMesh neighborhoods in addition to the mesh relief tests.

- **2.7** Three patterned footprints passed test_dynamics with simulated tilt and pressure.

- **2.12** Clay dispatches per-node computations with thread-local storage for each PBVH backend. Native and advanced suites passed under UBSan.

- **3.8** Ribbon replay at 0.06 and 0.12 radius spacing passed the 10% integrated variation bound.

- **4.3** Closed icosphere volume drift fell from 0.0499% to 0.000019% with correction over three passes.

- **9.2** Closed-surface fixture used a linear mask transition. All fully pinned vertices remained bitwise unchanged after three tissue passes.

- **9.3** Four local stretch and bend iterations with volume redistribution kept measured Soft Tissue volume drift at 0.033% over three passes.

- **9.15** Material output clamps each particle delta to one quarter radius per dab and rejects nonfinite lengths. Three successive tissue strokes passed the closed mesh displacement and volume bounds.

- **10.2** Planar Polish ran on the relief fixture through the sampled-plane brush path.

- **11.9** Four weighted passes with detail preservation produced a different result from four ordinary passes while fully protected boundaries remained fixed.

- **14.1** Symmetrize, destructive Multires operators, voxel replacement and Dyntopo can invalidate correspondence. Source guards plus the winding-change test prevent applying offsets to changed topology. Bake preserves current geometry.

- **14.7** Voxel copy retained the Sample attribute and sculpt stack. Temporary channel attributes are checked for collisions before projection.

- **14.10** test_topology checked the point-domain Sculpt Transfer Error metric. The largest distance was 0.0476 voxels on the sphere and the rejection threshold is two voxels.

- **14.13** test_isolation checks disconnected sheets and rejects motion on the disconnected surface.

- **2.4** Sampled planes use angular rejection and distance based smoothing. Alternating jitter and crossed and reversing Ribbon strokes passed numerical replay checks.

- **2.11** Ridge and cavity use incident edge directions against normals with valence normalization. The relief test found disjoint positive responses.

- **6.2** The active guide projects the simulated tilt into the sampled plane and orients its axes by the current heading. Hair Clump ran with guides enabled in foreground.

- **6.4** The guide draws every valid mirror pass from the primary frame. Mirrored Ribbon geometry agreed within 2e-5 and the foreground grid test ran with guides enabled.

- **6.5** Guide ring opacity uses sampled tip distances, hardness and the brush curve. This is a planar falloff preview before masking and texture factors.

- **6.9** Input is retained only with the sculpt undo step. Up to 4096 samples include local coordinates, pressure, tilt and gain. Replay passed with pen input.

- **6.10** Changing object transform or active brush canceled replay and left coordinates unchanged. The guard also compares viewport matrices and dimensions.

- **6.11** Guided and unguided Ribbon replay were bit-identical. Foreground Hair Clump canceled and undid cleanly with guides on.

- **7.2** Sorted sparse channels use block capture and changed positions are compacted into consecutive runs for undo. A two-layer 4225 point fixture used 64684 bytes of array payload.

- **7.15** The layer panel reports basis, mask and sparse channel payload in MiB. The stack test checks array lengths and payload against dense storage.

- **8.2** Level one visibility changes restored the full level three evaluated surface within 2e-5.

- **8.4** test_grid_refine switched sculpt levels from three to one and back with a layered surface.

- **8.9** After synchronizing Multires data the smoothing test checked exact equality on all four borders of every 5 by 5 grid.

- **8.10** Saved and reopened a subdivided masked stack. Foreground undo, redo and a second undo preserved all grid offsets exactly.

- **12.6** Paint coverage and sculpt masks round trip in test_masks_and_paint, with tile and slot restrictions checked by test_maps.

- **12.12** The Mask menu exposes geometric sources and saved point masks in VIEW3D_MT_surface_mask. Native mask storage, recall and deletion passed.

- **16.2** Material strokes gather vertices and faces only from nodes intersecting the brush on mesh, Multires and BMesh. Disconnected-sheet and masked strokes passed.

- **16.4** Clay uses per-thread scratch vectors and node-local arrays on the three tested backends.

- **16.5** Local material deformation updates changed PBVH bounds and tags affected nodes. The foreground cancellation and undo suite passed.

- **16.9** Repeated simulated pen strokes and repeated weighted smoothing produced the same positions within the numerical test tolerances.

- **5.4** Pinch Edge moved only the front sheet. The disconnected sheet 0.04 units behind it was unchanged.

- **5.10** Brow, cheek and smile strokes were run at portrait scale and reviewed on the Sunstone and Sienna renders.

- **9.16** Foreground Soft Tissue at one million points fell from 48.12 ms to 18.22 ms median with connected clusters. Retain the CPU solver to share native deformation, undo and mask semantics. Five million point physics remains expensive.

- **10.8** Reviewed Sunstone front with shaped fringe, stylized folds, smile creases and cheek transitions. The finish remains editable on separate objects.

- **11.6** The jittered three-dimensional pore field is anchored in object coordinates and sampled on the surface without UV seams. The temporal detail pass changed 187 points on Sienna.

- **11.8** Micro Polish moved 486 points at the palm knuckle. Its two passes use edge, volume and boundary protection.

- **11.11** Reopened both portrait projects and the seven-layer hand. The palm retained its exact saved coordinates.

- **12.7** Point attributes and vertex groups can supply simulation weights. test_thin read Stiffness weights of 0.75 on the back sheet and zero elsewhere. test_surface read Compliance.

- **14.2** Coarse Areas returned 0.5 for a grid with 0.125 edge length and 0.25 reference distance.

- **14.3** test_adaptive retained all original points and split only eligible edges inside the unprotected strip.

- **14.4** All 140 new points had mirrored counterparts and none lay on the open border.

- **14.9** Transferred two layer channels and coverage across Multires subdivision and compared with unlayered control copies. Arbitrary unrelated grid layouts remain unsupported.

- **14.11** Show Transfer Error uses the point error metric through the native mask overlay. test_adaptive read it on the new object and then toggled the layer.

- **15.2** Generated 256 square shaded previews from actual strokes. Every non-mask preview required measurable geometry movement. The mask preview reads its coverage.

- **15.7** The generator verified every asset catalog ID after library write and reload. Six presets share the existing Anatomy, Detail and Stylized categories.

- **15.8** The replay menu is limited to form brushes. The paint slider is limited to eligible mesh paint layers. Grid layers expose mask and smoothing tools without incompatible mesh-copy controls.

- **15.11** Named assets explain specific uses for palm creases, tendon, eyelid, hair and silhouette work. The native operators include descriptions for paint flow, replay and copy controls.

- **16.1** viewport.py measures simulated input injection through the next region POST_PIXEL callback on a fixed path and verifies geometry actually moved. It excludes device sampling and monitor scanout.

- **16.6** Current background peak RSS was 1340 MiB at one million points and 4975 MiB at five million. Undo records account for changed runs, recording samples and coverage bytes. Foreground redo stayed below 16 ms through five million.

- **16.8** Keep dense local solves on CPU for this release. The measured one million point target is met, and GPU readback, grid seams and determinism require separate validation before enabling an accelerator.

- **16.10** All three brush families completed 43-sample strokes on 9998244 points with finite results. Process peak reached 9580 MiB. Layer visibility exceeded 100 ms at this stress size.

- **17.2** The gallery retains original forms in the sculpt stacks, plus brows, cheeks and a hand with a separately shaped thenar mass.

- **17.4** Reopened the face studies with active paint stacks and reviewed front and three-quarter views after additional eyelid and cheek work.

- **17.5** Applied Hair Clump, Hair Groove and Hair Rake on both fringe pieces, two Stylized Fold passes on the cape and a Chisel Cut on the brooch.

- **17.6** Soft Tissue shaped the malar transition and the palm heel. Each pass changed coordinates and remained a separate layer.

- **17.7** Skin Pores, Wrinkle and Lid Fold made measurable small-scale changes on Sienna. Palm Crease and Micro Polish were checked on the hand.

- **18.3** Soft Clay and Ribbon medians were 2.79 and 6.07 ms at one million and 9.28 and 9.97 ms at five million. Soft Tissue was 18.22 ms at one million and 60.32 ms at five million. The 30 FPS physics target applies at one million.

- **18.5** Factory comparisons loaded both separate executables. Clay, Draw and Inflate had identical measured peak and volume, with respective daily versus Dev medians of 67.46 vs 66.70, 57.74 vs 57.85 and 55.48 vs 55.81 ms.

- **5.7** Form Grab translated a raised ridge sideways by more than 0.1 units while retaining its individual vertex heights within 2e-6.

- **8.7** Sculpted Wrinkle at level three and Soft Clay at level one on independent layers. Hiding the coarse pass restored the detailed surface within 3e-5. Showing it restored the shaped result.

## 20. Primary sculpt shelf · 15 December 2026

- **20.1–20.2** Verified the inventory against the 50 installed assets. Captured direct strokes on build a214063d37af and repeated them with pressure and tilt, a curved surface for grabs, a selected contact target and point weights for Soft Mask. Silhouette Grab needs a directional start on the curved surface. Every fixture produced a measurable change. The reference includes the asset file SHA-256 and per-point output for each original name.
- **20.3–20.4** The picker matched all 50 pre-change results within 1e-6 absolute and 1e-5 relative tolerance, with an unchanged library digest. The regression test also compares direct and picker activation on the same build. Reproduce the cross-build comparison with `-b --factory-startup --python-exit-code 1 -P tests/python/sculpt_paint/sculpt_families.py -- capture /tmp/reference.npz` on the reference executable and replace `capture` with `picker` on the candidate.
- **20.5–20.6** Tested all six Shift choices, mask smoothing, M toggling and previous brush restoration. Foreground input verified deferred selection after cancelling a stroke, replay, coordinated paint undo, layer visibility and Multires undo/redo. The pre-change file opened on Palm Crease in the original shelf. Enabling primary brushes retained Palm Crease. A saved local copy retained strength and Micro Polish after reload. Original library paths remain available for saved shortcuts and favorites. Individual user keymaps and favorites were not edited.
- **20.7** Daily Release passed all 33 tests in `tools/sculpt_dev/test` and seven brush asset tests. The foreground factory session started on Soft Clay. Pointer clicks selected brushes at 100% and 160% scale in a 1350 × 780 window, with ten columns and five columns respectively. Searching for Ribbon activated it. Sunstone, Sienna, the fringe pieces, cape, brooch and seven-layer palm passed through the picker with temporary output directories. Fixed an unescaped gallery link that prevented the hand fixture from importing its helpers.
- **Hardware** Pressure and tilt were simulated. Physical pen pressure, tilt, lift and Shift on a real tablet remain unverified.

Foreground event dispatch to viewport draw, in milliseconds, using `viewport.py -- 1000 2236`. Each row includes 30 movement events. The timing includes redraw and can vary with display load.

| Points | Brush | Median | 95th percentile | Redo |
| ---: | --- | ---: | ---: | ---: |
| 1,000,000 | Clay (Essentials) | 5.43 | 6.88 | 2.99 |
| 1,000,000 | Soft Clay | 4.27 | 5.26 | 3.02 |
| 1,000,000 | Ribbon | 4.67 | 7.01 | 3.90 |
| 1,000,000 | Soft Tissue | 27.11 | 39.29 | 4.67 |
| 4,999,696 | Clay (Essentials) | 11.78 | 13.38 | 23.27 |
| 4,999,696 | Soft Clay | 10.68 | 11.97 | 16.71 |
| 4,999,696 | Ribbon | 23.19 | 25.07 | 20.66 |
| 4,999,696 | Soft Tissue | 14.52 | 18.62 | 21.48 |

Median timings met the frame budgets at the target densities. Soft Tissue exceeded 33.3 ms at the 95th percentile at one million points. The faster five-million-point Soft Tissue result is a single measurement and should not be used to predict scaling. Undo at five million took 311–458 ms. Background layer visibility changes in `benchmark.py` took 9–18 ms at one million points and 53–85 ms at five million.

The separate Sculpt Dev build and daily build ran `legacy.py` with four threads. Median stroke times in milliseconds were 66.21 / 64.53 for Clay, 55.44 / 54.31 for Draw and 53.37 / 51.01 for Inflate. Integrated displacement matched for all three and peak differences were below 1e-8.

## 21. Standard sculpt library · 15 December 2026

- **21.1** Replaced the compact shelf with the native mesh sculpt shelf. The installed BlendPhys file exposes ten public brushes under one catalog, each with a different 256 × 256 shaded relief illustration. The original modes remain loadable by name. The stock Essentials file was unchanged.
- Clicked the BlendPhys tab in the daily build, selected Soft Tissue from its thumbnail and inspected the Variants menu. Verified All shows the ten tiles alongside stock brushes. The old file opened on Palm Crease and switched to Ribbon and Clay. The local-copy and reload tests passed. The preferences migration at file subversion 503.32 removes the retired BlendPhys subcategory tabs and enables the combined tab.
- The 50 stroke and mask results matched the pre-consolidation fixture within the original tolerances. The library digest changed with the new catalog and previews, so this cross-build check compared the point arrays. The regular regression suite passed 33/33. Foreground M toggle, cancellation, deferred switching, replay, coordinated paint undo, layer visibility and Multires checks passed.
