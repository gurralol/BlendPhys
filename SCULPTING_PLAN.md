# BlendPhys native sculpting

Continue on `blendphys` in the daily build. One tested commit per numbered step, prefix Sculpting: and the number. Tick only verified steps. Never push or promote automatically. Python is for UI, assets and tests. Geometry work belongs in native Sculpt Mode. Preserve existing Essentials, paint and physics behavior.

Targets are 60 FPS for normal brushes through 1M points and 30 FPS at 5M, 30 FPS for local physics at 1M. Measure end-to-end including picking and redraw. Target <8 ms preview and <100 ms layer visibility and redo, <5% legacy regression, <10% sampling variation and <2% closed-mesh volume drift. Fully protected points and disconnected test surfaces must remain fixed. Check undo, cancellation, reload, symmetry, masks, real and simulated tablets separately.

Use an optional independent sparse sculpt stack in rest space with signed influence and replace coverage. Store Multires detail in grid frames. Preserve layered sources when switching to Dyntopo or remeshing. Physics edits retain shape on release without touching timeline caches. Verify stylized and realistic adult character projects with editable paint and actual native strokes before release.

## 0. Isolation

- [x] 0.1 Retire prototype from both installations
- [x] 0.2 Verify existing studies and painting data
- [x] 0.3 Attach dedicated worktree and configure separate Ninja tree
- [x] 0.4 Build Release with CUDA, XPBD, OptiX, Cycles and DLSS
- [x] 0.5 Reuse pinned SDKs and Linux libraries
- [x] 0.6 Isolate user resources and temp files
- [x] 0.7 Brand launcher, icon and title
- [x] 0.8 Run both installations concurrently
- [x] 0.9 Automate build and regression runs

## 1. Baseline

- [x] 1.1 Audit stroke dispatch, PBVH and undo
- [x] 1.2 Audit Clay sampling
- [x] 1.3 Audit paint settings and assets
- [x] 1.4 Replay mouse and pen
- [x] 1.5 Surface fixtures
- [x] 1.6 Anatomical fixtures
- [x] 1.7 100K through 10M vertex sweeps
- [x] 1.8 Capture displacement, volume, roughness and silhouette
- [x] 1.9 Measure latency, redraw, memory and undo
- [x] 1.10 Mesh, grids and BMesh references

## 2. Native engine

- [x] 2.1 Versioned BrushSculptSettings DNA and RNA
- [x] 2.2 Extend stroke cache
- [x] 2.3 Area sampling
- [x] 2.4 Stable surface frames
- [x] 2.5 Backend neighborhoods
- [x] 2.6 Distance deposition
- [x] 2.7 Tip footprints and alpha
- [x] 2.8 Connected influence and angle
- [x] 2.9 Masks, clipping and face sets
- [x] 2.10 Independent symmetry frames
- [x] 2.11 Curvature statistics
- [x] 2.12 Parallel node processing
- [x] 2.13 Geometry regression tests

## 3. Dynamics

- [x] 3.1 Independent pressure curves
- [x] 3.2 Pressure and position stabilization
- [x] 3.3 Distance and tilt resampling
- [x] 3.4 Velocity
- [x] 3.5 Entry and exit taper
- [x] 3.6 Heading smoothing
- [x] 3.7 Tilt and aspect
- [x] 3.8 Spacing compensation
- [x] 3.9 First dab and holds
- [x] 3.10 Ray discontinuities
- [x] 3.11 Shift smoothing presets
- [x] 3.12 Ctrl inversion
- [x] 3.13 Synthetic tablet tests

## 4. Refinement

- [x] 4.1 Weighted filters
- [x] 4.2 Edge retention
- [x] 4.3 Volume correction
- [x] 4.4 Multiscale filtering
- [x] 4.5 Relax
- [x] 4.6 Directional smooth
- [x] 4.7 Plane polish
- [x] 4.8 Boundary controls
- [x] 4.9 Shift presets
- [x] 4.10 Measure repeatability

## 5. Core

- [x] 5.1 Clay family
- [x] 5.2 Draw and Draw Sharp
- [x] 5.3 Crease shoulders
- [x] 5.4 Topology-aware Pinch
- [x] 5.5 Inflate
- [x] 5.6 Flatten Scrape Fill
- [x] 5.7 Grab detail transport
- [x] 5.8 Elastic and surface move
- [x] 5.9 Crossing and reversal tests
- [x] 5.10 Character tuning

## 6. Feedback

- [x] 6.1 Tip outline
- [x] 6.2 Tilt and direction
- [x] 6.3 Plane
- [x] 6.4 Mirror tips
- [x] 6.5 Influence overlay
- [x] 6.6 Displacement preview
- [x] 6.7 Native redo
- [x] 6.8 Replay width and strength
- [x] 6.9 Local input retention
- [x] 6.10 Replay invalidation
- [x] 6.11 Preview isolation tests

## 7. Dedicated sculpt layers

- [x] 7.1 Mesh-owned versioned sparse stack
- [x] 7.2 Block compaction
- [x] 7.3 Evaluated geometry
- [x] 7.4 Rest space and inverse deformation
- [x] 7.5 Active layer writes
- [x] 7.6 Add subtract replace
- [x] 7.7 Masks
- [x] 7.8 Groups solo lock order
- [x] 7.9 Merge and bake
- [x] 7.10 Local erase
- [x] 7.11 Mirror
- [x] 7.12 Shape key conversion
- [x] 7.13 Block undo
- [x] 7.14 Dirty evaluation
- [x] 7.15 Memory reporting
- [x] 7.16 Persistence tests

## 8. Multires

- [x] 8.1 Grid layers
- [x] 8.2 Lower level detail preservation
- [x] 8.3 Tangent frame transport
- [x] 8.4 Level switching
- [x] 8.5 Add subdivisions
- [x] 8.6 Layer smoothing and erasing
- [x] 8.7 Large-form detail
- [x] 8.8 Detail transfer
- [x] 8.9 Seam tests
- [x] 8.10 Persistence and undo

## 9. Material sculpting

- [x] 9.1 Local XPBD solver
- [x] 9.2 Pinned transition band
- [x] 9.3 Stretch bending and volume
- [x] 9.4 Tissue
- [x] 9.5 Flesh Grab
- [x] 9.6 Compress
- [x] 9.7 Gather
- [x] 9.8 Fold
- [x] 9.9 Stretch
- [x] 9.10 Settle
- [x] 9.11 Contact
- [x] 9.12 Self-contact
- [x] 9.13 Directional materials
- [x] 9.14 Layers and grids
- [x] 9.15 Convergence bounds
- [x] 9.16 CPU profile and GPU decision

## 10. Stylized

- [x] 10.1 Directional profiles
- [x] 10.2 Plane simplification
- [x] 10.3 Chisel bevel and edge
- [x] 10.4 Hair clump groove ribbon
- [x] 10.5 Stylized fold
- [x] 10.6 Silhouette Grab
- [x] 10.7 Original tips
- [x] 10.8 Portrait tuning

## 11. Anatomy

- [x] 11.1 Muscle
- [x] 11.2 Fat Pad
- [x] 11.3 Skin Tension
- [x] 11.4 Wrinkle profiles
- [x] 11.5 Branching
- [x] 11.6 Surface-space pores
- [x] 11.7 Grain
- [x] 11.8 Microdetail smooth
- [x] 11.9 Detail preservation
- [x] 11.10 Regional presets
- [x] 11.11 Face and hand tests

## 12. Masks

- [x] 12.1 Curvature cavity convexity
- [x] 12.2 Direction
- [x] 12.3 Thickness
- [x] 12.4 Object distance
- [x] 12.5 Material face set connectivity
- [x] 12.6 Paint channels
- [x] 12.7 Simulation materials
- [x] 12.8 Morphology
- [x] 12.9 Named masks
- [x] 12.10 Mask composition
- [x] 12.11 Geodesic isolation
- [x] 12.12 Menu integration

## 13. Painting

- [x] 13.1 Shared geometry maps
- [x] 13.2 Height to layer
- [x] 13.3 Displacement to image
- [x] 13.4 Tangent normals
- [x] 13.5 Cavity and wear
- [x] 13.6 Mask to paint
- [x] 13.7 Paint to mask
- [x] 13.8 UDIM and slots
- [x] 13.9 Seams and padding
- [x] 13.10 Staleness
- [x] 13.11 Refresh
- [x] 13.12 Combined strokes
- [x] 13.13 Coordinated undo
- [x] 13.14 Pack and export

## 14. Topology

- [x] 14.1 Invalidation audit
- [x] 14.2 Local density
- [x] 14.3 Mask restrictions
- [x] 14.4 Boundary and symmetry
- [x] 14.5 Adaptive sizing
- [x] 14.6 Uniform triangles
- [x] 14.7 Attribute transfer
- [x] 14.8 Correspondence checks
- [x] 14.9 Multires transfer
- [x] 14.10 Projection error
- [x] 14.11 Quality overlays
- [x] 14.12 Dependency guard
- [x] 14.13 Thin surface tests

## 15. Library

- [x] 15.1 Essentials catalog
- [x] 15.2 Rendered thumbnails
- [x] 15.3 Alphas
- [x] 15.4 Fresh profile default
- [x] 15.5 Preserve legacy assets
- [x] 15.6 Native settings
- [x] 15.7 Groups
- [x] 15.8 Context visibility
- [x] 15.9 Layer list
- [x] 15.10 Shortcuts
- [x] 15.11 Tooltips
- [ ] 15.12 HiDPI and pen

## 16. Performance

- [x] 16.1 Input to viewport profiles
- [x] 16.2 Local gathering
- [x] 16.3 Connectivity cache
- [x] 16.4 Thread scratch
- [x] 16.5 Dirty redraw
- [x] 16.6 Layer and undo memory
- [x] 16.7 Constraint costs
- [x] 16.8 GPU decision
- [x] 16.9 Deterministic CPU
- [x] 16.10 Stress tests
- [x] 16.11 Diagnostic build
- [x] 16.12 Compare baselines

## 17. Production

- [x] 17.1 Original character sheets
- [x] 17.2 Primary forms
- [x] 17.3 Layered secondary forms
- [x] 17.4 Faces
- [x] 17.5 Hair clothing accessories
- [x] 17.6 Tissue work
- [x] 17.7 Fine detail
- [x] 17.8 Editable paint
- [x] 17.9 Clay and texture renders
- [x] 17.10 Reopen both files

## 18. Release

- [x] 18.1 Native regression suite
- [x] 18.2 Paint and physics regressions
- [x] 18.3 Dense performance
- [x] 18.4 Library review
- [x] 18.5 Side-by-side check
- [x] 18.6 Prototype absence
- [x] 18.7 User guide
- [x] 18.8 Validation log
- [x] 18.9 Reproducible Release
- [x] 18.10 Deliver source executable and studies

## 19. Sculpt layer interaction

- [x] 19.1 Real-time sculpt layer influence
