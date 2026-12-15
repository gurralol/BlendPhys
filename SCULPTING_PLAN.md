# BlendPhys native sculpting

Work on codex/native-sculpting only. One tested commit per numbered step, prefix Sculpting: and the number. Tick only verified steps. Never push or promote automatically. Python is for UI, assets and tests. Geometry work belongs in native Sculpt Mode. Preserve existing Essentials, paint and physics behavior. Keep the daily executable intact.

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

- [ ] 1.1 Audit stroke dispatch, PBVH and undo
- [ ] 1.2 Audit Clay sampling
- [ ] 1.3 Audit paint settings and assets
- [x] 1.4 Replay mouse and pen
- [x] 1.5 Surface fixtures
- [ ] 1.6 Anatomical fixtures
- [x] 1.7 100K through 10M vertex sweeps
- [ ] 1.8 Capture displacement, volume, roughness and silhouette
- [ ] 1.9 Measure latency, redraw, memory and undo
- [x] 1.10 Mesh, grids and BMesh references

## 2. Native engine

- [x] 2.1 Versioned BrushSculptSettings DNA and RNA
- [x] 2.2 Extend stroke cache
- [ ] 2.3 Area sampling
- [ ] 2.4 Stable surface frames
- [ ] 2.5 Backend neighborhoods
- [x] 2.6 Distance deposition
- [ ] 2.7 Tip footprints and alpha
- [x] 2.8 Connected influence and angle
- [ ] 2.9 Masks, clipping and face sets
- [ ] 2.10 Independent symmetry frames
- [ ] 2.11 Curvature statistics
- [ ] 2.12 Parallel node processing
- [x] 2.13 Geometry regression tests

## 3. Dynamics

- [ ] 3.1 Independent pressure curves
- [ ] 3.2 Pressure and position stabilization
- [ ] 3.3 Distance and tilt resampling
- [ ] 3.4 Velocity
- [ ] 3.5 Entry and exit taper
- [ ] 3.6 Heading smoothing
- [ ] 3.7 Tilt and aspect
- [ ] 3.8 Spacing compensation
- [ ] 3.9 First dab and holds
- [ ] 3.10 Ray discontinuities
- [ ] 3.11 Shift smoothing presets
- [x] 3.12 Ctrl inversion
- [x] 3.13 Synthetic tablet tests

## 4. Refinement

- [ ] 4.1 Weighted filters
- [x] 4.2 Edge retention
- [ ] 4.3 Volume correction
- [ ] 4.4 Multiscale filtering
- [ ] 4.5 Relax
- [x] 4.6 Directional smooth
- [x] 4.7 Plane polish
- [ ] 4.8 Boundary controls
- [ ] 4.9 Shift presets
- [ ] 4.10 Measure repeatability

## 5. Core

- [ ] 5.1 Clay family
- [ ] 5.2 Draw and Draw Sharp
- [ ] 5.3 Crease shoulders
- [ ] 5.4 Topology-aware Pinch
- [ ] 5.5 Inflate
- [ ] 5.6 Flatten Scrape Fill
- [ ] 5.7 Grab detail transport
- [ ] 5.8 Elastic and surface move
- [ ] 5.9 Crossing and reversal tests
- [ ] 5.10 Character tuning

## 6. Feedback

- [x] 6.1 Tip outline
- [ ] 6.2 Tilt and direction
- [ ] 6.3 Plane
- [ ] 6.4 Mirror tips
- [ ] 6.5 Influence overlay
- [ ] 6.6 Displacement preview
- [x] 6.7 Native redo
- [ ] 6.8 Replay width and strength
- [ ] 6.9 Local input retention
- [ ] 6.10 Replay invalidation
- [ ] 6.11 Preview isolation tests

## 7. Dedicated sculpt layers

- [x] 7.1 Mesh-owned versioned sparse stack
- [ ] 7.2 Block compaction
- [x] 7.3 Evaluated geometry
- [ ] 7.4 Rest space and inverse deformation
- [x] 7.5 Active layer writes
- [x] 7.6 Add subtract replace
- [x] 7.7 Masks
- [ ] 7.8 Groups solo lock order
- [x] 7.9 Merge and bake
- [x] 7.10 Local erase
- [x] 7.11 Mirror
- [x] 7.12 Shape key conversion
- [ ] 7.13 Block undo
- [x] 7.14 Dirty evaluation
- [ ] 7.15 Memory reporting
- [x] 7.16 Persistence tests

## 8. Multires

- [x] 8.1 Grid layers
- [ ] 8.2 Lower level detail preservation
- [ ] 8.3 Tangent frame transport
- [ ] 8.4 Level switching
- [ ] 8.5 Add subdivisions
- [ ] 8.6 Layer smoothing and erasing
- [ ] 8.7 Large-form detail
- [ ] 8.8 Detail transfer
- [ ] 8.9 Seam tests
- [ ] 8.10 Persistence and undo

## 9. Material sculpting

- [x] 9.1 Local XPBD solver
- [ ] 9.2 Pinned transition band
- [ ] 9.3 Stretch bending and volume
- [x] 9.4 Tissue
- [x] 9.5 Flesh Grab
- [x] 9.6 Compress
- [x] 9.7 Gather
- [x] 9.8 Fold
- [x] 9.9 Stretch
- [x] 9.10 Settle
- [x] 9.11 Contact
- [ ] 9.12 Self-contact
- [ ] 9.13 Directional materials
- [ ] 9.14 Layers and grids
- [ ] 9.15 Convergence bounds
- [ ] 9.16 CPU profile and GPU decision

## 10. Stylized

- [x] 10.1 Directional profiles
- [ ] 10.2 Plane simplification
- [ ] 10.3 Chisel bevel and edge
- [ ] 10.4 Hair clump groove ribbon
- [ ] 10.5 Stylized fold
- [ ] 10.6 Silhouette Grab
- [ ] 10.7 Original tips
- [ ] 10.8 Portrait tuning

## 11. Anatomy

- [x] 11.1 Muscle
- [x] 11.2 Fat Pad
- [ ] 11.3 Skin Tension
- [x] 11.4 Wrinkle profiles
- [ ] 11.5 Branching
- [ ] 11.6 Surface-space pores
- [ ] 11.7 Grain
- [ ] 11.8 Microdetail smooth
- [ ] 11.9 Detail preservation
- [ ] 11.10 Regional presets
- [ ] 11.11 Face and hand tests

## 12. Masks

- [x] 12.1 Curvature cavity convexity
- [ ] 12.2 Direction
- [ ] 12.3 Thickness
- [ ] 12.4 Object distance
- [ ] 12.5 Material face set connectivity
- [ ] 12.6 Paint channels
- [ ] 12.7 Simulation materials
- [ ] 12.8 Morphology
- [x] 12.9 Named masks
- [x] 12.10 Mask composition
- [ ] 12.11 Geodesic isolation
- [ ] 12.12 Menu integration

## 13. Painting

- [ ] 13.1 Shared geometry maps
- [x] 13.2 Height to layer
- [x] 13.3 Displacement to image
- [ ] 13.4 Tangent normals
- [ ] 13.5 Cavity and wear
- [ ] 13.6 Mask to paint
- [ ] 13.7 Paint to mask
- [ ] 13.8 UDIM and slots
- [ ] 13.9 Seams and padding
- [ ] 13.10 Staleness
- [ ] 13.11 Refresh
- [ ] 13.12 Combined strokes
- [ ] 13.13 Coordinated undo
- [ ] 13.14 Pack and export

## 14. Topology

- [ ] 14.1 Invalidation audit
- [ ] 14.2 Local density
- [ ] 14.3 Mask restrictions
- [ ] 14.4 Boundary and symmetry
- [ ] 14.5 Adaptive sizing
- [ ] 14.6 Uniform triangles
- [ ] 14.7 Attribute transfer
- [ ] 14.8 Correspondence checks
- [ ] 14.9 Multires transfer
- [ ] 14.10 Projection error
- [ ] 14.11 Quality overlays
- [x] 14.12 Dependency guard
- [ ] 14.13 Thin surface tests

## 15. Library

- [x] 15.1 Essentials catalog
- [ ] 15.2 Rendered thumbnails
- [ ] 15.3 Alphas
- [x] 15.4 Fresh profile default
- [ ] 15.5 Preserve legacy assets
- [ ] 15.6 Native settings
- [ ] 15.7 Groups
- [ ] 15.8 Context visibility
- [x] 15.9 Layer list
- [ ] 15.10 Shortcuts
- [ ] 15.11 Tooltips
- [ ] 15.12 HiDPI and pen

## 16. Performance

- [ ] 16.1 Input to viewport profiles
- [ ] 16.2 Local gathering
- [ ] 16.3 Connectivity cache
- [ ] 16.4 Thread scratch
- [ ] 16.5 Dirty redraw
- [ ] 16.6 Layer and undo memory
- [ ] 16.7 Constraint costs
- [ ] 16.8 GPU decision
- [ ] 16.9 Deterministic CPU
- [ ] 16.10 Stress tests
- [ ] 16.11 Diagnostic build
- [ ] 16.12 Compare baselines

## 17. Production

- [ ] 17.1 Original character sheets
- [ ] 17.2 Primary forms
- [ ] 17.3 Layered secondary forms
- [ ] 17.4 Faces
- [ ] 17.5 Hair clothing accessories
- [ ] 17.6 Tissue work
- [ ] 17.7 Fine detail
- [ ] 17.8 Editable paint
- [ ] 17.9 Clay and texture renders
- [x] 17.10 Reopen both files

## 18. Release

- [ ] 18.1 Native regression suite
- [ ] 18.2 Paint and physics regressions
- [ ] 18.3 Dense performance
- [ ] 18.4 Library review
- [ ] 18.5 Side-by-side check
- [ ] 18.6 Prototype absence
- [x] 18.7 User guide
- [ ] 18.8 Validation log
- [x] 18.9 Reproducible Release
- [ ] 18.10 Deliver source executable and studies
