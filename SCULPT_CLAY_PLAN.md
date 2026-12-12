# Surface-relative clay

Keep stock brushes and old files on their original code path. Each step is a separate commit.

- [x] 1. Capture repeatable stock strokes, height profiles, shaded comparisons and timings.
- [x] 2. Add opt-in surface sampling, angular rejection and distance-based stabilization.
- [ ] 3. Add bounded, travel-normalized deposition for round and directional tips.
- [ ] 4. Filter pen strength and tip direction independently of pointer smoothing.
- [ ] 5. Expose brush controls and add Soft Clay and Clay Buildup to Essentials.
- [ ] 6. Exercise geometry, backends, asset persistence and interactive strokes. Record tuning results.

Goals are 40% less high-frequency roughness at matched volume for Soft Clay, less than
10% volume change with spacing, and at most 20% additional median stroke time on dense meshes.
Review broad forms and layered edges with a pen before treating these as final artistic defaults.
