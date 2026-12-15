# Character sculpting

Track each step with regression coverage. Keep the existing Essentials brush defaults compatible.

- [x] 0. Repeatable comparison strokes and timing baseline
- [x] 1. Dynamics, stabilization, taper and tablet controls
- [x] 2. Feature-aware smoothing and polish
- [x] 3. Refine form brushes
- [x] 4. Footprint preview and stroke adjustment
- [x] 5. Fixed-topology sculpt layers
- [x] 6. Local material deformation with permanent results
- [x] 7. Stylized brush collection
- [x] 8. Anatomy and detail tools
- [ ] 9. Connected masks and named masks
- [ ] 10. Paint and sculpt interchange
- [ ] 11. Remesh and transfer
- [ ] 12. Performance and finished character validation

## Baseline
Run bin/blender -b --factory-startup -noaudio --python-exit-code 1 -P tests/python/sculpt_paint/clay_compare.py -- OUTPUT_DIRECTORY
with absolute paths from the build. The 5.3.1 release build at 11caab331b8d
recorded 71.2 ms Clay and 72.2 ms Clay Strips (five-run medians, 513² grid,
crossing strokes at 4% spacing). The script exports shaded previews, profiles,
timings, signed volume, extrema and curvature noise. These are explicit dabs,
not a measurement of tablet input latency.
