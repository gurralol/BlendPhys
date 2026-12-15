# Surface-relative clay

Clay uses the round Soft Clay preset. Clay Strips uses the square Clay Buildup preset.
Both use surface deposition unconditionally, including custom brushes saved with those types.
The earlier experiments below describe the development history.

- [x] 1. Capture repeatable stock strokes, height profiles, shaded comparisons and timings.
- [x] 2. Add opt-in surface sampling, angular rejection and distance-based stabilization.
- [x] 3. Add bounded, travel-normalized deposition for round and directional tips.
- [x] 4. Filter pen strength and tip direction independently of pointer smoothing.
- [x] 5. Expose brush controls and add Soft Clay and Clay Buildup to Essentials.
- [x] 6. Exercise geometry, backends, asset persistence and interactive strokes. Record tuning results.
- [x] 7. Match Soft Clay's stroke response, give Clay Buildup 45% hardness and retain its rounded square cursor.
- [x] 8. Use the actual Clay Strips footprint with Soft Clay's stabilized deposition.
- [x] 9. Replace the stock Clay and Clay Strips engines and controls. Keep the original asset paths and thumbnails, and remove the two additional presets.

Goals are 40% less high-frequency roughness at matched volume for Soft Clay, less than
10% volume change with spacing, and at most 20% additional median stroke time on dense meshes.
Review broad forms and layered edges with a pen before treating these as final artistic defaults.

## Current brushes

Use Clay for soft forms and Clay Strips for the same response with crisp square edges.
Position Radius, Normal Limit, Stabilize Normal, Stabilize Height and Pressure Smoothing
are available directly in Brush Settings. Stroke distance automatically controls buildup.
Clay Thumb is unchanged.

## Square Clay Buildup before the rename

Clay Buildup used Clay Strips' 15% corner roundness, tip scale and Smoother falloff.
The first stamp aligns to the cursor, then the square tracks the filtered stroke direction.
The wider tip uses the existing strip convergence rate. On the flat grid, single-pass peak
height was 0.0627 vs 0.0626 for Soft Clay. Crossing volume varied by 0.99% at 2–8% spacing.

## Superseded round Clay Buildup

Both brushes used the same circular deposition kernel and editable falloff. The cursor used
30% corner roundness on Clay Buildup. Its corners extended outside the painted circle.
At 2–8% spacing the revised brush's crossing volume varied by 2.04%.

## Initial verification before step 7

Run the sculpt brush, strength curve and brush asset Python suites and the UI simulation
`test_sculpt.clay_deposition_strokes`. For shaded displacement maps, profiles and median
stroke timings, run from the checkout with a build containing the current Essentials library.

```sh
blender -b -t 6 --factory-startup -P tests/python/sculpt_paint/clay_compare.py -- /tmp/clay-comparisons
```

Measured locally with the release build on a 193 × 193 grid. For the overlap test, setting
stock Clay strength to 0.24 brought the integrated displacement within 4% of Soft Clay.
The roughness measure is the RMS discrete Laplacian of the vertical displacement field.
It captures sharp shoulders as well as local bumps, so compare only similar tip styles.

| Measurement | Soft Clay | Clay Buildup |
| --- | ---: | ---: |
| Roughness reduction vs Clay, crossing / parallel | 40% / 51% | Different tip |
| Volume range relative to minimum, 2–8% spacing | 1.61% | 1.54% |
| Median crossing replay on 513 × 513 grid, 4% spacing | 59 ms | 63 ms |
| Corresponding stock Clay / Clay Strips | 86 ms | 53 ms |

Five interleaved timing runs per brush. These are replay times, not end-to-end tablet
latency. The UI test exercises modal pointer events and undo. Physical pen evaluation remains open.
The Soft Clay asset uses an editable falloff sampled from `(1 - r^1.15)^1.35`. The directional
brush uses a lower convergence rate to keep repeated passes controllable.
