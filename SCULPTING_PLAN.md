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
- [x] 9. Connected masks and named masks
- [x] 10. Paint and sculpt interchange
- [x] 11. Remesh and transfer
- [x] 12. Benchmark mesh and layer writes and validate two editable rendered studies

## Baseline
Run bin/blender -b --factory-startup -noaudio --python-exit-code 1 -P tests/python/sculpt_paint/clay_compare.py -- OUTPUT_DIRECTORY
with absolute paths from the build. The 5.3.1 release build at 11caab331b8d
recorded 71.2 ms Clay and 72.2 ms Clay Strips (five-run medians, 513² grid,
crossing strokes at 4% spacing). The script exports shaded previews, profiles,
timings, signed volume, extrema and curvature noise. These are explicit dabs,
not a measurement of tablet input latency.

## Using Character Sculpt

Open the 3D Viewport sidebar with N and choose Sculpt → Character Sculpt.
Select a single-user mesh in Object or Sculpt Mode, turn off visible modifiers
and Dyntopo, and choose New Sculpt Layer if you want to keep the basis unchanged.
With no shape keys, strokes edit the mesh directly. With layers, select an
unlocked independent relative key at 1.0 without a vertex group. Set influence,
negative values, groups and masks after sculpting. The shape tree is shared
with Object Data Properties.

Choose a brush, set Local Radius in object units, and click Start Sculpting.
The modal operator temporarily works in Object Mode and returns to the
starting mode on completion. Change brushes between sessions.

| Input | Effect |
| --- | --- |
| Left drag | Draw on the surface |
| Shift while drawing | Smooth |
| Ctrl while drawing | Reverse signed brushes |
| Wheel after a stroke | Adjust last displacement from zero to double |
| Shift and wheel | Replay last stroke with a different width |
| Ctrl Z / Ctrl Shift Z in session | Zero / restore the last stroke at full strength |
| Enter | Accept the session as one undo step |
| Esc or right click | Discard the whole session |

The Stroke panel controls spacing, orientation from tilt, tip aspect, entry
and exit taper in radii, pressure exponents and stabilization. Zero exponents
disable the corresponding pressure modulation. An exit taper replays the
stroke at release. Mirror axes follow the mesh settings. Connected Only
limits influence to the local connected component. Hidden points and the
sculpt mask protect vertices. The cursor shows a tangent-plane footprint.

The material tools use a local NumPy distance-constraint solve with a signed
normal displacement correction. They retain the result without running the
timeline. This approximates volume on evenly sampled meshes. It does not
run the tetrahedral world, enforce exact volume, or handle self-collision.

Protection Masks stores named float point attributes. Saving the same name
replaces that saved mask. In Object Mode, Material Painting requires one
material with a paint stack and one active UV tile. Height to Layer samples
signed composite height along evaluated normals and averages UV seams.
Paint to Mask reads the active mask or coverage alpha. Mask to Paint creates
a masked fill. Each transfer is a snapshot.

Refine Unmasked Copy splits edges with both endpoints below 50% protection.
Voxel Copy with Layers remeshes a closed basis and projects independent
unanimated relative layers and masks by nearest triangle. It creates a new
object without UVs, rig, or layer folders. Check the Projection Distance
attribute and inspect thin or closely spaced surfaces before using the copy.
Both operations leave the original mesh available.

## Validation

Run from the checkout using the companion build's bundled Python for
form_engine_test.py. Use blender -b --factory-startup -noaudio --python-exit-code 1
-P with the following scripts under tests/python/sculpt_paint.

- character_form_test.py exercises mesh and layer edits, cancellation, masks,
  paint interchange, local refinement, voxel projection, symmetry and replay.
- character_benchmark.py runs 101 input events on 264,196 points. Append
  -- layer for a relative key. Results below include dependency graph updates
  and exclude picking, viewport drawing and initial setup.
- character_studies.py -- OUTPUT_DIRECTORY generates, renders and reopens
  Sunstone and Sienna, checking layer names and active coordinates.
- Run character_form_ui.py in a foreground factory session with
  --enable-event-simulate. Check for PASS character form modal in the log.
  It exercises mouse input, cancellation, accept, undo and redo.

| Tool | Mesh median / p95 ms | Layer median / p95 ms |
| --- | --- | --- |
| Clay | 4.02 / 5.18 | 5.81 / 7.55 |
| Volume | 4.17 / 5.13 | 5.94 / 7.08 |
| Tissue | 4.93 / 5.46 | 6.73 / 7.56 |

These timings are per event on a small footprint and cannot be compared
directly to the full Essentials strokes above. The tools are bundled Python
operators with a separate brush selector. Existing native brush engines
and saved Essentials assets remain unchanged. Real tablet feel, large
production meshes and artist review of the studies remain unverified.
The new tool does not support active Multires or Dyntopo. Sienna is a
procedural clay anatomy study, not a photorealistic character.
