# Physics world settings plan

Scene > Simulation owns simulation groups. A new scene has one default group.
Each group has its own cache and can be simulated, baked or freed independently.
Bodies in the same group can exchange forces. For a staged simulation, bake the
source group and select it as an input to the receiving group. The receiver can
collide with the recorded motion or follow it through an attachment.

## Working rules

Work on `blendphys` and never push to `origin`. Make one buildable, tested commit
per step. Start its commit message with `Physics World:` and the step number,
and tick the checkbox here in that commit. Batch DNA and RNA changes. Physics
Precision belongs to the separate go/no-go decision in docs/plans/PHYSICS_PLAN.md step 10.5.

Run the physics suite after every step:

```
ctest --test-dir build -C Release -R "^(modifier_(tetrahedral|physics)|physics_cuda_drop)" -j 4 --output-on-failure
```

## Steps

- [x] **1.1 Record the baseline and migration rules.** Run
  `physics_device_benchmark.py -- CPU --world-groups` and its CUDA equivalent
  with the Release binary. Measure 40 frames of two separated dressed
  characters with legacy collision grouping on and off, then edit only A's
  flesh density and replay. Record device, playback and edit timings.
  Legacy groups are connected components of enabled bodies joined by the
  collision checkbox, attachments or rigid constraints. Include participating
  jiggle bones. Leave rigid-only simulation with Rigid Body World. For each
  deformable-containing component migrate the maximum deformable substeps
  (per 1/60 s), the former host's cache range and the collider collection of
  the first collision-enabled deformable in the old traversal. Keep constraint
  iterations, material, contact response, pins and attachments on each body.
  Reuse a legacy bake only when the mapping of its stored samples to members
  is verifiable. Matching total point counts alone is insufficient. Report
  incompatible bakes as requiring a rebake.
- [x] **1.2 Add scene groups and transfer cache ownership.** Give groups stable
  identities and scene-local member assignments, shared defaults and per-group
  overrides for substeps, frame range and collider collection. Implement the
  migration above. Have the current evaluator use the group cache before
  removing host election. Expose bake, free, status and cache slots per group.
  Verify memory and disk replay after save/reopen, migrating old files with
  different effective settings and isolating A's bake from edits and frees on B.
- [x] **1.3 Evaluate groups from the scene.** Supply the geometry entering each
  participating modifier, then publish the group's output to body modifiers,
  rigid transforms and jiggle poses. Preserve viewport/render enablement and
  avoid depsgraph cycles. Store a persistent member-to-frame mapping across
  rename and reopen. Collision flags control contacts within a group.
  Verify joint two-way contact, upstream deformation, cache replay and the
  cramped-contact retry. Bake two equal-sized bodies with different poses,
  reverse their name order and reopen to verify both poses.
- [x] **1.4 Use baked groups as one-way inputs.** Allow a receiver to sample
  source collisions and attachment targets at its simulation time. Check for
  missing source frames and circular dependencies before baking. Preserve the
  source when editing or freeing a receiver. Flag dependent bakes for rebake
  when their source is freed or replaced. Test a coat against a moving baked
  body, a baked attachment target, and two completely independent groups.
- [x] **1.5 Update panels, presets, guides and diagnostics.** Show assignment
  on participating bodies and world controls in Scene > Simulation. Preserve
  classic particle-hair cloth settings and cache behavior. Keep body presets
  limited to body settings. Document independent, staged and joint workflows.
  Report the actual device per evaluated group and repeat the CPU/CUDA timing
  comparison using explicit groups. Verify rigid and jiggle members, particle
  hair, viewport/render evaluation and both cache storage modes.
- [x] **1.6 Simplify the Simulation panel.** Show the device and shared physics
  range and substeps first. Put inherited settings and baked-motion inputs in
  the selected group's settings. Keep its saved slots and bake button together,
  with storage and all-physics actions under Bake Tools. Verify narrow and wide
  layouts, edit and reset inheritance, preserve recorded ranges, and reopen
  files with custom colliders and a baked source.
- [x] **1.7 Resume simulation after deleting a bake.** Reuse recorded inputs
  only when the group has live solver history. Verify that an unsaved cloth
  scene with a collider can delete its memory bake at a playback frame,
  respond to a gravity edit, and bake again.
- [x] **1.8 Show and remove group assignments.** Display the selected group's
  live assignments beside the selector. Ignore deleted objects during removal
  and move surviving members to the default group after confirmation.

- [x] **1.9 Enable or disable group physics.** Add scene-wide and per-group switches for
  live simulation, baked playback, recorded inputs and baking. Preserve saved bakes
  and each group's choice when toggling the scene switch.

- [x] **1.10** Preserve stock cloth cache settings during migration and require a fresh bake.
  Verify with a baked cloth file from stock Blender 5.3 and a saved BlendPhys 5.2 scene.

## Pre-change measurements

Release binary in this checkout, reporting build hash `29a4e46ef371`, RTX 4070.
One run per device, 650 vertices across two flesh bodies and two attached vests.
Playback covers frames 1–40. Edit update measures changing A's density and
reevaluating frame 1. Edit replay covers frames 2–40. Legacy joint membership
also enables collision detection, so the timings include its cost.

| Device | Legacy grouping | Median frame, ms | Playback, s | Edit update, ms | Edit replay, s |
| --- | --- | ---: | ---: | ---: | ---: |
| CPU | Independent | 32.9 | 1.30 | 2.45 | 1.59 |
| CPU | Joint | 82.7 | 3.24 | 4.37 | 3.23 |
| CUDA | Independent | 49.4 | 2.58 | 672 | 1.91 |
| CUDA | Joint | 53.1 | 2.82 | 740 | 2.06 |

## Scene-group measurements

The same RTX 4070, scene, frame range and material edit were used for one
Release run per device. The benchmark checked the active backend for both
independent groups and for the single joint group.

| Device | Scene groups | Median frame, ms | Playback, s | Edit update, ms | Edit replay, s |
| --- | --- | ---: | ---: | ---: | ---: |
| CPU | Independent | 33.3 | 1.30 | 2.65 | 1.28 |
| CPU | Joint | 82.5 | 3.23 | 4.55 | 3.23 |
| CUDA | Independent | 50.2 | 3.24 | 701 | 1.84 |
| CUDA | Joint | 53.8 | 2.87 | 777 | 2.16 |

Independent CUDA playback took 0.66 s longer than the baseline, with 1.27 s
spent on its first frame. Its median frame increased by 0.8 ms. CPU playback
times for both configurations were within 0.01 s of baseline.
