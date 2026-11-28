# Jiggle bone stability plan

A chain of jiggle bones goes unstable at moderate stiffness: the bones flip back and forth up to
170° per frame and never settle. This plan fixes the cause, the smaller problems found next to
it, and locks the result in with tests.

## Working rules

- Same as `PHYSICS_PLAN.md`: branch `blendphys`, never push; one commit per step, prefixed
  `Jiggle: <step>`, with the step's checkbox ticked in the same commit; tag `jiggle-p1` when all
  steps are done, then stop.
- Keep every existing test passing (the 26 physics tests and the soft body reference dump).
  Build only the touched projects: the follow spring lives in `bf_simulation`, the jiggle solver
  in `bf_blenkernel`.
- Settings stay in the Jiggle constraint's struct. Avoid DNA changes unless a step needs one.

## What was measured (2026-11-28)

The reported setup, Add Armature and extrude twice with a Jiggle constraint on the last two
bones, settles at the default stiffness of 0.1, which is also all the existing tests use. It
breaks once the stiffness is raised. The map below drives a chain of 1 m bones by a root that
moves 0.3 m over 10 frames. A case counts as unstable when it still turns more than 0.5° per
frame four seconds later.

| Bones point | Gravity | Jiggle bones | Unstable from stiffness |
| --- | --- | --- | --- |
| Up | Off | 1 | 0.8 |
| Up | Off | 2 | 0.3 |
| Up | On | 1 | 0.5 |
| Up | On | 2 | 0.3 |
| Sideways | Off | 1 or 2 | Stable up to 0.8 (the root moves along them) |
| Sideways | On | 1 | 0.5 |
| Sideways | On | 2 | 0.3 |

- **Cause, confirmed.** The follow spring (`rigid::solve_orientation` in
  `simulation/intern/xpbd_rigid.cc`) is a soft XPBD constraint that keeps one scalar Lagrange
  multiplier along the current error axis. The ball joint at the head and the spring at the
  center of mass pull the bone in different directions, so that axis turns between iterations.
  When the error overshoots and the axis flips, the stored multiplier pushes the next
  correction further the wrong way. With the multiplier ignored, as an experiment, 37 of the
  40 cases of the map settle, the two-bone chain at 0.8 included. The World mode's jiggle links
  (`xpbd_rigid_soft.cc`) use the same spring.
- **Contributing.** The gyroscopic torque is integrated explicitly, and a thin bone's inertia
  about its own axis is about 400 times smaller than across it. Turning the torque off helped
  partly. The three cases still moving 1 to 3° per frame with the multiplier ignored (sideways
  under gravity at 0.5 and 0.8) are the next lead.
- **Not the cause.** Re-evaluating the same frame, playing every third frame, connected and
  disconnected bones, and a keyframed and an unanimated root all gave identical results.
- **The rigid world's joint springs are sound.** Rigid Body Constraint springs keep a signed
  multiplier along a fixed joint axis.
- **Short bones sag more.** Stiffness is a correction fraction per 1/60 s, independent of the
  bone's size, while gravity turns a short bone faster (its angular acceleration grows as
  1/length). At stiffness 0.1 a chain of 0.2 m bones falls over and hangs while 1 m bones stay
  up. That's how a spring of fixed frequency behaves, so this is a design question, not a bug.

## Steps

- [x] **J.1** Fix the follow spring, with a stability test.
  Keep the follow spring's multiplier as a 3D vector, the accumulated angular impulse, and
  correct by the error plus its compliance term in full, so an overshoot is pulled back
  instead of pushed on. Use it in both the jiggle solver and the World jiggle links.
  New test `physics_body_jiggle_stability.py`:
  - the map above, for stiffness 0.1 to 0.9, chains of 1 to 3 jiggle bones, up and sideways,
    gravity on and off;
  - the reported rig: Add Armature, extrude twice, Jiggle on the last two, at the default
    stiffness and at 0.5 and 0.9;
  - per case: after the root stops, no bone turns more than 15° in a frame; within four
    seconds every bone turns less than 0.5° per frame; joints stay together within 1 mm.

  *Done when:* every case passes, and the existing jiggle, character, rigid body and world
  tests still pass.
  Done 2026-11-28. Two changes to `rigid::solve_orientation`, and both were needed:
  - **The rotation turned, as a vector.** The spring keeps the rotation it has turned the
    bodies by in the substep (`turned`, a `double3`) instead of a scalar multiplier. With the
    normalized compliance proportional to the angular weight, the XPBD step is then the same
    along every axis: `step = (error - c * turned) / (1 + c)`. An overshoot is pulled back.
  - **The full inertia.** The step is applied through the bodies' summed 3x3 inverse inertia,
    so they turn by exactly the step. With one weight along the step's axis, a mixed step
    turned a bone mostly about its own axis, where it turns 400 times more easily. The spring
    then counted rotation it never made, and the bone kept wobbling at the spring's frequency.
    With the vector alone, 16 of the 60 cases still failed, mostly under gravity.

  The jiggle solver and the World jiggle links (`JiggleLink::turned`) zero it at each substep.
  `physics_body_jiggle_stability.py` runs all 60 cases of the map and the reported rig in
  9 s. After the root stops, no bone turns more than 10° in a frame, and the slowest case to
  settle, the softest three-bone chain, ends at 0.38° per frame. The stiffer the chain, the
  sooner it settles. 27 physics tests pass and the reference dump is unchanged. The
  gyroscopic term is unchanged. Turned off, it helped only partly, and J.2 checks it.
- [ ] **J.2** Energy and the gyroscopic term.
  Measure each capsule's energy (kinetic, rotational and gravitational) through a frame. With
  damping 0, a chain swinging freely under gravity must not gain energy. With damping on, its
  energy only falls. Treat the gyroscopic torque implicitly, or leave it out for capsules if
  that measures better.
  *Done when:* a free capsule spinning about a tilted axis keeps its energy within 1% over
  10 s without damping, and a swinging two-bone chain without damping doesn't gain energy over
  20 s.
- [ ] **J.3** World mode and viewport conditions.
  Run the stability map with World on, in a world that a flesh body makes. Lock in what
  already measures right: re-evaluating a frame changes nothing, playing every other frame
  stays stable, scrubbing back replays exactly, and a root posed by hand without keyframes
  still drives the chain.
  *Done when:* those checks pass in `physics_body_jiggle_stability.py`.
- [ ] **J.4** Bone size and stiffness. Decide with the user between documenting it (the
  guide and the Stiffness tooltip: short bones droop more at the same stiffness) and a
  size-aware option. Then do the chosen one.
  *Done when:* the guide says how stiffness, bone length and gravity relate, and any option has
  a test showing a short and a long chain sag to the same angle.
