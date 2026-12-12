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

## Mass along the chain (measured after J.1)

Three jiggle bones of 1 m above the same moving root, under gravity, at stiffness 0.1, 0.5 and
0.9, pointing up and sideways. The gap is the largest distance between a bone's head and its
parent's tail.

| Masses, root to tip | Joint gap | Settles |
| --- | --- | --- |
| 0.01, 0.01, 0.01 kg, or 0.5 or 50 each | 0.1 mm | Yes, and moves exactly like any other uniform mass |
| 0.05, 0.05, 5 (heavy tip) | 3 to 34 mm | Up: no, it topples slowly |
| 0.05, 5, 0.05 (heavy middle) | 3 to 20 mm | Mostly |
| 0.05, 0.5, 5 (rising) | 3 to 37 mm | Up: no, it hangs and keeps sinking |
| 5, 5, 0.05 (light tip) | 0 mm | Yes, after whipping up to 22° per frame at 0.1 |
| 5, 0.5, 0.05 (falling) | 0 mm | Yes, after whipping up to 44° per frame at 0.1 |

- **Joints pull apart when a child is heavier than its parent.** The ball joints are solved one
  after another, which converges slowly across a mass ratio. More iterations only shrink the
  gap: at 64 per substep a 1:100 tip still opens 1 to 4 mm, and 32 substeps leave up to 7 mm.
- **A heavy bone collapses the lighter bones below it.** Each bone's spring is scaled to that
  bone's own inertia, so a light bone holding a heavy one has a spring far too weak for its
  load. The chain topples or sinks slowly: that is the motion that doesn't settle, not a
  solver fault. Turning the gyroscopic term off, raising the iterations or giving the spring a
  compliance that doesn't depend on the bones' orientation all left it unchanged.
- **The same mass on every bone changes nothing.** Gravity, the springs and the damping are all
  independent of mass, so Mass only matters between bones and, in World mode, against other
  bodies.
- **A light tip on heavy bones whips.** It keeps its joints and settles. A turn of 44° per
  frame at the tip is what a whip does, so the 15° check of J.1 doesn't suit these chains.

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
  gyroscopic term is unchanged. Turned off, it helped only partly, and J.5 checks it.
- [x] **J.2** Joints that hold under uneven masses.
  Solve the ball joints of each group of connected jiggle bones together, as one linear
  system per iteration, instead of one after another. The system follows the bones'
  hierarchy, so a chain solves in time linear in its bones. Swing limits, hinges, the follow
  springs and collisions stay as they are. Add the mass cases of the table above to
  `physics_body_jiggle_stability.py`:
  - uniform masses of 0.01, 0.5 and 50 kg move exactly alike;
  - in every mixed case, at stiffness 0.1, 0.5 and 0.9, up and sideways, the joints stay
    together within 1 mm and nothing becomes not-a-number;
  - the light-tip chains settle (their whip is allowed: no limit on the turn per frame).

  *Done when:* those checks pass, the 60 cases of J.1 still pass, and so do the existing
  jiggle, character, rigid body and world tests.
  Done 2026-11-28, in one commit with J.3: each needed the other (see J.3).
  `rigid::solve_joints` replaces `solve_ball` and `solve_orientation` for jiggle bones:
  - **One system.** Per iteration, the ball joints and the follow springs of each group of
    bones that share a moving body make one linear system: three rows per joint for its
    points, three per spring for its rotation, the spring's compliance on the diagonal, and
    each spring's angular impulse summed over the substep as its multiplier. It is symmetric
    positive definite and solved by a dense Cholesky factorization. That costs the cube of a
    group's bones rather than the linear time planned above, which is still small for chains
    of a few dozen bones. Swing limits, hinges and collisions still follow one at a time.
  - **Moves summed per body.** Each body moves and turns once, by the sum of what all the
    impulses give it. A light bone between a heavy one and a fixed one takes large impulses
    from both sides that nearly cancel. Turned by each in turn, it ended up far from where
    their sum puts it, and a 1:100 chain flew apart.
  - **Two guards.** One solve turns no body more than 0.25 rad, and a step that would open
    the joints further is halved, up to three times. A chain can't fly apart where the solve
    is far from linear.
  - **World mode.** The World jiggle links use the same solve. A link whose parent follows
    its animation exactly is held like one under a fixed parent.

  The joint solve on its own, with each spring scaled to its own bone, closed the joints but
  let the softest three-bone chain of the J.1 map topple, and a 1:100 heavy tip still opened
  7.6 mm. Results with J.3 are under J.3.
- [x] **J.3** What stiffness is relative to. Real springs, for realistic chains
  (2026-11-28).
  - **Its own inertia, as before.** The same Mass on every bone changes nothing, and a heavy bone
    collapses the lighter bones below it.
  - **What it carries.** Scale each bone's spring to its inertia plus that of the bones beyond
    it, so a chain holds its shape however its mass is spread.
  - **A real spring.** Give each spring a strength that doesn't change with mass. A heavier
    bone sags further and swings slower, and weighs down the bones holding it.

  The user first chose what it carries, and it went in with J.2 (58ec120f9b2). Then a 25 kg bone
  on a 0.5 kg parent didn't weigh the chain down, which isn't realistic. The user wants
  jiggle bones to act realistic, so a heavy child weighs on a lighter parent. That is the real
  spring, which replaced it.
  *Done when:* the guide says what Mass does, a heavy bone drags a lighter parent down, and
  a chain with heavier bones sags further than the same chain with light ones.
  Done 2026-11-28. Each spring's compliance comes from its bone's inertia across, as if the bone
  weighed 0.5 kg, the Jiggle constraint's default Mass (`rigid::spring_weight`). The spring's
  strength is then the same whatever the bone weighs. A bone at the default mass feels as it did
  before J.3, and its compliance still doesn't depend on how the bones are turned.
  - **Results, sideways.** How far the two bones droop, root first:

    | Masses | Stiffness 0.5 | Stiffness 0.9 |
    | --- | --- | --- |
    | 0.5 and 0.5 kg | 4° and 5° | 0° and 1° |
    | 0.5 and 25 kg | 60° and 74° | 15° and 20° |
    | 25 and 25 kg | 67° and 77° | 19° and 24° |
  - **Upright chains too heavy for their springs topple.** They fall at up to 23° per frame,
    never flipping, and come to rest within 300 frames, hanging or bent where the springs hold.
    The even three-bone chain of the J.1 map at stiffness 0.1 is one of them now, as it is for
    any 3 m chain on soft springs.
  - **Joints.** Every case keeps its joints within 0.1 mm, as with J.2.
  - **Tests.** `physics_body_jiggle_stability.py` now plays 300 frames, so a toppling chain can
    come to rest, and allows 30° per frame (a fall reaches 25°, the J.1 flips were 140 to 170).
    `check_heavy_bone_weighs_down_its_parent` and `check_heavier_chains_sag_more` replace the
    checks of the version that held its load. It runs in 34 s.
- [x] **J.4** Damping that slows the swing, not the carrying (2026-11-28).
  Damping slowed all of a bone's motion, so a bone carried along trailed behind, as if moved
  through syrup. Carried upright at a steady 1 m/s, it leaned 1.5° behind at damping 2 and 4.1°
  at damping 5. The damping of a real bone is in the tissue that holds it: it slows the swing,
  not the trip.
  *Done when:* a bone carried at a steady speed leans no further with damping than without,
  more damping still settles a swing faster, and every earlier check still passes.
  Done 2026-11-28. Each substep, `rigid::damp_swing` takes the damping's share of the bone's
  motion relative to its animated motion: the velocity of its animated center and the turning
  of its animated pose. The damper holds the bone to its animation as the spring does. In World
  mode a jiggle bone's body has no rigid damping of its own; the world damps it the same way
  after the velocities (`damp_jiggle_links`).
  - **Tried first: damping against the parent bone.** Parent and child damped each other,
    equally and oppositely. It removed the lean, but nothing damped a chain swinging as one:
    the reported rig, an upright chain on soft springs, swung for 450 frames or more. Damped
    against the animation, it settles by frame 100.
  - **Tried next: a damper of fixed strength,** like the spring. A heavier bone then swings on
    much longer: a 25 kg bone still swung 6.6° per frame after 200 frames, and the heavy-tip
    chains of the mass checks didn't settle. Damping stays a rate instead, as for flesh and
    cloth: a swing dies out as fast whatever the bone weighs, and a heavy bone swings slower.
  - **Results.** Carried at 1 m/s, the bone is within 0.25° of upright at damping 0, 2 and 5.
    After the root stops, its turn per frame over the last 30 of 120 frames is 4.8° at
    damping 0, 0.13° at 2 and 0° at 5. In World mode, measured by hand in a world that a
    flesh block hosts, the same bone turns 4.5°, 0.14° and 0°, and stays within 0.25° of
    upright when carried. J.6 makes that a test.
  - **Tests.** `check_damping_doesnt_drag` and `check_damping_settles_swings` in
    `physics_body_jiggle_stability.py`, which runs in 35 s.
- [x] **J.5** Energy and the gyroscopic term (2026-11-28).
  Measure each capsule's energy (kinetic, rotational and gravitational) through a frame. With
  damping 0, a chain swinging freely under gravity must not gain energy. With damping on, its
  energy only falls. Treat the gyroscopic torque implicitly, or leave it out for capsules if
  that measures better.
  *Done when:* a free capsule spinning about a tilted axis keeps its energy within 1% over
  10 s without damping, and a swinging two-bone chain without damping doesn't gain energy over
  20 s.
  Done 2026-11-28. The energy is measured from the frames: each bone's motion from one frame
  to the next gives its speed and spin.
  - **Spinning was wrong.** A jiggle bone always hangs from a joint, so the free capsule is a
    rigid body, spun up by a motor about an axis 30° or 60° from its own and let go without
    gravity. Over 10 s, a slow spin lost a quarter of its energy and a fast one doubled it.
    There were two causes. The gyroscopic torque, which turns the angular velocity of a body
    spinning about a tilted axis, was taken a whole substep ahead, and that feeds the spin. And
    bodies turned to first order, which slows every spin a little each substep.
  - **The fix.** `rigid::spin_freely` solves Euler's equations by the midpoint rule, which keeps
    the energy and angular momentum of a free spin exactly. Bodies then turn by
    `rigid::turn_exactly`, and their angular velocity comes back through the exact rotation
    vector. The jiggle solver and the rigid world share the code. The free capsule now keeps
    how fast it turns, across its axis and about it, within 0.01% over 10 s.
  - **Swinging was right.** No chain gained energy, before the fix or after it. Without springs
    or damping, a chain falling from level under gravity loses about 4.5% of its energy per
    second at its fastest. The joints take it: each substep's position correction takes a
    little of the swing, less with more substeps. That is about what a Damping of 0.05 takes,
    a fortieth of the default. A chain whose root turns it 120° about its length while it
    swings never swings up, and the fix didn't change it.
  - **Tests.** `check_free_spin` in `physics_rigid_body.py`, and `check_energy_never_grows`
    (one and two bones, damping 0 and 2) and `check_twisting_chain_calms` in
    `physics_body_jiggle_stability.py`, which runs in 37 s.
- [x] **J.6** World mode and viewport conditions.
  Run the stability map with World on, in a world that a flesh body makes. Lock in what
  already measures right: re-evaluating a frame changes nothing, playing every other frame
  stays stable, scrubbing back replays exactly, and a root posed by hand without keyframes
  still drives the chain.
  Passed the 60-case World sweep and playback checks in `physics_body_jiggle_stability.py`.
- [ ] **J.7** Bone size and stiffness. Decide with the user between documenting it (the
  guide and the Stiffness tooltip: short bones droop more at the same stiffness) and a
  size-aware option. Then do the chosen one. This is the same question as J.3, for length
  instead of mass, and may be answered with it.
  *Done when:* the guide says how stiffness, bone length and gravity relate, and any option has
  a test showing a short and a long chain sag to the same angle.
