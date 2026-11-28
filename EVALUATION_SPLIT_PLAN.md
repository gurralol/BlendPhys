# Evaluation split plan

Evaluate each physics body and each rig in two stages, before and after the physics world, so
one character needs one mesh and one rig, with no driver objects and no control and deform rig
split. This is the "Later (optional)" item of `PHYSICS_PLAN.md`.

## Working rules

- Same as `PHYSICS_PLAN.md`: branch `blendphys`, never push; one commit per step, prefixed
  `Split: <step>`, with the step's checkbox ticked in the same commit; tag `split-pN` at each
  phase end, then stop.
- Keep every existing test passing, and the soft body reference dump identical unless a step
  says why it changes.
- These steps touch Blender's core: the dependency graph (`bf_depsgraph`), object and armature
  evaluation (`bf_blenkernel`) and the modifiers (`bf_modifiers`). Rebuilds are much larger than
  the solver steps of the physics plan, so batch edits and measure the rebuild time in E.0.
- Old files keep working: a driver object or a separate control rig saved in a file must still
  play the same.

## Why

Blender evaluates an object as one unit in dependency order. Physics needs part of an object
before the world simulates and part after:

- **Before:** a body's modifiers above its body modifier (an Armature, a Tetrahedralize), and a
  rig's animated pose. Pins, attachments and jiggle bones read these.
- **After:** the body's own result and the modifiers below it, a rig's jiggle bones as the world
  moved them, and anything those bones deform.

Three workarounds cover the gap today:

1. **The host runs its members' stacks** (6B.2, `member_geometry` in `MOD_physics_world.cc`).
   The host evaluates each member's modifiers above its body modifier itself, because the member
   only evaluates them after the world. Those modifiers run twice per frame, and the host has to
   depend on whatever they read.
2. **Driver objects** (4.4). A hidden duplicate carries the armature-deformed mesh for pins. 6B.2
   made them mostly unnecessary, but Create Driver is still in the Shape panel.
3. **Control and deform rigs** (8.6). A rig whose jiggle bones simulate in a world can't also
   deform a body of that world above its body modifier: the body feeds the world, the world
   moves the rig's bones, and the rig deforms the body, which is a cycle. Characters need a
   second rig.

## Target

- Each physics body gets a **pre-physics geometry** operation in the dependency graph: its stack
  up to the body modifier, with the result kept on the evaluated object. The world's host
  depends on those operations, and each body's remaining stack depends on the world.
- Each armature keeps its **animated pose** (the pose at `BONE_READY`, before the jiggle solver
  or the world writes it) apart from its final pose. An Armature modifier in a body's
  pre-physics stage reads the animated pose and depends on `BONE_READY`. Modifiers after physics
  read the final pose.
- A character is then one armature that is animated, deforms the flesh above its body modifier,
  carries World jiggle bones, and deforms things after physics.

## Phase 1: Design

- [ ] **E.0** Map the current evaluation and write the design into this file. No code.
  - The geometry operations of an object and its data (`GEOMETRY_EVAL` and its neighbors), and
    where the modifier stack runs (`BKE_object_handle_data_update`, the mesh wrapper).
  - The pose operations (`POSE_INIT`, `BONE_LOCAL` to `BONE_READY` and `BONE_DONE`,
    `POSE_JIGGLE_SOLVER`, `POSE_DONE`), and which of them an Armature modifier depends on.
  - The world relations in `depsgraph/intern/depsgraph_physics.cc`
    (`DEG_add_world_member_relations`, `DEG_add_jiggle_world_member_relations`) and the
    callbacks the kernel registers.
  - Where a stage's result can live across copy-on-evaluation, undo and render depsgraphs, and
    what an F12 render or a frame change handler sees.
  - Measure what the duplicated member evaluation costs in the two-characters hug scene, and
    how long a rebuild of `bf_depsgraph` and `bf_blenkernel` takes.

  *Done when:* the design is written here, with the operations to add, the relations to move,
  where the results live, and the risks, and the user has agreed to it. Tag `split-p1`.

## Phase 2: Bodies

- [ ] **E.1** Pre-physics geometry stage. Split a body object's geometry evaluation at its body
  modifier into two operations. The first keeps its result. The host reads each member's kept
  result instead of running its stack, and `member_geometry` goes away.
  *Done when:* all physics tests pass, the reference dump and a dump of the world scenes are
  bit-identical to before, no object evaluates another object's modifiers, and the hug scene's
  playback time is measured.
- [ ] **E.2** Driver objects retired. Pins read the pre-physics stage directly. Create Driver
  leaves the UI. A driver saved in an old file still drives its body.
  *Done when:* the checks of `tetrahedral_softbody_driver.py` pass with the Armature on the body
  itself, and an old-file case with a driver still plays the same. Tag `split-p2`.

## Phase 3: Rigs

- [ ] **E.3** Animated pose stage. Keep each bone's animated pose apart from its final pose.
  Armature modifiers in a body's pre-physics stage read the animated pose, and their relations
  point at `BONE_READY` instead of the final pose.
  *Done when:* a flesh body deformed by the same rig whose World jiggle bones it holds builds
  without a dependency cycle, and moves like the control and deform rig version of the 8.6
  scene.
- [ ] **E.4** One-rig character. A test scene with one armature that is animated, deforms the
  flesh, carries World jiggle bones attached to the flesh, and deforms a strand after physics.
  `PHYSICS_GUIDE.md` drops its note about needing a separate control rig.
  *Done when:* the scene plays back stably, its cache replays, and the guide describes the
  one-rig setup. Tag `split-p3`.

## Risks

- A change in how objects evaluate reaches every Blender feature, not only physics. The full
  regression suite, not only the physics tests, has to run before each commit of Phases 2 and 3.
- Render depsgraphs, undo and linked or library-override rigs can each keep stale stage results.
  E.0 has to say how each one gets a fresh result.
- Rebuilds of the core libraries take much longer than the solver work so far, so the steps
  are sized to change each library as few times as possible.
