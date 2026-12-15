# Evaluation split plan

Evaluate each physics body and each rig in two stages, before and after the physics world, so
one character needs one mesh and one rig, with no driver objects and no control and deform rig
split. This is the "Later (optional)" item of `docs/plans/PHYSICS_PLAN.md`.

## Working rules

- Same as `docs/plans/PHYSICS_PLAN.md`: branch `blendphys`, never push; one commit per step, prefixed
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

- [x] **E.0** Map the current evaluation and write the design into this file. No code.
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

- [x] **E.1** Pre-physics geometry stage. Split a body object's geometry evaluation at its body
  modifier into two operations. The first keeps its result. The host reads each member's kept
  result instead of running its stack, and `member_geometry` goes away.
  *Done when:* all physics tests pass, the reference dump and a dump of the world scenes are
  bit-identical to before, no object evaluates another object's modifiers, and the hug scene's
  playback time is measured.
- [x] **E.2** Driver objects retired. Pins read the pre-physics stage directly. Create Driver
  leaves the UI. A driver saved in an old file still drives its body.
  *Done when:* the checks of `tetrahedral_softbody_driver.py` pass with the Armature on the body
  itself, and an old-file case with a driver still plays the same. Tag `split-p2`.

## Phase 3: Rigs

- [x] **E.3** Animated pose stage. Keep each bone's animated pose apart from its final pose.
  Armature modifiers in a body's pre-physics stage read the animated pose, and their relations
  point at `BONE_READY` instead of the final pose.
  *Done when:* a flesh body deformed by the same rig whose World jiggle bones it holds builds
  without a dependency cycle, and moves like the control and deform rig version of the 8.6
  scene.
- [x] **E.4** One-rig character. A test scene with one armature that is animated, deforms the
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

## E.0 evaluation design

### Current order

The dependency graph builders register a keyed PHYSICS_GROUP_SIM on the
scene point cache. BKE_modifier_eval_physics_group gathers the evaluated
members and calls simulate in MOD_physics_world.cc. Time, object parameters,
the preceding modifier and any source group feed the operation. The result
feeds the body modifier. DEG_add_world_member_relations supplies membership,
transforms and the data ID's GEOMETRY_EVAL_DONE. This only guarantees the
base data. Modifier operations order dependencies and invalidation.

The actual stack runs between GEOMETRY_EVAL_INIT and completion of the
object's GEOMETRY_EVAL, through BKE_object_eval_uber_data and
BKE_object_handle_data_update. For meshes, mesh_build_data calls
mesh_calc_modifiers, which handles virtual shape keys, deformation,
constructive operations, custom data, mapping and the final geometry set.
Edit meshes have a separate path. Hair uses Curves geometry sets.

Today member_geometry repeats the prefix using another modifier list or a
separate Curves loop. It can reuse a viewport checkpoint for a static
tetrahedral prefix. After simulation, deform_member looks up results by
original session UID and verifies the point count. Attachment colliders and
baked source bodies also use member_geometry. Rigid transforms come from
DEG_add_rigid_world_member_relations. DEG_add_jiggle_world_member_relations
orders animated bones before the group and the group before POSE_JIGGLE_SOLVER.

### Geometry

Insert PHYSICS_INPUT before the first active body modifier in each graph's
mode. Connect the preceding modifier or GEOMETRY_EVAL_INIT to this operation,
then to the group, the body modifier and the suffix. Order visibility,
transform, parameters, evaluated data and virtual modifiers before the
input. Keep custom data requirements from the entire stack. A Collision-only
attachment surface stops at Collision. Its existing geometry dependency
orders it before the group. Source groups precede receivers.

Keep the intermediate geometry set on the object's graph ID node beside
PhysicsMeshCheckpoint. Save leading deformation, ORCO meshes, constructive
state and the cut modifier UID. The group borrows the owned geometry
read-only. Final evaluation resumes from a copy-on-write reference and
preserves non-mesh components. Leave the public object data pointer alone.
Retain regular edit-mode evaluation when the body is disabled.

Changes in data, prefix, masks, visibility or topology invalidate the
input. A suffix-only edit should reuse it. Rebuilding the graph for undo,
linked data or library overrides discards the snapshot. No evaluated pointer
is saved in DNA. Viewport and F12 graphs have separate inputs and modifier
visibility settings. Frame-change pre handlers see the preceding published
state and post handlers the finished result.

### Pose

POSE_INIT prepares channels. BONE_LOCAL, parenting, constraints and IK
lead to BONE_READY and the applicable solver operations. Jiggle sits
between READY and BONE_DONE on affected bones, before POSE_DONE.
MOD_armature.cc normally depends on final bones by vertex group or the
entire pose for envelopes. Feeding that back into the group creates a cycle.

Capture a graph-local animated pose after required READY and IK operations,
before the group. Derive deform matrices, dual quaternions and B-Bone data
from that snapshot. Prefix Armature modifiers in the same group depend on
the animated stage and transform. Never replace the live pose temporarily.
The group then drives jiggle, final bone matrices and POSE_DONE. Other rigs
and suffix modifiers retain final-pose dependencies. Keep saved drivers
working. Test parent chains, IK, constraints, nonuniform transforms, multiple
groups, motion blur, undo and replay against the two-rig setup.

### Measurements

In the ten-job Release rebuild after the diagnostics DNA change, Ninja
recorded 24 dependency graph translation units in 8.5 seconds and 111 kernel
translation units in 174.5 seconds, including 135 seconds for volume.cc.
These are concurrent incremental build spans excluding the final link.

Across CPU frames 2–40 the dressed hug took 95.36 ms/frame, including
94.89 ms in the group. The tetrahedralization is applied and pins follow
bones directly, so this scene duplicates no Armature calls. With an
Armature before each body it took 97.44 ms/frame including 96.96 ms in
the group. The two ordinary Armature timers totalled 0.039 ms/frame,
an estimate of repeated modifier work excluding geometry copies. The
difference between scenes includes changes in solver inputs. Compare
ordered float coordinates over all 40 frames in both setups and 2,051
samples from pins, collisions, frame-rate and world tests after the split.

### E.1 verification

All 779 non-CUDA and 29 CUDA checks passed. The six coordinate digests
matched E.0 exactly. The standard hug averaged 93.70 ms/frame and the
Armature variant 92.25 ms/frame. Other tests ran concurrently, so these
measurements do not establish a speedup. Reused objects receive fresh
input on graph rebuild, including static collision surfaces. The stack
test checks downstream animation, upstream target edits and rewind.

### E.2 verification

Direct Armature pins and a saved and reloaded driver matched within 1 µm
over 20 frames in both single-body and shared worlds. The creation operator
remains available to scripts and is hidden from search. The panel shows
the driver field only for existing assignments. All 779 non-CUDA and 29
CUDA checks passed, including the resumed CUDA run.
