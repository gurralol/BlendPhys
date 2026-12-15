# Unified character physics plan

## Goal

One physics system in BlendPhys that brings characters to life on top of their animation,
with every part able to affect every other part.

- **Flesh:** tetrahedral soft bodies.
- **Clothes:** cloth, including layers and stiff pieces like belts and holsters.
- **Accessories:** necklaces and cords as strands, plus rigid bodies (guns, pendants, buckles).
- **Hair:** hair guides (Curves objects) as strands, sharing contacts with flesh and cloth.
- **Jiggle bones:** per-bone settings, blended with the keyframes.
- **Force fields:** wind and the other Blender fields.
- **Attachments between any two pieces:** clothing stitched together, clothing pinned to flesh,
  a rigid body glued to a strand, anything pinned to a bone or to animated geometry.
  Each attachment has a strength, and it pulls both ways.

Everything shares one base: a single XPBD solver that steps all of it together, so every
contact and attachment pushes both ways, including between characters. Skeletons follow the
keyframes and the physics adds the secondary motion. Floors and props stay ordinary
Collision objects that push but don't get pushed.

**How it looks to the user:** one modifier per material, each with its own Physics tab
button. A mesh becomes cloth with Blender's Cloth button, flesh with Tetrahedral Soft Body,
and a string, necklace or hair with Strand. A solid object uses Blender's Rigid Body button. Each
of them has an Attachments panel and a collision checkbox, and every body with that checkbox on
interacts with every other one. There is no host object to choose.

**Rigid bodies:** Blender's Rigid Body is replaced completely (the user's decision,
2026-11-27). Its buttons, settings, operators and cache stay, but the unified solver runs them
and Bullet is not used. So ordinary rigid body scenes (stacks, falling objects, constrained
mechanisms) have to keep working, not only character accessories.

**Not the goal:** ragdolls, or characters knocking each other over.

## Working rules

- **Branch:** work in this checkout on `blendphys`. Never push to `origin` (upstream Blender).
- **One commit per step**, made once the step builds and its tests pass. Start the message
  with `Physics:` and the step number, for example `Physics: 1.1 Apply force fields to soft bodies`.
  Tick the step's checkbox in this file in the same commit.
- **Tag the end of each phase** (`physics-p0`, `physics-p1`, ...) so there is a known-good
  point to return to.
- **If something breaks:** find the last good commit with `git -C blender log --oneline`,
  then `git -C blender revert <commit>` to undo a step while keeping history, or check out a
  tag to inspect an older state.
- **Every step keeps the existing tests passing:**
  `ctest -C Release -R "modifier_tetrahedral"` from the build directory, plus the step's new tests.
- **Build only the touched projects**, never ALL_BUILD unless needed.

## Rebuild costs (measured on the old computer)

| Change | Rebuild |
| --- | --- |
| Core solver code in its own library | 1–2.5 min (a few files + relink) |
| Modifier `.cc` | 1–1.5 min |
| Depsgraph operation codes (`deg_node_operation.hh`) | 1–2 min + relink |
| Constraint settings (`DNA_constraint_types.h`, 56 files) | ~8–10 min with bf_rna |
| Modifier settings (`DNA_modifier_types.h`, 270 files) | ~10 min with bf_rna |
| Rigid body settings (`DNA_rigidbody_types.h`, ~25 files) | ~8 min with bf_rna (estimate) |
| New RNA property (`RNA_prototypes.hh`, 378 files) | ~10 min; batch new properties |
| Scene settings (`DNA_scene_types.h`, 1,495 files) | ~35 min |
| Object or pose channel settings (1,800+ files) | ~45 min |
| Full build | ~2 h |

Put each setting where it belongs, even when that header is expensive to rebuild. The user
moved to a faster computer (2026-12-03), so long rebuilds are acceptable. Use the table only
to batch changes to the same header.

## Phase 0: Baseline

- [x] **0.1** Commit the existing uncommitted work so the tree is clean before physics work starts.
  Done as seven topic commits (branding, EEVEE panoramic cameras, shape key folders, sculpt
  tetrahedral interiors, Remesh Minimum Size, Tetrahedralize sliver repair, soft body pin
  groups and skin).
- [x] **0.2** Build and run all tetrahedral tests. Record any failures here as the starting point.
  Baseline 2026-11-25: all 10 `modifier_tetrahedral*` tests pass (55 s).
- [x] **0.3** Commit this plan. Tag `physics-p0`.

## Phase 1: Force fields in the soft body

- [x] **1.1** Apply the scene's force fields to soft body vertices every substep
  (`BKE_effectors_create` / `BKE_effectors_apply`, as cloth does), with all fields at full
  strength so no new settings are needed. Add force field dependency relations, and include
  the fields in the frame history so replay stays correct.
  *Done when:* a new `tetrahedral_softbody_fields.py` shows wind pushing a body, and a scene
  with no fields gives the same result as before.
  Done 2026-11-26. Each frame records its fields, and Blender's field code evaluates the
  records. The part of a field that acts along surfaces (Wind Factor) presses on the boundary
  faces that meet the air, as on a 1 kg/m² sheet, so heavier bodies move less. The rest
  accelerates every vertex like gravity. Surface, Every Point, Texture, Fluid Flow and
  particle fields are ignored with a warning. With no fields the solver path is unchanged.

## Phase 2: Extract the shared core

- [x] **2.1** Move the solver state, substep loop, material and skin constraints, contacts
  and frame history out of `MOD_tetrahedral_softbody.cc` and `MOD_tetrahedral_collision.cc`
  into a core library under `source/blender/simulation/`, as plain C++ with no DNA. The
  modifier becomes a thin adapter.
  Done 2026-11-26: `SIM_xpbd_softbody.hh` and `SIM_xpbd_contact.hh` in `bf_simulation`
  (namespace `blender::xpbd`). The modifier reads vertex groups, pins, Collision objects,
  force fields and the point cache. Force fields reach the core through `FieldRecord` and
  `FieldEvaluator`. A reference run of 21 position samples (floor, pins, moving collider,
  self-collision, skin with weights, fields with noise, frame-rate replay, subframes) is
  bit-identical before and after.
- [x] **2.2** Introduce the world, body and constraint structure: a world holds bodies, each
  body type adds its constraints, and corrections can be summed per body (needed later for
  rigid bodies).
  *Done when:* every existing tetrahedral test passes with unchanged results.
  Done 2026-11-26 in `SIM_xpbd_world.hh`. A `World` keeps every body's points in one set of
  particle arrays, so later constraints and contacts can join points of different bodies by
  index. A `Body` owns a range of points and an ordered list of `ConstraintSet`s
  (`TetrahedronSet`, and `TriangleStretchSet` / `HingeBendingSet` for the skin, which cloth
  can reuse). Contacts hand their summed corrections to a per-body rule
  (`contact::ApplyCorrections`); deformable bodies use `apply_average`. The recorded history
  keeps per-body inputs (`BodyInputs`). The 21-sample reference stays bit-identical.
- [x] **2.3** Solve constraints in parallel. When a body is built, sort each constraint type into
  colors so that no two constraints of one color share a vertex, then solve one color at a
  time with `threading::parallel_for` (colored Gauss-Seidel). Color by vertex indices only, so
  cloth, strands and attachments added later are colored without extra work. The per-vertex
  loops (prediction, floor, velocities) run in parallel too. Contacts stay serial for now,
  because they change every substep.
  *Done when:* results are bit-identical for any thread count, the existing tests pass, and
  the time per frame for a character-sized body is recorded here before and after.
  Done 2026-11-26 (`Coloring`, `color_constraints` in `SIM_xpbd_world.hh`). Results are
  bit-identical for 1, 2 and 4 threads. Timings on this 4-core machine for a 1.7 m body with
  9,208 vertices (an icosphere, Tetrahedralize at 0.035 m, 8 substeps, 8 iterations, falling
  onto the floor), averaged over 24 frames:

  | | Before (serial) | After, 4 threads | After, 1 thread |
  | --- | --- | --- | --- |
  | No skin | 1,702 ms/frame | 737 ms/frame | 2,262 ms/frame |
  | Skin | 1,801 ms/frame | 852 ms/frame | |

  One thread is slower than before because a color's constraints are spread out in memory.

**Note on 2.3:** today the solver runs on one core: tetrahedra, skin, pins and contacts are
solved one after another in `advance_substep`. Threading is done here, not in 9.3, because the
core is being restructured anyway, every later body type then gets it for free, and playback
speed decides how pleasant tuning is on a slow machine. The constraint order changes, so
results move slightly. That's fine: the tests check behavior and replay, not stored positions.

## Phase 3: Cloth in the core (one object)

- [x] **3.1** Give triangles that belong to no tetrahedron a mass from their area, plus stretch
  and bending constraints, so a cloth sheet can live in the same object as a soft body.
  Done 2026-11-26 (`add_deformable_body`, `ShellSettings`). Cloth reuses the skin's stretch
  and bending sets. A mesh without Tetrahedralize data is all cloth. Wind presses on cloth
  from either side. Until 3.3, cloth uses 0.2 kg/m^2, 0.001 m/N and 1e5 1/(N m).
  `tetrahedral_softbody_cloth.py` covers the floor, a pinned sheet hanging, draping over a
  pad joined into the same object, and wind.
  Self-collision is slow: a 0.3 m sheet with 441 vertices takes 771 ms per frame with it and
  17 ms without, and a small pad 475 ms instead of 45 ms. The time is spent in the serial
  feature tests. Making contacts parallel stays in 9.3, but should come earlier if it gets in
  the way.
- [x] **3.2** Contact between separate pieces uses the full contact gap. The rest-pose gap cap
  applies only within one piece.
  Done 2026-11-26. `Particles::pieces` numbers the connected pieces (joined by cells and cloth
  triangles), unique across bodies. Pieces that start a tick closer than the contact distance
  separate at 0.1 m/s instead of all at once: without that limit, a sheet placed 3 mm above a
  pad was launched half a meter into the air. Colliders still push out at once; the same limit
  may be worth adding there later.
- [x] **3.3** Cloth settings (mass per area, stretch and bending stiffness, thickness) in the
  modifier struct, added in one batch.
  *Done when:* a sheet drapes over a soft pad in one object, cloth settles on the floor, and a
  heavy cloth visibly dents the pad.
  Done 2026-11-26: Cloth Density, Stretch Compliance and Bending Compliance, appended to
  `TetrahedralSoftbodyModifierData`, in a Cloth subpanel. Thickness got no setting of its own:
  the existing Distance and Self Distance already set how far cloth stays from colliders and
  from the rest of the body. The rebuild took 12 minutes (RNA 250 s, all modifiers 323 s).

## Phase 4: Shared world (several objects)

- [x] **4.1** Risk check first: a Physics World modifier on a host object and a Physics Body
  modifier on members, which only passes base meshes through the world and back. Confirm there
  are no dependency cycles, edits update, and scrubbing works.
  Done 2026-11-26 without new modifier types: the Tetrahedral Soft Body modifier is both. A
  body with **Simulate With** set is a member of that object's world. The host simulates
  itself and its members, which copy their result back. The host reads members' own mesh
  data and transforms through `DEG_add_world_member_relations` (new), never their evaluated
  geometry, so there is no cycle. A member's settings edits also re-evaluate the host. The
  host's timing, colliders and fields apply to the whole world. While a world has members it
  skips Blender's point cache (4.3). A **Driver** object pointer was added in the same
  settings batch for 4.4. `tetrahedral_softbody_world.py` checks that non-touching members
  match standalone bodies bit for bit, scrubbing, edits, and leaving the world, with no cycle
  warnings.
- [x] **4.2** Soft bodies and cloth as members, with two-way contact between members.
  Done 2026-11-26 (`contact::solve_between_bodies`). Each pass, after the bodies' own
  material and contacts, the collision faces of different bodies collide with each other.
  Both sides move by their masses. A pair keeps the larger of the two Distances and averages
  their Self Friction, and each body applies its own Impulse Clamp. The world test checks a
  box resting on a soft pad, a heavy box denting the pad more, and a separate cloth object
  draping over the pad.
- [x] **4.3** World-level frame history and cache: replay after edits, and baking.
  Done 2026-11-26. The recorded inputs already lived in the world (2.2). The host's point
  cache now stores a shared world's frame: the host's points, then each member's points in
  the member's own local space, so cached and baked playback give members exactly the
  positions they were simulated with. A single body's frames are unchanged. Members read the
  frame from the host whether it was simulated or read from the cache, and a baked host keeps
  only that frame in memory. Baking is done from the host.
- [x] **4.4** Driver objects: pins and immovable body parts read hidden armature-deformed
  copies of the body, plus an operator that creates the driver.
  Done 2026-11-26. With **Driver** set, pin targets come from the driver's evaluated mesh, and
  fully pinned points take the driver's positions. Whoever simulates the body depends on the
  driver: a standalone body itself, or the host of its world through a callback of
  `DEG_add_world_member_relations`. **Create Driver** (`object.tetrahedral_softbody_driver_add`,
  in the Shape panel) links a hidden duplicate that shares the body's mesh, keeps the
  modifiers above the soft body, and takes the body's deform-only ones such as its Armature.
  `tetrahedral_softbody_driver.py` checks the operator and that pins follow a sliding bone,
  alone and as a world member.
- [x] **4.5** Force fields at world level. Collision objects act as the one-way environment.
  *Done when:* two characters' flesh press into each other both ways, cloth on a character
  follows its driver, and replay after scrubbing matches.
  Done 2026-11-26. The host samples fields and Collision objects once for the whole world:
  fields push every body, and each body's collision faces meet the colliders. Tests: a wind
  field moves host and member by the same closed-form amount, a member rests on a Collision
  plane, bodies press into each other both ways (4.2), a rigged cloth member follows its
  driver while resting on its host, and cached replay and scrubbing match (4.3).

## Phase 5: Attachments

- [x] **5.1** Point-to-point and point-to-surface attachments between any members (cloth to
  cloth, cloth to flesh), with a strength, and a bind operator that stores the bindings.
- [x] **5.2** Pins to bones and animated geometry, reworked as attachments to targets that
  can't move.
  *Done when:* a collar stitched to a shirt stays on, a tight waistband squeezes the flesh, and
  strength behaves smoothly from loose to rigid.
  Done 2026-11-26, in one settings batch. **Attachments** (a list on the modifier) hold a
  vertex group to the nearest surface of a target body in the same world, or of the body's
  own other pieces, within Max Distance. Instead of a bind operator, the binding is found
  from the rest pose whenever the world is built, so it can't go stale. `AttachmentSet`
  solves them with the pins' normalized compliance and moves both sides by their masses.
  **Pin groups** can follow an armature's bone directly, as if fully weighted to it. Pins to
  animated geometry were already there (the stack above, or a driver), so pins kept their own
  code. `tetrahedral_softbody_attachments.py` checks a stitched sheet hanging from another,
  strength from loose to rigid, a strip lifting a soft pad, and bone pins.
  Limitation: a light cloth attached to heavy flesh passes on only part of its tension at the
  default 8 substeps, because Gauss-Seidel converges slowly across that mass ratio. A strip
  pulled up by its ends lifted a pad 0.13 mm at 8 substeps, 1.1 mm at 32, and 1.5 mm at 32
  with 32 iterations. 9.4 addresses it.

- [x] **5.3** Allow explicitly selected Collision meshes to anchor body attachments, including
  animated and deforming surfaces outside the contact collection.
- [x] **5.4** Allow Curves hair strands to own attachments, optionally selected by point attribute.
- [x] **5.5** Complete rigid-body and world-enabled jiggle-bone attachments, including groups
  with no deformable member. The CPU and CUDA pairing tests move each of the seven target
  types and measure the bound point on each of the six source types.
- [x] **5.6** Painted surface sliding for cloth, flesh, mesh strands and Curves hair on cloth,
  tetrahedral boundaries and animated Collision meshes. Slide weights set tangential freedom.
  One damped spring resists displacement and returns the point along connected faces. Settle
  weights retain a fraction of each new excursion. The signed surface gap follows the target.
  Fixed attachments remain the default. CUDA worlds synchronize the sliding pass with the CPU
  because the target vertices can change at every crossing.
  `physics_surface_slide.py` checks a 10 cm pull and release, painted anchors, repainting,
  return around folds and openings, two-way pull, Curves attributes, replay and baked reload.
- [x] **5.7** Add optional smooth edge crossings for surface slides. Surface Smoothing sets
  the distance over which the gap direction blends across connected faces. Return Time gives
  the spring's approximate 95% recovery time in seconds. Existing files keep their original
  crossing mode and spring frequency. The CPU and CUDA slide tests cover a convex crease,
  smoothing width, timed release and saved settings.

- [x] **5.8** Preview the accepted rest-pose links for each tetrahedral soft body attachment
  while adjusting Max Distance.
- [x] **5.8a** Redraw the stationary viewport when attachment link visibility changes.
  Verify both toggles through the normal event loop.
- [x] **5.8b** Follow the evaluated source point and target surface in the attachment overlay.
  Track sliding contacts and rotating rigid surfaces during playback and scrubbing. Store the
  endpoints in new bakes so the overlay can also be enabled after reopening the file.
- [x] **5.9** Add per-vertex Pivot attachments for tetrahedral soft bodies. Keep the rest gap
  and paint angular stiffness and damping independently on links to mesh surfaces.

- [x] **5.10** Add Sliding Eyelet attachments for strands. Bind an object origin to one edge's
  interior and feed along the connected chain in either direction, retaining open ends.
  Cover mesh and Curves authoring, moving guides, CUDA, replay and baked reload.

- [x] **5.11** Add Smoothness to Sliding Eyelet. Blend the feed estimated from both ends of
  an edge and sample strain on the adjacent legs. Keep guide contact exact and preserve
  the original behavior at zero. New eyelets start at 0.5. On the 33-point ring demo,
  0.25 reduced the largest frame-to-frame change in feed from 0.244 to 0.121 scene units
  over 72 frames. Cumulative travel changed from 2.119 to 2.080 scene units.

- [x] **5.12** Generate a shared cloth fascia around a selected limb's anatomy and bind
  the fat cavity to it with painted surface sliding. Preserve the outer sculpt on a display
  copy. Check a two-muscle crossing, a tether, release, cell orientation and invalid walls
  in `fascia_fat.py`.

- [x] **5.12a** Allow shallow fascia intersections near the skin. Bound each local
  adjustment, preserve the outer sculpt, and test the repaired fat volume under motion.

- [x] **5.12b** Classify fascia containment across deep skin folds using the closed
  surface. Check the Rachel hip and thigh selection and a synthetic concave fold.

- [x] **5.12c** Prepare evaluated fascia inputs on temporary copies. Clean, close and orient surfaces, isolate the enclosing wall and preserve the display mesh.

- [x] **5.12d** Search bounded voxel resolutions and bridge widths for a connected fascia. Preserve manual lengths and check the Rachel settings in fascia_fat.py.

- [x] **5.12e** Validate Conform and retry with regularized walls before binding. Support flat cells on recovered walls and verify temporary volume cleanup and sliding.

- [x] **5.12f** Report fascia preparation, chosen lengths and failure stage. Mark clearance problems and the thinnest regions on diagnostic previews.

- [x] **5.12g** Set Fat Tet Size at generation or preview live Conform spacing on saved walls. Check cancellation, legacy rigs, weight transfer and rebinding in fascia_fat.py.

- [x] **5.13 Bend a mesh strand at a sliding eyelet.** An optional point at the guide splits the evaluated edge. Its two legs share the edge's rest length as the strand slides. Preserve the authored points and record the active edge for baked playback. Cover bending, edge crossings, and replay in the sliding eyelet tests.

- [x] **5.14 Thread an open mesh strand through multiple bending eyelets.** Bind rings in strand order, share the stretch budget when several occupy one edge, and preserve each guide in evaluated geometry and baked playback.

## Phase 6: Strands

- [x] **6.1** A strand body type for necklaces and cords: stretch, bending and a thickness
  (twist later). Read the strand's points through a small adapter so the body type doesn't
  depend on meshes, because 6.4 feeds it hair curves.
- [x] **6.2** Contact between thick strand edges and triangles, and between strands.
- [x] **6.3** Strand attachments (clasps, cord ends).
  *Done when:* a necklace rests on a moving neck without passing through, and a cord hangs and
  swings.
  Done 2026-11-26, in one commit. For now, strands are the loose edges of a Tetrahedral Soft
  Body mesh outside its cells, with their own settings (mass per length, stretch 1/EA, bending
  1/EI, radius); 6B.4 moves them to the Strand modifier. The core takes plain edge lists.
  Bending follows Kelager's triangle constraint, and bends under about two degrees at rest
  count as straight. **Each chain of edges is solved at once** as a banded linear system
  (Deul et al.), because Gauss-Seidel barely stiffened a long strand: a 21-point cord held at
  one end drooped 144 mm at the default 8 substeps and 8 iterations against 0.2 mm converged.
  It now droops 0.2 mm at any setting. Loops are cut at one point, and the constraints across
  the cut are solved one at a time. Wind pushes strand edges across their diameter.
  **Contact** treats each strand edge as a triangle with two equal corners and adds the radius
  to the body's distances. Bodies with strands project contacts after every material pass,
  because the direct solve moves points by the whole correction. **Attachments** can target
  strand edges, and a body attached to itself now skips only the points near each attached
  point along its edges (within twice Max Distance), not its whole piece, so a clasp can join
  the two ends of one necklace. `tetrahedral_softbody_strands.py` checks a hanging cord's
  length, that stiffer cords droop less, a necklace settling on shoulders and staying around
  a moving neck, a cord resting on a taut cord, wind, a clasp that keeps a necklace closed
  while an open one opens, and a heavy tag hanging on a cord.
  Known issue: joining a Tetrahedralized mesh with another mesh corrupts its cells, because
  the cells are stored on edges and the joined edges get default values. Separate objects
  (Phase 6B) avoid it, but Join should be fixed or refused.

Hair (Curves objects) was 6.4. It moved to 6B.4, where strands get their own modifier.

## Phase 6B: One modifier per material

Until now cloth and strands were parts of a Tetrahedral Soft Body mesh (triangles and edges
outside the cells), and bodies joined a world through a Simulate With object. The user-facing
model changes to one modifier per material. The solver core stays as it is: these steps change
the adapters, settings and panels.

- [x] **6B.1** Shared body front end. Split the adapter so one module reads any body from its
  modifier: settings, pins, pin groups that follow bones, a driver, attachments, collision
  settings and the cache. Move the attachment list into a struct that every physics modifier
  can hold, and let attachment targets be any physics body.
  Done 2026-11-26. `MOD_physics_world.cc` now holds the world: force fields, reading a body,
  the host and member paths and the relations. A small `ModifierSettings` reads what every body
  modifier has (collisions, substeps, pins, attachments, cache), and each modifier type adds its
  own material. `TetrahedralSoftbodyPinGroup` and `TetrahedralSoftbodyAttachment` became
  `PhysicsPinGroup` and `PhysicsAttachment` (renamed for old files), the Cloth modifier got an
  attachment list, and the cache ID works for any body modifier. No behavior change: the tests
  pass and the reference scenarios are bit-identical.
- [x] **6B.2** Automatic worlds. Every body whose collision checkbox is on simulates in one world
  with every other body that has it on. Bodies joined by an attachment share a world even with
  the checkbox off. Contact between two bodies needs the checkbox on both. Nobody picks a host:
  the adapter elects one in a fixed order, and both the depsgraph relations and the evaluation
  use that order. The host's point cache stores the shared frames. The world uses the most
  substeps and the earliest start frame of its bodies. Simulate With leaves the UI, and the
  world tests move to the checkbox.
  Done 2026-11-27. The host is the first body of the world by object name. The world uses the
  most substeps of its bodies and the host's cache frame range (not the earliest start frame),
  and collides with the Collision objects that its first colliding body is set to. **The host
  now runs each member's own modifiers above its body modifier** (an Armature, a Tetrahedralize
  that wasn't applied, and so on) and depends on what they read, so any body can be a member
  without applying its modifiers or making a driver. An edit to any body's settings re-evaluates
  every body, since one of them hosts, and reordering a body's modifiers rebuilds the
  relations, since the order decides what the host reads. New checks: an attachment joins two
  worlds with collisions off, and a member's Armature moves its pins while another body hosts.
  The cache test's two bodies turn collisions off to keep separate worlds.
- [x] **6B.3** Blender's Cloth modifier on the unified solver, replacing the classic solver for
  the modifier. Map the cloth settings onto a cloth body: vertex mass, tension, compression,
  shear and bending stiffness, damping, air viscosity, quality steps, the pin group and its
  stiffness, shrinking, collision and self-collision distances, friction and impulse clamps,
  field weights and the cache. Hide what the unified solver doesn't do yet (pressure, internal
  springs, dynamic base mesh); sewing becomes attachments. Add an Attachments panel to the
  Cloth tab. Particle hair dynamics keep calling the classic solver directly. Update or retire
  Blender's cloth regression tests whose expected results came from the classic solver.
  Done 2026-11-27. The Cloth modifier's evaluation, relations and cache go through
  `MOD_physics_world.cc`. Its settings map as: a new **Density** (kg/m², in the padding at the
  end of the cloth settings, 0.2 by default and for older files) replaces Vertex Mass;
  Quality Steps are substeps per 1/60 s; Air Viscosity is the damping per second; Tension and
  Bending scale the solver's compliances (0.015/tension and 50000/bending, so Blender's defaults
  give the soft body's default cloth); the pin group's weights are pin strengths; and the
  collision settings map one to one. The Cloth tab hides speed, bending model, spring damping,
  internal springs, pressure, sewing, shrinking, dynamic mesh, property weights and field
  weights, and gets an Attachments panel shared with the other body modifiers.
  `physics_body_cloth.py` checks hanging from the pin group, lying on a Collision plane,
  draping over a soft body with collisions on and falling through it with them off, being
  pushed out of a soft body it starts inside, a heavy sheet denting the soft body, bending
  stiffness, wind from either side, an attachment to a soft body, and the panels. The classic
  `physics_cloth` regression test is retired.
- [x] **6B.4** A Strand modifier with its own Physics button, for meshes made of edges (strings,
  necklaces, cords) and for hair Curves objects. Settings: density, stretch, bending, radius,
  pins, attachments and collisions. Curves objects accept only Geometry Nodes and Mesh
  Sequence Cache modifiers (`BKE_object_support_modifier_type_check` in
  `blenkernel/intern/object.cc`), so add the Strand modifier there and give it a
  `modify_geometry_set` that handles curves. Hair root points stay kinematic, taken from the
  incoming curves (after Deform Curves on Surface). Children are still interpolated by the hair
  node groups after the simulation.
  Done 2026-11-27. `MOD_strand.cc` is the new modifier: a Physics tab button for meshes and
  Curves objects, with physical properties, cache, pin groups, attachments and collision panels.
  On a mesh, every edge is a strand and faces are an error. On curves, the first two points of
  each curve follow the incoming curves, which holds the hair at its root and its direction
  there. Curves have no vertex groups in Blender, so hair has no pin groups or attachments of
  its own (other bodies can still attach to it). The world reads a hair member by running its
  geometry modifiers above the Strand modifier. Pin groups became generic like attachments.
  `physics_body_strands.py` holds the strand checks from Phase 6, now on the Strand modifier,
  with the tag and cord as separate objects; `physics_body_hair.py` checks Curves support,
  guides hanging from fixed roots around a head, roots following a moving head, and long
  guides resting on a cloth sheet.
  The hair found a contact bug: a contact whose point lies mostly on pinned points (a hair root
  inside the scalp's margin) can't be resolved, and the generalized mass multiplied its
  correction onto the nearest free point on every pass, so the hair thrashed instead of
  settling. Such contacts are now skipped. This changes the soft body reference's self-collision
  scenario (a body hanging from a pinned top) by up to 0.7 mm; the other 19 samples stay
  bit-identical, and the new baseline is `ref_p6b`. Hair needs much more damping than cords (5
  per second in the test), or it keeps swinging around the head.
- [x] **6B.5** Tetrahedral Soft Body is flesh only. Its cloth and strand settings leave the UI
  and RNA (the DNA fields stay for old files). A mesh with faces or edges outside its cells
  gets an error that points to the Cloth and Strand modifiers.
  *Done when:* a flesh body, a shirt with the Cloth modifier and a necklace with the Strand
  modifier, all with collisions on, interact with no other setup; turning collisions off on
  one lets it pass through the others; the shirt's Attachments panel holds its collar to the
  flesh; hair guides on a moving head swing, settle, and rest on the shoulders and the shirt
  without passing through; and each tab shows only its own material's settings.
  Done 2026-11-27. The soft body needs tetrahedra, and every mesh face must be one of their
  faces; faces or edges outside them get an error naming the Cloth or Strand modifier. Its
  cloth and strand settings left RNA and the Physics tab (the DNA fields stay). The soft body's
  cloth test is gone (its checks moved to `physics_body_cloth.py` in 6B.3), and the
  attachment, world and driver tests use the Cloth modifier for their cloth: a stitched sheet,
  a strip on a pad as two objects joined by an attachment, a sheet draping over a soft body, and
  a cloth that follows its own Armature while a soft body hosts the world. A new world check
  puts a soft pad, a Cloth sheet and a Strand necklace in one scene with no setup: the cloth
  drapes on the pad, the necklace rests on the cloth, and with its collisions off the necklace
  falls through both. Note: at Blender's default cloth friction (0.05) a sheet draped over a
  free soft block slowly slides off it; the soft body's cloth used to be caught by its floor.
  **Phase 6B done:** every *done when* above is covered by `physics_body_cloth.py`,
  `physics_body_strands.py`, `physics_body_hair.py` and the world and attachment tests. Tagged
  `physics-p6b`.

**Note on 6B.4:** no Blender hair system collides with soft bodies and cloth in both
directions, so hair is the largest gain for its cost in the plan.

## Phase 7: Rigid bodies and joints, through jiggle bones

- [x] **7.1** Rigid body core: position and rotation, inertia, corrections summed per body.
  Done 2026-11-27. `SIM_xpbd_rigid.hh` and `intern/xpbd_rigid.cc` hold plain C++ rigid bodies:
  position, quaternion rotation and a diagonal inertia in the body frame (a solid cylinder for
  a bone capsule). They are integrated with gravity and the gyroscopic term, corrected by XPBD
  positional and angular corrections between one body and a target or two bodies (Müller et
  al. 2020), and get their velocities from each substep's motion. Corrections apply in turn
  (Gauss-Seidel), which suits chains. Summing them per body is only needed once rigid bodies
  join the world's parallel passes in Phase 8. The world's soft solver is unchanged.
- [x] **7.2** Joints (ball and hinge, with angle limits) and the follow-the-animation spring.
  Done 2026-11-27. A ball joint, a swing limit (a cone around the target's Y axis, off at
  180°), a hinge (the X axes held together, with twist limits about them), and the follow
  spring: an orientation constraint toward the target with the pins' normalized strength
  compliance, so a strength of 1 is rigid. Each joint also has capsule-capsule and
  capsule-triangle contact.
- [x] **7.3** A Jiggle bone constraint (settings and influence) solved by a jiggle solver step
  for each armature, like IK. Bone capsules collide with the rig's other bones and one-way with
  Collision objects. Includes a frame history.
  *Done when:* a bone chain swings and settles, full follow strength matches the keyframes,
  influence fades smoothly, and scrubbing replays.
  Done 2026-11-27. The Jiggle constraint (Relationship list) has these settings: Stiffness
  (the follow spring), Damping, Gravity, Mass, Max Angle, Radius, Substeps, Ball or Hinge
  joint, and collision with objects and with bones. Its own evaluate step does nothing.
  - **Solver.** Each armature with jiggle bones gets a Jiggle Solver operation in the
    depsgraph (`BKE_armature_jiggle.hh`, `intern/armature_jiggle.cc`). It runs between the
    READY and DONE states of the bones it moves (the jiggle bones and everything below them),
    which are grouped as one IK-like tree so a child still waits for its parent. It depends on
    the time source and on Collision objects that the rig neither deforms nor parents.
  - **Simulation.** It works in world space, with the animated poses interpolated per
    substep. Each jiggle bone is a capsule body held at its head by a ball joint to its
    parent, which is either the parent's body or the animated parent when that isn't a jiggle
    bone. The follow spring pulls it toward its animated pose relative to that parent.
  - **Output.** The output is the animated pose blended toward the simulated one by
    influence; bones below a jiggle bone follow it rigidly.
  - **Full stiffness.** At Stiffness 1 a bone is kinematic and follows its animation exactly.
    Solved as a spring, four passes left up to 1 cm of error between the joint and the spring
    in a chain.
  - **Bone collision.** Jiggle bone capsules use the Radius setting and collide with each other
    and with the bones they hang from, which use their envelope radii. Pairs that touch at
    rest are skipped, as are a bone and its parent.
  - **Object collision.** Collision objects push the capsules one way, with their outer
    thickness.
  - **History.** Each armature's history keeps the inputs and state of every frame. Scrubbing
    back replays the recorded frames exactly. A changed setting re-solves the recorded frames.
    New animation at a frame drops the frames after it. A jump past the recorded frames holds
    the last recorded animation until the current frame.
  - **Limits.** Constraints that target a jiggle bone see its animated pose. Bones that aren't
    jiggle bones or their ancestors don't collide with jiggle bones. The rig's own deformed
    mesh can't be a collider (that would be a cycle; Phase 8 adds it through the world). The
    histories are kept until Blender quits.
  `physics_body_jiggle.py` covers each *done when* and also checks chains staying jointed,
  re-solving after an edit, the angle limit, the hinge, resting on a Collision plane, and two
  bones animated through each other staying apart.
  **Phase 7 done:** tagged `physics-p7`.

## Phase 8: Rigid bodies on the unified solver

The user decided at the start of this phase (2026-11-27) to replace Blender's Rigid Body
completely, rather than add a new modifier. The Rigid Body and Rigid Body Constraint buttons,
the scene's Rigid Body World and its cache keep their settings and operators, but the unified
solver simulates them instead of Bullet. On top of that, rigid bodies follow the 6B model:
they get a collision checkbox and an Attachments panel, and they share a world with the flesh,
cloth and strands they touch.

- [x] **8.1** Rigid bodies in the solver core. Each body has a position, rotation and inertia
  from its shape: box, sphere, capsule, cylinder, cone, convex hull or mesh, with a compound as
  the union of its children's shapes. Rigid bodies step in the same substeps as the deformable
  bodies. Covers:
  - contacts between rigid bodies (each shape's surface points against the other's distance
    field), with friction and bounciness;
  - damping and sleeping;
  - passive and animated bodies;
  - collision collections.
  Done 2026-11-27, together with 8.2. `SIM_xpbd_rigid_world.hh` and
  `intern/xpbd_rigid_world.cc` hold a `RigidWorld` built on the 7.1 bodies.
  - **Surface points.** Each shape gets points on its surface: a sphere is its center with its
    radius (so it rolls smoothly), a capsule is points along its axis, a box is its corners and
    points along its edges, a cylinder or cone is its rims and lines along its side, a hull is
    its corners and edges, and a mesh is its vertices and edges.
  - **Contacts.** Contacts are the points of one shape tested against the distance field of
    the other, both ways.
  - **Flat shapes.** A flat box or hull (a plane) and a mesh have two sides, and a body stays on
    the side its center was on at the start of the step. Points that went past a flat shape are
    caught at any depth.
  - **Stacked boxes.** Where faces of a box are nearly tied for the nearest, the one facing the
    touching point wins. That way equal boxes stack instead of slipping through each other's
    edges.
  - **Each substep:**
    1. Integrate, with gravity, the central forces, Bullet's damping, the axis locks and the
       gyroscopic term.
    2. Project joints and contacts for the world's solver iterations. Static friction holds
       each point up to its own share of the load.
    3. Derive the velocities.
    4. Run the same number of passes for bounciness and dynamic friction, so that an impact on
       many points stays even, then joint damping and motors.
  - **Sleeping.** A body sleeps after two seconds below its thresholds. It wakes when something
    hits it faster than its thresholds, or when an animated body moves into it.
  - **Overlaps.** Bodies that already overlap separate at most at 1 unit/s instead of
    exploding apart.
- [x] **8.2** Blender's Rigid Body on the unified solver. The scene's Rigid Body World steps a
  world of its rigid bodies instead of a Bullet world. Its substeps, solver iterations, time
  scale, frame range, cache and effector weights carry over, and Bake to Keyframes, Calculate
  Mass and Copy from Active keep working. Bullet is no longer used for rigid bodies.
  *Done when:* boxes fall and rest stacked, a sphere rolls down a slope, an animated body
  pushes others, collision collections and the friction and bounciness settings behave, a
  deactivated body wakes when hit, scrubbing replays, and Bake to Keyframes reproduces the
  simulation.
  Done 2026-11-27.
  - **Backend.** `intern/rb_xpbd_api.cc` in bf_simulation implements Blender's rigid body API
    (`RBI_api.h`) on the `RigidWorld`, and `rb_bullet_api.cpp` left the build. So the kernel's
    rigid body code, its RNA, operators and point cache are unchanged and now drive the
    unified solver. Bullet only computes the convex hull of a mesh, as Blender's Convex Hull
    node does.
  - **Bullet's rules kept.** Friction and bounciness of two bodies multiply. The Animated and
    Passive types and the axis locks behave as before. Cones, meshes and hulls with a custom
    margin get it as a skin around them. Inertia is exact for boxes, spheres and cylinders and
    taken from the bounds otherwise. Unlike Bullet, it follows the object's scale.
  - **Sweep test.** The world's convex sweep test sweeps the shape's points and narrows down
    the first touch.
  - **Tests.** `physics_rigid_body.py` covers each *done when*, plus a dropped cube, five
    stacked cubes, the sweep test, and baking by reading the cached frames from the start
    (the Bake to Keyframes operator itself inserts keys through an editor, which a background
    test doesn't have).
  - **Limits:**
    - Exporting a `.bullet` file is no longer possible.
    - Per-constraint solver iterations and split impulses are ignored.
    - Equal boxes placed overlapping by more than an eighth of their size aren't pushed apart.
    - Contacts are found after each substep's motion, so a very fast body can pass through a
      thin one.
    - 200 cubes in a pile take about 60 ms per frame, slower than Bullet.
- [x] **8.3** Rigid Body Constraints on the unified joints: Fixed, Point, Hinge, Slider,
  Piston, Generic, Generic Spring and Motor, with limits, springs, motors, breaking and
  disabled collisions.
  *Done when:* a hinged door swings within its limits, a chain of point constraints hangs and
  swings, a slider and a piston keep to their axis, a spring oscillates and settles, a motor
  turns a wheel, and a constraint past its threshold breaks.
  Done 2026-11-27. The joints came with the 8.1 backend; this step tests them through
  Blender's constraints.
  - **One joint for every type.** Every constraint type is one joint with Bullet's six axes in
    the constraint object's frame: linear X, Y and Z, then angular X, Y and Z (Euler angles of
    the second body's frame in the first). Each axis is locked, limited or free, by Bullet's
    convention.
  - **How each type maps.** A hinge turns about Z, a slider and a piston move along X, and a
    motor drives X. Point, Fixed, Hinge, Slider, Piston, Generic and Motor set their axes as
    Bullet does.
  - **Springs.** Springs are compliant axes toward the pose at creation. The first spring
    type's damping is a fraction of critical damping, the second's a rate.
  - **Motors.** Motors drive the velocity at the end of each substep, limited by their "max
    impulse" as a force, as in Bullet.
  - **Breaking.** A joint breaks when its impulse in a substep passes the threshold.
  - **Checks.** `physics_rigid_constraints.py` checks a trapdoor hinge with and without ±45°
    limits, a chain of five boxes on point joints, a slider down a 45° axis stopping at its
    limit, a piston turning about and sliding along a tilted axis, both spring types bouncing
    and settling at the loaded length, a motor holding 3 rad/s on a hinged wheel, and a fixed
    joint that holds below its threshold and breaks above it.
- [x] **8.4** Rigid bodies with flesh, cloth and strands. A rigid body whose collision checkbox
  is on joins the world of the other bodies that have it on. Contact goes both ways: soft
  points against the rigid body's distance field, and its surface points against their faces.
  A world with any deformable body is hosted by the first of them, as in 6B, and uses that
  host's substeps and cache. A world of only rigid bodies is stepped by the scene's Rigid Body
  World.
  Done 2026-11-27.
  - **Checkbox.** The Rigid Body's Collisions panel got the collision checkbox
    (`use_collision`, stored as `RBO_FLAG_NO_COLLISION` so old files keep it on). Off, the
    body collides with nothing.
  - **Membership.** Membership follows 6B, with rigid bodies added to the candidates. Rigid
    Body Constraints join their two bodies' worlds, like attachments.
  - **Building members.** The host builds its rigid members with the Rigid Body World's own
    code (`BKE_rigidbody_shape_new`, `BKE_rigidbody_body_new` and
    `BKE_rigidbody_constraint_new`, factored out of `rigidbody.cc`). Each member and each
    joint between members gets a key, so an edit rebuilds the world.
  - **Stepping.** The rigid world steps inside the host's substeps: it integrates with the
    deformable points, gets a pass in each of their passes, and fixes its velocities after
    them. Animated and passive members follow their animation, interpolated like pins.
  - **Contact.** A new sequential pass (`xpbd_rigid_soft.cc`) tests the deformable points
    against the rigid distance field, and the rigid surface points against the deformable
    collision faces, with static friction. It keeps each point on the side of a mesh or flat
    shape it came from. The distance is the deformable body's contact distance, and the
    friction is the rigid body's (the deformable bodies' friction values are far smaller).
  - **Hand-off.** A callback that the modifiers register tells the Rigid Body World which
    bodies a host simulates. It leaves those bodies and the joints between them out of its own
    world, and their transform sync reads the host's output. In the depsgraph, the host reads
    a member's transform before the rigid body simulation, its settings and its geometry, and
    the member's simulated transform waits for the host. Membership is read from the original
    objects, which no evaluation is changing.
  - **Cache.** The host's point cache stores each rigid member as three points (its origin
    and the tips of two axes), so replayed frames give the transform exactly.
  - **Tests.** `physics_body_rigid_world.py` checks:
    - a rigid box on a soft pad, pressing it in more when heavier;
    - a box with collisions off falling through;
    - cloth draped over a passive rigid box;
    - a ball resting in a cloth held at its edges;
    - a strand necklace on a rigid box;
    - two rigid boxes stacked on the pad;
    - exact replay when scrubbing;
    - rigid bodies that share no world with a deformable body simulating exactly as before.
  - **Limits.** Rigid bodies in such a world ignore Collision objects and the deformable
    bodies' own floors, so give them a rigid ground. The world's frame range and substeps are
    its host's. Deciding membership costs a search over the view layer's physics bodies for
    each rigid body on each frame.
- [x] **8.5** Attachments involving rigid bodies: an Attachments panel on Rigid Body, and rigid
  bodies as attachment targets (a pendant glued to a strand, a holster clip).
  Done 2026-11-27.
  - **Solver.** A new constraint in the world holds a deformable point to a point fixed on a
    rigid body, with the attachments' normalized strength. Both move by their masses.
  - **Rigid body as target.** Flesh, cloth and strand attachments can target a rigid body. Each
    attached point that lies within the max distance of its surface at rest is glued to the
    body where it is.
  - **Rigid Body panel.** Rigid Body got an Attachments panel: `RigidBodyOb.attachments`, read,
    written, copied and freed with the object, with `new_attachment` and `remove_attachment`.
    The attachment operators take a hidden `rigid_body` option. Each vertex of the group holds
    the nearest point of the target body, which stays where it was at rest relative to the
    rigid body. Each target point is held only once.
  - **Worlds.** Attachments from either side join worlds. A rigid body attached to another
    rigid body gets a warning that points to Rigid Body Constraints.
  - **Tests.** `physics_body_rigid_attachments.py` hangs a pendant on a slack necklace, attached
    from the pendant's side and from the necklace's: either way it pulls the middle down and
    stays at it. It also checks that a cloth strip held to an animated passive rigid body
    follows it while the rest of the strip hangs.
- [x] **8.6** Jiggle bones as world members, using a control rig and deform rig split, with
  flesh attached to the simulated bones.
  *Done when:* a gun settles in its holster and rattles when the character runs, a pendant
  drags the necklace down, and a rigid body hitting flesh swings the jiggle bone inside it.
  Done 2026-11-27.
  - **World checkbox.** The Jiggle constraint got a World checkbox (`JIGGLE_USE_WORLD`, off by
    default). With it on, every jiggle bone of the rig simulates in the world of the
    deformable and rigid bodies with their collisions on.
  - **Capsule bodies.** Each bone becomes a capsule rigid body from head to tail, with the
    constraint's radius, mass, damping and gravity. Phase 7's joint functions hold it: a ball
    joint at the head to its parent's body (or to its animated pose when the parent isn't a
    jiggle bone), the swing limit or hinge, and the follow spring. At full stiffness the bone
    is placed on its anchor.
  - **Contacts and attachments.** The bones touch everything else in the world both ways, but
    not each other. Flesh, cloth and strand attachments can target the rig: each point glues
    to its nearest bone.
  - **Depsgraph.** The host reads the bones' animated pose from their `BONE_READY` operations,
    and the rig's jiggle solver waits for the host. Through a callback it writes the world's
    result, blended by influence, instead of solving.
  - **Control and deform rigs.** The flesh must not be deformed by the rig whose jiggle bones
    it holds, or the depsgraph has a cycle. Drive it with a separate control rig or with its
    own pins.
  - **Fixes found by the scenarios:**
    - A body no longer touches the rigid bodies or bones it is attached to (a bone glued inside
      its flesh fought the flesh's surface).
    - Soft and rigid contacts got a velocity pass that drops the separation their projection
      added, as rigid contacts have.
  - **Tests.** `physics_body_character.py` covers the phase's *done when*:
    - a kinematic ball pushed into a flesh blob, whose core is glued to the World jiggle bone
      inside it, swings the bone away from the hit, and the same rig stays still without the
      hit;
    - a gun settles in a cloth holster held at its rim, then rattles in it without falling out
      while the holster jerks back and forth;
    - the pendant on the necklace is the 8.5 test.
  - **Limits:**
    - A light cloth carrying a rigid body about a hundred times heavier lets it through at
      Blender's default cloth quality. The holster in the test uses quality 10, and XPBD needs
      more substeps for such mass ratios.
    - In a world, the jiggle bones ignore Collision objects and their own substeps.
  **Phase 8 done:** every *done when* above is covered by `physics_rigid_body.py`,
  `physics_rigid_constraints.py`, `physics_body_rigid_world.py`,
  `physics_body_rigid_attachments.py` and `physics_body_character.py`. Tagged `physics-p8`.

## Phase 9: Characters together, and hardening

- [x] **9.1** Several characters in one world, with contact across characters.
  Done 2026-11-27. Phase 6B already put every colliding body in one world, so the work was in
  the contacts between bodies, which let finely meshed flesh pass through other flesh under a
  steady load.
  - **Converged contacts.** A point takes part in several contacts at once, as a point and as
    a corner of faces. One averaged projection removed only about 60% of the overlap, and the
    rest added up over the ticks until two pressed bodies met and crossed. Each pass between
    bodies now keeps the contacts it finds and projects them four times, which needs no new
    tree or prism tests.
  - **Closed volumes.** A flesh body's collision faces are also kept wound outward. A point of
    another body over such a face is held out by its signed distance, so a point that slipped
    in comes back out instead of being pushed on through. A point that was already inside at
    the start of the tick counts only if it started less than two contact distances deep and
    faces the face, so points near the edge of the other body aren't pushed out sideways.
  - **Attachments.** A point attached to a body doesn't collide with that body, so a sleeve
    bound 1 mm from its arm isn't pushed out to the contact distance against its attachment.
  - **Test.** `physics_body_characters.py` has two rigs carrying 6 cm flesh blocks walk into
    each other: the fronts keep their 3 mm clearance and are dented alike. A fine and a coarse
    character also hold each other off, and a fine block dropped on another one rests on it.
    In `tetrahedral_softbody_world.py` the draped sheet now stays put: before, it slid 1.7 cm
    off the pad by frame 30, and that slide is what took its edge 2 cm below the pad's top.
    Its edges now hang 1.1 cm below the top, wrapped around the rim at the contact distance.
    The single-body reference dump is unchanged.
  - **Limits.** Light cloth attached to heavy flesh, like a vest squeezed between two bodies,
    can't pass the push on to its flesh yet: that is 9.4, and the dressed version of the test
    is 9.3's. Contact friction between bodies defaults to 0.05 (self friction 5), so stacked
    soft blocks slide off each other. The test uses 0.5, and 9.3's presets should too. A soft
    block stacked off-center on another one still slides off. The contact distance defaults
    to 1.5 cm, which suits human-sized bodies, not these small test blocks.
- [x] **9.2** Pinch handling: contacts give up softly when animated parts crush flesh or cloth.
  Done 2026-11-27. Before, a crushed point that ended up inside a collider lost track of its
  side: a sheet clamped between two boxes kept points stuck inside the lower one, and flesh
  crushed by a press stayed tangled with it, 1.5 cm off its rest shape, after the press left.
  - **Closed colliders.** A Collision object whose triangles close a volume, every edge
    joining two faces that run along it in opposite directions, is wound outward
    (`closed_outward`, once per topology). Points against it are held out by their signed
    distance, like those against closed flesh in 9.1.
  - **Pinched points.** A point that was already inside a closed surface at the start of the
    tick is pinched: something keeps pushing it in. It comes back out only over the nearest
    face it faces, and only by a quarter of its depth in each pass. The contact gives way
    gradually under a crush, and once the crush lets go the point comes back out over a few
    ticks. A point that can't move, like a collider's corner pressed into flesh, doesn't push
    the face away, since that would hold the flesh up inside the collider.
  - **Signs for the other contacts.** Edge-to-edge contacts and contacts against open sheets
    have no inside of their own. Where a closed surface takes part and nothing crossed during
    the tick, they may no longer push toward its inside, judged by its points' outward
    normals. Without that, an edge that crossed into the press kept pushing the flesh on into
    it. A crossing during the tick still restores the side it had at the start of the tick,
    so a wall sweeping through a body in one tick carries it along.
  - **Test.** `physics_body_pinch.py` clamps a sheet between two boxes until they touch, and
    the sheet ends up lying on the lower box again. A press crushes pinned flesh by a quarter
    (it moves at most 6 mm per frame) and by half, and the flesh recovers both times. Two
    characters squeeze into each other by a third and step back, and they let go.
  - **Limits.** Crushed by half, nearly incompressible flesh can't flow aside, and the contact
    gives way in a burst, moving points up to 2 cm in a frame. After release, its corners ring
    for about 20 frames. Crushed further, the flesh
    closes over the press and is carried up with it, which is what that much displaced volume
    does. A point that ends up more than two contact distances inside a collider is lost until
    the collider moves away. Open colliders, like a plane, still track sides only within a
    tick.
- [x] **9.3** Performance (parallel contacts, reusing collision trees; constraint threading is
  in 2.3), UI polish, presets and docs.
  *Done when:* a test scene with two dressed characters hugging plays back stably.
  Done 2026-11-28. `physics_body_hug.py` dresses two characters in Cotton vests bound to
  their Flesh blocks and walks them into each other. The vests keep at least a third of their
  clearance point by point, stay on their own flesh, and hold still once the walk is over, and
  the cache replays every frame bit for bit. Built last, after 9.4: as attachments, the light
  vests couldn't pass the push on to their flesh and were crushed through each other.
  - **Performance.** Playing that scene went from 9.05 s to 5.74 s for 40 frames. The pairs
    of a contact pass are searched in chunks on several threads, then projected in the order
    of the pairs, so results stay bit for bit the same, for colliders and self contacts too.
    Each body gets its own tree, and only pairs of different bodies are overlapped. A body
    whose collision faces are all attached to another skips it entirely (the vests against
    their own flesh were 60% of the pairs), and a pair of triangles one of which is attached
    all over to the other's body returns at once. Rebuilding the trees is now about an eighth
    of the contact time, so they are still rebuilt in every pass instead of refitted.
  - **Presets.** Tetrahedral Soft Body got a preset menu (Fat, Flesh, Muscle, Rubber:
    density, compliances, damping and friction). Blender's cloth presets now set what the
    unified solver reads (substeps, density, stretch, bending, air viscosity and friction),
    and so does the cloth preset operator. Both presets use friction 50 or more, since the
    default 5 is too slippery for bodies resting on each other.
  - **UI.** The Cloth Stiffness panel shows only Stretch and Bending. The classic solver's
    unregistered panels are gone from the file. The Object Collisions panels of Tetrahedral
    Soft Body, Cloth and Strand show **Body Friction**: friction against other bodies uses
    the self collision friction, which was only shown under Self Collisions.
  - **Docs.** `PHYSICS_GUIDE.md` explains how to set a character up: the body types, worlds,
    the steps for flesh, clothes, strands, props and jiggle bones, the settings in physical
    units with the presets, contacts, pinches, performance and limits.
  - Some doc comments from Phases 5 and 8 had a control character where `\a` belonged; fixed.

**Phase 9 done:** characters share a world and touch across characters (9.1), contacts give
way softly under pinches and recover (9.2), light cloth embeds in heavy flesh (9.4), and two
dressed characters hug stably (9.3). 26 physics tests pass and the reference dump is unchanged.
Tagged `physics-p9`.
- [x] **9.4** Light cloth on heavy flesh: embed rigid attachments, so an attached cloth point
  is part of the flesh triangle it is bound to, and constraints that move it move the
  triangle's points by their masses. That removes the slow convergence noted in 5.1.
  *Done when:* the strip-on-pad test lifts the pad by its converged amount at 8 substeps.
  Done 2026-11-27. The strip lifts the pad 1.60 mm at 8 substeps and 1.63 mm at 32. As an
  attachment it lifted 0.13 mm at 8 and 1.08 mm at 32, which hadn't converged either.
  - **Embeddings.** An attachment at full strength whose point isn't pinned becomes an
    `Embedding` of the world: the point, its triangle and weights, and its rest offset in the
    triangle's frame. The point's mass moves to the triangle's points, and in every substep it
    gets the inverse mass of its place on the triangle, `sum(w_i^2 / m_i)`, after the pins
    have set the triangle's points'. Any constraint then moves the point as hard as the flesh
    under it.
  - **Carrying.** After each body's pass, the contacts between bodies, the rigid bodies and
    the floor, whatever moved an embedded point moves its triangle's points by
    `w_i / (m_i * sum(w_j^2 / m_j))` times its displacement. That moves its place on the
    triangle by exactly as much, and the point is put back on it.
  - **Simple chains only.** A point embedded in a triangle can't itself be a corner of
    another embedding's triangle. Such attachments, and those at lower strength, stay
    constraints.
  - Contacts between bodies skip an embedded point against its own triangle's body, as for
    attachments in 9.1. The reference dump is unchanged.
  - **Limits.** An embedded point stays at its rest offset: it can't slide or stretch away
    from the surface, the way an attachment at full strength with a rest distance could turn
    about the point it holds to.

- [x] **9.5** Fit cloth to a character with keyframeable uniform or independent UV shrink and
  expansion, scaled by a painted vertex group. Done 2026-12-04. The CPU and CUDA dress tests
  tightened a tube to 85.5% of its starting circumference against a collider, retained 100.1%
  of its waist-to-hem length, and measured a minimum vertex clearance of 1.69 mm. Both tests
  also checked release and replay. All 32 cloth and tetrahedral regression tests passed.

- [x] **9.6** Reuse the static mesh above Tetrahedral Soft Body for live and baked Object
  Mode playback. The viewport and physics group share a dependency-graph checkpoint.
  In a 279-vertex Remesh and Tetrahedralize benchmark, ten warm frames dropped from twenty
  calls per upstream modifier to zero for both live and baked playback.

- [x] **9.7** Isolate standalone jiggle history by evaluated armature and preserve it across
  relation rebuilds. Check that subframes and a second scene leave whole-frame playback unchanged.

- [x] **9.8** Rebuild rigid mesh shapes after connectivity edits and keep closed colliders
  outward-facing after reflections. Test both cases and evaluate the swept-wall fixture at its
  edited start pose before advancing it.

- [x] **9.9** Protect sliding tetrahedral volumes from inversion with the membrane disabled,
  and preserve the original skin weight groups in generated fascia setups.

## Phase 10 — CUDA physics

- [x] **10.1** Fix CPU benchmarks before changing the solver. Run
  `physics_device_benchmark.py` in a fresh background Release process. It evaluates frames
  1–40 and reads evaluated geometry and transforms. Baseline on c67dd0b34fb (seconds):

  | Scene | Vertices | Frame 1 | Median frames 2–40 | Total |
  | --- | ---: | ---: | ---: | ---: |
  | Dressed hug | 650 | 0.0049 | 0.1294 | 4.520 |
  | Dense dressed hug | 3992 | 0.0340 | 1.2585 | 43.535 |
  | Rigid stack | 136 | 0.0011 | 0.0081 | 0.279 |

  All 29 tetrahedralization and physics regression tests passed on CPU.
- [x] **10.2** Build embedded CUDA physics kernels independently of Cycles with
  `WITH_XPBD_CUDA=ON`. Scene > Simulation selects the device. Each evaluated deformable world
  host exposes `active_physics_device` in Python and the Physics panel. Forced CUDA reports
  initialization or execution errors on the modifier. Automatic uses CPU until 10.7.
  The first kernel predicts deformable positions. The RTX 4070 passed the forced-device drop,
  fractional sampling, backward replay, and repeated fresh-run checks. The CPU path passed
  all 29 physics and tetrahedralization tests in the CUDA build.
- [x] **10.3** Port deformable integration, tetrahedral shear, bulk and orientation, triangle
  stretch, hinge bending, attachments, pins, embedding displacement transfer, strand chains
  and loop closures, floor friction and velocity updates. Material buffers and positions stay
  on CUDA between passes until a host operation needs them. Fields are sampled on the CPU.
  The CPU and CUDA build passed 50 tests, including forced-device tests which inspect the
  evaluated world host. Enable those hardware tests with `WITH_XPBD_CUDA_TESTS=ON`.
  Before moving contact search off the CPU, dense hug median was 0.893 s on CUDA and
  1.230 s on CPU; small hug median was 0.169 s on CUDA and 0.129 s on CPU.
- [x] **10.4** Port contact search and projection with deterministic ordering and overflow retry.
  Collider, self and between-body contacts are found and projected on CUDA, with the CPU's
  rules for closed surfaces, pinched points, attached points and the push-out limit. Nothing
  in a contact pass waits for the CPU.
  - **Search.** Each pass gathers its faces (and the colliders' substep samples) into face-pair
    groups. A kernel bounds each 16-face tile by its swept box, and a broad phase lists the
    tile pairs whose boxes overlap. Each block of the narrow phase takes a tile pair, compacts
    the face pairs whose boxes overlap, and spreads their features over its threads. Features
    whose crossing needs bisection wait for a second round, so a warp's threads stay together.
  - **Deterministic.** Each pinched point keeps the face the CPU keeps: the deepest pinch, then
    the first in the CPU's order of group, faces and feature. Points sum their corrections in
    fixed point (2^-40 m), so the sums don't depend on the order the hits arrive in, and a run
    repeats exactly. `physics_cuda_drop` runs the dressed hug twice on CUDA and compares every
    frame.
  - **Overflow.** Hits and tile pairs that don't fit their buffers are counted and dropped.
    Without rigid bodies the particles stay on the device for the whole frame, and the counts
    are read once it is done. If a search dropped any, the buffers grow to fit and the frame
    is solved again from where it started, up to four times. With rigid bodies, each search
    checks right away. Waiting for the device inside a frame costs more than the search
    itself, because the GPU idles while the next launches are submitted.
  - [x] **10.4a** Rebuild the overlapping tile-pair list when an immediate contact retry grows
    its buffer. The CUDA hug test compares every frame with ample and cramped buffers in a
    world containing a rigid body, which selects the immediate retry path.
  - **Launches.** A substep's material, embedding and velocity passes are recorded into one
    cached CUDA graph. Bodies that share no constraints run on parallel branches, and
    embeddings are grouped by the bodies they join, so one character's don't wait for the
    other's. Masses and particle settings are uploaded through pinned staging buffers.
  - **Tests.** The CPU and CUDA build passed all 50 tests (29 on CPU, 21 forced to CUDA).
    `physics_cuda_drop` also runs the hug with room for only 16 hits and tile pairs. Frames
    12–14 overflow and are solved again, at twice their usual time, and every frame matches
    the run with room to spare.
  - **Benchmark** (RTX 4070, seconds, two CUDA runs within 1%). In brackets, this step's first
    version, which sorted the hits on the CPU:

    | Scene | CPU median | CUDA median | CPU total | CUDA total |
    | --- | ---: | ---: | ---: | ---: |
    | Dressed hug | 0.128 | 0.063 (0.195) | 4.46 | 2.43 (6.75) |
    | Dense dressed hug | 1.219 | 0.154 (1.015) | 41.44 | 5.06 (32.63) |

    The dense hug plays 8.2× faster than on the CPU. Its frames before contact take 0.076 s
    against 0.74 s (9.7×), and those in contact 0.156 s against 1.23 s (7.9×). The dressed hug,
    at 650 vertices, has too little work per launch to fill the GPU and gains 2×. In contact
    frames the GPU is busy 94% of the time, mostly in the narrow phase and the material passes.
    Both are double precision, which the RTX 4070 runs at 1/64 of its single-precision rate.
    Single precision is the next large gain, if the solver stays accurate enough.
- [x] **10.5** Evaluate mixed precision. **No go on the RTX 4070.** Three
  40-frame dense hugs measured 131.63 ms in double and 66.21 ms in the
  packed float prototype (median of frame medians, 1.99x). The 34,560-cell
  arm measured 57.97 vs 29.70 ms at the origin (1.95x) and 57.42 vs
  29.60 ms at 50 m (1.94x). Even the best arm run missed 2x. The first
  hold frames include settling (0.142 mm maximum motion even in double).
  Keep double throughout and omit the precision switch. Reproduce the arm
  with `physics_device_benchmark.py -- CUDA --tissue`. The prototype used
  float local element and feature math with packed material rows. World
  positions, contact accumulation and host interfaces stayed double or
  fixed point. The experimental kernels were discarded. All 36 tetrahedral
  and CUDA drop checks passed after restoring the shipping kernels.

  Original proposal and decision criteria follow.

  Run the CUDA solver in mixed precision. The RTX 4070 does double-precision math
  at 1/64 of its single-precision rate. In 10.4's contact frames the GPU is busy 94% of the
  time, nearly all of it on that math: the contact narrow phase (`xpbd_contact_find`, about
  1.7 ms per call and 48 calls per frame) and the material passes (`xpbd_material_groups`).
  Positions stay in double precision, and the math of each constraint and contact runs in single
  precision on short local vectors. Planned with the user on 2026-12-02. The measurement below
  decides whether it is built.
  - **First, a go/no-go measurement.**
    1. Build a human-scale muscle-and-fat test, `physics_device_tissue.py`. Model an upper arm
       about 30 cm long: an animated bone at its core, a muscle body around it, and a fat layer
       attached over the muscle, with tens of thousands of tetrahedra in all. Animate a bend,
       then hold still for 50 frames. Run it at the origin and 50 m away from it. The hug
       scenes are a few centimetres across, so they can't show what precision does at human
       size.
    2. Make a throwaway build whose narrow phase and material kernels compute entirely in
       single precision. Time its best case on the tissue scene and the dense hug.
    3. If the best case isn't at least 2× faster on both, stop and record why here.

    Otherwise the step goes ahead, with these bars. They are proposals, to adjust once the
    double-precision values are known:
    - **Still at rest:** over the held frames, no vertex moves more than 0.01 mm in a frame.
    - **Volume:** each body's total volume stays within 0.1% of the double-precision run.
    - **Layers:** no more fat vertices end up inside the muscle than in double precision.
    - **Speed:** at least 2× faster than double precision on CUDA, on both scenes.
  - **Switch.** Add a Physics Precision setting (Double, Mixed) beside Physics Device in
    Scene > Simulation, stored in the scene's physics settings next to the device. It applies
    to CUDA only, and Double stays the default. During the go/no-go measurement, a temporary
    environment variable can stand in for it, like `XPBD_CUDA_CONTACT_ROOM`.
  - **Materials.** In `xpbd_kernel.cu`, `xpbd_cuda_material.hh` and `xpbd_cuda_strand.cuh`,
    read the positions in double precision and take each constraint's edges from its first
    point. Project in single precision and add the corrections to the double positions. Store
    rest data and compliances in single precision too, which halves what each pass reads.
    Volume is the most sensitive: compute it from those edges, never from world positions.
  - **Contacts.** In `xpbd_cuda_contact.cuh`, test features in single precision first, with
    each margin widened by a bound on the rounding error so that no hit is lost. Run the
    features that pass, and every crossing (orientation sign) test, in double precision. The
    fixed-point sums stay, so a run still repeats exactly.
  - **Tests.** Run `physics_cuda_drop` in both precisions. In mixed precision it compares
    against the CPU with a looser tolerance, set from the measurement. It still requires exact
    repeats and an exact cramped retry. The tissue test checks the bars above. Benchmark both
    precisions with `physics_device_benchmark.py`, with the tissue scene added to it.
  - **Measuring.** Nsight Systems with `--cuda-graph-trace=node` shows each kernel inside the
    graphs. Nsight Compute also needs GPU performance counters allowed for all users (NVIDIA
    Control Panel > Developer). That's an administrator setting, so only the user changes it.
- [x] **10.6** Port rigid integration, constraints, contacts and jiggle coupling in both world
  entry points, in the precision 10.5 settled on.
  Double precision CUDA integrates bodies, projects independent mechanisms in parallel
  with ordered joint and contact sweeps, and solves coupled jiggle impulses. Mesh and
  compound contact projections, broad phase, friction, motors and soft-rigid coupling
  remain on the host. A failed rigid batch reuses the unchanged host input on CPU.
  All 47 targeted CPU and CUDA checks passed, including long chains and standalone worlds.
- [x] **10.7** Verify cache/replay, fallback and background/viewport evaluation. Run both test
  configurations and benchmark the RTX 4070. Enable automatic selection, decide whether it
  picks mixed precision, and update the guide.

  Automatic keeps double precision and chooses CUDA for eligible deformable groups
  at 4,096 tetrahedra and cloth triangles combined. It falls back to CPU on
  initialization failure or after restoring a failed frame. The 5,760-cell arm
  replay, including fractional samples and backward seeks, produced identical
  vertex hashes in the viewport and background. All 42 CPU physics checks passed
  in both the CPU-only build and the CUDA build with the GPU hidden. All 17 CUDA
  checks for selection, replay, attachments and tetrahedral soft bodies passed.

  Median milliseconds per frame over frames 2–40 on the RTX 4070 system:

  | Scene | CPU | CUDA | Automatic | Selected |
  | --- | ---: | ---: | ---: | --- |
  | Dressed hug | 75.81 | 68.28 | 74.76 | CPU |
  | Dense dressed hug | 362.16 | 132.24 | 133.70 | CUDA |
  | Rigid stack | 12.28 | 277.18 | 12.18 | CPU |

## Phase 11: Physics interpolation for armatures

- [x] **11.1** Build an opt-in torso motion prototype for viewport evaluation.
  1. Link `BlendPhys-ArmaturePreview.exe` under `build/armature-preview/` with its own
     runtime and portable preferences. The regular Release build and shortcut stay available.
  2. Map 15 humanoid roles on the armature: pelvis, chest, head, and left/right upper arm,
     forearm, hand, thigh, shin and foot. Read proportions and orientations from rest bones.
     Support intervening spine, neck and shoulder bones, and separate keyed pelvis/chest FK
     controls. Identify mapping problems by role.
  3. In Pose Mode, choose pelvis, chest or both, a frame range and Strength, then Rebuild
     Preview. Use the character dimensions, inertia, gravity, damping and parent motion to
     interpolate between the authored endpoints. Generate a separate Action from the source
     on each rebuild. Switch between Original and Physics at the same frame.
  4. Ship a pre-mapped, visible demo with a quick torso turn and an independently keyed elbow
     over frames 0–24. Check endpoints, zero strength, selection, bone lengths, repeatability,
     scrubbing and a second differently named and proportioned rig with an extra spine bone.
     Verify side-by-side operation with the regular build.

  Completed 2026-12-05. Run `tools/armature_preview/build.ps1` against the installed Windows
  Release build to link the preview executable, stage the private startup module and generate
  `Torso Turn.blend`. The prototype-only regression test runs against the packaged demo.
  The two executables opened together, with the demo in Pose Mode and its controls visible.
  The official executable and shortcut matched their pre-build hashes. All 32 tetrahedral
  and jiggle CTests passed (450 s).

  Review the motion in the viewport before live interval evaluation, the interpolation menu,
  hand/foot pins, or promotion into the official executable.

- [x] **11.1a** Add a standing broad jump to the isolated preview. The pads are 2 m apart.
  Animate a crouch, takeoff on frame 14, apex on 23, touchdown on 32 and recovery through 52.
  Use the scene gravity to author the airborne pelvis arc and apply the existing preview
  solver to the chest across the jump. Original and Physics share the same foot placements.
  Package `Standing Jump.blend` and open it on launch for the bundled profile. Keep the torso
  demo available and preserve a customized startup file. The packaged-scene regression checks
  the crossing, planted ankles, visible chest follow-through and repeatable rebuilds.
  Verified both Actions in the viewport. The largest chest difference during landing recovery
  was 20.7 degrees. The prototype checks and all 32 tetrahedral and jiggle CTests passed.

- [x] **11.1b** Add Ballistic Jump to the armature preview. Read the mapped pelvis at two
  original pose keys (or explicit flight frames) and solve its world-space translation with
  scene gravity and the elapsed seconds. Fit the resulting local location curves on the preview
  Action. Use two Bézier keys per axis when one quadratic fits; sample moving control spaces
  more densely. The selected chest can add follow-through over the same flight span.
  Ship `Two Pose Jump.blend` with exactly two poses in the entire source Action, and retain the
  two earlier demos. Check takeoff, subframes, landing, retiming, custom FK controls, source
  recovery and a rejected flight on locked channels. The 18-frame demo at 24 fps rises 0.690 m
  above the straight path at frame 23. Verified in the viewport and at fractional frames.
  The three packaged demo checks, the rig regressions and all 32 tetrahedral/jiggle CTests passed.

- [x] **11.1c** Add two-foot jump preparation and landing to the isolated armature preview.
  Use the ballistic pelvis velocity at each contact to drive a critically damped support
  response. Read leg length from the rig and tune the response to the selected stance duration.
  Solve the mapped FK legs to hold each foot's contact transform, or use the rig's foot IK.
  Blend back into surrounding authored poses at the outer ends of the stance intervals.
  Expose preparation and recovery in frames. Either duration can be zero.

  `Grounded Jump.blend` uses two authored poses, at frames 14 and 32. The 24 fps demo loads
  the legs for 12 frames and recovers over 16. The pelvis dips 0.189 m in each stance.
  With half gravity the landing dip measures 0.134 m. Foot drift stayed below 0.5 mm on
  sixteenth-frame samples. The packaged tests also check contact velocity, optional surrounding
  poses, a mixed IK/FK rig, preview rebuilds and recovery from an unsolvable locked knee.
  Verified the default demo and comparison controls in the viewport. All 32 tetrahedral and
  jiggle CTests passed. The two support locations come from the keyed feet. General terrain
  collision and single-foot support remain future work.

- [x] **11.1d** Package a multi-pose dance in the isolated armature preview. `Step Touch.blend`
  plays 28 authored body poses over frames 0–156 at 24 fps. Independently keyed foot IK targets
  and knee poles support the side steps, arm cross and knee lift. Apply chest follow-through on
  12–48, pelvis on 60–96, and both on 108–144. The surrounding phrases and arm keys stay authored.
  Store named, editable sections per source Action slot and rebuild one comparison Action.
  Overlapping settings on the same control use the strongest influence at each frame.
  The sidebar can mute individual sections and shows which controls have baked physics at the playhead.
  Verified the viewport, half-frame samples across the dance, authored gaps, section edits,
  overlaps and repeatable rebuilds. The feet tracked their targets within 0.1 mm.
  All preview regressions and 32 tetrahedral and jiggle CTests passed.

- [x] **11.1e** Support generic armatures in the separate preview. For new rigs, use selected
  keyed controls for follow-through, a named bone for a timed section, and one movable control
  for ballistic flight. Estimate generic rotational inertia from each bone's rest segment.
  Keep the humanoid mass model and stored role mappings for existing shots.
  Grounded jumps accept a list of upper/lower/contact chains with optional IK targets.
  All participating limbs share takeoff and touchdown times.
  Package `Fox Hop.blend` and check its four support paws, a flight with no limb map, selected
  tail bones, an isolated tail-tip section, source recovery and the existing humanoid examples.

- [x] **11.2** Integrate armature physics with the standard startup scripts and animation
  editors. In Pose Mode, the Dope Sheet and Graph Editor Key and context menus preview
  follow-through from two selected key times on one or more rig controls. Store the
  intervals on the original Action slot, including fractional frames. Put rig setup
  under Armature Data Properties and preview, comparison and editable bake in the viewport
  sidebar. The bake creates an independent working Action and retains the original.
  Add per-limb early release and late planting to grounded jumps. Carry body velocity
  between changes in support stiffness, keeping simultaneous contacts as the default.
  Verified both editors on a fresh shot, saved and reopened its baked Action, checked
  staggered support on the fox, and ran the existing armature tests and 32 physics CTests.
  Distribute this step in the separate test executable pending animator feedback.

- [x] **11.2a** Accept two or more selected key times in Physics Between Keys. Store the
  selected interior times on each control's section and solve between adjacent poses.
  Preserve those boundaries when follow-through sections overlap. Verify fractional
  endpoints, the interior pose, motion on either side, and persistence after saving.

- [x] **11.2b** Correct follow-through near selected pose anchors. Use the authored pose as
  the supported equilibrium, apply inertial torque from pivot acceleration, and ease the
  response across each interval. Read every interval's incoming motion before writing
  corrections to the same control. Test a stationary pitched hip and a moving hip with four
  exact anchors. In the reported 30 fps shot at full strength, the 94–95 rotation fell from
  9.72° to 3.34° against an authored 2.26°. Verified the full interval at quarter frames.

- [x] **11.2c** Add Live Foot Balance to the armature preview panel. Capture an independent
  foot IK target in world space, anticipate keyed lifts of the opposite IK control and apply
  additive pelvis translation and chest counter-tilt. Recompute the helper animation when
  lift keys or settings change and restore authored motion when the preview stops.

- [x] **11.2d** Preview unkeyed foot IK drags on top of the keyed balance response. Update
  pelvis and chest during a viewport transform, retain the pose on confirm and restore the
  keyed response on cancel. Verify both operations and key insertion on Rachel.

- [x] **11.2e** Add a live stance-based pose balance mode. Measure the projected center of
  mass of the evaluated rig and calibrate the response of its pelvis and chest controls.
  Compensate for hip and limb edits during posing, preserving the authored channels.

- [x] **11.2f** Share the standing hip-drag correction across the spine, both hand IK
  controls and both legs. Capture foot targets in world space, allow knee flexion and
  calibrate against the resulting whole-body mass response. Verify planting and cancellation.

- [x] **11.2g** Select pelvis, chest, head, hand and foot controls during Auto Balance
  Pose. Release a selected foot from the standing pin and recapture its new placement
  when selection changes. Verify both foot targets on Rachel.

## Later (optional)

Split each object's evaluation into a before-physics and after-physics part inside Blender's
core, so driver objects and the control/deform rig split are no longer needed. Planned in
`docs/plans/EVALUATION_SPLIT_PLAN.md`.

## Physics 2.0

Use the working rules above. Character and general simulations have equal priority.
New behavior applies directly. Standard viewport playback and baking use the same
solver settings. Preview is explicit and has its own disposable cache.

### Phase 12 — Solver consistency

- [x] **12.1** Measure two-way coupling at fixed material coordinates for different
  tetrahedral resolutions, triangulations, substep counts and frame rates. Report
  values alongside the existing vertex-based test without relaxing its assertions.
- [x] **12.2** Project zero-offset embedded membrane gradients through shared target vertices
  with their combined effective mass. Verify pinning, offset transport, replay
  and CPU/CUDA agreement. Restore the 1.4 mm strip lift and 5% convergence test.
  The coupled passes run on the host for both devices. Offset bindings retain
  frame transport. With the new default bulk modulus of 200 kPa, strip lift was
  1.477 and 1.534 mm at 8 and 32 substeps. Most of the lift improvement came
  from the bulk modulus. At 8 substeps, fixed-disk lift for high-quality meshes
  was 1.56, 0.48 and 0.23 mm at 20, 15 and 10 mm. This remains open in 12.3.
- [x] **12.3a** Check shear, compression, stretch, damping and energy in loaded
  blocks across three resolutions at 24, 60 and 120 fps. Require variation below
  10% across meshes and 5% between 8 and 32 substeps. Add deterministic
  residual-based stopping for uncoupled CPU material passes.
  The 162, 384 and 750 cell blocks passed. Maximum variation was 6.6% across
  resolutions and 2.0% across substep counts. This does not resolve strip lift.
- [x] **12.3b** Meet the same 10% mesh and 5% substep targets on the fixed
  material disk in the attached pad. Preserve the 1.4 mm strip regression.
  Free, homogeneous, nearly incompressible elastic pieces share a mean pressure
  while retaining a local dilation penalty. Anchored pieces retain local pressure.
  Fully bonded isotropic fabric distributes part of its stiffness into the
  supporting volume. Both backends solve these coupled materials on the host.
  At 24 fps the 20 mm standard mesh and 20, 15 and 10 mm high-quality meshes
  lifted the disk by 2.936, 2.885, 2.778 and 2.851 mm at 8 substeps and 2.835,
  2.852, 2.745 and 2.792 mm at 32. CPU and CUDA matched. Maximum variation
  was 5.7% across meshes and 3.6% across substep counts. The original
  vertex-based strip test also passed on both backends.

- [x] **12.4** Evaluate animated field parameters before recording the force
  history. Verify the per-frame impulse against the current wind strength and
  repeat the frame-rate round trip. Skip absent rigid world rebuild operations.

### Phase 13 — Contact

- [x] **13.1a** Accumulate normal and friction multipliers across the eight sweeps
  of each inter-body contact pass on CPU and CUDA. Test draping, pinches, swept
  wall limits and dressed hugs. Static friction is 1.25 times sliding friction.
- [x] **13.1b** Test an incline with frictionless, sliding and sticking pairs
  in both material orders on CPU and CUDA. Recheck the rigid stack regression.
- [x] **13.1c** Expose independent static and dynamic friction. The CPU incline
  and replay checks passed. Device validation passed in 13.2b.
- [x] **13.2a** Check multiple coplanar times in one tick for moving open
  triangles and edges. The moving sheet and near-miss regressions passed on CPU.
  The shared cubic solver also compiled into the CUDA contact kernel.
- [x] **13.2b** Verify friction, sweeps and buffer retries on CUDA. Catch diagonal
  crossings of closed triangles and convex rigid shapes, and limit speculative
  contacts to the finite triangle. Use Cloth's Bend Damping to settle folds
  after release. The clamp passed the original 2 mm test on both backends.
  A box moving completely past the sheet in one tick raised it by 62 mm as a
  collider and 61 mm as a rigid box. Neither near miss moved it. Rigid sweeps
  approximate rotation with a segment in local space and exclude mesh and
  compound shapes.
- [x] **13.2c** Weight contacts between open surfaces by rest area on CPU
  and CUDA. Avoid redundant edge contacts for parallel overlapping faces.
  Both the single triangle and the triangulated sheet stayed within 1 µm of
  center under equal pressure with 1× to 8× unilateral fan subdivision.
  A one-sided patch still moved the sheet by over 1 mm.
- [x] **13.2d** Persist loaded rigid samples on their deformable support faces.
  Release on separation and reset. The box and pad matched exactly with and
  without intermediate subframe samples on both CPU and CUDA.
- [x] **13.2e** Extend pressure weighting to overlapping parallel faces
  on closed volumes. Keep separate constraints where normals differ. The
  cloth draped 20.67 mm below the pad top on CPU and also passed the
  original 20 mm requirement on CUDA.
- [x] **13.2f** Persist a sticking point-face anchor per deformable particle.
  Release sliding or separated contacts. The incline replay with intermediate
  subframes and forced CUDA buffer retries matched exactly. Edge contacts
  remain local to each pass.
- [x] **13.3** Expose collision layers, exclusion groups and pair overrides.
  Verify edits on a paused frame, copied modifiers, conflicting overrides and
  rigid collision collections. All 33 CPU and six CUDA checks passed.

### Phase 14 — Soft materials

- [x] **14.1a** Expose Young's modulus and Poisson's ratio, retain advanced
  compliance ranges and verify conversion and painted endpoints. Add starting
  presets for muscle, foam, gelatin and silicone and tune Flesh settling.
- [x] **14.1b** Add inversion-resistant hyperelastic response, nonlinear stiffening
  and internal damping. Test recovery and volume.
  The pinned cell kept at least 9% volume through the compression pulse.
  After unloading from compression and stretch it returned to within 0.5%
  of rest volume on CPU. All 33 CPU and 19 CUDA tests passed.
- [x] **14.2a** Add rest-space fiber direction and animated contraction.
  Check the fat, flesh, muscle, gelatin, foam, silicone and rubber presets
  against axial loading. All nine presets matched to within 0.1% on CPU.
  The rotation, replay and load checks also passed on CUDA.
- [x] **14.2b** Add skin shear, painted plasticity, yield and recovery.
  At zero, one eighth and full flow, residual compression measured 0%, 2.8%
  and 21.7%. Recovery, replay, 8 vs 16 substeps and skin edits passed on CPU
  and CUDA. Active plastic material constraints synchronize with the host.

### Phase 15 — Fabric

- [x] **15.1** Separate UV warp, weft and shear response, directional bending,
  damping and compression. Verify bias stretch and folds at multiple resolutions.
  At 24 passes the fine swatch stretched 1.70 mm with high damping and
  1.77 mm without it. Mirrored UVs, compression and folds
  passed at both resolutions. All 33 CPU and five CUDA tests passed.
- [x] **15.2a** Paint stretch, compression, bending and shear. Check five
  fabric presets against their own weight and retain animated UV fitting.
  Both peak and mean deflection decreased with increasing stiffness on
  CPU and CUDA. The full 33 CPU and three CUDA checks passed.
- [x] **15.2b** Add sewing, animated tightening, pressure and layer ordering.
  At 60 fps a 40 mm seam closed completely, while a 10 µN limit kept a
  38 mm gap. Mirrored inflation, close-start ordering and playback passed
  on both devices. All 33 CPU and five CUDA tests passed.

### Phase 16 — Strands and jiggle

- [x] **16.1** Add oriented rods with twist, rest curls, taper, anisotropic bending,
  root profiles and guide clumping. Test ropes, ribbons and hair at rest and in motion.
  Open chains use host rod constraints with CUDA contacts. Curl retention, animated
  twist, subframe replay and two hair clumps passed on both devices. All 33 CPU
  and five CUDA tests passed.
- [x] **16.2a** J.6 in docs/plans/JIGGLE_PLAN.md. Verify the stability map, hand posing,
  skipped frames, repeated evaluation, scrub and replay in a shared world.
- [x] **16.2b** J.7 in docs/plans/JIGGLE_PLAN.md. Support length compensation for jiggle rigs.
- [x] **16.2c** Add frequency, damping ratio, angular limits and twist controls.
  Standalone and world bones track 2 and 4 Hz, preserve swing timing under
  a tenfold mass change and respect twist limits. All 35 CPU checks passed.

### Phase 17 — Rigid bodies and attachments

- [x] **17.1** Improve rolling, stack propagation, sleep, wake and joint convergence.
  Test mass ratios, motors and breakable force and torque limits.
  Verified a 20:1 chain, reversed stack creation, sleeping motor, rolling
  resistance and independent loads at 5 and 20 substeps. All 36 CPU and
  both rigid CUDA regressions passed.
- [x] **17.2** Unify point, patch, sliding, pivot, weld and breakable bindings.
  Normalize patches by area or length and support falloff and progressive release.
  Cord sag matched the predicted 5.886 mm at 3, 6 and 12 segments. Tested
  weld rotation, overload duration and subframe replay. Rigid anchors use
  equal initial shares. All 37 CPU and five CUDA tests passed.

### Phase 18 — Controls and diagnostics

- [x] **18.1a** Give Cloth, Strand (including hair), Tetrahedral Soft Body and
  classic Soft Body an optional built-in floor. Default it off and verify height,
  friction, pinned roots, cache edits and independent floors within one group.
- [x] **18.1b** Share preset and physical controls across modifiers. Group material,
  shape, constraints, collision, advanced parameters and diagnostics consistently.
  Material menus cover cloth, flesh, strand and classic Soft Body. Checked
  six new presets and retained independent floors. All 26 CPU checks passed.
- [x] **18.2a** Report group solve time, geometry counts and device in Scene
  Properties and benchmarks. Validate the evaluated group in the pad benchmark.
- [x] **18.2b** Show strain, inversion, penetration, contact normals, friction, attachment
  forces, sleep and unconverged regions. Report estimated host memory.
  Contact and residual samples require CPU projection. Cache hits clear live samples.

### Phase 19 — Evaluation and caches

- [x] **19.1** Complete E.0–E.4 in docs/plans/EVALUATION_SPLIT_PLAN.md for single evaluation
  of body inputs and a single animated and simulated armature.
- [x] **19.2a** Link source and receiving groups next to assigned objects.
  Warn about stale, missing, disabled and short source bakes before evaluation.
- [x] **19.2b** Include implicit default world members. Add checkpoints, cache
  versions and per-group partial rebaking with explicit invalidation reasons.
  Live groups retain four solver checkpoints at 12-frame intervals. Version 1
  bakes replay and verify the earlier frames before writing the selected slot
  from the current frame onward. All 779 non-CUDA and 29 CUDA tests passed.
  All six CPU reference dumps matched the baseline exactly.

### Phase 20 — Performance

- [x] **20.1** Profile and parallelize independent islands, reuse spatial data,
  adapt iterations and sleep settled regions. Target 2x CPU throughput on dense hugs.
  CPU material passes group attachments and embedded garments with their targets.
  Routed guides and external collision passes keep their serial ordering. Each
  substep refits swept inter-body trees and reuses narrow-phase contact buffers
  across projection sweeps. Fixed blocks accumulate corrections in parallel and
  merge in order. Isolated materials can skip passes after two quiet sweeps.
  Unloaded free elastic solids can sleep at rest immediately. Contact motion
  wakes them and the next substep checks prediction again.

  On the Ryzen 9 3900X, the 40-frame CPU dense hug (12,288 tetrahedra and
  1,156 cloth faces) went from 889 to 390 ms median per frame (2.28x) and
  from 28.29 to 12.67 seconds total (2.23x). The new contact order changed
  positions relative to 12.3b by 0.008 mm on average and 0.254 mm at most.
  All 40 frames matched exactly between the default thread count and three
  threads with diagnostics enabled. All 779 non-CUDA and 29 CUDA tests passed,
  including bonded island independence and wake-up on contact.
- [x] **20.2** Complete 10.5–10.7 including mixed precision evaluation, rigid and
  jiggle coverage, replay and device selection. Verify the CPU quality gates on GPU.
  All 780 non-CUDA and 35 CUDA tests passed. The RTX 4070 passed the same
  shear, stretch, compression, strain energy and damped flight checks as CPU
  across three resolutions, 8 and 32 substeps, and 24, 60 and 120 fps.
  The CUDA suite also exercises the 34,560-cell arm at the origin and 50 m,
  long jiggle chains, rigid mechanisms, attachments and replay. Automatic
  reduced dense hug median frame time from 362.16 to 133.70 ms (2.71x).
- [x] **20.3** Add Preview, Standard and High quality. Verify preview isolation,
  viewport/bake agreement and deterministic replay on characters and mechanisms.
  Standard uses the configured substeps. High doubles them. Preview halves
  them rounded up, uses disposable playback state and switches to Standard
  for bakes and renders. Existing locked bakes keep their recorded result.
  Store animated endpoints exactly to avoid mistaking interpolation rounding
  for a rig edit. On the shared rig, a 14 → 6 → 13 seek previously displaced
  vertices by up to 5.9 mm. The mesh and pose now repeat exactly.
  Character, hinge and standalone jiggle replay passed on CPU and CUDA.
  Character and hinge bakes matched playback within 1e-5, including Standard
  bakes started in Preview. All 781 non-CUDA and 36 CUDA tests passed.

## 21. Animated tissue under compression

- [x] **21.1** Reuse the static modifier prefix when only fiber contraction changes.
  Route viewport animation of the active soft body's contraction to the physics input.
  Check the result against applied and passive controls, edits to the source mesh
  and resolution, and animation upstream. In four paired 20-frame CPU bakes,
  the live tetrahedralizer went from 72 warm evaluations to zero. Median wall
  time fell from 734 to 452 ms. The applied control took 459 ms after the change.
- [x] **21.2** Trial an opt-in signed-volume safeguard on CPU and CUDA. Measure
  the minimum determinant along the straight segment of each substep, correct
  affected cells after contacts and sliders, and retry failed ticks with half
  and quarter steps. Refuse an incomplete strict bake. Exercise shared cells,
  an intermediate collapse with valid endpoints, near-flat pinned cells,
  impossible targets, cache conversion and recovery on both devices. Add
  optional fiber volume and deep point recovery for tissue experiments.
  This step does not guarantee surface separation or minimum element quality.
- [x] **21.3** Protect straight interpolation inside one frame advance.
  Test the determinant along both the solver tick and the line from the start
  of the advance. Retain some material motion in the first two restarts before
  retrying at zero margin. Include the bulk row in the tissue test on CPU and CUDA.
  Check cached samples independently, including any conversions to float.
- [ ] **21.4** Resolve pre-existing intersections in fitted anatomical inputs and
  couple contact, fascia containment and volume in a common solve. Include
  swept edge contacts, attachment clearances and geometric layer thickness.
- [x] **21.5** Add a per-group frame-rate draft for staged animation bakes.
  Override base substeps with zero to run once per animation frame at Standard
  quality, subdividing very slow timelines to keep a minimum rate near 24 Hz.
  Verify free fall, replay, fractional rates, High quality, and restoration of
  the inherited fixed clock. Positive values keep the 60 Hz base step.
