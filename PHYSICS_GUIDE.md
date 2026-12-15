# Character physics in BlendPhys

One XPBD solver simulates flesh, cloth, strands, rigid props and jiggle bones together, with
contact and attachments between all of them, also between characters. This guide shows how to
set a character up. [The physics plan](docs/plans/PHYSICS_PLAN.md) records how each part was built and tested.

## Bodies

Each material is its own modifier with its own Physics tab button.

| Material | Modifier | Mesh |
| --- | --- | --- |
| Flesh, fat, muscle | Tetrahedral Soft Body | Tetrahedra: put a Tetrahedralize modifier above it, or apply one |
| Clothes, sheets | Cloth | Faces |
| Necklaces, cords, hair | Strand | Edges, or a hair Curves object |
| Props: guns, pendants | Rigid Body | Any shape |
| Secondary bone motion | Jiggle bone constraint | Bones of an armature |

The skeleton follows its keyframes. Physics is the secondary motion on top.

## Choosing a physics device

Set **Physics Device** in **Scene Properties > Simulation**. Both backends use
double precision. **Automatic** chooses once per group when building the solver.
It tries CUDA at 4,096 or more tetrahedra and cloth triangles combined. A volume
counts only its tetrahedra. Groups with rigid or jiggle coupling, plasticity or
sliding volume attachments stay on CPU. This conservative threshold keeps
small workloads off the GPU when transfers can cost more than the solve.

Automatic uses CPU if CUDA is unavailable. If a CUDA frame fails after retries,
the solver restores the frame's starting state and continues on CPU. For a
repeatable backend across machines, select **CPU** or **CUDA** explicitly.
CUDA requires a build with `WITH_XPBD_CUDA` and a compatible NVIDIA driver.
Forced CUDA reports deformable solver failures on the modifier.

CUDA accelerates particle dynamics, rigid integration, ordered joint and contact
projections and coupled jiggle impulses. The CPU still handles rigid broad phase,
mesh and compound contact projections, motors, friction and soft-rigid coupling.
Rigid operations can fall back individually to CPU. For small mechanisms use CPU.

Check the evaluated group's `active_device` or the host modifier's
`active_physics_device` in Python. For a standalone rigid world, check
`depsgraph.scene_eval.rigidbody_world.active_physics_device` after advancing
a frame. A CUDA reading means the solver used GPU acceleration for part of the work.

## Choosing simulation quality

Choose **Quality** in **Scene Properties > Simulation**. Start with **Standard**.
The setting changes how often the solver steps without editing your material
parameters, group overrides or base substeps.

| Quality | Live viewport | Bake and render |
| --- | --- | --- |
| Preview | Half the base substeps, rounded up to at least one | Standard |
| Standard (default) | Base substeps | Base substeps |
| High | Twice the base substeps | Twice the base substeps |

For example, a group with eight base substeps at 24 fps runs 10 ticks per
frame in Preview, 20 in Standard and 40 in High. Standalone rigid mechanisms
use their rigid world’s substeps per frame as the base. Standalone jiggle
chains use their constraint settings.

Use **Preview** to check timing. Faster motion and contacts can differ from
the final simulation. Replay from the start after switching quality so the
solver sees the full animation. Preview uses disposable memory and does not
write to bake slots. Existing bakes always play their recorded motion.
To replace a bake at a different quality, delete it and bake again.

## Worlds

In **Scene Properties > Simulation**, choose the **Physics Device**, **Base Substeps**, and
**Start** and **End** frames. For a single simulation, leave **Default** selected and press
**Bake** under **Bakes for Default**. The list there holds that group's cache slots. Select
a slot to bake, replay, or delete its bake. **Bake Tools** contains disk storage and the
commands that act on all physics. Geometry Nodes has its own simulation range.

Select a group in **Physics Groups** and expand **Group Settings** to customize it.
Substeps, frame range, and collider collection follow the scene until you edit them here.
**Use Scene Default** restores inheritance for that setting. The two frame endpoints reset
together. A baked slot keeps its recorded range. Set the shared collider collection under
**Scene Defaults**.

| Workflow | Setup |
| --- | --- |
| Joint simulation | Leave both parts in the default group. Enable collisions on both for two-way contact, or add an attachment on a body. |
| Independent passes | Create a second group. Select the objects for that pass and assign them to the group. Bake or free either group from its cache panel. |
| Simulate against a recorded result | Bake the source group. Select the receiving group and choose the source under **Group Settings > Use Baked Motion From**. A coat can collide with the recorded body or attach to it. The source must have a frame for every frame of the receiving bake. |

Freeing or replacing a source bake marks dependent bakes for an update. Free and bake
each affected group again. Rigid bodies ordinarily use the scene's **Rigid Body World**. A
group with body attachments can also simulate rigid bodies and jiggle bones on their own.

- **Substeps** count per 1/60 s. The default of 8 is 20 ticks per frame at 24 fps.
- **Iterations** are material passes per tick. Contacts between bodies run in Collision
  Quality of them.
- Collision objects (the Collision physics) are the one-way environment: floors, walls, and
  animated parts of a character that should push but not be pushed.
- A Jiggle constraint joins the world when its World checkbox is on.

## Revising a bake

Expand **Group Members** to see assigned objects. In **Default**, **Included by Default**
also lists physics objects that have no explicit assignment.

If only the end of a take changes, select its group and baked slot, move to the first
frame to replace, and click **Rebake from Current Frame**. Choose a frame after the
start and up to the last baked frame. Blender replays the earlier animation to recover
velocities and material state, then compares it with the stored frames. This takes time
even for a short edit. If earlier motion or membership differs, the original bake stays
locked. Use **Delete Bake** and **Bake** to replace the entire take.

The operation replaces the selected frame through the end of that slot. Dependent
groups keep their recordings and show a warning until you rebake them. If you interrupt
writing, the incomplete take is unlocked. Legacy bakes need one full bake to support
partial updates. The cache version appears next to the baked range.

During live playback, each group keeps up to four solver checkpoints, spaced 12 frames
apart. A backward seek can resume from the nearest earlier checkpoint. Checkpoints
live in memory and disappear when you reopen the file. **Simulation Statistics** shows
the checkpoint count, the last restored frame and the reason for the last cache reset.

## Built-in floor

New Cloth, Strand (including hair) and Tetrahedral Soft Body modifiers start
with the floor off. In Physics Properties, open **Collisions** and check
**Built-in Floor**. For classic Soft Body the checkbox is directly under
**Soft Body**. Expand the panel to set the world Z height and friction.
Height defaults to 0 and friction to 0.3. Zero friction allows free sliding.

Each floor affects only its own modifier, even within a shared group.
It works with object collisions turned off. Fully pinned points follow their
targets through the plane. After changing classic Soft Body settings, replay
from the start to refresh the point cache. For a common ground surface, use a Collision object
and turn off the individual floors.

## Setting up a character

1. **Rig.** Animate the armature as usual.
2. **Flesh.** Give the body mesh a Tetrahedralize modifier (Target Size about the thickness of
   the thinnest part you care about) and a Tetrahedral Soft Body below it. For a symmetric
   body, turn on **Symmetry X**: the modifier fills only the +X half and mirrors it, so every
   inside point and tetrahedron has an exact twin on the other side. Vertex groups follow the
   Mirror modifier: hand.L on the +X side becomes hand.R on the -X side. If the mesh isn't
   quite symmetric, a warning says so, and the -X side is built from the +X side. For a
   sculpted mesh, or one with holes, loose parts or uneven triangles, turn on **Remesh**: the
   surface is rebuilt from even triangles of about Target Size first, so a Remesh modifier
   above isn't needed. With Symmetry the new triangles are mirrored too. Thin parts such as
   ears get smaller triangles. If filling fails there, raise **Minimum Size**. Vertex groups,
   materials and UVs are taken from the nearest point of the original surface. Pick a preset in
   the panel header. Hold the flesh to the skeleton with **Pin Groups**: a vertex group with a
   bone set pins those points to the bone, as if fully weighted to it. Or keep an Armature
   modifier above the soft body so the pins follow the deformed mesh.
   Below full strength a pin is a spring, and the points it holds bounce around their target.
   The group's **Damping** calms that bounce: at 0 they keep bouncing, at 1 they settle onto
   the target without overshooting, at any strength. It slows only motion relative to the
   target, so flesh carried along doesn't trail behind, as it does with the body's own
   Damping, which slows all motion.
3. **Clothes.** Add a Cloth modifier and pick a preset. In its **Attachments** panel, bind a
   vertex group (a collar, a waistband, or the whole garment) to the flesh, with Max Distance
   a little more than the gap between them. At full strength an attachment is exact: the
   cloth point becomes part of the flesh triangle under it.
4. **Strands.** Necklaces and cords are meshes of edges with a Strand modifier. Attach their
   ends, or a clasp to the strand's other end. Hair is a Curves object with a Strand modifier
   after Deform Curves on Surface. The roots follow the scalp. A hair attachment binds all
   points within Max Distance. Choose a Boolean or numeric **Point Attribute** to limit the
   selection to points with a positive value.
5. **Props.** Use a Rigid Body's **Attachments** panel to hold its vertex group to another
   body. To attach any body to an animated prop or floor, select its Collision mesh as the
   target. It follows its animation and can anchor attachments outside the collider collection.
6. **Jiggle bones.** Add a Jiggle constraint to the bones and turn on World, then attach flesh
   to the rig. Each point binds to its nearest jiggle bone. To attach from the bone, open
   **Attachments** on its Jiggle constraint. **Bone Position** places the anchor from head
   (0) to tail (1), with the tail selected initially.
   One rig can animate the flesh and receive the simulation. Keep the rig and
   the flesh in the same physics group. Put **Armature** above **Tetrahedral
   Soft Body** to skin the input with the animated pose, then pin a vertex group
   on that mesh. Attach the moving region to the rig's World jiggle bones.
   To deform a cord with the simulated pose, put **Armature** below **Strand**.
   A separate control rig or a saved driver still works.
   **Stiffness** is the strength of the spring that pulls a bone toward its animation, set so a
   bone of the default 0.5 kg follows it firmly at 0.5. **Mass** works like real weight: the
   spring stays as strong, so a heavier bone sags further and swings slower, and a heavy bone
   weighs down the lighter bones holding it. An upright chain too heavy for its springs falls
   over and hangs. Raise the stiffness to hold heavier bones up. In World mode, Mass also sets
   how hard the bones push other bodies. **Damping** is how fast a swing dies out, per second,
   whatever the bone weighs. It slows only the swing: a bone the animation carries along at a
   steady speed doesn't trail behind.

A second character is set up the same way. With collisions on, both share the world.

## Painting the inside of a soft body

Flesh is simulated through its whole volume, but its inside points belong to no face, so an
ordinary weight brush only reaches the skin. To paint the inside:

1. **Apply the Tetrahedralize modifier**, so the inside points are part of the object's own
   mesh. With the modifier still live, only the skin has points to paint.
2. **Pick the Volume falloff.** In Weight Paint mode, set **Falloff Shape** to **Volume** in
   the brush's Falloff popover. The cursor becomes a shaded, see-through ball with globe lines,
   centered on the surface under the mouse. It turns with the surface: its poles point along the
   surface normal, and its brighter equator lies along the skin. It follows each dab while you
   paint. Every point
   inside the ball is painted, skin and inside alike: strongest at the ball's center and fading
   toward its edge with the brush's falloff curve. A flat curve such as Constant paints the whole
   ball evenly. The fainter inner circle shows the brush strength. Press F to resize the ball;
   it reaches one radius into the mesh. Front Faces Only doesn't apply, since the ball paints
   everything inside it. Blur, Smear and Average work through the inside as well.
3. **Turn on X-Ray** (Alt+Z) in Solid shading to see what you paint. The skin turns
   see-through, and the inside edges and points are drawn on top in their weight colors, which
   follow each dab. X-Ray Alpha sets how see-through the skin is. Without X-Ray, and in
   Wireframe shading, the view is as usual. With GPU subdivision, a mesh with a Subdivision
   modifier shows only its skin.
4. **Paint both sides at once.** If the mesh was built with Symmetry, turn on X in the
   Mirror options of Weight Paint mode. Every point, inside points included, has an exact
   twin, so each dab paints the other side too.

These groups read the weights. In the soft body's **Property Weights** panel, the Density,
Shear, Volume and Damping groups blend each point from the base value at weight 0 to the
**At Weight 1** value. For example, to make a belly jiggle more than the rest of the body, set
larger Shear and Volume compliances at weight 1 and paint the belly with a ball that reaches
as deep as the fat. The fat softens all the way in from the skin, where a Sphere brush would
soften only the skin's own points. **Pin Groups** hold each point, inside points included, as
firmly as its weight times the group's Strength: weight 0.5 at Strength 1 holds like Strength
0.5, so a painted gradient fades from held to free. Attachments use their vertex groups only to
pick the points they hold.

For flesh that should swing from a surface, choose **Pivot** in the attachment's **Mode**
menu. Each selected vertex swings about its own spot on the target. Leave **Strength** at 1
to keep the original gap. A vertex touching the surface has no gap and stays at its spot.
Raise **Bend Stiffness** to pull the link back toward its original direction on the moving
surface. Raise **Bend Damping** to slow its swing. Each control has an optional vertex group
whose painted weights multiply the slider. Use **Show Attachment Links** to inspect the gaps
in the rest pose.

## Settings, in physical units

**Flesh** (Tetrahedral Soft Body). Density in kg/m³. Shear (edge) compliance is 1/G and volume
compliance 1/K, both in 1/Pa: smaller is stiffer. Damping is per second.

| Preset | Density | Shear compliance | Volume compliance | Damping | Body friction |
| --- | --- | --- | --- | --- | --- |
| Fat | 900 | 1e-3 | 1e-4 | 2.0 | 50 |
| Flesh | 1000 | 2e-4 | 2e-5 | 1.5 | 50 |
| Muscle | 1060 | 5e-5 | 5e-6 | 1.0 | 50 |
| Rubber | 1100 | 3e-6 | 3e-7 | 0.5 | 80 |

**Cloth.** Density in kg/m². Stretch and Bending use Blender's cloth scale (the defaults, 15
and 0.5, match the solver's default cloth). Bend Damping is the relaxation time in milliseconds
(default 0.5). Increase it to reduce oscillations in folds. Zero disables it. Air Viscosity
damps all motion per second. The presets
(Cotton, Denim, Leather, Rubber, Silk) set those, 8 substeps and the body friction.

**Fitting clothes.** Under **Cloth → Shape → Fit**, positive amounts shorten the fabric and
negative amounts expand it. Uniform fits the whole sheet in all directions. For a dress,
unwrap U around the body and V from waist to hem. Choose **UV Directions** and select that UV
map (leave the field empty to use the active map). Keyframe U from 0% to 15% over the first
20 frames and leave V at 0%. The dress tightens around the character while retaining its
waist-to-hem rest length. Enable cloth collisions and give the character a colliding surface.
To tighten just the waist, choose a **Strength Group** and paint the waist at full weight,
fading toward the skirt. A weight of 0.5 applies half the requested change. Keyframing the
amount back to zero lets the cloth relax toward its original dimensions.

**Friction.** Friction values are hundredths of the friction coefficient: 50 is 0.5.
Blender's default of 5 (0.05) is ice; bodies stacked or draped on each other slide off. Use
the presets, or about 50 for skin and fabric.

## Contacts

- **Distance** (Object Collisions) is the clearance kept from colliders, on top of their outer
  thickness, and from other bodies. The default 1.5 cm suits human-sized bodies; small props
  want a few millimeters.
- **Dynamic Friction** controls sliding against other deformable bodies and at
  self contacts. Against Collision objects, the collider's own friction applies.
- **Collision Quality** is how many of the iterations project contacts. Raise it when heavy
  bodies press on light ones.
- Flesh and closed Collision meshes are treated as volumes: a point pushed inside comes back
  out over the face it faces. Open meshes, like a plane, keep points on the side they were on
  at the start of a tick.
- A point attached to a body doesn't collide with it, so a sleeve bound 1 mm from its arm
  isn't pushed out to the contact distance.

### Filtering body pairs

In **Object Collisions** on Cloth, Strand (including hair) and Tetrahedral
Soft Body, use **Collision Layers** to decide which bodies can touch. The 20
buttons correspond to Rigid Body's Collision Collections. New bodies start on
layer 1. Two bodies need a shared layer and must be in the same physics group.

- Assign an **Exclusion Group** number to skip contacts among parts of one
  costume. Zero leaves this rule off. Other costumes can use different numbers.
- Select an object in **Pair Override** to ignore just that object. Turn on
  **Collide with Pair** to allow contact across layers or exclusion groups.
  Either body can specify a pair. An explicit exclusion wins if they disagree.
  Clear the object field to return to the ordinary rules.
- Overrides respect disabled collisions and attachment exclusions. Self
  collisions, built-in floors and one-way Collision objects have separate
  controls. Rigid-to-rigid contacts use their existing Collision Collections.

## Pinches

When an animated part crushes flesh or cloth further than it can give way, for example a
collider pressing flesh against pinned points, or two characters squeezing into each other,
the contact gives way gradually instead of fighting the animation: the crushed points sink in
and come back out over a few ticks once the pinch lets go. Nearly incompressible flesh crushed
by half or more can't flow aside fast enough, so it gives way in a burst.

## Performance

- Contacts are found on several threads, and the material passes are solved in parallel by
  graph coloring.
- Bodies bound all over to another body, like a vest to its torso, skip each other entirely.
- Fewer substeps are the biggest saving. 8 is enough for flesh with clothes; raise it for
  heavy props on light cloth.
- Tetrahedralize coarser where the shape allows: the cost follows the number of tetrahedra
  and surface triangles.

## Limits

- Light cloth embedded on flesh stays at its rest offset from the surface: an attachment at
  full strength doesn't slide.
- A soft block stacked off-center on another one slides off.
- A heavy rigid body on light cloth (about 100 to 1 in mass) needs cloth Collision Quality 10.
- A point pushed more than two contact distances inside a collider is lost until the collider
  moves away.
- A jiggle bone with Damping 0 still stops swinging, slowly: its joint takes about as much of
  the swing as a Damping of 0.05 would.

## Fascia and sliding fat

1. At the physics group's start frame, select the anatomy meshes for one closed limb
   region. Use Collision on modeled bones and Tetrahedral Soft Body with collisions enabled
   on the muscles. Select the outer body sculpt last to make it active.
2. Press F3 and run **Generate Fascia and Fat**, also available in **Object → Quick Effects**.
   Enable **Preview Envelope Only** for a wire overlay. Increase **Bridge Distance** to
   span a groove or join separate muscles. Reduce **Voxel Size** for finer anatomy.
   Crosses mark disconnected regions or insufficient room for fat. The preview keeps your
   inputs selected. Run the operator again with preview disabled to generate the rig.
   At bony landmarks, **Clearance Tolerance (voxels)** lets the generated fascia move
   inward locally. It defaults to 0.75 voxel and accepts thin spots down to 0.1 voxel.
   Increase it for shallow clipping, or set it to zero for the original strict check.
   Inspect the **Adjusted Clearance** vertex group to see which fascia vertices moved.
   The bone and outer sculpt stay unchanged. A repaired patch can sit closer to, or
   slightly inside, its bone, so check that landmark during playback.
3. Play the animation. In the generated collection, the visible skin follows the fat.
   The original sculpt is hidden in the current view layer and in renders. Its geometry,
   materials and modifier stack are retained. The fascia and fat are hidden helpers that
   can be shown individually in the Outliner.
4. On the fascia, edit the **Anchor** groups to change where it attaches to bone. On the
   fat, paint **Slide Freedom** on the inner wall. One allows glide and zero holds the
   original spot. **Return Time** controls recovery after a pull. Fascia supplies muscle
   contact to the fat. Direct fat collisions are disabled by default, including contact
   with external props, to avoid the enclosed anatomy pushing it twice.

The regression example uses two independently animated muscles and adds a controlled
12 mm skin pull to make the crossing visible. Play from frame 1. Yellow marks the sliding
fat and green marks a tether. Disable the skin's **Inspection window** modifier to see
the whole outer surface. To recreate the playable file, run the BlendPhys executable in
background mode with `--factory-startup --python tests/python/modeling/modifiers/fascia_fat.py
-- <absolute-output-path.blend>` from the checkout.

## Tests

The checks under `tests/python/modeling/modifiers/` show each feature in a small scene:
`physics_body_characters.py` (contact across characters), `physics_body_pinch.py`,
`physics_body_hug.py` (two dressed characters), `physics_body_cloth.py`,
`physics_body_strands.py`, `physics_body_hair.py`, `physics_body_rigid*.py`,
`physics_body_jiggle.py`, `physics_body_character.py`, and the `tetrahedral_softbody_*.py`
files for the flesh itself.

## Comparing solver settings

Run Blender in background mode with factory settings and
`--python tests/python/modeling/modifiers/physics_solver_benchmark.py`.
Append `-- --full` for 24, 48 and 120 fps at 4, 8, 16 and 32 substeps.
The shorter run tests 8 and 32 substeps at 24 fps. Each JSON line reports
the mesh settings, elapsed seconds, unbound sag and lift due to the attachment
in millimeters. The test follows the same disk of material on the pad for every
mesh. It compares a pulled strip with the identical scene at zero strength.
Use the separate attachment regression for the original vertex-based thresholds.

## Contact between deformable bodies

For open sheets, the solver weights contacts by the area of each triangle in
the rest pose. On a closed volume, it applies the same weighting to parallel
overlapping faces. Contacts at creases keep separate directions. In mixed
scenes, a loaded rigid sample retains its supporting triangle across ticks
while it stays close and another face is no closer within tolerance.

Set **Dynamic Friction** in Collisions on Cloth, Strand or Tetrahedral Soft Body.
By default a resting contact resists 25% more tangential force before sliding.
Enable **Custom Static Friction** to set the threshold separately. The solver
keeps it at least as high as dynamic friction. For example, 60% static and
20% dynamic gives a high initial grip followed by easier sliding.

The solver combines each coefficient separately, giving the more slippery
surface more influence. Zero dynamic friction on one side permits free sliding.
Set both values to zero to disable sticking too. The solver tracks the load
during one contact pass. For volumes it can refresh contact
more often as material iterations increase. Use a single collision pass or
a displacement clamp to retain the specified pass count.

## Directional fabric

Turn on **Directional Fabric** in Cloth's material controls. Choose the
fabric UV map or leave it empty to use the active UVs. The same map drives
UV fitting. The U direction defines the warp on each triangle. The weft
runs perpendicular to it in the triangle's plane. Rotating a UV island
rotates the grain. Mirroring or changing UV scale preserves stiffness.

Use **Warp** and **Weft** to control tension along the two axes. **Shear**
resists changes to the angle between them, especially on the bias.
**Compression** controls shortening along either axis. Increase **Warp
Bending** to resist folds across the warp, or **Weft Bending** to resist
folds parallel to it. Both sides contribute at a UV seam. Damping times
are in milliseconds. Larger values reduce oscillation.

Cloth with usable fabric directions runs 24 material passes per tick and
can take longer to simulate. Triangles without usable UVs keep the ordinary
stretch model. Uniform
fitting remains available. A missing map or collapsed UV triangle skips
directional fitting there.

Under **Stiffness → Property Weights**, select vertex groups for stretch,
shear and bending. At zero weight each triangle uses the base value. At
full weight it uses the higher endpoint. The solver averages the three
corner weights. With directional fabric, stretch and bending scale both
directions together. The stretch group also controls compression through
its own endpoint. Without fabric directions the shear group changes
distortion resistance relative to stretch.

The Cotton, Denim, Leather, Rubber and Silk presets set directional values
while keeping your choice of UV map and fabric mode. Rubber uses equal
stiffness in both directions. The other presets stretch more across the
warp. These are starting points tested under their own weight.

### Sewing, pressure and garment order

In Cloth → Shape, turn on **Sew Loose Edges**. Each edge connecting two
cloth vertices without belonging to a face becomes a stitch. Animate
**Tightness** from zero to one to close it. Stitches pull only when taut.
**Force Limit** caps each stitch in newtons. Zero disables the cap.

Use **Pressure** on a closed, consistently wound surface. Each cloth
object shares one gas volume, so use separate objects for independent
chambers. Pressure Scale is in kPa. The pressure value is a multiplier.
At zero, compression pushes the shell back toward its initial volume.
Enable the custom volume option to specify a different reference volume.
An explicit volume of zero applies constant pressure without feedback.
Sewing and pressure use synchronized host projections in CUDA scenes.

**Fabric Layer** controls overlapping open sheets. Give the lining a lower
number than the coat. Point the lining's normals outward. Close contacts
separate toward the positive side of the lower layer. Equal numbers use
ordinary two-sided contact. This does not undo large initial intersections.
Collision Layers still control which bodies interact.

## Tetrahedral soft body materials

Start with a material preset. Under Physical Properties, raise Stiffness (Pa)
to resist stretching. A Poisson's Ratio near 0.5 keeps volume under load.
The default bulk modulus is 200 kPa. Advanced Elasticity exposes the same
material as shear and volume compliance. Changing either representation updates
the other. For painted properties the controls edit the zero-weight endpoint,
leaving the full-weight endpoint independent.

Large stretches stiffen progressively. A cell squeezed below half its
original volume resists further collapse more strongly. Below 5% the force
continues with a finite slope so inverted cells can recover. Severe loads
can still invert cells. Internal volume damping (25 Pa·s) acts on changes in
compression, independently of the Damping control for particle motion.

Open **Muscle Fibers** under Physical Properties. Set **Fiber Direction** along
the muscle in the object's local rest pose. The axis follows the deforming
cells. **Fiber Stiffness** adds resistance along that axis in Pa. Zero turns
the effect off. Keyframe **Contraction** from 0 to 0.25 to shorten each
fiber's target length by a quarter. The actual shortening depends on the
other elastic forces and constraints.

The muscle presets use an axial stiffness of 80 kPa. Contracted Muscle starts
at 25% contraction. Relaxed Muscle and Muscle start at zero. Built-in presets
keep the direction you chose. Other materials turn fibers off.

### Dents and recovery

Set **Plastic Flow** above zero to let a loaded body retain a dent. Set
**Yield Strain** to the elastic strain the material can tolerate before it
starts to flow. Both shape distortion and volume change can cross the
threshold. **Recovery** lets a dent fade when the load is removed. Flow and
recovery are rates per second. At zero recovery a dent persists until the
simulation resets. Paint **Plasticity Group** under Property Weights to vary
flow between the base and full-weight settings.

The model limits permanent volume change to 40% and caps the norm of the
permanent deviatoric Green strain at 0.25. It skips flow in inverted cells.
In a CUDA world, a body with active plasticity solves its material constraints
on the CPU and synchronizes positions each pass. This can slow playback.

With **Use Skin** enabled, **Shear Stiffness** scales the skin's resistance
to changes of shape at fixed mean strain. A multiplier of one gives the
original isotropic response. Lower it to let the surface distort more easily
while retaining resistance to uniform stretching.

## Inspecting a live solve

Open Simulation Statistics in the scene's Physics Groups panel. Play forward
to see the active device and counts for the selected group. Solve time measures
solver advancement and fractional sampling in milliseconds. It excludes
mesh preparation, drawing and the rest of the dependency graph. A cached frame
may require no solver work. From Python, read these properties on the evaluated
scene's physics group.

## Following bake dependencies

In Physics Groups, expand Bake Dependencies and click a group name to
inspect its settings. Uses Motion From leads to the source. Provides Motion
To lists direct consumers. Check the warnings above the bake controls for
a missing recording, a short range or a disabled source. A disabled source
can affect live playback even when a baked receiver still plays correctly.
The range check compares endpoints. The bake itself checks each input frame.

## Setting up several jiggle bones

In Pose Mode, select the bones, making a bone with a Jiggle constraint
active last. In that constraint choose **Add Jiggle to Selected Bones**.
The new constraints copy spring settings, mass, damping, gravity, joint type,
swing and twist limits and World. Existing Jiggle constraints are skipped. Attachments
and collisions stay individual.

Under gravity, a shorter bone sags more at the same stiffness. Leave
**Compensate for Bone Length** on to adjust stiffness once when creating
the constraints. For example, a horizontal 1 m bone at stiffness 0.1
and an unloaded 20 cm bone at about 0.357 both settled near 8 degrees
in the test. A chain carries its children, so roots may need more stiffness.
Turn compensation off to copy the active bone's stiffness or frequency exactly.

Enable **Use Frequency** for a swing rate in hertz. At 2 Hz an isolated
bone takes about half a second per small swing cycle. **Damping Ratio** of
zero allows oscillation. One targets critical damping. Chains, contacts
and large rotations will change the response. Length compensation scales
the frequency by the square root of the reference-to-new length ratio.

For ball joints, **Max Angle** limits swing and **Max Twist** limits roll
in either direction relative to the animated pose. Zero locks that motion.
Hinges use **Max Angle** around the local X axis. These controls work with
**World** on or off.

## Checking material consistency

Run the CPU regression `modifier_physics_material_consistency` to compare
10 cm blocks with 162, 384 and 750 equal-volume tetrahedra. One block hangs
from its top and another stands on a fixed base under the same lateral and
vertical load. The test measures volume-averaged shear, free-face displacement,
elastic energy density and damped flight at 24, 60 and 120 fps.

On CPU, an isolated material solve can end before the iteration limit after
two complete sweeps each change every point's velocity by at most 1e-10 m/s.
The full pass schedule stays in effect with contacts, floors, mixed iteration
counts, rigid bodies, attachments or device execution.

### Curls, ribbons and hair clumps

Enable **Oriented Rods** in Strand physical properties for open chains.
The solver stores the original curl and tracks rotation along each segment.
Pin the first two points to hold the root direction. A single pinned end
defines the root, otherwise the first endpoint in point order does.
Closed loops continue to use ordinary bending.

- Animate **Root Roll** to rotate the curl or **Twist** to distribute a
  turn along the strand. Raise **Twist Compliance** for softer torsion.
- For a ribbon, raise **Cross Stiffness** to resist bending along the second
  axis. The first transverse axis starts along projected world X, using Y
  when the root tangent nearly follows X.
- **Root Stiffness** fades toward the tip. **Tip Radius Ratio** scales mass
  and stiffness along the strand. Collision and wind use the original radius.
- **Clumping** draws tips toward the first guide in each consecutive group
  of **Guides per Clump**. Order nearby guides together. Correspondence
  uses the fraction of points along each guide.

Rod constraints run on the CPU even with CUDA contacts enabled.

### Rolling and breakable joints

**Rolling Resistance** slows rotation along a loaded surface. The larger
of the two bodies' values applies. Zero permits free rolling. Spin around
the contact normal is unaffected.

Enable **Breakable** on a rigid constraint to set an impulse threshold,
a **Force** limit in newtons or a **Torque** limit in newton metres.
Any exceeded limit breaks the joint. Zero disables the corresponding
force or torque limit. The impulse threshold remains active, so set it
high when testing only physical limits. Physical limits use the net
positional and angular corrections per substep, excluding motor impulses.

### Attachment strength and release

A **Fixed** link binds a point to the nearest target feature. Use **Weld**
on a mesh face when an offset should rotate with the face. **Pivot** lets
the offset swing, and **Surface Slide** moves the anchor across faces.
Sliding eyelets route strands separately.

- **Patch Stiffness** sets the spring stiffness of the full selection in
  N/m. Zero keeps the original strength control. Strength scales the spring.
  Surface Slide applies patch stiffness to the gap and uses Return Time
  for tangential motion.
- **Falloff** gives points near the center a larger share. The shares sum
  to one. Surface vertices use incident triangle area, strands use segment
  length, and rigid anchors start with equal shares.
- **Break Force** distributes a total capacity in newtons across those
  shares. A locally overloaded link can peel away before the rest.
  Zero disables breaking. **Release Time** sets the accumulated overload
  duration for full release. Zero releases immediately. Damage persists
  until replay or reset.
- A breakable or compliant patch uses explicit constraints so links can
  separate. The original full-strength fixed mode can embed the points
  directly. Patch projections run on the host with CUDA contacts enabled.

### Choosing a material

Use the preset menu beside the physics modifier name to choose a starting
material or save a custom one. Cloth and Tetrahedral Soft Body keep their
fabric and tissue libraries. Strand offers Cord, Ribbon and Hair. Classic
Soft Body offers Elastic, Gel and Springy. These are starting points for
tuning. Changing a preset leaves pins, attachments and the floor alone.

The Material panel shows the main settings. Strand and tetrahedral
materials put compliance controls in Advanced Elasticity. Density is
per metre for strands, per square metre for cloth and per cubic metre
for volumes. Classic Soft Body uses point mass and its own solver.
Expand Diagnostics under a shared simulation group to inspect the cache,
live device and solve time.

### Live diagnostics

In Scene Properties, select a physics group, turn on **Live Diagnostics**
and advance the simulation. Enable viewport overlays. Orange edges exceed
10% strain in either direction. Red cells are inverted. Blue points are
sleeping rigid bodies. The group shows peak absolute edge strain and an
estimate of tracked host storage in KiB. That estimate includes particle
arrays, tetrahedra, output, diagnostic lines and recorded body inputs.
It excludes GPU allocations, allocator overhead and temporary work buffers.

On CPU, pink points moved faster than 1 cm/s due to the last solver pass.
They flag places to inspect for convergence. Cyan lines show sampled
contact normals and yellow lines show tangential corrections magnified
ten times. Depth is measured during projection, so a large sample can
represent contact the solver successfully resolved. Sampling covers
deformable contacts and built-in floors, up to 2,048 samples per tick
and 16,384 displayed lines per group. Peak link force excludes embedded
points. Cached playback has no live diagnostic samples.

## Experimental tetrahedral volume safeguards

Start BlendPhys in a fresh process with `BLENDPHYS_STRICT_VOLUME=2` and bake
from the start. The switch is process-wide. The file does not store it.
Free earlier caches before changing modes. Existing locked takes play as saved.
With the variable unset, the usual solver and cache behavior apply.

The experimental pass projects signed cell volumes after the last positional
constraints. It checks the cubic determinant along each straight substep path.
If a group cannot accept a tick, the solver rolls the frame back, tries two
then four smaller steps for that tick, and reports a failure if it still cannot
proceed. Check the named group, then the body and cell indices in the error.
Look for fully constrained corners or intersecting motion targets. After
fixing an input, free the cache and restart. In this mode a full group bake
requires a complete frame sequence for conversion from a live cache.

Use `BLENDPHYS_STRICT_VOLUME=1` for diagnosis only. It attempts projection
and logs unresolved inversions but can save an invalid result. Lines beginning
with `XPBD_VOLUME` include the tick, minimum signed ratio, interior path
minimum, number of paths reaching zero, count below 5% of rest, projection
sweeps and transported restarts. A restart estimates motion from the previous
sample and the hard pins. Repeated restarts can restrict local motion. Mode 2
also checks the straight line from the start of the frame advance to each
accepted tick. Check saved samples independently, especially when using
fractional steps, skipping frames, or exporting to lower precision.

Add `BLENDPHYS_TISSUE=1` to either mode for an experimental bulk constraint
on fiber solids and bounded recovery of points inside closed collision
surfaces. Use a single connected muscle per fiber body. The bulk constraint
targets its total rest volume, with compressed cells reserved for orientation
protection. Deep recovery is a discrete vertex test. It cannot guarantee
separation at edges or prevent contact changes during orientation projection.
The CUDA path synchronizes with the host for these extra passes. Inspect
deformation, element quality, attachment motion and contact independently.
