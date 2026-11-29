# Volume weight painting plan

Weight painting an applied tetrahedral mesh misses its inside, and the inside can't be seen in
Weight Paint mode. This plan adds a Volume brush that paints everything inside a ball, and an
X-Ray view of the inside edges and points in weight colours.

## Goal

- **Falloff Shape: Volume** (weight brushes only). The ball is centred on the surface point
  under the cursor and paints every point inside it, surface and inside alike, with the brush's
  falloff curve. It reaches one radius deep; F resizes it. The cursor draws the ball, also while
  painting. Front Faces Only and Front-Face Falloff don't apply to it.
- **Seeing the inside:** with X-Ray (Alt+Z) in Weight Paint mode, the painted surface becomes
  see-through and the inside edges and points are drawn on top in weight colours. Without
  X-Ray, and on ordinary meshes, the view stays as it is.
- The user's choices (2026-11-29): ball centred on the surface, Tetrahedralize applied (the
  object's own mesh holds the tetrahedra), inside shown with X-Ray.

## Why it fails today

- A tet mesh keeps only its outer skin as faces (`geometry/GEO_mesh_tetrahedra.hh`). Every
  inside edge is a loose edge and the inside points belong to no face.
- The weight brush visits only points held by the paint BVH (`bke::pbvh::Tree`), which is built
  from faces (`blenkernel/intern/pbvh.cc`). The inside points are in no node. Their vertex
  normals are zero, so front-face and Average checks would reject them too.
- In Weight Paint mode the weight surface writes depth, after a surface depth prepass that also
  runs in X-Ray (`overlay_instance.cc`). The loose edges are drawn after it and get hidden. The
  weight batch is built from triangles, so inside points never get a colour.

## Working rules

- Branch `blendphys`, never push. One commit per step, prefixed `Weight Paint: <step>`, with the
  step's checkbox ticked in the same commit. Tag `volume-paint-pN` at each phase
  end, then stop until the user continues.
- No DNA edits: `DNA_brush_enums.h` is under `DNA_scene_types.h`, so touching it rebuilds about
  half of Blender. The Volume value (2) is a local `constexpr` in each `.cc` that needs it,
  kept in sync with `rna_brush.cc`.
- No new RNA properties. An enum item plus an `itemf` only rebuilds `rna_brush_gen.cc`; check
  that `RNA_prototypes.hh` keeps its timestamp.
- Build only the touched projects, with `-p:BuildProjectReferences=false`. Copy edited
  `scripts/startup/bl_ui/*.py` files into the build's `bin/Release/5.2/scripts/startup/bl_ui/`.
- Sphere and Projected keep painting exactly as before; ordinary meshes draw exactly as before.

## Rebuild costs

| Change | Rebuilds |
| --- | --- |
| `rna_brush.cc` enum item and itemf | `rna_brush_gen.cc` |
| `paint_weight.cc`, `paint_vertex.cc`, cursor `.cc` files | bf_editor_sculpt_paint |
| `draw_cache_extract.hh` (new batch members) | about 35–65 bf_draw files (~2 min) |
| `overlay_paint_infos.hh` and the weight shader | bf_draw_shaders and bf_gpu (~1 min) |
| New test in `tests/python/CMakeLists.txt` | `cmake .` (~90 s), or run the test directly |

## Phase 1: the Volume brush

- [x] **1.1** Volume falloff option. Add `{2, "VOLUME", ...}` to `falloff_shape_unit_items` in
  `rna_brush.cc`, with an `itemf` (like `rna_Brush_stroke_itemf`) that offers it only for
  brushes whose `ob_mode` includes Weight Paint, and the full list when there is no data.
  Sculpt, vertex paint and curves brushes can't take Volume, so their code needs no guards.
  *Done when:* a weight brush accepts `'VOLUME'`, a sculpt brush rejects it.
- [x] **1.2** Paint the inside points (Draw and Average). `vwpaint::pbvh_gather_generic` uses
  the sphere node test for Volume. `WPaintData` keeps the face-less points
  (`Mesh::verts_no_face()`), and each dab paints them in chunks next to the gathered nodes,
  through the same hide, clip, selection, distance and falloff filters. Volume skips the
  front-face and normal-angle tests. The face selection mask leaves the inside out (it belongs
  to no face); the vertex selection mask, hiding, accumulate and X-mirror keep working. New
  test `tests/python/sculpt_paint/weight_paint_volume_test.py` (`bl_weight_paint_volume`):
  paints an applied tet cube and checks the inside gets weight that falls off with distance,
  nothing beyond the radius changes, Average reaches the inside, and Sphere still leaves it at 0.
  *Done when:* the new test and `bl_weight_paint_brushes` pass.
- [x] **1.3** Blur and Smear through the volume. In Volume mode, Blur averages each point with
  its edge neighbours, so the inside blurs too, and Smear picks the edge neighbour that best
  matches the stroke direction. Other shapes keep their face-based behaviour.
  *Done when:* the test also shows Volume Blur evening out the inside weights and Volume Smear
  carrying weight along the stroke inside the mesh.
- [x] **1.4** Ball cursor. In Weight Paint with Volume, the cursor draws the ball's outline
  facing the view, the ring where the ball cuts the surface, and a fainter strength ring. It
  also draws during strokes, at each dab's location and radius. Off the mesh it falls back to
  the usual screen circle.
  *Done when:* hovering shows the ball, it follows the dabs while painting, and F resizes it
  (checked with GUI screenshots).
- [x] **1.5** UI. Front Faces Only and the Front-Face Falloff panel grey out for Volume.
  *Done when:* they grey out for Volume and come back for Sphere and Projected. Tag
  `volume-paint-p1`.

## Phase 2: seeing the inside with X-Ray

- [x] **2.1** Weights for loose edges and points in the draw cache. The weights buffer takes
  the position buffer's layout (corners, then loose edge ends, then loose points). Loose
  geometry is computed for weights-only rebuilds too, and for normals-only ones, since the new
  batches read the normals buffer's loose range as well. Two new batches, inside lines and points
  with weights, are cleared with the surface weights when the active group changes, and are
  null with GPU subdivision. This is the riskiest step: mistakes show up as GPU out-of-bounds
  reads that background tests can't catch.
  *Done when:* switching groups, toggling X-Ray, a Subdivision mesh with GPU subdiv and Edit
  mode's weight display all work without crashes or stale colours.
- [x] **2.2** X-Ray drawing of the inside. A point variant of the weight shader (it needs
  `gl_PointSize`). With X-Ray on in Solid shading, a mesh with loose edges draws the front of its
  weight surface at the X-Ray alpha and its inside lines and points on top, unshaded and not
  hidden by the surface. The wireframe overlay leaves out those loose edges, which would
  otherwise cover the weight colors in grey. Other meshes, views without X-Ray, and Wireframe
  shading (whose edges are all drawn on top anyway) take today's path.
  *Done when:* with Alt+Z an applied tet mesh shows its inside in weight colours that update
  while painting, and ordinary meshes look as before (screenshot comparison).
- [x] **2.3** Guide. A "Painting the inside of a soft body" section in `PHYSICS_GUIDE.md`.
  *Done when:* committed. Tag `volume-paint-p2`.

## Phase 3: a real ball for the cursor

The Phase 1 cursor is a flat circle turned toward the eye, which reads as 2D. The user wants a
ball like Houdini's weight painting brush. The ball stays centred on the surface point under the
cursor, and painting is unchanged: each dab paints everything inside the ball, with the brush's
falloff curve from the centre.

- [x] **3.1** Shaded ball cursor with globe lines. The Volume cursor draws a lit, see-through
  sphere (the GPU sphere preset with the simple lighting shader, near half only), latitude and
  longitude lines that are bright where they face you and faint behind the ball, a crisp outline,
  and a fainter outline for the strength. The globe keeps its tilt to the view, so it doesn't
  wobble over a bumpy surface. Drawn on top of the mesh, while hovering and during strokes. Only
  `mesh/paint_cursor.cc` changes.
  *Done when:* GUI screenshots show a ball that reads as 3D in front and tilted views, while
  hovering and mid-stroke, resized with F, and the usual inactive cursor off the mesh.
- [x] **3.2** Guide wording. Describe the ball, and replace the firm-core example (which wanted
  weight strongest along the bone) with one that suits a ball centred on the skin.
  *Done when:* committed. Tag `volume-paint-p3`.
- [x] **3.3** Ball aligned to the surface (the user asked after Phase 3). The globe's pole is
  the surface normal, sampled over the brush area like sculpt's cursor, so its equator lies along
  the skin and is drawn brighter. The view-facing globe from 3.1 is turned the shortest way onto
  the normal (taken on the side facing the eye), which keeps the meridians from spinning. While
  painting, the Volume shape samples the normal on each dab's first, unmirrored pass into
  `StrokeCache::sculpt_normal`, which weight paint doesn't otherwise use; before the first dab
  the cursor uses the hover normal.
  *Done when:* GUI screenshots on a tet ico sphere and cube show the ball tipping with the
  surface toward the silhouette, at a corner, and mid-stroke, and painting is unchanged.

## Verification

- `ctest -C Release -R "bl_weight_paint"`, and `ctest -C Release -R
  "modifier_tetrahedral|modifier_physics_body"` to confirm the physics is untouched.
- GUI scripts (`bpy.app.timers` with `screenshot_area`) for the cursor and the X-Ray view.
- End to end: paint a stiff core inside an applied tet limb, play the simulation, and check the
  core stays firmer than the skin.
