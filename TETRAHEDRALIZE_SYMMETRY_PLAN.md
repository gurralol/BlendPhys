# Tetrahedralize symmetry plan

A tetrahedral mesh of a symmetric surface is almost never symmetric itself. This plan adds a
Symmetry option to the Tetrahedralize modifier that builds an exactly mirror-symmetric volume,
and a built-in Remesh, so one modifier turns a symmetric mesh into an even, symmetric soft body.

## Goal

- **Symmetry: X Y Z** toggles (like the Mirror modifier's Axis row), off by default. The
  modifier builds the positive side only and mirrors it. Every point, inside points included,
  every tetrahedron and every surface face has an exact mirror twin. Weight Paint X-Mirror
  then works on the applied mesh.
- **Remesh** checkbox: rebuild the surface from even triangles of about Target Size before
  filling it, also without Symmetry, so a Remesh modifier above isn't needed. **Minimum Size**
  under it gives thin parts such as fingers smaller triangles, like Remesh > Uniform Triangles.
  Both sizes are in world space, like Target Size.
- The result works with Tetrahedral Soft Body: pin, density and volume groups, collisions.
- The mesh is expected to be symmetric. If it isn't, a warning says the −X side is built from
  the +X side, and the modifier still builds the result.
- The user's choices (2026-11-30): vertex groups on the −X side follow the Mirror modifier
  (copied from +X, with .L/.R names swapped). Remesh gets a Minimum Size.

## Why it isn't symmetric today

- Conform hands the whole surface to TetGen (`MOD_tetrahedralize_conform.cc`). Its quality
  refinement inserts Steiner points in an order unrelated to any mirror plane.
- Radial triangulates quads with a fixed diagonal, which a mirror image reverses.
- Remesh > Uniform Triangles (`MOD_remesh_uniform.cc`) collapses, flips and relaxes in mesh
  order, so its output isn't symmetric either.

## How

Cut at the plane and keep the + side. Cap each cut with a constrained Delaunay triangulation
(`BLI_delaunay_2d`, holes allowed). Optionally remesh that closed half, with the cut ring marked
sharp so it stays on the plane. Tetrahedralize the half with the existing pipeline. Put the
points on the plane exactly on it. Then mirror with the Mirror modifier's tetrahedral code
(`MOD_mirror.cc`, commit 8a6e7bf1de9), merging only vertices exactly on the plane. The mirror
is an exact float copy (x → −x), so the twins are exact.

## Working rules

- Branch `blendphys`, never push. One commit per step, prefixed `Tetrahedralize: <step>`, with
  the step's checkbox ticked in the same commit. Tag `tet-symmetry-pN` at each phase end, then
  stop until the user continues.
- With Symmetry and Remesh off, the output is identical to today's. All `tetrahedralize_*`
  and `tetrahedral_softbody_*` tests keep passing.
- All three RNA properties go in at once (1.1), so bf_rna rebuilds once.
- Build only the touched projects, with `-p:BuildProjectReferences=false`.

## Rebuild costs

| Change | Rebuilds |
| --- | --- |
| `TetrahedralizeModifierData`: `symmetry_axes`, `flag` in the old `_pad[4]`, `min_size` + pad appended | makesdna, bf_dna |
| 3 new RNA properties | makesrna, all of bf_rna (~5.5 min) |
| New `MOD_tetrahedralize_symmetry.cc` in `modifiers/CMakeLists.txt` | `cmake .` (~1.7 min) |
| Modifier `.cc` files | bf_modifiers (~30 s) + relink (~1 min) |
| New test in `tests/python/CMakeLists.txt` | `cmake .`, or run the test directly |

## Phase 1: Symmetry

- [x] **1.1** Settings. `symmetry_axes` (X/Y/Z bits), `flag` (`MOD_TETRAHEDRALIZE_REMESH`) and
  `min_size` in `TetrahedralizeModifierData`. RNA `use_symmetry_axis` (bool[3], like Mirror's
  `use_axis`), `use_remesh` and `min_size`. A Symmetry toggle row in the panel. Remesh and
  Minimum Size stay hidden until 2.2.
  *Done when:* Python sets and reads the properties, they survive save and reload, and the
  existing tests pass.
- [x] **1.2** Shared mirror. `tetrahedralize::mirror_volume()` in `MOD_mirror.cc`, declared in
  `MOD_tetrahedralize.hh`, runs the Mirror modifier's axis mirror with vertex group flipping and
  a merge that takes only vertices exactly on the plane.
  *Done when:* `tetrahedralize_mirror.py` passes unchanged.
- [x] **1.3** Cut, cap, snap and mirror, in the new `MOD_tetrahedralize_symmetry.cc`. Check the
  input's symmetry (BVH distance of each mirrored vertex to the surface) for the warning. Cut
  each enabled axis in turn: bisect, put plane points exactly on the plane, delete the − side,
  drop faces lying in the plane that face + (they belonged to the removed side), mark the cut
  ring sharp, cap. Tetrahedralize the half, snap boundary points within a tiny distance of a
  plane onto it, recheck that every cell keeps a positive volume, and mirror Z, Y, X.
  *Done when:* a symmetric sphere with Conform and Symmetry X gives exact point, cell and face
  twins, and a soft body falls with it.
- [x] **1.4** Test `tests/python/modeling/modifiers/tetrahedralize_symmetry.py`. Exact twins
  for points, cells and faces, positive volumes, boundary = surface, number of volumes, total
  volume. Cases: sphere X (Conform and Radial), cylinder X+Y, a torus with its axis along X
  (a ring-shaped cap), a body crossing the plane plus a separate +X island, a scaled and rotated
  object, an asymmetric input (warning, still symmetric), hand.L → hand.R on the −X side, and a
  soft body that falls.
  *Done when:* it passes with all `tetrahedralize_*` and `tetrahedral_softbody_*` tests.
- [x] **1.5** Docs. Symmetry in the guide's character setup, and the new file and test in
  `AGENTS.md`.
  *Done when:* committed. Tag `tet-symmetry-p1`.

## Phase 2: built-in Remesh

- [x] **2.1** Remesher entry. An overload of `remesh_uniform_triangles` that takes the sizes,
  the feature angle and the modifier that receives errors. The Remesh modifier calls it through
  the old signature.
  *Done when:* `remesh_uniform.py` passes.
- [x] **2.2** Remesh step. Remesh the closed half (or the whole mesh without Symmetry) at Target
  Size and Minimum Size, converted to object space with the object's average scale. Snap the
  cap back onto its planes, and check that nothing crosses to the − side. Carry point, face and
  corner attributes over from the surface before the remesh by nearest-surface sampling. Show
  Remesh and Minimum Size in the panel.
  *Done when:* Remesh + Symmetry on a sphere and on the torus gives exact twins and even
  triangles, and vertex groups come through.
- [x] **2.3** Cap points start unpainted. With Symmetry, points that are only on a cap end up
  inside once mirrored, but kept values blended from the rim (vertex groups too). Reset their
  point attributes, as for any other inside point.
  *Done when:* no inside point of a painted sphere with Remesh + Symmetry has a weight.
- [x] **2.4** Test and guide. Remesh cases in `tetrahedralize_symmetry.py`, and Remesh in the
  guide. Check the mesh as given for symmetry, not the remesher's repair of an open mesh,
  which isn't symmetric itself.
  *Done when:* committed. Tag `tet-symmetry-p2`.

## Verification

- `ctest -C Release -R "modifier_(remesh_uniform|tetrahedral)"`. Before `cmake .`, run a new
  test directly with `bin/Release/BlendPhys.exe --background --factory-startup --python <test>`.
- By hand: a closed character with Symmetry X shows mirrored inside edges in Wireframe. Applied,
  Weight Paint with X-Mirror paints both sides. A soft body with .L/.R pin groups holds each side
  to its own bone.

## Not in scope

The simulation may drift slightly out of symmetry over many frames, because the solver works
through its constraints in index order. The rest shape is exact.

The Uniform Triangles remesher and Conform give the same result for the same mesh, in one
session or across sessions, so a saved file reopens to the same volume. The UV sphere primitive
numbers its faces differently each time it is added, though. The remesher builds in an order
given by the surface alone, so its triangles repeat, and so does a Conform volume made from them
(Remesh turned on, or a Remesh modifier first). Conform on its own keeps the numbering of its
input: TetGen's result, and on nearly degenerate input whether it succeeds at all, depends on
the order of its points and facets.
