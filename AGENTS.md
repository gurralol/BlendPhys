# BlendPhys modifiers

Paths below are relative to this checkout. Start with the requested modifier in `source/blender/modifiers/intern/` and its matching test in `tests/python/modeling/modifiers/`.

For the unified character physics work, follow `docs/plans/PHYSICS_PLAN.md`: one commit per step, and tick the step's checkbox in the same commit.
For moving the physics world's settings (substeps, cache, frame range, colliders) from the bodies to the scene, follow `docs/plans/WORLD_SETTINGS_PLAN.md` the same way.
For the DLSS denoiser backport and Cycles DLSS viewport playblasts, follow `docs/plans/DLSS_PLAN.md` the same way.
For native stylized texture painting, follow `docs/plans/PAINTING_PLAN.md` the same way. Start in `source/blender/editors/sculpt_paint/` and `tests/python/sculpt_paint/`.
For native sculpting follow `docs/plans/SCULPTING_PLAN.md` on `blendphys`. Build and test in `~/Projects/build_blendphys`.

| Feature | Implementation | Tests or related code |
| --- | --- | --- |
| Remesh (Uniform Triangles) | `MOD_remesh.cc`, `MOD_remesh_uniform.cc` | `remesh_uniform.py` |
| Tetrahedralize | `MOD_tetrahedralize.cc`, `MOD_tetrahedralize.hh`, `MOD_tetrahedralize_conform.cc`, `MOD_tetrahedralize_symmetry.cc` (Symmetry: cut, cap, snap; the mirror itself is `tetrahedralize::mirror_volume` in `MOD_mirror.cc`) | `tetrahedralize_resolution.py`, `tetrahedralize_conform.py`, `tetrahedralize_symmetry.py`, `tetrahedralize_mirror.py` |
| Tetrahedral Soft Body | Adapter: `MOD_tetrahedral_softbody.cc`, `MOD_tetrahedral_collision.cc`. Solver core (plain C++, no DNA): `source/blender/simulation/SIM_xpbd_world.hh` (world, bodies, constraint sets, replay), `SIM_xpbd_contact.hh`, and `intern/xpbd_world.cc`, `xpbd_tetrahedral.cc`, `xpbd_contact.cc` | `tetrahedral_softbody_*.py` |
| Deform Points | `MOD_deform_points.cc` | Bind and unbind operators live in `source/blender/editors/object/object_modifier.cc`. |

Search these files directly by path so new, untracked implementations are included. Read the functions or diff hunks relevant to the task. Expand to another subsystem when a symbol, integration change, or failing test leads there.

For settings, look up the modifier by name in `source/blender/makesdna/DNA_modifier_types.h` and `source/blender/makesrna/intern/rna_modifier.cc`. The Physics panel and Add Modifier menu live in `scripts/startup/bl_ui/properties_physics_common.py` and `properties_data_modifier.py`, respectively.

Keep routine searches out of `lib/`, `extern/`, assets, and build output. For TetGen issues, start at the call site in `MOD_tetrahedralize_conform.cc` before following it into `extern/tetgen/`. For builds and tests, capture the relevant failure and a short result summary.
