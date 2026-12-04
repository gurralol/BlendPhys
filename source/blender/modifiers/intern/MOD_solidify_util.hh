/* SPDX-FileCopyrightText: 2023 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup modifiers
 */

#pragma once

#include "BLI_span.hh"

namespace blender {

struct Mesh;
struct ModifierData;
struct ModifierEvalContext;

/** Limit the computed offset on closed inputs. Takes ownership of the evaluated result. */
Mesh *solidify_limit_intersections(ModifierData *md,
                                   const ModifierEvalContext &ctx,
                                   Mesh &source,
                                   Mesh *result,
                                   Span<int> source_verts,
                                   Span<int> source_faces);

/* MOD_solidify_extrude.cc */

Mesh *MOD_solidify_extrude_modifyMesh(ModifierData *md,
                                      const ModifierEvalContext *ctx,
                                      Mesh *mesh);

/* MOD_solidify_nonmanifold.cc */

Mesh *MOD_solidify_nonmanifold_modifyMesh(ModifierData *md,
                                          const ModifierEvalContext *ctx,
                                          Mesh *mesh);

}  // namespace blender
