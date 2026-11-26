/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/** \file
 * \ingroup modifiers
 *
 * Feeds Blender data to the XPBD contact solver: the body's collision faces from its mesh,
 * and the surfaces of Collision objects.
 */

#include "SIM_xpbd_contact.hh"

namespace blender {
struct Mesh;
struct ModifierEvalContext;
struct TetrahedralSoftbodyModifierData;
}  // namespace blender

namespace blender::tetrahedral_collision {

/** The body's collision faces, plus its strand edges as triangles with two equal corners. */
xpbd::contact::Surface surface_from_mesh(const Mesh &mesh,
                                         const TetrahedralSoftbodyModifierData &data,
                                         Span<int2> strands);

/** Sample the Collision objects. A collider that did not change keeps its sample in \a known. */
xpbd::contact::Colliders sample_colliders(const ModifierEvalContext &ctx,
                                          const TetrahedralSoftbodyModifierData &data,
                                          double meters_per_unit,
                                          const xpbd::contact::Colliders &known);

}  // namespace blender::tetrahedral_collision
