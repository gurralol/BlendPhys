/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

namespace blender {

struct Mesh;
struct ModifierEvalContext;
struct RemeshModifierData;

Mesh *remesh_uniform_triangles(const Mesh &mesh,
                               RemeshModifierData &settings,
                               const ModifierEvalContext &ctx);

}  // namespace blender
