/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include "DNA_customdata_types.h"

namespace blender {

struct Depsgraph;
struct ModifierData;
struct Object;
struct Scene;

/** First active simulation modifier in the graph's evaluation mode. */
ModifierData *BKE_modifier_physics_cut(const Scene &scene, Object &object, int mode);
void BKE_modifier_eval_physics_input(Depsgraph *graph, Scene *scene, Object *object);

namespace bke {
void mesh_physics_input(Depsgraph &graph,
                        const Scene &scene,
                        Object &object,
                        ModifierData &cut,
                        CustomData_MeshMasks mask);
}  // namespace bke
void BKE_curves_physics_input(Depsgraph *graph, Scene *scene, Object *object, ModifierData *cut);

}  // namespace blender
