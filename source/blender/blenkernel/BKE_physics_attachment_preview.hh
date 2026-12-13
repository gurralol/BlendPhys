/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include <array>

#include "BLI_math_vector_types.hh"
#include "BLI_span.hh"

namespace blender {
struct Object;
struct Scene;

namespace physics_world {

struct DiagnosticLine {
  float3 a, b;
  float4 color;
};
Span<DiagnosticLine> diagnostic_lines(const Scene &scene, const Object &object);

/** Accepted links at the published physics frame, in world-space scene units. */
Span<std::array<float3, 2>> attachment_links(const Scene &scene,
                                            const Object &object,
                                            int attachment_index);

}  // namespace physics_world
}  // namespace blender
