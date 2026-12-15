/* SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once
#include "BLI_math_vector_types.hh"
#include "BLI_span.hh"

namespace blender {
struct Brush;
namespace ed::sculpt_paint {
struct StrokeCache;
namespace brushes::clay {
void preview_section(const Brush &brush,
                     const StrokeCache &cache,
                     const float3 &side,
                     MutableSpan<float3> points,
                     MutableSpan<float> influence);
}
}
}
