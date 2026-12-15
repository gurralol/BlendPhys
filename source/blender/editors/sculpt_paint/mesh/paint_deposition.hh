/* SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include <cmath>

#include "BKE_colortools.hh"
#include "DNA_brush_types.h"
#include "IMB_paint_deposition.hh"

namespace blender {

/** Only constant-color draw brushes can reuse one coverage value per pixel. A mask texture
 * modulates coverage and remains supported. Variable-color stamps need their own color buffer. */
inline bool paint_deposition_enabled(const Brush &brush)
{
  return brush.texture_paint_settings.use_deposition &&
         brush.image_brush_type == IMAGE_PAINT_BRUSH_TYPE_DRAW && !brush.mtex.tex &&
         !(brush.flag & BRUSH_USE_GRADIENT);
}

inline imbuf::PaintDeposition paint_deposition_get(const Brush &brush,
                                                     const float pressure,
                                                     const float step_distance,
                                                     const float radius,
                                                     const float flow_factor)
{
  const BrushTexturePaintSettings &settings = brush.texture_paint_settings;
  if (!paint_deposition_enabled(brush)) {
    return {};
  }
  float flow = settings.flow * flow_factor;
  if (settings.use_flow_pressure) {
    flow *= std::clamp(BKE_curvemapping_evaluateF(brush.curve_strength, 0, pressure), 0.0f, 1.0f);
  }
  if (settings.use_spacing_compensation && settings.use_build_up && step_distance > 0.0f &&
      brush.stroke_method == BRUSH_STROKE_SPACE && flow < 1.0f)
  {
    /* The reference dab spacing is 10% of diameter. Use the actual path length between
     * samples to account for varying spacing, pressure and zoom. Keep clicks full strength. */
    const float steps = step_distance / std::max(0.2f * radius, 1.0f);
    flow = -std::expm1(steps * std::log1p(-flow));
  }
  const float opacity = settings.opacity * (settings.use_opacity_pressure ? pressure : 1.0f);
  return {flow, opacity, bool(settings.use_build_up), true};
}

}  // namespace blender
