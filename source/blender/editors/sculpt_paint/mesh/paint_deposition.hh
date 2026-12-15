/* SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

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

inline imbuf::PaintDeposition paint_deposition_get(const Brush &brush, const float pressure)
{
  const BrushTexturePaintSettings &settings = brush.texture_paint_settings;
  if (!paint_deposition_enabled(brush)) {
    return {};
  }
  float flow = settings.flow;
  if (settings.use_flow_pressure) {
    flow *= std::clamp(BKE_curvemapping_evaluateF(brush.curve_strength, 0, pressure), 0.0f, 1.0f);
  }
  const float opacity = settings.opacity * (settings.use_opacity_pressure ? pressure : 1.0f);
  return {flow, opacity, bool(settings.use_build_up), true};
}

}  // namespace blender
