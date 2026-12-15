/* SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include <cmath>

#include "BKE_brush.hh"
#include "BKE_colortools.hh"
#include "BLI_hash_c.hh"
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

/** Share each seeded sample across all projection views and UDIM tiles. */
struct PaintColorVariation {
  int seed = 0;
  int sample = 0;

  void advance(const Paint *paint, const Brush *brush, std::optional<float3> &values)
  {
    if (!values || !paint_deposition_enabled(*brush)) {
      return;
    }
    const auto settings = BKE_brush_color_jitter_get_settings(paint, brush);
    if (!settings) {
      return;
    }
    auto value = [&](const int flag, const int channel) {
      return BLI_hash_int_3d_to_float(seed, settings->flag & flag ? 0 : sample, channel);
    };
    values = float3(value(BRUSH_COLOR_JITTER_USE_HUE_AT_STROKE, 11),
                    value(BRUSH_COLOR_JITTER_USE_SAT_AT_STROKE, 12),
                    value(BRUSH_COLOR_JITTER_USE_VAL_AT_STROKE, 13));
    sample++;
  }
};

inline imbuf::PaintDeposition paint_deposition_get(const Brush &brush,
                                                     const float pressure,
                                                     const float step_distance,
                                                     const float radius,
                                                     const float flow_factor)
{
  const BrushTexturePaintSettings &settings = brush.texture_paint_settings;
  if (brush.image_brush_type == IMAGE_PAINT_BRUSH_TYPE_SMEAR && settings.grain_strength > 0) {
    /* Smear modulates pickup directly, without accumulating draw coverage. */
    imbuf::PaintDeposition dab{};
    dab.grain_strength = settings.grain_strength;
    dab.grain_mapping = settings.grain_mapping;
    dab.grain_frequency = (settings.grain_mapping == 2 ? 512.0f : 1.0f) /
                          (1.0f + 31.0f * settings.grain_scale);
    return dab;
  }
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
  /* Canvas cells range from one to 32 pixels. Object cells use local mesh units. */
  const float cell = 1.0f + 31.0f * settings.grain_scale;
  const float frequency = settings.grain_mapping == 2 ? 512.0f / cell : 1.0f / cell;
  return {flow,
          opacity,
          bool(settings.use_build_up),
          true,
          settings.grain_strength,
          frequency,
          settings.grain_mapping};
}

}  // namespace blender
