/* SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include <algorithm>

#include "BLI_noise.hh"

namespace blender::imbuf {

/** Per-dab values in [0, 1]. Both image painters store stroke coverage in 16-bit undo tiles.
 * Work in those units so a pressure drop never takes away paint already deposited. */
struct PaintDeposition {
  float flow;
  float opacity;
  bool build_up;
  bool enabled;
  float grain_strength;
  float grain_frequency;
  int grain_mapping;

  float grain(const float3 &point) const
  {
    const float value = noise::perlin_signed(point * grain_frequency + float3(0.37f, 0.53f, 0.19f));
    return 1.0f - grain_strength * std::clamp(0.5f + value, 0.0f, 1.0f);
  }

  float coverage(const unsigned short previous, const float mask) const
  {
    const float limit = opacity * 65535.0f;
    const float amount = std::clamp(mask * flow, 0.0f, 1.0f);
    const float next = build_up ? previous + (limit - previous) * amount : limit * amount;
    return std::max(float(previous), next);
  }
};

}  // namespace blender::imbuf
