/* SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include "BLI_math_color_c.hh"
#include "BLI_math_vector.hh"
#include "DNA_brush_types.h"
#include "IMB_colormanagement.hh"
#include "IMB_imbuf_types.hh"

namespace blender {

/* A stroke-local load of straight scene-linear pigment. Sample before workers start.
 * Transparent samples contribute proportionally and never supply hidden RGB. */
struct PaintPickup {
  float3 reservoir = float3(0);
  float3 pigment = float3(0);
  bool loaded = false;
  float amount = 0;

  static float4 linear(const uchar *pixel, const ImBuf &image)
  {
    float4 color;
    rgba_uchar_to_float(color, pixel);
    if (image.byte_buffer.colorspace) {
      IMB_colormanagement_colorspace_to_scene_linear_v3(color, image.byte_buffer.colorspace);
    }
    straight_to_premul_v4(color);
    return color;
  }

  template<typename Sample>
  void update(const Brush &brush, float radius, const float3 &color, Sample sample)
  {
    amount = 0;
    if (!brush.texture_paint_settings.use_deposition) {
      return;
    }
    /* Dry pigment replaces part of the wet load without changing subsequent pickup. */
    const float dry = brush.flow;
    if (brush.wet_mix <= 0 || dry >= 1) {
      amount = dry;
      pigment = color;
      return;
    }
    const float step = std::max(1.0f, radius * brush.wet_paint_radius_factor * 0.7f);
    float4 sum(0);
    for (int y = -1; y <= 1; y++) {
      for (int x = -1; x <= 1; x++) {
        sum += sample(float2(x, y) * step);
      }
    }
    if (sum.w > 1e-6f) {
      const float3 fresh = sum.xyz() / sum.w;
      reservoir = loaded ? math::interpolate(fresh, reservoir, brush.wet_persistence) : fresh;
      loaded = true;
    }
    const float wet = loaded ? brush.wet_mix * (1.0f - dry) : 0.0f;
    amount = wet + dry;
    if (amount > 0) {
      pigment = (reservoir * wet + color * dry) / amount;
    }
  }

  void apply(float *pixel) const
  {
    if (amount > 0) {
      copy_v3_v3(pixel, math::interpolate(float3(pixel), pigment * pixel[3], amount));
    }
  }

  void apply(uchar *pixel, const ImBuf &image) const
  {
    if (amount > 0 && pixel[3]) {
      float4 color = linear(pixel, image);
      float3 rgb = math::interpolate(color.xyz() / color.w, pigment, amount);
      if (image.byte_buffer.colorspace) {
        IMB_colormanagement_scene_linear_to_colorspace_v3(rgb, image.byte_buffer.colorspace);
      }
      rgb_float_to_uchar(pixel, rgb);
    }
  }
};

}  // namespace blender
