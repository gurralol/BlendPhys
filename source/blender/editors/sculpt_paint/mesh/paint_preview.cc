/* SPDX-License-Identifier: GPL-2.0-or-later */

#include "paint_preview.hh"

#include <algorithm>
#include <cmath>

#include "MEM_guardedalloc.h"

#include "BLI_hash_mm2a.hh"
#include "BLI_math_vector.hh"
#include "BLI_set.hh"
#include "DNA_texture_types.h"
#include "BLI_vector.hh"

#include "DNA_brush_types.h"
#include "DNA_scene_types.h"

#include "BKE_context.hh"
#include "BKE_image.hh"
#include "BKE_paint.hh"
#include "BKE_paint_types.hh"
#include "BKE_screen.hh"

#include "BIF_glutil.hh"
#include "ED_screen.hh"
#include "ED_space_api.hh"

#include "IMB_imbuf.hh"
#include "IMB_imbuf_types.hh"
#include "WM_api.hh"
#include "WM_types.hh"

#include "paint_deposition.hh"

namespace blender {
namespace {

constexpr int width = 320;
constexpr int height = 144;

struct Point {
  float2 xy;
  float pressure;
};

static Set<ARegion *> open_previews;

struct Canvas {
  wmTimer *timer = nullptr;
  std::optional<uint32_t> signature;
  ImBuf *image = IMB_allocImBuf(width, height, ImBufFlags::FloatData);
  ARegion *region = nullptr;
  ARegionType *type = nullptr;
  void *handle = nullptr;
  Vector<Point> points;
  bool drawing = false;

  void append(const Point &point)
  {
    /* Bound both replay cost and memory for a long drag. */
    constexpr int limit = 2048;
    if (points.size() >= limit) {
      return;
    }
    const Point start = points.is_empty() ? point : points.last();
    const int steps = std::max(1, int(std::ceil(math::distance(start.xy, point.xy))));
    for (int i = 1; i <= steps && points.size() < limit; i++) {
      const float t = float(i) / steps;
      points.append({math::interpolate(start.xy, point.xy, t),
                     math::interpolate(start.pressure, point.pressure, t)});
    }
    signature.reset();
  }

  ~Canvas()
  {
    if (handle) {
      ED_region_draw_cb_exit(type, handle);
    }
    open_previews.remove(region);
    IMB_freeImBuf(image);
  }

  void standard_stroke()
  {
    points.clear();
    for (int i = 0; i <= 160; i++) {
      const float t = i / 160.0f;
      points.append({float2(28 + 264 * t, 72 - 30 * std::sin(t * float(2 * M_PI))),
                     0.15f + 0.85f * std::sin(t * float(M_PI))});
    }
  }

  void update(const Paint &source, Brush &brush)
  {
    uint32_t key = 0;
    auto add = [&](const auto &value) {
      key = BLI_hash_mm2(reinterpret_cast<const uchar *>(&value), sizeof(value), key);
    };
    add(brush.id.session_uid);
    add(brush.texture_paint_settings);
    add(brush.mask_mtex);
    if (brush.mask_mtex.tex) {
      add(brush.mask_mtex.tex->ima);
    }
    add(brush.flag);
    add(brush.spacing);
    add(brush.stroke_method);
    add(brush.curve_distance_falloff_preset);
    for (const CurveMapping *curve :
         {brush.curve_distance_falloff, brush.curve_size, brush.curve_strength})
    {
      if (curve) {
        add(curve->changed_timestamp);
      }
    }
    add(BKE_brush_radius_get(&source, &brush));
    add(BKE_brush_alpha_get(&source, &brush));
    const float3 color = BKE_brush_color_get(&source, &brush);
    add(color);
    if (signature == key) {
      return;
    }
    signature = key;
    ED_region_tag_redraw(region);
    /* Never borrow the active canvas, its stroke state or its undo tiles. */
    Paint scratch{};
    bke::PaintRuntime runtime;
    scratch.runtime = &runtime;
    bke::brush::common_pressure_curves_init(brush);
    ImagePool *pool = BKE_image_pool_new();
    const float radius = std::clamp(BKE_brush_radius_get(&source, &brush), 1.0f, 42.0f);
    runtime.start_pixel_radius = radius;
    const float3 pigment = BKE_brush_color_get(&source, &brush);
    const float3 paper = math::length(pigment) > 0.8f ? float3(0.06f) : float3(0.85f);
    auto *pixels = reinterpret_cast<float4 *>(image->float_data_for_write());
    std::fill_n(pixels, width * height, float4(paper, 1));
    Vector<ushort> coverage(width * height, 0);
    float2 previous(0);
    int index = 0;
    for (const Point &point : points) {
      const float2 delta = point.xy - previous;
      const float travel = index ? math::length(delta) : 0.0f;
      const float size = BKE_brush_use_size_pressure(&brush) ?
                             BKE_curvemapping_evaluateF(brush.curve_size, 0, point.pressure) :
                             1.0f;
      const float r = std::max(0.5f, radius * size);
      if (index && travel < std::max(1.0f, r * brush.spacing / 50.0f)) {
        continue;
      }
      runtime.pixel_radius = r;
      runtime.size_pressure_value = size;
      runtime.mask_tex_mouse = point.xy;
      const MTex &tip = brush.mask_mtex;
      if (tip.brush_angle_mode & MTEX_ANGLE_RAKE) {
        runtime.brush_rotation_sec = (index ? std::atan2(delta.y, delta.x) : 0.0f) + float(M_PI_2);
      }
      if (tip.brush_angle_mode & MTEX_ANGLE_RANDOM) {
        runtime.brush_rotation_sec = (BLI_hash_int_3d_to_float(42, index, 5) - 0.5f) * tip.random_angle;
      }
      imbuf::PaintDeposition dab = paint_deposition_get(brush, point.pressure, travel, r, 1.0f);
      if (!dab.enabled) {
        const float pressure = BKE_brush_use_alpha_pressure(&brush) ?
                                   BKE_curvemapping_evaluateF(brush.curve_strength, 0, point.pressure) :
                                   1.0f;
        dab.flow = BKE_brush_alpha_get(&source, &brush) * pressure;
        dab.opacity = 1.0f;
        dab.build_up = brush.flag & BRUSH_ACCUMULATE;
      }
      for (int y = std::max(0, int(point.xy.y - r)); y < std::min(height, int(point.xy.y + r + 1)); y++) {
        for (int x = std::max(0, int(point.xy.x - r)); x < std::min(width, int(point.xy.x + r + 1)); x++) {
          const float2 xy(x, y);
          const float d = math::distance(point.xy, xy);
          if (d > r) {
            continue;
          }
          float mask = BKE_brush_curve_strength_clamped(&brush, d, r);
          mask *= BKE_brush_sample_masktex(&scratch, &brush, xy, 0, pool);
          if (dab.grain_strength > 0) {
            const float2 uv = dab.grain_mapping ? xy : xy - point.xy;
            mask *= dab.grain(float3(uv.x, uv.y, 0.0f));
          }
          const int offset = y * width + x;
          ushort &value = coverage[offset];
          value = ushort(dab.coverage(value, mask));
          pixels[offset] = float4(math::interpolate(paper, pigment, value / 65535.0f), 1);
        }
      }
      previous = point.xy;
      index++;
    }
    BKE_image_pool_free(pool);
  }
};

static Brush *preview_brush(bContext *C)
{
  if (!ELEM(BKE_paintmode_get_active_from_context(C), PaintMode::Texture2D, PaintMode::Texture3D)) {
    return nullptr;
  }
  Paint *paint = BKE_paint_get_active_from_context(C);
  Brush *brush = paint ? BKE_paint_brush(paint) : nullptr;
  return brush && brush->image_brush_type == IMAGE_PAINT_BRUSH_TYPE_DRAW &&
                 !brush->mtex.tex && !(brush->flag & BRUSH_USE_GRADIENT) &&
                 !(brush->mask_mtex.tex && brush->mask_mtex.tex->nodetree) ?
             brush :
             nullptr;
}

static void draw_preview(const bContext *C, ARegion *region, void *arg)
{
  const auto &canvas = *static_cast<Canvas *>(arg);
  if (region == canvas.region) {
    ED_draw_imbuf_ctx(C, canvas.image, 16, 16, true, 1, 1);
  }
}

static void close_preview(bContext *C, wmOperator *op)
{
  auto *canvas = static_cast<Canvas *>(op->customdata);
  WM_event_timer_remove(CTX_wm_manager(C), CTX_wm_window(C), canvas->timer);
  MEM_delete(canvas);
  op->customdata = nullptr;
  if (ARegion *region = CTX_wm_region(C)) {
    ED_region_tag_redraw(region);
  }
}

static wmOperatorStatus modal(bContext *C, wmOperator *op, const wmEvent *event)
{
  auto *canvas = static_cast<Canvas *>(op->customdata);
  Brush *brush = preview_brush(C);
  if (event->type == EVT_ESCKEY || !brush || CTX_wm_region(C) != canvas->region) {
    close_preview(C, op);
    return OPERATOR_FINISHED;
  }
  if (event->type == TIMER && event->customdata == canvas->timer) {
    canvas->update(*BKE_paint_get_active_from_context(C), *brush);
    return OPERATOR_RUNNING_MODAL;
  }
  const float2 xy = float2(event->mval) - float2(16);
  const bool inside = xy.x >= 0 && xy.x < width && xy.y >= 0 && xy.y < height;
  if (inside && event->val == KM_PRESS && ELEM(event->type, EVT_CKEY, EVT_RKEY)) {
    canvas->points.clear();
    if (event->type == EVT_RKEY) {
      canvas->standard_stroke();
    }
    canvas->signature.reset();
    return OPERATOR_RUNNING_MODAL;
  }
  if (inside && event->type == LEFTMOUSE && event->val == KM_PRESS) {
    canvas->drawing = true;
    canvas->points.clear();
  }
  if (canvas->drawing && ELEM(event->type, LEFTMOUSE, MOUSEMOVE, INBETWEEN_MOUSEMOVE)) {
    if (event->type == LEFTMOUSE && event->val == KM_RELEASE) {
      canvas->drawing = false;
    }
    else if (inside) {
      const float pressure = WM_event_is_tablet(event) ?
                                 WM_event_tablet_data(event, nullptr, nullptr) :
                                 1.0f;
      canvas->append({xy, pressure});
    }
    return OPERATOR_RUNNING_MODAL;
  }
  return OPERATOR_PASS_THROUGH;
}

static wmOperatorStatus invoke(bContext *C, wmOperator *op, const wmEvent * /*event*/)
{
  ARegion *region = CTX_wm_region(C);
  Brush *brush = preview_brush(C);
  if (!region || !brush || region->regiontype != RGN_TYPE_WINDOW) {
    return OPERATOR_CANCELLED;
  }
  if (!open_previews.add(region)) {
    return OPERATOR_CANCELLED;
  }
  Canvas *canvas = MEM_new<Canvas>(__func__);
  canvas->region = region;
  canvas->type = region->runtime->type;
  canvas->standard_stroke();
  canvas->timer = WM_event_timer_add(CTX_wm_manager(C), CTX_wm_window(C), TIMER, 1.0 / 30);
  canvas->update(*BKE_paint_get_active_from_context(C), *brush);
  op->customdata = canvas;
  canvas->handle = ED_region_draw_cb_activate(
      canvas->type, draw_preview, canvas, REGION_DRAW_POST_PIXEL);
  ED_region_tag_redraw(region);
  WM_event_add_modal_handler(C, op);
  return OPERATOR_RUNNING_MODAL;
}

}  // namespace

void PAINT_OT_texture_brush_preview(wmOperatorType *ot)
{
  ot->name = "Preview Brush";
  ot->idname = "PAINT_OT_texture_brush_preview";
  ot->description = "Drag to preview a stroke. Hover and press C to clear or R to restore. Esc closes";
  ot->invoke = invoke;
  ot->modal = modal;
  ot->cancel = close_preview;
  ot->poll = [](bContext *C) { return preview_brush(C) != nullptr; };
}

}  // namespace blender
