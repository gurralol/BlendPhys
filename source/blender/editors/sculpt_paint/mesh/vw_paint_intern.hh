/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edsculpt
 */

#pragma once

#include "DNA_brush_types.h"
#include "DNA_scene_types.h"

#include "RNA_types.hh"

#include "BKE_paint.hh"

#include "../paint_intern.hh"
#include "sculpt_intern.hh"

namespace blender::ed::sculpt_paint {
/**
 * Weight paint's Volume falloff shape: like Sphere, but it also paints the points that belong
 * to no face (the inside of tetrahedral meshes) and ignores which way points face.
 * Not in #eBrushFalloffShape yet, to avoid a DNA header change; keep in sync with the
 * `falloff_shape` items in `rna_brush.cc` and with `paint_cursor.cc`.
 */
inline constexpr char WPAINT_FALLOFF_SHAPE_VOLUME = 2;
}  // namespace blender::ed::sculpt_paint

namespace blender::ed::sculpt_paint::vwpaint {
bool test_brush_angle_falloff(const Brush &brush, float angle_cos);
bool use_normal(const VPaint &vp);

bool brush_use_accumulate_ex(const Brush &brush, eObjectMode ob_mode);
bool brush_use_accumulate(const VPaint &vp);

void get_brush_alpha_data(const SculptSession &ss,
                          const Paint &paint,
                          const Brush &brush,
                          float *r_brush_size_pressure,
                          float *r_brush_alpha_value,
                          float *r_brush_alpha_pressure);

void init_stroke(
    const wmOperator &op, Main &bmain, Paint &paint, Depsgraph &depsgraph, Object &ob);
StrokeToggleSettings create_toggle_settings(const wmOperator &op, Main &bmain, Paint &paint);

void update_sculpt_normal(const Depsgraph &depsgraph,
                          const Object &ob,
                          const VPaint &vp,
                          const Brush &brush,
                          IndexMask node_mask);

bool mode_toggle_poll_test(bContext *C);

void smooth_brush_toggle_off(Paint *paint, StrokeCache *cache);
void smooth_brush_toggle_on(Main *bmain, Paint *paint, StrokeToggleSettings &toggle_settings);

/** Initialize the stroke cache variants from operator properties. */
void update_cache_variants(Depsgraph &depsgraph,
                           ViewContext &vc,
                           VPaint &vp,
                           PaintMode paint_mode,
                           Object &ob,
                           Base &base,
                           const PaintStroke::StrokeStep &ptr);
/** Initialize the stroke cache invariants from operator properties. */
void update_cache_invariants(VPaint &vp, SculptSession &ss, wmOperator *op, const float mval[2]);
}  // namespace blender::ed::sculpt_paint::vwpaint
