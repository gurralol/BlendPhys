/* SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once
#include "BKE_multires.hh"

namespace blender {
struct ReportList;
struct bContext;
namespace ui {
struct Layout;
}
namespace ed::sculpt_paint {
void ui_template_sculpt_layer_influence(bContext &C, ui::Layout &layout, int layer);
bool protect_sculpt_layers(const Object &object, ReportList *reports);
bool subdivide_sculpt_layers(Scene &scene, Object &ob, MultiresModifierData &modifier,
                             MultiresSubdivideModeType mode, ReportList *reports);
}
}
