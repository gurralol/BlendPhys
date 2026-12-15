/* SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once
#include "BKE_multires.hh"

namespace blender {
struct ReportList;
namespace ed::sculpt_paint {
bool protect_sculpt_layers(const Object &object, ReportList *reports);
bool subdivide_sculpt_layers(Scene &scene, Object &ob, MultiresModifierData &modifier,
                             MultiresSubdivideModeType mode, ReportList *reports);
}
}
