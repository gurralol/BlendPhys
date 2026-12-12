/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include "BKE_tetrahedralize_diagnostics.hh"
#include "DNA_modifier_types.h"

#include "overlay_base.hh"

namespace blender::draw::overlay {

class TetrahedralizeIssues : Overlay {
  PassSimple pass_ = {"Tetrahedralize Issues"};
  LinePrimitiveBuf lines_ = {SelectionType::DISABLED};
  PointPrimitiveBuf points_ = {SelectionType::DISABLED};

 public:
  void begin_sync(Resources &res, const State &state) final
  {
    enabled_ = state.is_space_v3d() && !state.hide_overlays && !res.is_selection() &&
               !state.is_depth_only_drawing;
    lines_.clear();
    points_.clear();
  }

  void object_sync(Manager & /*manager*/,
                   const ObjectRef &ob_ref,
                   Resources & /*res*/,
                   const State & /*state*/) final
  {
    if (!enabled_) {
      return;
    }
    const Object &object = *ob_ref.object;
    for (const ModifierData &md : object.modifiers) {
      if (md.type != eModifierType_Tetrahedralize || !(md.mode & eModifierMode_Realtime) ||
          !md.runtime)
      {
        continue;
      }
      const auto &issues = *static_cast<const tetrahedralize::MeshIssues *>(md.runtime);
      const auto &data = reinterpret_cast<const TetrahedralizeModifierData &>(md);
      if (issues.cell_count ? !data.show_poor_cells :
                              (!md.error || !(data.flag & MOD_TETRAHEDRALIZE_SHOW_ISSUES)))
      {
        continue;
      }
      const float4x4 &transform = object.object_to_world();
      for (const auto &line : issues.lines) {
        lines_.append(math::transform_point(transform, line[0]),
                      math::transform_point(transform, line[1]),
                      float4(1.0f, 0.06f, 0.01f, 1.0f));
      }
      for (const float3 &point : issues.points) {
        points_.append(math::transform_point(transform, point), float4(1.0f, 0.5f, 0.02f, 1.0f));
      }
    }
  }

  void end_sync(Resources &res, const State &state) final
  {
    if (!enabled_) {
      return;
    }
    pass_.init();
    pass_.state_set(DRW_STATE_WRITE_COLOR | DRW_STATE_DEPTH_ALWAYS, state.clipping_plane_count);
    pass_.bind_ubo(OVERLAY_GLOBALS_SLOT, &res.globals_buf);
    pass_.bind_ubo(DRW_CLIPPING_UBO_SLOT, &res.clip_planes_buf);
    auto &lines = pass_.sub("Edges");
    lines.shader_set(res.shaders->extra_wire.get());
    lines_.end_sync(lines);
    auto &points = pass_.sub("Locations");
    points.shader_set(res.shaders->extra_loose_points.get());
    points_.end_sync(points);
  }

  void draw_line(Framebuffer &framebuffer, Manager &manager, View &view) final
  {
    if (enabled_) {
      GPU_framebuffer_bind(framebuffer);
      manager.submit(pass_, view);
    }
  }
};

}  // namespace blender::draw::overlay
