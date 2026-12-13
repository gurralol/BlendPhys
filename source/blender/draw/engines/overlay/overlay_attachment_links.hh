/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include "BKE_physics_attachment_preview.hh"
#include "DEG_depsgraph_query.hh"
#include "DNA_modifier_types.h"

#include "overlay_base.hh"

namespace blender::draw::overlay {

class AttachmentLinks : Overlay {
  PassSimple pass_ = {"Attachment Links"};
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
                   const State &state) final
  {
    if (!enabled_ || is_from_dupli_or_set(ob_ref)) {
      return;
    }
    const Object &object = *ob_ref.object;
    for (const auto &line : physics_world::diagnostic_lines(*state.scene, object)) {
      lines_.append(line.a, line.b, line.color);
      points_.append(line.a, line.color);
    }
    /* The checkbox only requests a redraw. Read it directly from the editable modifier. */
    const Object *original = DEG_get_original(&object);
    for (const ModifierData &md : original->modifiers) {
      if (!ELEM(md.type,
                eModifierType_TetrahedralSoftbody,
                eModifierType_Cloth,
                eModifierType_Strand))
      {
        continue;
      }
      /* Only the first body modifier on an object participates in its physics world. */
      if (md.type != eModifierType_TetrahedralSoftbody || !(md.mode & eModifierMode_Realtime)) {
        return;
      }
      const auto &body = reinterpret_cast<const TetrahedralSoftbodyModifierData &>(md);
      for (const auto [index, attachment] : body.attachments.enumerate()) {
        if (!attachment.show_links) {
          continue;
        }
        const float4 color(0.1f, 0.85f, 1.0f, 1.0f);
        const auto links = physics_world::attachment_links(*state.scene, object, index);
        for (const auto &line : links) {
          lines_.append(line[0], line[1], color);
          points_.append(line[1], color);
        }
      }
      return;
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
