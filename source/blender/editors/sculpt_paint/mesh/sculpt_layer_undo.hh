/* SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once

#include <memory>

namespace blender {
struct Object;
struct Scene;
struct bContext;
struct wmOperator;
struct wmOperatorType;
namespace ed::sculpt_paint {
void SCULPT_OT_replay_form(wmOperatorType *ot);
namespace undo {

/* Independent of the tree and its node indices. A stack edit can rebuild
 * the tree, including when switching between Multires levels. */
void apply_paint_coverage(Object &ob, float radius);
struct Recording;
std::shared_ptr<const Recording> active_recording();
void attach_recording(std::shared_ptr<const Recording> recording, size_t bytes);

struct LayerChange {
  virtual ~LayerChange() = default;
  virtual void swap_state(bContext *C, Object &object) = 0;
  size_t bytes = 0;
};

void push_layer_change(const Scene &scene,
                       Object &ob,
                       const wmOperator *op,
                       std::unique_ptr<LayerChange> change);

}  // namespace undo
}  // namespace ed::sculpt_paint
}  // namespace blender
