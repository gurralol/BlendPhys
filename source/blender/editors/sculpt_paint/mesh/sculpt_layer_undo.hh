/* SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once

#include <memory>

namespace blender {
struct Object;
struct Scene;
struct bContext;
struct wmOperator;
namespace ed::sculpt_paint::undo {

/* Independent of the tree and its node indices. A stack edit can rebuild
 * the tree, including when switching between Multires levels. */
struct LayerChange {
  virtual ~LayerChange() = default;
  virtual void swap_state(bContext *C, Object &object) = 0;
  size_t bytes = 0;
};

void push_layer_change(const Scene &scene,
                       Object &ob,
                       const wmOperator *op,
                       std::unique_ptr<LayerChange> change);

}  // namespace ed::sculpt_paint::undo
}  // namespace blender
