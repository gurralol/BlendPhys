/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include <memory>

namespace blender {
struct Depsgraph;
struct Object;

namespace ed::sculpt_paint {

/** Extend a mesh brush stroke's boundary displacements through an applied tetrahedral volume. */
class TetrahedralSculptDeform {
  struct System;
  std::unique_ptr<System> system_;

 public:
  TetrahedralSculptDeform();
  ~TetrahedralSculptDeform();
  void begin(const Depsgraph &depsgraph, const Object &object);
  void update(const Depsgraph &depsgraph, Object &object);
  void restore(const Depsgraph &depsgraph, Object &object);
};

}  // namespace ed::sculpt_paint
}  // namespace blender
