/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include <string>

namespace blender {

struct Depsgraph;
struct Object;

/** One engine session per output view. The editor owns the frame range and the file writer. */
class ViewportCapture {
 public:
  virtual ~ViewportCapture() = default;
  /** Remember evaluated changes on a frame that will not be exported. */
  virtual void skip_frame(Depsgraph &depsgraph) = 0;
  virtual void begin_frame(Depsgraph &depsgraph, Object *camera, const char *viewname) = 0;
  enum class Status { Pending, Ready, Failed };
  virtual Status status(std::string &error) = 0;
  /** Draw the completed scene-linear image in region pixel space. */
  virtual void draw() = 0;
};

}  // namespace blender
