/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

namespace blender {

struct Mesh;
struct ModifierData;
struct ModifierEvalContext;
struct Object;
struct RemeshModifierData;

Mesh *remesh_uniform_triangles(const Mesh &mesh,
                               RemeshModifierData &settings,
                               const ModifierEvalContext &ctx);

struct UniformRemeshOptions {
  bool fill_holes;
  bool preserve_features;
};

/**
 * Rebuild a surface from even triangles of about \a base_size (object space), down to
 * \a min_size on thin parts, keeping edges sharper than \a feature_angle. Errors and warnings go
 * to \a report, and name the base size as \a size_name. Returns null on failure.
 */
Mesh *remesh_uniform_triangles(const Mesh &mesh,
                               float base_size,
                               float min_size,
                               float feature_angle,
                               Object *ob,
                               ModifierData &report,
                               const char *size_name,
                               UniformRemeshOptions options);

}  // namespace blender
