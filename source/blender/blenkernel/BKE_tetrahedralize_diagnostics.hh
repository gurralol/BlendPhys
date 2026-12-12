/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include <array>

#include "BLI_math_vector_types.hh"
#include "BLI_vector.hh"

namespace blender::tetrahedralize {

/** Object-local snapshots of rejected geometry, owned by the evaluated modifier. */
struct MeshIssues {
  int cell_count = 0;
  int poor_count = 0;
  double min_quality = 0;
  double median_quality = 0;
  double min_dihedral = 0;
  Vector<float3> points;
  Vector<std::array<float3, 2>> lines;

  void add_face(const Span<float3> positions, const Span<int> verts)
  {
    for (const int i : verts.index_range()) {
      lines.append({positions[verts[i]], positions[verts[(i + 1) % verts.size()]]});
    }
  }

  void add_cell(const Span<float3> positions, const Span<int> cell)
  {
    double3 center(0.0);
    for (int i = 0; i < 4; i++) {
      center += double3(positions[cell[i]]);
      for (int j = 0; j < i; j++) {
        lines.append({positions[cell[i]], positions[cell[j]]});
      }
    }
    points.append(float3(center / 4.0));
  }
};

}  // namespace blender::tetrahedralize
