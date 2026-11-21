/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include <array>
#include <optional>

#include "BLI_string_ref.hh"
#include "BLI_vector.hh"

namespace blender {
struct Mesh;
}

namespace blender::tetrahedralize {

/* Each boundary triangle points to its center. At higher resolutions, each vertex on a
 * shell also points to the corresponding vertex one shell inward. */
inline constexpr StringRef center_attribute = ".blendphys_tet_center";
inline constexpr StringRef inner_attribute = ".blendphys_tet_inner";

using Cell = std::array<int, 4>;
inline constexpr int max_cells = 1000000;
/* Mesh has no cell domain. Store the cell table as pairs of vertex indices in edge-domain
 * attributes. All six edges of every cell are present, and unused rows have index -1. */
inline constexpr StringRef cell_ab_attribute = ".blendphys_tet_ab";
inline constexpr StringRef cell_cd_attribute = ".blendphys_tet_cd";
std::optional<Vector<Cell>> read_cells(const Mesh &mesh);

bool is_connectivity_attribute(StringRef name);
/** Append the source cells in the destination vertex numbering. */
bool append_cells(const Mesh &src, int vertex_offset, bool flip_winding, Vector<Cell> &dst);
void write_cells(Mesh &mesh, Span<Cell> cells);

}  // namespace blender::tetrahedralize
