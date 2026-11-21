/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include <algorithm>

#include "BLI_ordered_edge.hh"
#include "BLI_set.hh"

#include "BKE_attribute.hh"
#include "BKE_mesh.hh"

#include "GEO_mesh_tetrahedra.hh"

namespace blender::tetrahedralize {

bool is_connectivity_attribute(const StringRef name)
{
  return ELEM(name, cell_ab_attribute, cell_cd_attribute, center_attribute, inner_attribute);
}

/* Before Join remapped cell indices, each applied Conform cage kept a separate run of
 * rows followed by unused rows. Its wire edges were rebased correctly. Only accept an
 * offset if it reproduces the entire original sequence of unique cell edges. */
static void restore_legacy_conform_block(const int verts_num,
                                         const Span<int2> mesh_edges,
                                         MutableSpan<Cell> cells)
{
  const Cell &first = cells.first();
  const OrderedEdge first_edge(mesh_edges.first());
  const int offset = first_edge.v_low - std::min(first[0], first[1]);
  if (offset <= 0 || first_edge.v_high - offset != std::max(first[0], first[1])) {
    return;
  }
  Set<OrderedEdge> seen;
  for (const Cell &cell : cells) {
    for (int j = 0; j < 4; j++) {
      if (cell[j] >= verts_num - offset) {
        return;
      }
      for (int k = 0; k < j; k++) {
        const OrderedEdge edge(cell[j] + offset, cell[k] + offset);
        if (seen.add(edge) &&
            (seen.size() > mesh_edges.size() || edge != OrderedEdge(mesh_edges[seen.size() - 1])))
        {
          return;
        }
      }
    }
  }
  if (seen.size() == mesh_edges.size()) {
    for (Cell &cell : cells) {
      for (int &vertex : cell) {
        vertex += offset;
      }
    }
  }
}

std::optional<Vector<Cell>> read_cells(const Mesh &mesh)
{
  const bke::AttributeAccessor attributes = mesh.attributes();
  if (attributes.contains(cell_ab_attribute) || attributes.contains(cell_cd_attribute)) {
    const VArray<int2> ab = *attributes.lookup<int2>(cell_ab_attribute, bke::AttrDomain::Edge);
    const VArray<int2> cd = *attributes.lookup<int2>(cell_cd_attribute, bke::AttrDomain::Edge);
    if (!ab || !cd) {
      return std::nullopt;
    }
    Vector<Cell> cells;
    Vector<int2, 1> block_starts;
    int previous_edge = -2;
    for (const int i : IndexRange(mesh.edges_num)) {
      const int2 first = ab[i], last = cd[i];
      if (first == int2(-1) && last == int2(-1)) {
        continue;
      }
      const Cell cell{first.x, first.y, last.x, last.y};
      for (int j = 0; j < 4; j++) {
        if (!IndexRange(mesh.verts_num).contains(cell[j]) ||
            std::find(cell.begin(), cell.begin() + j, cell[j]) != cell.begin() + j)
        {
          return std::nullopt;
        }
      }
      if (cells.size() >= max_cells) {
        return std::nullopt;
      }
      if (i != previous_edge + 1) {
        block_starts.append(int2(i, cells.size()));
      }
      previous_edge = i;
      cells.append(cell);
    }
    if (cells.is_empty()) {
      return std::nullopt;
    }
    if (block_starts.size() > 1) {
      block_starts.append(int2(mesh.edges_num, cells.size()));
      for (int i = 1; i + 1 < block_starts.size(); i++) {
        const int2 start = block_starts[i], size = block_starts[i + 1] - start;
        restore_legacy_conform_block(mesh.verts_num,
                                     mesh.edges().slice(start.x, size.x),
                                     cells.as_mutable_span().slice(start.y, size.y));
      }
    }
    return cells;
  }
  const VArray<int> centers = *attributes.lookup<int>(center_attribute, bke::AttrDomain::Face);
  if (!centers || mesh.faces_num == 0) {
    return std::nullopt;
  }
  const VArray<int> inner = *attributes.lookup<int>(inner_attribute, bke::AttrDomain::Point);
  const Span<int> corners = mesh.corner_verts();
  const OffsetIndices faces = mesh.faces();
  const IndexRange vertices(mesh.verts_num);
  Vector<Cell> cells;
  cells.reserve(faces.size());
  for (const int face : faces.index_range()) {
    const Span<int> tri = corners.slice(faces[face]);
    const int center = centers[face];
    if (cells.size() >= max_cells || tri.size() != 3 || !vertices.contains(center) ||
        tri.contains(center))
    {
      return std::nullopt;
    }
    int3 layer(tri[0], tri[1], tri[2]);
    if (inner) {
      std::array<int, 3> order = {0, 1, 2};
      /* All prisms incident on a radial quad must choose the same diagonal. Use
       * the surface vertex order, independent of either incident triangle's winding. */
      std::sort(order.begin(), order.end(), [&](int a, int b) { return layer[a] < layer[b]; });
      for (int depth = 0;; depth++) {
        const int3 next(inner[layer[0]], inner[layer[1]], inner[layer[2]]);
        if (next == int3(center)) {
          break;
        }
        /* A valid chain visits a different point on each shell. Also bound expansion
         * when reading connectivity from an applied or edited mesh. */
        if (depth >= mesh.verts_num || cells.size() + 3 >= max_cells) {
          return std::nullopt;
        }
        for (const int i : order) {
          if (!vertices.contains(next[i]) || next[i] == center || next[i] == layer[0] ||
              next[i] == layer[1] || next[i] == layer[2])
          {
            return std::nullopt;
          }
          cells.append({next[i], layer[0], layer[1], layer[2]});
          layer[i] = next[i];
        }
      }
    }
    cells.append({center, layer[0], layer[1], layer[2]});
  }
  return cells;
}

bool append_cells(const Mesh &src,
                  const int vertex_offset,
                  const bool flip_winding,
                  Vector<Cell> &dst)
{
  auto cells = read_cells(src);
  if (!cells || cells->size() > src.edges_num) {
    return false;
  }
  for (Cell &cell : *cells) {
    for (int &vertex : cell) {
      vertex += vertex_offset;
    }
    if (flip_winding) {
      std::swap(cell[0], cell[1]);
    }
  }
  dst.extend(*cells);
  return true;
}

void write_cells(Mesh &mesh, const Span<Cell> cells)
{
  BLI_assert(cells.size() <= mesh.edges_num);
  auto attrs = mesh.attributes_for_write();
  auto ab = attrs.lookup_or_add_for_write_only_span<int2>(cell_ab_attribute,
                                                          bke::AttrDomain::Edge);
  auto cd = attrs.lookup_or_add_for_write_only_span<int2>(cell_cd_attribute,
                                                          bke::AttrDomain::Edge);
  for (const int i : cells.index_range()) {
    ab.span[i] = int2(cells[i][0], cells[i][1]);
    cd.span[i] = int2(cells[i][2], cells[i][3]);
  }
  ab.span.drop_front(cells.size()).fill(int2(-1));
  cd.span.drop_front(cells.size()).fill(int2(-1));
  ab.finish();
  cd.finish();
}

}  // namespace blender::tetrahedralize
