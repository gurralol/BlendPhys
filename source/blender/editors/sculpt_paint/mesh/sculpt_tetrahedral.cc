/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "sculpt_tetrahedral.hh"

#include <Eigen/IterativeLinearSolvers>
#include <Eigen/SparseCore>

#include "BLI_map.hh"
#include "BLI_math_vector.hh"
#include "BLI_offset_indices.hh"

#include "BKE_attribute.hh"
#include "BKE_mesh.hh"

#include "DNA_object_types.h"

#include "DEG_depsgraph.hh"

#include "GEO_mesh_tetrahedra.hh"

#include "sculpt_intern.hh"
#include "sculpt_undo.hh"

namespace blender::ed::sculpt_paint {

using SparseMatrix = Eigen::SparseMatrix<double, Eigen::RowMajor>;
using Displacements = Eigen::Matrix<double, Eigen::Dynamic, 3>;

struct TetrahedralSculptDeform::System {
  Array<float3> rest;
  Vector<int> surface;
  Vector<int> interior;
  SparseMatrix stiffness;
  SparseMatrix boundary_weights;
  Eigen::ConjugateGradient<SparseMatrix, Eigen::Lower | Eigen::Upper> solver;
  bool undo_pushed = false;
};

TetrahedralSculptDeform::TetrahedralSculptDeform() = default;
TetrahedralSculptDeform::~TetrahedralSculptDeform() = default;

/** One row of the linear tetrahedral element stiffness matrix, up to a common factor of six. */
static std::array<double, 4> cell_stiffness_row(const Span<float3> positions,
                                                const tetrahedralize::Cell &cell,
                                                const int row)
{
  const double3 p(positions[cell[0]]);
  const double3 a = double3(positions[cell[1]]) - p;
  const double3 b = double3(positions[cell[2]]) - p;
  const double3 c = double3(positions[cell[3]]) - p;
  const double3 na = math::cross(b, c), nb = math::cross(c, a), nc = math::cross(a, b);
  const double volume6 = std::abs(math::dot(a, na));
  const double size_sq = std::max(
      {math::length_squared(a), math::length_squared(b), math::length_squared(c)});
  if (volume6 <= 1e-12 * size_sq * std::sqrt(size_sq)) {
    /* Previously flattened cells still transmit motion through their six edges. */
    const double weight = size_sq > 0.0 ? std::sqrt(size_sq) : 1.0;
    std::array<double, 4> weights = {-weight, -weight, -weight, -weight};
    weights[row] = 3.0 * weight;
    return weights;
  }
  const std::array<double3, 4> normals = {-na - nb - nc, na, nb, nc};
  std::array<double, 4> weights;
  for (const int j : IndexRange(4)) {
    weights[j] = math::dot(normals[row], normals[j]) / volume6;
  }
  return weights;
}

void TetrahedralSculptDeform::begin(const Depsgraph &depsgraph, const Object &object)
{
  const Mesh &mesh = *id_cast<const Mesh *>(object.data);
  const auto cells = tetrahedralize::read_cells(mesh);
  if (!cells) {
    return;
  }
  Array<int> offsets, corners;
  const GroupedSpan<int> incident = offset_indices::build_groups_from_indices(
      cells->as_span().cast<int>(), mesh.verts_num, offsets, corners);
  Array<bool> on_surface(mesh.verts_num, false);
  on_surface.as_mutable_span().fill_indices(mesh.corner_verts(), true);
  const bke::AttributeAccessor attrs = mesh.attributes();
  const VArray<bool> hide = *attrs.lookup_or_default<bool>(
      ".hide_vert", bke::AttrDomain::Point, false);
  const VArray<float> mask = *attrs.lookup_or_default<float>(
      ".sculpt_mask", bke::AttrDomain::Point, 0.0f);

  auto system = std::make_unique<System>();
  Array<int> index(mesh.verts_num, -1);
  for (const int vert : index.index_range()) {
    if (incident[vert].is_empty()) {
      continue;
    }
    if (on_surface[vert]) {
      index[vert] = system->surface.size();
      system->surface.append(vert);
    }
    else if (!hide[vert] && mask[vert] < 1.0f) {
      index[vert] = system->interior.size();
      system->interior.append(vert);
    }
  }
  if (system->interior.is_empty() || system->surface.is_empty()) {
    return;
  }

  system->rest = bke::pbvh::vert_positions_eval(depsgraph, object);
  /* Assemble only the free rows. K_ii * displacement_i = -K_is * displacement_s.
   * Accumulate each row before storing it to keep peak memory linear in the cell edges. */
  Vector<Eigen::Triplet<double>> interior_terms, boundary_terms;
  Map<int, double, 32> weights;
  for (const int row : system->interior.index_range()) {
    const int vert = system->interior[row];
    weights.clear();
    for (const int corner : incident[vert]) {
      const tetrahedralize::Cell &cell = (*cells)[corner / 4];
      const auto local = cell_stiffness_row(system->rest, cell, corner % 4);
      for (const int j : IndexRange(4)) {
        weights.lookup_or_add(cell[j], 0.0) += local[j];
      }
    }
    /* A partial mask tethers this vertex to its stroke-start position. */
    weights.lookup(vert) /= 1.0 - std::max(mask[vert], 0.0f);
    for (const auto item : weights.items()) {
      const int col = index[item.key];
      if (col < 0 || item.value == 0.0) {
        continue;
      }
      if (on_surface[item.key]) {
        boundary_terms.append_as(row, col, -item.value);
      }
      else {
        interior_terms.append_as(row, col, item.value);
      }
    }
  }
  system->stiffness.resize(system->interior.size(), system->interior.size());
  system->stiffness.setFromTriplets(interior_terms.begin(), interior_terms.end());
  system->boundary_weights.resize(system->interior.size(), system->surface.size());
  system->boundary_weights.setFromTriplets(boundary_terms.begin(), boundary_terms.end());
  system->solver.compute(system->stiffness);
  system->solver.setTolerance(1e-6);
  system->solver.setMaxIterations(100);
  system_ = std::move(system);
}

void TetrahedralSculptDeform::update(const Depsgraph &depsgraph, Object &object)
{
  if (!system_) {
    return;
  }
  System &system = *system_;
  const Span<float3> positions = bke::pbvh::vert_positions_eval(depsgraph, object);
  Displacements surface_delta(system.surface.size(), 3);
  for (const int i : system.surface.index_range()) {
    const int vert = system.surface[i];
    const float3 delta = positions[vert] - system.rest[vert];
    surface_delta.row(i) << delta.x, delta.y, delta.z;
  }
  if (surface_delta.isZero(0.0)) {
    this->restore(depsgraph, object);
    return;
  }
  const Displacements rhs = system.boundary_weights * surface_delta;
  const Displacements displacement = system.solver.solve(rhs);
  if (!displacement.allFinite()) {
    return;
  }
  Array<float3> translations(system.interior.size());
  for (const int i : system.interior.index_range()) {
    const int vert = system.interior[i];
    const float3 delta(displacement(i, 0), displacement(i, 1), displacement(i, 2));
    translations[i] = (system.rest[vert] + delta) - positions[vert];
  }
  if (!system.undo_pushed) {
    undo::push_loose_vert_positions(object, system.interior);
    system.undo_pushed = true;
  }
  PositionDeformData(depsgraph, object).deform(translations, system.interior);
  /* The loose wires are drawn from the evaluated mesh, outside the PBVH draw batches. */
  DEG_id_tag_update(&object.id, ID_RECALC_GEOMETRY);
}

void TetrahedralSculptDeform::restore(const Depsgraph &depsgraph, Object &object)
{
  if (!system_ || !system_->undo_pushed) {
    return;
  }
  const System &system = *system_;
  const PositionDeformData deform(depsgraph, object);
  Array<float3> translations(system.interior.size());
  for (const int i : system.interior.index_range()) {
    const int vert = system.interior[i];
    translations[i] = system.rest[vert] - deform.eval[vert];
  }
  deform.deform(translations, system.interior);
  DEG_id_tag_update(&object.id, ID_RECALC_GEOMETRY);
}

}  // namespace blender::ed::sculpt_paint
