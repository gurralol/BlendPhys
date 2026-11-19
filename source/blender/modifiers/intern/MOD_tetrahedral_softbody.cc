/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup modifiers
 */

#include <algorithm>
#include <array>
#include <cmath>
#include <iterator>
#include <map>
#include <optional>

#include "BLI_array.hh"
#include "BLI_math_matrix.h"
#include "BLI_math_matrix.hh"
#include "BLI_math_vector.hh"

#include "BKE_deform.hh"
#include "BKE_mesh.hh"
#include "BKE_modifier.hh"
#include "BKE_unit.hh"
#include "BLT_translation.hh"
#include "DEG_depsgraph_build.hh"
#include "DEG_depsgraph_query.hh"
#include "DNA_meshdata_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"
#include "DNA_screen_types.h"
#include "MEM_guardedalloc.h"
#include "MOD_tetrahedralize.hh"
#include "MOD_ui_common.hh"
#include "RNA_prototypes.hh"
#include "RNA_types.hh"
#include "UI_interface_layout.hh"
#include "UI_resources.hh"

namespace blender {

struct TetSoftbodySettings {
  double frame_seconds;
  double shear_compliance;
  double volume_compliance;
  double damping;
  double floor_height;
  double3 gravity;
  int substeps;
  int iterations;
  int start_frame;

  bool operator==(const TetSoftbodySettings &) const = default;
};

struct TetSoftbodyConstraint {
  std::array<int, 4> vertices;
  double inverse_rest_determinant;
  double inverse_rest_volume;
  double3x3 rest_inverse;
  double shear_lambda = 0.0;
  double volume_lambda = 0.0;
};

struct TetSoftbodyRuntime {
  TetSoftbodySettings settings;
  Array<double3> rest;
  Array<double3> positions;
  Array<double3> previous;
  Array<double3> velocities;
  Array<double> inverse_masses;
  Vector<int> pins;
  Array<TetSoftbodyConstraint> tetrahedra;
  int frame = 0;

  void reset()
  {
    positions.as_mutable_span().copy_from(rest);
    velocities.fill(double3(0));
    frame = settings.start_frame;
  }
};

struct TetSoftbodyCache {
  TetSoftbodyRuntime sim;
  /* Only store whole frames where the target pose changed. Replaying these inputs on a
   * backward seek is cheaper than caching the entire simulated mesh. */
  std::map<int, Array<double3>> pin_history;
  int history_end;
};

static double3x3 edge_matrix(const Span<double3> positions, const std::array<int, 4> &vertices)
{
  const auto [a, b, c, d] = vertices;
  return {positions[b] - positions[a], positions[c] - positions[a], positions[d] - positions[a]};
}

static bool initialize_constraints(TetSoftbodyRuntime &sim)
{
  /* World positions are in meters. Lump a uniform density (kg/m^3) onto the four vertices. */
  constexpr double density = 1000.0;
  sim.inverse_masses.fill(0.0);
  double orientation = 0.0;
  for (TetSoftbodyConstraint &tet : sim.tetrahedra) {
    const double3x3 edges = edge_matrix(sim.rest, tet.vertices);
    const double3 bc = math::cross(edges[1], edges[2]);
    const double det = math::dot(edges[0], bc);
    const double volume = std::abs(det) / 6.0;
    if (!(volume > 0.0) || !std::isfinite(1.0 / volume) || det * orientation < 0.0) {
      return false;
    }
    orientation = std::copysign(1.0, det);
    tet.inverse_rest_determinant = 1.0 / det;
    tet.inverse_rest_volume = 1.0 / volume;
    tet.rest_inverse = math::transpose(double3x3(
                           bc, math::cross(edges[2], edges[0]), math::cross(edges[0], edges[1]))) *
                       tet.inverse_rest_determinant;
    for (const int vertex : tet.vertices) {
      sim.inverse_masses[vertex] += density * volume / 4.0;
    }
  }
  for (double &mass : sim.inverse_masses) {
    if (!(mass > 0.0) || !std::isfinite(mass)) {
      return false;
    }
    mass = 1.0 / mass;
  }
  for (const int vertex : sim.pins) {
    sim.inverse_masses[vertex] = 0.0;
  }
  return true;
}

static void project_constraint(TetSoftbodyRuntime &sim,
                               const std::array<int, 4> &vertices,
                               const double3x3 &gradient,
                               const double value,
                               const double alpha,
                               double &lambda)
{
  const std::array<double3, 4> gradients = {
      -gradient[0] - gradient[1] - gradient[2], gradient[0], gradient[1], gradient[2]};
  double denominator = alpha;
  for (const int i : IndexRange(4)) {
    denominator += sim.inverse_masses[vertices[i]] * math::length_squared(gradients[i]);
  }
  if (denominator == 0.0) {
    return;
  }
  const double step = -(value + alpha * lambda) / denominator;
  lambda += step;
  for (const int i : IndexRange(4)) {
    sim.positions[vertices[i]] += gradients[i] * (step * sim.inverse_masses[vertices[i]]);
  }
}

static void solve_material(TetSoftbodyRuntime &sim,
                           TetSoftbodyConstraint &tet,
                           const double shear_alpha,
                           const double volume_alpha)
{
  /* Green strain E = (F^T F - I)/2. The shear energy is G V0 ||dev(E)||^2.
   * With C = ||dev(F^T F)|| this gives an XPBD compliance of 2 / (G V0). */
  const double3x3 deformation = edge_matrix(sim.positions, tet.vertices) * tet.rest_inverse;
  double3x3 deviator = math::transpose(deformation) * deformation;
  const double mean = (deviator[0][0] + deviator[1][1] + deviator[2][2]) / 3.0;
  for (const int i : IndexRange(3)) {
    deviator[i][i] -= mean;
  }
  const double shear = std::sqrt(math::length_squared(deviator[0]) +
                                 math::length_squared(deviator[1]) +
                                 math::length_squared(deviator[2]));
  /* Dimensionless roundoff at rest or during a rigid motion. */
  if (shear > 1e-12) {
    const double3x3 gradient = deformation * deviator * math::transpose(tet.rest_inverse) *
                               (2.0 / shear);
    project_constraint(sim,
                       tet.vertices,
                       gradient,
                       shear,
                       shear_alpha * tet.inverse_rest_volume,
                       tet.shear_lambda);
  }

  /* Re-evaluate after the shear projection. det(F) is the signed volume ratio, including
   * for a mirrored object. The bulk energy is K V0 (det(F) - 1)^2 / 2. */
  const double3x3 edges = edge_matrix(sim.positions, tet.vertices);
  const double3x3 gradient = double3x3(math::cross(edges[1], edges[2]),
                                       math::cross(edges[2], edges[0]),
                                       math::cross(edges[0], edges[1])) *
                             tet.inverse_rest_determinant;
  const double volume_ratio = math::dot(edges[0], gradient[0]);
  project_constraint(sim,
                     tet.vertices,
                     gradient,
                     volume_ratio - 1.0,
                     volume_alpha * tet.inverse_rest_volume,
                     tet.volume_lambda);
}

static void advance_substep(TetSoftbodyRuntime &sim,
                            const double dt,
                            const Span<double3> targets,
                            const double target_fraction)
{
  const TetSoftbodySettings &settings = sim.settings;
  const double shear_alpha = 2.0 * settings.shear_compliance / (dt * dt);
  const double volume_alpha = settings.volume_compliance / (dt * dt);
  const double decay = std::exp(-settings.damping * dt);
  sim.previous.as_mutable_span().copy_from(sim.positions);
  for (const int vertex : sim.positions.index_range()) {
    if (sim.inverse_masses[vertex] == 0.0) {
      continue;
    }
    sim.velocities[vertex] += settings.gravity * dt;
    sim.positions[vertex] += sim.velocities[vertex] * dt;
  }
  for (const int i : targets.index_range()) {
    double3 &position = sim.positions[sim.pins[i]];
    position = math::interpolate(position, targets[i], target_fraction);
  }
  for (TetSoftbodyConstraint &tet : sim.tetrahedra) {
    tet.shear_lambda = 0.0;
    tet.volume_lambda = 0.0;
  }

  for ([[maybe_unused]] const int iteration : IndexRange(settings.iterations)) {
    for (TetSoftbodyConstraint &tet : sim.tetrahedra) {
      solve_material(sim, tet, shear_alpha, volume_alpha);
    }
    for (const int vertex : sim.positions.index_range()) {
      if (sim.inverse_masses[vertex] == 0.0) {
        continue;
      }
      double3 &position = sim.positions[vertex];
      const double penetration = settings.floor_height - position.z;
      if (penetration <= 0.0) {
        continue;
      }
      position.z = settings.floor_height;
      /* Apply Coulomb friction to the displacement while projecting contact. Correcting
       * velocity alone lets the material projection move resting vertices along the floor
       * on every substep, even when their final tangential velocity is zero. */
      const double2 slip = position.xy() - sim.previous[vertex].xy();
      const double distance = math::length(slip);
      if (distance > 0.0) {
        const double2 correction = slip * std::min(1.0, 0.3 * penetration / distance);
        position.x -= correction.x;
        position.y -= correction.y;
      }
    }
  }

  for (const int vertex : sim.positions.index_range()) {
    const double3 &position = sim.positions[vertex];
    double3 velocity = (position - sim.previous[vertex]) / dt;
    if (position.z == settings.floor_height) {
      /* Inelastic contact. The stored strain provides the rebound. */
      velocity.z = 0.0;
    }
    sim.velocities[vertex] = velocity * decay;
  }
}

static void advance(TetSoftbodyRuntime &sim, const double fraction, const Span<double3> targets)
{
  if (sim.pins.size() == sim.positions.size()) {
    /* A fully kinematic mesh has no degrees of freedom to solve. */
    for (const int i : targets.index_range()) {
      sim.positions[sim.pins[i]] = targets[i];
    }
    return;
  }
  const double dt = sim.settings.frame_seconds / sim.settings.substeps;
  const double steps = fraction * sim.settings.substeps;
  const int full_steps = int(steps);
  for (const int i : IndexRange(full_steps)) {
    /* Move through equal increments, reaching the evaluated target on the last substep. */
    advance_substep(sim, dt, targets, 1.0 / (steps - i));
  }
  if (steps > full_steps) {
    advance_substep(sim, (steps - full_steps) * dt, targets, 1.0);
  }
}

static Array<double3> gather_pins(const Span<double3> positions, const Span<int> pins)
{
  Array<double3> result(pins.size());
  for (const int i : pins.index_range()) {
    result[i] = positions[pins[i]];
  }
  return result;
}

static void advance_to_frame(TetSoftbodyCache &cache,
                             const double time,
                             const Span<double3> targets)
{
  TetSoftbodyRuntime &sim = cache.sim;
  const int whole_frame = int(std::floor(time));
  /* A rig can also be edited without leaving the current frame. Re-solve that last frame
   * against the new targets, retaining the material rest shape and the preceding motion. */
  if (!targets.is_empty() && time == whole_frame && whole_frame <= cache.history_end) {
    const auto after = cache.pin_history.upper_bound(whole_frame);
    if (std::prev(after)->second.as_span() != targets) {
      cache.pin_history.erase(cache.pin_history.lower_bound(whole_frame), cache.pin_history.end());
      cache.history_end = whole_frame - 1;
    }
  }
  if (whole_frame < sim.frame || sim.frame > cache.history_end) {
    sim.reset();
  }
  while (sim.frame < std::min(whole_frame, cache.history_end)) {
    const auto sample = cache.pin_history.find(++sim.frame);
    const Span<double3> pose = sample == cache.pin_history.end() ? Span<double3>() :
                                                                   sample->second.as_span();
    advance(sim, 1.0, pose);
  }
  while (sim.frame < whole_frame) {
    /* The depsgraph supplies one pose per evaluation. Interpolate across any skipped frames. */
    Array<double3> next = gather_pins(sim.positions, sim.pins);
    if (next.as_span() != targets) {
      const double factor = 1.0 / (time - sim.frame);
      for (const int i : next.index_range()) {
        next[i] = math::interpolate(next[i], targets[i], factor);
      }
      advance(sim, 1.0, next);
      cache.pin_history.emplace(sim.frame + 1, std::move(next));
    }
    else {
      advance(sim, 1.0, {});
    }
    sim.frame++;
    cache.history_end = sim.frame;
  }
}

static void free_runtime_data(void *runtime)
{
  MEM_delete(static_cast<TetSoftbodyCache *>(runtime));
}

static void free_data(ModifierData *md)
{
  free_runtime_data(md->runtime);
  md->runtime = nullptr;
}

static void init_data(ModifierData *md)
{
  auto *data = reinterpret_cast<TetrahedralSoftbodyModifierData *>(md);
  INIT_DEFAULT_STRUCT_AFTER(data, modifier);
}

static void required_data_mask(ModifierData *md, CustomData_MeshMasks *mask)
{
  const auto *data = reinterpret_cast<const TetrahedralSoftbodyModifierData *>(md);
  if (data->pin_vertex_group[0]) {
    mask->vmask |= CD_MASK_MDEFORMVERT;
  }
}

static void deform_verts(ModifierData *md,
                         const ModifierEvalContext *ctx,
                         Mesh *mesh,
                         MutableSpan<float3> positions)
{
  const auto *data = reinterpret_cast<const TetrahedralSoftbodyModifierData *>(md);
  const Scene &scene = *DEG_get_evaluated_scene(ctx->depsgraph);
  if (!mesh || positions.size() != mesh->verts_num) {
    BKE_modifier_set_error(ctx->object, md, "Place Tetrahedralize above this modifier");
    free_data(md);
    return;
  }

  const float4x4 &object_to_world = ctx->object->object_to_world();
  float4x4 world_to_object;
  if (!invert_m4_m4(world_to_object.ptr(), object_to_world.ptr())) {
    BKE_modifier_set_error(ctx->object, md, "The object transform must be invertible");
    free_data(md);
    return;
  }

  const double meters_per_unit = BKE_unit_value_scale(scene.unit, B_UNIT_LENGTH, 1.0);
  const double3 gravity = (scene.physics_settings.flag & PHYS_GLOBAL_GRAVITY) ?
                              double3(scene.physics_settings.gravity) :
                              double3(0);
  TetSoftbodySettings settings{
      double(scene.r.frs_sec_base) / scene.r.frs_sec,
      data->edge_compliance,
      data->volume_compliance,
      data->damping,
      data->floor_height * meters_per_unit,
      gravity * meters_per_unit,
      std::clamp(data->substeps, 1, 32),
      std::clamp(data->iterations, 1, 32),
      scene.r.sfra,
  };

  const auto cells = tetrahedralize::read_cells(*mesh);
  if (!cells) {
    BKE_modifier_set_error(ctx->object, md, "Invalid tetrahedral connectivity");
    free_data(md);
    return;
  }

  const double4x4 local_to_world(object_to_world);
  Array<double3> input(positions.size());
  for (const int i : input.index_range()) {
    input[i] = math::transform_point(local_to_world, double3(positions[i])) * meters_per_unit;
  }

  Vector<int> pins;
  const int group = data->pin_vertex_group[0] ?
                        BKE_id_defgroup_name_index(&mesh->id, data->pin_vertex_group) :
                        -1;
  if (group >= 0) {
    const Span<MDeformVert> weights = mesh->deform_verts();
    for (const int i : weights.index_range()) {
      if (BKE_defvert_find_weight(&weights[i], group) > 0.0f) {
        pins.append(i);
      }
    }
  }
  const double time = std::max(double(settings.start_frame),
                               double(DEG_get_ctime(ctx->depsgraph)));
  auto *cache = static_cast<TetSoftbodyCache *>(md->runtime);
  TetSoftbodyRuntime *sim = cache ? &cache->sim : nullptr;
  /* With a target group the upstream pose is animated input. Capture the material reference
   * at the start of the run and allow editing that pose at the start frame. */
  if (!sim || !(sim->settings == settings) || sim->rest.size() != input.size() ||
      pins.as_span() != sim->pins.as_span() ||
      ((group < 0 || time == settings.start_frame) && input.as_span() != sim->rest.as_span()) ||
      !std::equal(cells->begin(),
                  cells->end(),
                  sim->tetrahedra.begin(),
                  sim->tetrahedra.end(),
                  [](const tetrahedralize::Cell &a, const TetSoftbodyConstraint &b) {
                    return a == b.vertices;
                  }))
  {
    free_data(md);
    cache = MEM_new<TetSoftbodyCache>(__func__);
    md->runtime = cache;
    sim = &cache->sim;
    sim->settings = settings;
    sim->rest = input;
    sim->pins = std::move(pins);
    sim->tetrahedra.reinitialize(cells->size());
    for (const int i : cells->index_range()) {
      sim->tetrahedra[i].vertices = (*cells)[i];
    }
    sim->positions.reinitialize(positions.size());
    sim->previous.reinitialize(positions.size());
    sim->velocities.reinitialize(positions.size());
    sim->inverse_masses.reinitialize(positions.size());
    if (!initialize_constraints(*sim)) {
      BKE_modifier_set_error(ctx->object, md, "Expected a non-degenerate tetrahedral volume");
      free_data(md);
      return;
    }
    sim->reset();
    cache->history_end = sim->frame;
    if (!sim->pins.is_empty()) {
      cache->pin_history.emplace(sim->frame, gather_pins(input, sim->pins));
    }
  }

  const Array<double3> targets = gather_pins(input, sim->pins);
  advance_to_frame(*cache, time, targets);

  const double fraction = time - sim->frame;
  std::optional<TetSoftbodyRuntime> partial;
  if (fraction > 0.0) {
    partial.emplace(*sim);
    advance(*partial, fraction, targets);
  }

  const Array<double3> &output = partial ? partial->positions : sim->positions;
  const double4x4 world_to_local(world_to_object);
  for (const int i : positions.index_range()) {
    input[i] = math::transform_point(world_to_local, output[i] / meters_per_unit);
    const float3 local(input[i]);
    if (!std::isfinite(local.x) || !std::isfinite(local.y) || !std::isfinite(local.z)) {
      BKE_modifier_set_error(ctx->object, md, "The tetrahedral simulation diverged");
      free_data(md);
      return;
    }
  }
  for (const int i : positions.index_range()) {
    if (sim->inverse_masses[i] != 0.0) {
      positions[i] = float3(input[i]);
    }
  }
}

static bool depends_on_time(Scene * /*scene*/, ModifierData * /*md*/)
{
  return true;
}

static void update_depsgraph(ModifierData * /*md*/, const ModifierUpdateDepsgraphContext *ctx)
{
  DEG_add_depends_on_transform_relation(ctx->node, "Tetrahedral Soft Body");
}

static void panel_draw(const bContext * /*C*/, Panel *panel)
{
  ui::Layout &layout = *panel->layout;
  PointerRNA *ptr = modifier_panel_get_property_pointers(panel, nullptr);
  layout.label(RPT_("Settings are inside the Physics tab"), ICON_NONE);
  modifier_error_message_draw(layout, ptr);
}

static void panel_register(ARegionType *region_type)
{
  modifier_panel_register(region_type, eModifierType_TetrahedralSoftbody, panel_draw);
}

ModifierTypeInfo modifierType_TetrahedralSoftbody = {
    /*idname*/ "TetrahedralSoftbody",
    /*name*/ N_("Tetrahedral Soft Body"),
    /*struct_name*/ "TetrahedralSoftbodyModifierData",
    /*struct_size*/ sizeof(TetrahedralSoftbodyModifierData),
    /*srna*/ &RNA_TetrahedralSoftbodyModifier,
    /*type*/ ModifierTypeType::OnlyDeform,
    /*flags*/ eModifierTypeFlag_AcceptsMesh | eModifierTypeFlag_Single,
    /*icon*/ ICON_MOD_SOFT,

    /*copy_data*/ BKE_modifier_copydata_generic,
    /*deform_verts*/ deform_verts,
    /*deform_matrices*/ nullptr,
    /*deform_verts_EM*/ nullptr,
    /*deform_matrices_EM*/ nullptr,
    /*modify_mesh*/ nullptr,
    /*modify_geometry_set*/ nullptr,
    /*init_data*/ init_data,
    /*required_data_mask*/ required_data_mask,
    /*free_data*/ free_data,
    /*is_disabled*/ nullptr,
    /*update_depsgraph*/ update_depsgraph,
    /*depends_on_time*/ depends_on_time,
    /*depends_on_normals*/ nullptr,
    /*foreach_ID_link*/ nullptr,
    /*foreach_tex_link*/ nullptr,
    /*free_runtime_data*/ free_runtime_data,
    /*panel_register*/ panel_register,
    /*blend_write*/ nullptr,
    /*blend_read*/ nullptr,
    /*foreach_cache*/ nullptr,
    /*foreach_working_space_color*/ nullptr,
};

}  // namespace blender
