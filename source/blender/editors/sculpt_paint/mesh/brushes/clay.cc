/* SPDX-FileCopyrightText: 2024 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edsculpt
 *
 * Clay and Clay Strips share a surface-relative target. Their round and square
 * footprints determine where the stroke deposits material.
 */

#include "editors/sculpt_paint/mesh/brushes/brushes.hh"

#include "DNA_brush_types.h"
#include "DNA_mesh_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"

#include "BKE_brush.hh"
#include "BKE_mesh.hh"
#include "BKE_object_types.hh"
#include "BKE_paint.hh"
#include "BKE_paint_bvh.hh"
#include "BKE_subdiv_ccg.hh"

#include "BLI_enumerable_thread_specific.hh"
#include "BLI_math_geom_c.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_vector.hh"
#include "BLI_task.hh"
#include "BLI_noise.hh"

#include "editors/sculpt_paint/mesh/mesh_brush_common.hh"
#include "editors/sculpt_paint/mesh/sculpt_automask.hh"
#include "editors/sculpt_paint/mesh/sculpt_intern.hh"

#include "bmesh.hh"

#include "clay_preview.hh"

namespace blender::ed::sculpt_paint::brushes::clay {

namespace {

struct LocalData {
  Vector<float3> positions;
  Vector<float2> xy_positions;
  Vector<float> z_positions;
  Vector<float> factors;
  Vector<float> distances;
  Vector<float3> translations;
};

/**
 * If plane trim is enabled, vertices with `z` values greater than the
 * specified `plane_trim` threshold are ignored (i.e., their factors are set to zero).
 */
static void apply_plane_trim_factors(const Brush &brush,
                                     const Span<float> z_positions,
                                     const MutableSpan<float> factors)
{
  PRF_scope(ProfileCategory::Editor);
  BLI_assert(factors.size() == z_positions.size());

  const bool use_plane_trim = brush.flag & BRUSH_PLANE_TRIM;
  if (!use_plane_trim) {
    return;
  }

  for (const int i : factors.index_range()) {
    if (z_positions[i] > brush.plane_trim) {
      factors[i] = 0.0f;
    }
  }
}

static void tip_distances(const Brush &brush,
                          const Span<float2> positions,
                          const MutableSpan<float> distances)
{
  if (brush.sculpt_brush_type == SCULPT_BRUSH_TYPE_CLAY) {
    for (const int i : positions.index_range()) {
      distances[i] = math::length(positions[i]);
    }
    return;
  }
  calc_brush_cube_distances<float2>(brush, positions, distances);
}

/* The matrix expresses signed distance to the target in radii, positive on the
 * depositing side for either stroke direction. Apply the exponential after mask,
 * texture and falloff so subdividing a step preserves the convergence rate. */
static void deposit(const Brush &brush,
                    const StrokeCache &cache,
                    const Span<float> depths,
                    const MutableSpan<float> factors)
{
  const float rate = brush.sculpt_brush_type == SCULPT_BRUSH_TYPE_CLAY ? 5.0f : 2.1f;
  const float step = rate * cache.clay.strength * cache.clay.travel;
  for (const int i : factors.index_range()) {
    const float z = depths[i];
    if (z <= 0.0f || z >= 1.0f || factors[i] <= 0.0f) {
      factors[i] = 0.0f;
      continue;
    }
    /* Fade out at the back of the tip instead of pulling up distant surfaces. */
    const float fade = std::min(1.0f, (1.0f - z) * 2.0f);
    factors[i] = -std::expm1(-step * factors[i] * fade) * z;
  }
}

/* Evaluate in a surface-relative frame. Positive depth points into the model, so
 * the signed correction to a target relief h is z + h. Clamp each step so a
 * detached surface behind the stroke cannot be pulled onto the sampled plane. */
static float relief(const BrushSculptSettings &settings,
                    const float2 &xy,
                    const float3 &position,
                    const float radius)
{
  const float x = xy.x / std::max(settings.width, 0.01f);
  const float a = std::abs(x);
  const float y = xy.y;
  const auto bell = [](float t) { return std::exp(-t * t); };
  switch (settings.profile) {
    case SCULPT_FORM_CHISEL:
      return -std::max(0.0f, 1.0f - a);
    case SCULPT_FORM_SOFT_BEVEL:
      return -0.5f * bell(1.4f * x);
    case SCULPT_FORM_EDGE_DEFINE:
      return std::max(0.0f, 1.0f - a);
    case SCULPT_FORM_HAIR_CLUMP:
      return bell(x) * (0.82f + 0.18f * std::cos(10.0f * x));
    case SCULPT_FORM_HAIR_GROOVE:
      return -bell(2.0f * x);
    case SCULPT_FORM_RIBBON:
      return std::clamp((1.0f - a) * 9.0f, 0.0f, 1.0f);
    case SCULPT_FORM_STYLIZED_FOLD:
      return bell(1.8f * x) - settings.shoulder * bell(4.0f * (a - 1.0f));
    case SCULPT_FORM_MUSCLE:
      return bell(1.3f * x) * bell(y);
    case SCULPT_FORM_FAT_PAD:
      return std::sqrt(std::max(0.0f, 1.0f - x * x - y * y));
    case SCULPT_FORM_WRINKLE: {
      const float line = x + 0.17f * std::sin(5.0f * y);
      const float fork = settings.branching * bell(3.0f * (y - .29f)) *
                         bell(3.4f * (line - 1.65f * y));
      return -bell(2.0f * line) + settings.shoulder * bell(3.0f * (std::abs(line) - 0.8f)) - fork;
    }
    case SCULPT_FORM_PORES: {
      /* Jittered object-space cells. Keep the point in the inner half of its cell
       * and truncate its support before the cell boundary. */
      /* Rotate the lattice so planar XY, XZ and YZ surfaces cannot lie
       * entirely in the gap between consecutive slices of cells. */
      const float3 q = position / std::max(1e-8f, radius * settings.grain);
      const float3 p = float3(2 * q.x - 2 * q.y + q.z,
                              2 * q.x + q.y - 2 * q.z,
                              q.x + 2 * q.y + 2 * q.z) / 3.0f + float3(0.5f);
      const float3 cell = math::floor(p);
      const float3 random = noise::hash_float_to_float3(float4(cell, float(settings.seed)));
      const float3 d = p - cell - (0.25f + 0.5f * random);
      const float f = std::max(0.0f, 1.0f - 16.0f * math::length_squared(d));
      return -f * f;
    }
    case SCULPT_FORM_SCULPT_CREASE:
      return -bell(2.4f * x) + settings.shoulder * bell(3.2f * (a - 0.85f));
    default:
      return 0.0f;
  }
}

template<typename Position>
static void form_deposit(const Brush &brush,
                         const StrokeCache &cache,
                         const Span<float2> xy,
                         const Span<float> depths,
                         const Position &position,
                         const float3 &offset,
                         MutableSpan<float> factors,
                         MutableSpan<float3> translations)
{
  const BrushSculptSettings &settings = brush.sculpt_settings;
  if (settings.profile == SCULPT_FORM_STANDARD) {
    deposit(brush, cache, depths, factors);
    translations_from_offset_and_factors(offset, factors, translations);
    return;
  }
  const float step = 5.0f * cache.clay.strength * cache.clay.travel;
  const float3 across = math::normalize(math::cross(offset, cache.clay.direction_symm));
  for (const int i : factors.index_range()) {
    translations[i] = float3(0);
    const float z = depths[i];
    if (factors[i] <= 0.0f || std::abs(z) >= 0.85f) {
      continue;
    }
    const float3 p = position(i);
    const float alpha = -std::expm1(-step * factors[i]) *
                        std::min(1.0f, (0.85f - std::abs(z)) * 3.0f);
    const float2 tip(xy[i].x / std::max(.03f, cache.clay.width), xy[i].y);
    float pattern = 1.0f;
    if (settings.tip_pattern == 1) {
      pattern = .5f + .5f * std::cos(45.0f * tip.x);
    }
    else if (settings.tip_pattern == 2) {
      pattern = math::square(std::max(0.0f, std::cos(12.0f * tip.x)));
    }
    else if (settings.tip_pattern == 3) {
      pattern = .5f + .25f * (std::cos(37.0f * tip.x) + std::sin(91.0f * tip.x));
    }
    const float target = settings.depth * cache.clay.depth *
                         math::interpolate(1.0f, pattern, settings.tip_grain) *
                         relief(settings, tip, p, cache.initial_radius);
    const float correction = std::clamp(z + target, -0.35f, 0.35f);
    if (settings.profile == SCULPT_FORM_SKIN_TENSION) {
      const float3 v = p - cache.location_symm;
      const float3 n = math::normalize(offset);
      translations[i] = alpha * (correction * offset +
                                  settings.depth * (v - math::dot(v, n) * n) *
                                      (cache.bstrength < 0.0f ? -1.0f : 1.0f));
    }
    else if (settings.profile == SCULPT_FORM_PLANAR_POLISH) {
      translations[i] = alpha * std::clamp(z, -settings.depth, settings.depth) * offset;
    }
    else if (settings.profile == SCULPT_FORM_PORES) {
      translations[i] = alpha * target * offset;
    }
    else {
      translations[i] = alpha * correction * offset;
      if (settings.profile == SCULPT_FORM_SCULPT_CREASE) {
        translations[i] -= across * (math::dot(p - cache.location_symm, across) *
                                     alpha * brush.crease_pinch_factor);
      }
    }
  }
}


static void calc_faces(const Depsgraph &depsgraph,
                       const Sculpt &sd,
                       const Brush &brush,
                       const float4x4 &mat,
                       const float3 &offset,
                       const Span<float3> vert_normals,
                       const MeshAttributeData &attribute_data,
                       const bke::pbvh::MeshNode &node,
                       Object &object,
                       const PositionDeformData &position_data)
{
  SculptSession &ss = *object.runtime->sculpt_session;
  const StrokeCache &cache = *ss.cache;

  const Span<int> verts = node.verts();

  Array<float, bke::pbvh::MESH_LEAF_LIMIT> factors(verts.size());
  fill_factor_from_hide_and_mask(attribute_data.hide_vert, attribute_data.mask, verts, factors);
  filter_region_clip_factors(ss, position_data.eval, verts, factors);
  if (brush.flag & BRUSH_FRONTFACE) {
    calc_front_face(cache.view_normal_symm, vert_normals, verts, factors);
  }

  Array<float2, bke::pbvh::MESH_LEAF_LIMIT> xy_positions(verts.size());
  Array<float, bke::pbvh::MESH_LEAF_LIMIT> z_positions(verts.size());

  calc_local_positions(position_data.eval,
                       verts,
                       mat,
                       cache.location_symm,
                       cache.view_normal_symm,
                       PAINT_FALLOFF_SHAPE_SPHERE,
                       xy_positions,
                       z_positions);
  apply_plane_trim_factors(brush, z_positions, factors);

  Array<float, bke::pbvh::MESH_LEAF_LIMIT> distances(verts.size());
  tip_distances(brush, xy_positions, distances);
  filter_distances_with_radius(1.0f, distances, factors);
  apply_hardness_to_distances(1.0f, cache.hardness, distances);
  BKE_brush_calc_curve_factors(eBrushCurvePreset(brush.curve_distance_falloff_preset),
                               brush.curve_distance_falloff,
                               distances,
                               1.0f,
                               factors);

  auto_mask::calc_vert_factors(depsgraph, object, cache.automasking.get(), node, verts, factors);

  calc_brush_texture_factors(PaintMode::Sculpt, ss, brush, position_data.eval, verts, factors);

  Array<float3, bke::pbvh::MESH_LEAF_LIMIT> translations(verts.size());
  form_deposit(brush,
               cache,
               xy_positions,
               z_positions,
               [&](const int i) { return position_data.eval[verts[i]]; },
               offset,
               factors,
               translations);

  clip_and_lock_translations(sd, ss, position_data.eval, verts, translations);
  position_data.deform(translations, verts);
}

static void calc_grids(const Depsgraph &depsgraph,
                       const Sculpt &sd,
                       Object &object,
                       const Brush &brush,
                       const float4x4 &mat,
                       const float3 &offset,
                       const bke::pbvh::GridsNode &node,
                       LocalData &tls)
{
  SculptSession &ss = *object.runtime->sculpt_session;
  const StrokeCache &cache = *ss.cache;
  SubdivCCG &subdiv_ccg = *ss.subdiv_ccg;

  const Span<int> grids = node.grids();
  const MutableSpan positions = gather_grids_positions(subdiv_ccg, grids, tls.positions);

  tls.factors.resize(positions.size());
  const MutableSpan<float> factors = tls.factors;
  fill_factor_from_hide_and_mask(subdiv_ccg, grids, factors);
  filter_region_clip_factors(ss, positions, factors);
  if (brush.flag & BRUSH_FRONTFACE) {
    calc_front_face(cache.view_normal_symm, subdiv_ccg, grids, factors);
  }

  tls.xy_positions.resize(positions.size());
  tls.z_positions.resize(positions.size());
  MutableSpan<float2> xy_positions = tls.xy_positions;
  MutableSpan<float> z_positions = tls.z_positions;

  calc_local_positions(positions,
                       mat,
                       cache.location_symm,
                       cache.view_normal_symm,
                       PAINT_FALLOFF_SHAPE_SPHERE,
                       xy_positions,
                       z_positions);
  apply_plane_trim_factors(brush, z_positions, factors);

  tls.distances.resize(positions.size());
  const MutableSpan<float> distances = tls.distances;
  tip_distances(brush, xy_positions, distances);
  filter_distances_with_radius(1.0f, distances, factors);
  apply_hardness_to_distances(1.0f, cache.hardness, distances);
  BKE_brush_calc_curve_factors(eBrushCurvePreset(brush.curve_distance_falloff_preset),
                               brush.curve_distance_falloff,
                               distances,
                               1.0f,
                               factors);

  auto_mask::calc_grids_factors(depsgraph, object, cache.automasking.get(), node, grids, factors);

  calc_brush_texture_factors(PaintMode::Sculpt, ss, brush, positions, factors);

  tls.translations.resize(positions.size());
  form_deposit(brush,
               cache,
               xy_positions,
               z_positions,
               [&](const int i) { return positions[i]; },
               offset,
               factors,
               tls.translations);

  clip_and_lock_translations(sd, ss, positions, tls.translations);
  apply_translations(tls.translations, grids, subdiv_ccg);
}

static void calc_bmesh(const Depsgraph &depsgraph,
                       const Sculpt &sd,
                       Object &object,
                       const Brush &brush,
                       const float4x4 &mat,
                       const float3 &offset,
                       bke::pbvh::BMeshNode &node,
                       LocalData &tls)
{
  SculptSession &ss = *object.runtime->sculpt_session;
  const StrokeCache &cache = *ss.cache;

  const Set<BMVert *, 0> &verts = BKE_pbvh_bmesh_node_unique_verts(&node);
  const MutableSpan positions = gather_bmesh_positions(verts, tls.positions);

  tls.factors.resize(verts.size());
  const MutableSpan<float> factors = tls.factors;
  fill_factor_from_hide_and_mask(*ss.bm, verts, factors);
  filter_region_clip_factors(ss, positions, factors);
  if (brush.flag & BRUSH_FRONTFACE) {
    calc_front_face(cache.view_normal_symm, verts, factors);
  }

  tls.xy_positions.resize(positions.size());
  tls.z_positions.resize(positions.size());
  MutableSpan<float2> xy_positions = tls.xy_positions;
  MutableSpan<float> z_positions = tls.z_positions;

  calc_local_positions(positions,
                       mat,
                       cache.location_symm,
                       cache.view_normal_symm,
                       PAINT_FALLOFF_SHAPE_SPHERE,
                       xy_positions,
                       z_positions);
  apply_plane_trim_factors(brush, z_positions, factors);

  tls.distances.resize(positions.size());
  const MutableSpan<float> distances = tls.distances;
  tip_distances(brush, xy_positions, distances);
  filter_distances_with_radius(1.0f, distances, factors);
  apply_hardness_to_distances(1.0f, cache.hardness, distances);
  BKE_brush_calc_curve_factors(eBrushCurvePreset(brush.curve_distance_falloff_preset),
                               brush.curve_distance_falloff,
                               distances,
                               1.0f,
                               factors);

  auto_mask::calc_vert_factors(depsgraph, object, cache.automasking.get(), node, verts, factors);

  calc_brush_texture_factors(PaintMode::Sculpt, ss, brush, positions, factors);

  tls.translations.resize(positions.size());
  form_deposit(brush,
               cache,
               xy_positions,
               z_positions,
               [&](const int i) { return positions[i]; },
               offset,
               factors,
               tls.translations);

  clip_and_lock_translations(sd, ss, positions, tls.translations);
  apply_translations(tls.translations, verts);
}

}  // namespace

/* Evaluate a section of the current dab on its sampled plane. Never access
 * the PBVH or write paint state from the overlay callback. */
void preview_section(const Brush &brush,
                     const StrokeCache &cache,
                     const float3 &side,
                     MutableSpan<float3> points,
                     MutableSpan<float> influence)
{
  const int count = points.size();
  Array<float2, 65> xy(count);
  Array<float, 65> distances(count), depths(count, 0.0f);
  Array<float3, 65> delta(count);
  for (const int i : points.index_range()) {
    const float x = 2.0f * i / (count - 1) - 1.0f;
    xy[i] = {x, 0.0f};
    points[i] = cache.clay.center + side * (cache.radius * x);
  }
  influence.fill(1.0f);
  tip_distances(brush, xy, distances);
  filter_distances_with_radius(1.0f, distances, influence);
  apply_hardness_to_distances(1.0f, cache.hardness, distances);
  BKE_brush_calc_curve_factors(eBrushCurvePreset(brush.curve_distance_falloff_preset),
                               brush.curve_distance_falloff,
                               distances,
                               1.0f,
                               influence);
  const float3 offset = cache.clay.normal * (cache.bstrength < 0 ? -cache.radius : cache.radius);
  form_deposit(
      brush, cache, xy, depths, [&](int i) { return points[i]; }, offset, influence, delta);
  for (const int i : points.index_range()) {
    points[i] += delta[i];
  }
}

void apply(const Depsgraph &depsgraph,
           const Sculpt &sd,
           Object &object,
           const IndexMask &node_mask,
           const float3 &plane_normal,
           const float3 &plane_center)
{
  PRF_scope(ProfileCategory::Editor);
  SculptSession &ss = *object.runtime->sculpt_session;
  const Brush &brush = *BKE_paint_brush_for_read(&sd.paint);
  bke::pbvh::Tree &pbvh = *bke::object::pbvh_get(object);
  const bool flip = (ss.cache->bstrength < 0.0f);

  const float3 &tip_normal = eBrushFalloffShape(brush.falloff_shape) ==
                                     PAINT_FALLOFF_SHAPE_SPHERE ?
                                 plane_normal :
                                 ss.cache->view_normal_symm;
  float4x4 mat = calc_local_matrix(brush, *ss.cache, tip_normal, plane_center, flip);
  if (brush.falloff_shape == PAINT_FALLOFF_SHAPE_TUBE) {
    /* The view-aligned matrix already projects XY. Keep the unprojected positions and
     * evaluate signed depth along the actual surface normal, even on a tilted plane. */
    const float3 depth = plane_normal * ((flip ? 1.0f : -1.0f) / ss.cache->radius);
    mat[0][2] = depth.x;
    mat[1][2] = depth.y;
    mat[2][2] = depth.z;
    mat[3][2] = -math::dot(depth, plane_center);
  }

  const float strength = flip ? -1.0f : 1.0f;
  const float3 offset = plane_normal * strength * ss.cache->radius;

  threading::EnumerableThreadSpecific<LocalData> all_tls;
  switch (pbvh.type()) {
    case bke::pbvh::Type::Mesh: {
      Mesh &mesh = *id_cast<Mesh *>(object.data);
      MutableSpan<bke::pbvh::MeshNode> nodes = pbvh.nodes<bke::pbvh::MeshNode>();
      const PositionDeformData position_data(depsgraph, object);
      const MeshAttributeData attribute_data(mesh);
      const Span<float3> vert_normals = bke::pbvh::vert_normals_eval(depsgraph, object);
      node_mask.foreach_index(
          [&](const int i) {
            calc_faces(depsgraph,
                       sd,
                       brush,
                       mat,
                       offset,
                       vert_normals,
                       attribute_data,
                       nodes[i],
                       object,
                       position_data);
            bke::pbvh::update_node_bounds_mesh(position_data.eval, nodes[i]);
          },
          exec_mode::grain_size(1));
      break;
    }
    case bke::pbvh::Type::Grids: {
      SubdivCCG &subdiv_ccg = *object.runtime->sculpt_session->subdiv_ccg;
      MutableSpan<float3> positions = subdiv_ccg.positions;
      MutableSpan<bke::pbvh::GridsNode> nodes = pbvh.nodes<bke::pbvh::GridsNode>();
      node_mask.foreach_index(
          [&](const int i) {
            LocalData &tls = all_tls.local();
            calc_grids(depsgraph, sd, object, brush, mat, offset, nodes[i], tls);
            bke::pbvh::update_node_bounds_grids(subdiv_ccg.grid_area, positions, nodes[i]);
          },
          exec_mode::grain_size(1));
      break;
    }
    case bke::pbvh::Type::BMesh: {
      MutableSpan<bke::pbvh::BMeshNode> nodes = pbvh.nodes<bke::pbvh::BMeshNode>();
      node_mask.foreach_index(
          [&](const int i) {
            LocalData &tls = all_tls.local();
            calc_bmesh(depsgraph, sd, object, brush, mat, offset, nodes[i], tls);
            bke::pbvh::update_node_bounds_bmesh(nodes[i]);
          },
          exec_mode::grain_size(1));
      break;
    }
  }
  pbvh.tag_positions_changed(node_mask);
  pbvh.flush_bounds_to_parents();
}

float4x4 calc_local_matrix(const Brush &brush,
                           const StrokeCache &cache,
                           const float3 &tip_normal,
                           const float3 &plane_center,
                           const bool flip)
{
  /* TODO: the current calculations always behave as if Rake is enabled. Use similar logic to
   * calc_brush_local_mat in sculpt.cc to fix the issue. */

  float4x4 mat = float4x4::identity();
  float3 direction = cache.clay.direction_symm;
  /* Align the first stamp with the cursor until the stroke provides a heading. */
  if (math::is_zero(direction)) {
    direction = math::cross(tip_normal, cache.tip_motion_normal_symm);
  }
  mat.x_axis() = math::cross(tip_normal, direction);
  if (math::is_zero(mat.x_axis())) {
    mat.x_axis() = math::orthogonal(tip_normal);
  }
  mat.y_axis() = math::cross(tip_normal, mat.x_axis());
  mat.z_axis() = tip_normal;

  /* Flip the z-axis so that the vertices below the plane have positive z-coordinates. When the
   * brush is inverted, the affected z-coordinates are already positive. */
  if (!flip) {
    mat.z_axis() *= -1.0f;
  }

  mat.location() = plane_center;
  mat = math::normalize(mat);

  /* Scale brush local space matrix. */
  const float4x4 scale = math::from_scale<float4x4>(float3(cache.radius));
  float4x4 tmat = mat * scale;
  tmat.y_axis() *= brush.tip_scale_x;
  mat = math::invert(tmat);
  return mat;
}

}  // namespace blender::ed::sculpt_paint::brushes::clay
