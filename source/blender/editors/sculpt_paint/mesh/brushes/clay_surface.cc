/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edsculpt
 */

#include "editors/sculpt_paint/mesh/brushes/brushes.hh"

#include "DNA_brush_types.h"
#include "DNA_mesh_types.h"
#include "DNA_object_types.h"

#include "BKE_attribute.hh"
#include "BKE_mesh.hh"
#include "BKE_object_types.hh"
#include "BKE_paint_bvh.hh"
#include "BKE_subdiv_ccg.hh"

#include "BLI_math_matrix.hh"
#include "BLI_math_vector.hh"
#include "BLI_task.hh"

#include "editors/sculpt_paint/mesh/sculpt_intern.hh"
#include "editors/sculpt_paint/paint_intern.hh"

#include "bmesh.hh"

namespace blender::ed::sculpt_paint::brushes::clay {

struct Sample {
  float3 normal = float3(0);
  float3 offset = float3(0);
  float weight = 0.0f;
};

/* Integrate over faces instead of counting vertices. In particular a densely remeshed
 * patch on one side of the cursor should not pull the entire plane towards it. */
struct Sampler {
  float3 origin;
  float3 reference;
  float normal_radius_sq;
  float center_radius_sq;
  float limit;

  void add(Sample &sum, const float3 &center, const float3 &area_vector) const
  {
    const float3 offset = center - origin;
    const float d = math::length_squared(offset);
    if (d >= std::max(normal_radius_sq, center_radius_sq)) {
      return;
    }
    const float area = math::length(area_vector);
    if (area == 0.0f) {
      return;
    }
    const float cosine = math::dot(reference, area_vector) / area;
    if (cosine <= 0.0f) {
      return;
    }
    const float t = limit < 0.0f ?
                        1.0f :
                        std::clamp(2.0f * (cosine - limit) / std::max(1.0f - limit, 1e-6f),
                                   0.0f,
                                   1.0f);
    const float angular = t * t * (3.0f - 2.0f * t);
    if (d < normal_radius_sq) {
      sum.normal += area_vector * (angular * math::square(1.0f - d / normal_radius_sq));
    }
    if (d < center_radius_sq) {
      const float weight = area * angular * math::square(1.0f - d / center_radius_sq);
      sum.offset += offset * weight;
      sum.weight += weight;
    }
  }

  void quad(Sample &sum, const float3 &a, const float3 &b, const float3 &c, const float3 &d) const
  {
    add(sum, (a + b + c + d) * 0.25f, math::cross(c - a, d - b));
  }

  void triangle(Sample &sum, const float3 &a, const float3 &b, const float3 &c) const
  {
    add(sum, (a + b + c) / 3.0f, math::cross(b - a, c - a));
  }
};

static Sample sample_nodes(const Depsgraph &depsgraph,
                           Object &object,
                           const IndexMask &mask,
                           const Sampler &sampler)
{
  SculptSession &ss = *object.runtime->sculpt_session;
  bke::pbvh::Tree &tree = *bke::object::pbvh_get(object);
  const auto reduce = [&](auto sample_node) {
    return threading::parallel_reduce(
        mask.index_range(),
        1,
        Sample{},
        [&](const IndexRange range, Sample sum) {
          mask.slice(range).foreach_index([&](const int i) { sample_node(i, sum); });
          return sum;
        },
        [](const Sample &a, const Sample &b) {
          return Sample{a.normal + b.normal, a.offset + b.offset, a.weight + b.weight};
        });
  };
  switch (tree.type()) {
    case bke::pbvh::Type::Mesh: {
      const Mesh &mesh = *id_cast<Mesh *>(object.data);
      const Span<float3> p = bke::pbvh::vert_positions_eval(depsgraph, object);
      const OffsetIndices faces = mesh.faces();
      const Span<int> verts = mesh.corner_verts();
      const VArraySpan hide = *mesh.attributes().lookup<bool>(".hide_poly", bke::AttrDomain::Face);
      const auto nodes = tree.nodes<bke::pbvh::MeshNode>();
      return reduce([&](const int i, Sample &sum) {
        for (const int f : nodes[i].faces()) {
          if (!hide.is_empty() && hide[f]) {
            continue;
          }
          const Span<int> v = verts.slice(faces[f]);
          if (v.size() == 4) {
            sampler.quad(sum, p[v[0]], p[v[1]], p[v[2]], p[v[3]]);
          }
          else {
            for (int j = 2; j < v.size(); j++) {
              sampler.triangle(sum, p[v[0]], p[v[j - 1]], p[v[j]]);
            }
          }
        }
      });
    }
    case bke::pbvh::Type::Grids: {
      const SubdivCCG &ccg = *ss.subdiv_ccg;
      const auto nodes = tree.nodes<bke::pbvh::GridsNode>();
      const int size = ccg.grid_size;
      return reduce([&](const int i, Sample &sum) {
        for (const int grid : nodes[i].grids()) {
          const Span<float3> p = ccg.positions.as_span().slice(grid * ccg.grid_area, ccg.grid_area);
          for (int y = 0; y < size - 1; y++) {
            for (int x = 0; x < size - 1; x++) {
              const int j = y * size + x;
              if (!ccg.grid_hidden.is_empty()) {
                const auto hidden = ccg.grid_hidden[grid];
                if (hidden[j] || hidden[j + 1] || hidden[j + size] || hidden[j + size + 1]) {
                  continue;
                }
              }
              sampler.quad(sum, p[j], p[j + 1], p[j + size + 1], p[j + size]);
            }
          }
        }
      });
    }
    case bke::pbvh::Type::BMesh: {
      MutableSpan nodes = tree.nodes<bke::pbvh::BMeshNode>();
      return reduce([&](const int i, Sample &sum) {
        for (const BMFace *f : BKE_pbvh_bmesh_node_faces(&nodes[i])) {
          if (!BM_elem_flag_test(f, BM_ELEM_HIDDEN)) {
            const BMLoop *l = BM_FACE_FIRST_LOOP(f);
            sampler.triangle(sum, l->v->co, l->next->v->co, l->prev->v->co);
          }
        }
      });
    }
  }
  BLI_assert_unreachable();
  return {};
}

/* Express filter memory in radii, independent of event rate and dab spacing. */
static float retention(const float amount, const float travel)
{
  if (amount <= 0.0f || amount >= 1.0f) {
    return amount;
  }
  return std::exp(-travel * (1.0f - amount) / (0.25f * amount));
}

CursorSampleResult sample_surface(const Depsgraph &depsgraph,
                                  Object &object,
                                  const Brush &brush,
                                  IndexMaskMemory &memory)
{
  StrokeCache &cache = *object.runtime->sculpt_session->cache;
  auto &state = cache.clay;
  const BrushSculptSettings &settings = brush.sculpt_settings;
  const bool form = settings.profile != SCULPT_FORM_STANDARD;
  const bke::pbvh::Tree &tree = *bke::object::pbvh_get(object);
  const float radius = cache.radius;
  if (radius <= 0.0f) {
    state.valid = false;
    return {};
  }
  const auto gather = [&](const float scale) {
    return gather_nodes(tree,
                        eBrushFalloffShape(brush.falloff_shape),
                        false,
                        cache.location_symm,
                        math::square(scale * radius),
                        cache.view_normal_symm,
                        memory);
  };
  if (stroke_is_main_symmetry_pass(cache)) {
    /* Ray casting the same pixel after deposition can produce a different hit. This
     * is motion of the surface, not additional pen travel. */
    if (state.valid && cache.mouse == state.mouse) {
      state.travel = 0.0f;
      return {};
    }
    const float3 delta = cache.location - state.location;
    const bool reset = !state.valid || math::length_squared(delta) > math::square(radius * 2);
    const float3 seed = cache.first_time && !math::is_zero(cache.initial_normal) ?
                            cache.initial_normal :
                            cache.view_normal;
    const float3 reference = reset ? seed : state.normal;
    const float nr = std::max(brush.normal_radius_factor, 0.05f);
    const float cr = std::max(brush.area_radius_factor, 0.05f);
    const IndexMask nodes = gather(std::max(nr, cr));
    const Sampler sampler{cache.location,
                          reference,
                          math::square(nr * radius),
                          math::square(cr * radius),
                          brush.clay_normal_limit > 0 ? std::cos(brush.clay_normal_limit) : -1.0f};
    const Sample sample = sample_nodes(depsgraph, object, nodes, sampler);
    float3 normal = math::normalize(sample.normal);
    if (math::is_zero(normal)) {
      /* A small brush may lie between face centers or cross a crease. */
      normal = calc_area_normal(depsgraph, brush, object, nodes).value_or(float3(0));
    }
    if (math::is_zero(normal)) {
      state.valid = false;
      return {};
    }
    switch (brush.sculpt_plane) {
      case SCULPT_DISP_DIR_VIEW:
        normal = cache.view_normal;
        break;
      case SCULPT_DISP_DIR_X:
        normal = float3(1, 0, 0);
        break;
      case SCULPT_DISP_DIR_Y:
        normal = float3(0, 1, 0);
        break;
      case SCULPT_DISP_DIR_Z:
        normal = float3(0, 0, 1);
        break;
      case SCULPT_DISP_DIR_AREA:
        break;
    }
    const bool restart = reset || math::dot(normal, state.normal) < 0.35f;
    /* A tap deposits the equivalent of one step at 3% diameter spacing. */
    const float3 tangent = delta - state.normal * math::dot(delta, state.normal);
    const float travel = restart ? 0.06f : math::length(tangent) / radius;
    if (!restart) {
      const float keep = brush.flag & BRUSH_ORIGINAL_NORMAL ?
                             1.0f :
                             retention(brush.stabilize_normal, travel);
      normal = math::normalize(math::interpolate(normal, state.normal, keep));
    }
    float height = sample.weight > 0 ? math::dot(sample.offset / sample.weight, normal) : 0.0f;
    if (!restart) {
      height = math::interpolate(height,
                                 math::dot(state.center - cache.location, normal),
                                 brush.flag & BRUSH_ORIGINAL_PLANE ?
                                     1.0f :
                                     retention(brush.stabilize_plane, travel));
    }
    /* A rectangular tip has no preferred sign. Keep its axis continuous through reversals. */
    if (restart) {
      state.direction = float3(0);
    }
    else if (travel > 1e-5f) {
      float3 axis = math::normalize(delta - normal * math::dot(delta, normal));
      if (math::dot(axis, state.direction) < 0.0f) {
        axis = -axis;
      }
      const float smoothing = form ? settings.heading_smoothing : 0.12f;
      const float weight = smoothing > 0.0f ? std::exp(-travel / smoothing) : 0.0f;
      state.direction = math::normalize(math::interpolate(axis, state.direction, weight));
    }
    state.accumulated = restart ? travel : state.accumulated + travel;
    const float taper = form && settings.entry_taper > 0.0f ?
                            std::min(1.0f, state.accumulated / settings.entry_taper) :
                            1.0f;
    const float strength = std::abs(cache.bstrength) * taper;
    const float length = 0.5f * (form ? settings.pressure_smoothing : brush.clay_pressure_smoothing);
    const float keep = restart || length <= 0.0f || strength == 0.0f ?
                           0.0f :
                           std::exp(-travel / length);
    state.strength = math::interpolate(strength, state.strength, keep) * state.gain;
    state.valid = true;
    state.mouse = cache.mouse;
    state.location = cache.location;
    state.center = cache.location + normal * height;
    state.normal = normal;
    state.travel = travel;
  }
  if (!state.valid || state.travel == 0.0f || state.strength == 0.0f) {
    return {};
  }
  const auto transform = [&](const float3 &v) {
    return math::transform_direction(cache.symm_rot_mat, symmetry_flip(v, cache.mirror_symmetry_pass));
  };
  float3 direction = state.direction;
  if (form && settings.tilt > 0 && math::length_squared(cache.tilt) > 1e-5f) {
    const float3 tilted = tilt_apply_to_normal(state.normal, cache, 1.0f);
    float3 axis = math::normalize(tilted - math::dot(tilted, state.normal) * state.normal);
    if (math::dot(axis, direction) < 0.0f) {
      axis = -axis;
    }
    direction = math::normalize(math::interpolate(direction, axis, settings.tilt));
  }
  float3 plane_normal = transform(state.normal);
  float3 plane_center = transform(state.center) + cache.plane_offset;
  state.direction_symm = transform(direction);
  if (form && !stroke_is_main_symmetry_pass(cache) && brush.sculpt_plane == SCULPT_DISP_DIR_AREA) {
    /* Mirror the intent, then fit a local plane. A parallel but offset
     * surface must not be pulled toward the main stroke's height. */
    const float3 location = cache.location_symm;
    const float nr = std::max(brush.normal_radius_factor, .05f);
    const float cr = std::max(brush.area_radius_factor, .05f);
    const auto nodes = gather(std::max(nr, cr));
    const int4 key(int(cache.mirror_symmetry_pass),
                   cache.radial_symmetry_pass,
                   cache.tile_pass,
                   cache.frame_axis);
    auto &frame = cache.form_frames.lookup_or_add_default(key);
    const bool reset = !frame.valid ||
                       math::distance_squared(location, frame.location) > 4 * radius * radius;
    const Sampler local{location,
                        reset ? plane_normal : frame.normal,
                        math::square(nr * radius),
                        math::square(cr * radius),
                        brush.clay_normal_limit > 0 ? std::cos(brush.clay_normal_limit) : -1.0f};
    const Sample sample = sample_nodes(depsgraph, object, nodes, local);
    if (sample.weight > 0 && !math::is_zero(sample.normal)) {
      plane_normal = math::normalize(sample.normal);
      const bool restart = reset || math::dot(plane_normal, frame.normal) < .35f;
      if (!restart) {
        plane_normal = math::normalize(math::interpolate(
            plane_normal,
            frame.normal,
            brush.flag & BRUSH_ORIGINAL_NORMAL ? 1.0f :
                                                 retention(brush.stabilize_normal, state.travel)));
      }
      float height = math::dot(sample.offset / sample.weight, plane_normal);
      if (!restart) {
        height = math::interpolate(height,
                                   math::dot(frame.center - location, plane_normal),
                                   brush.flag & BRUSH_ORIGINAL_PLANE ?
                                       1.0f :
                                       retention(brush.stabilize_plane, state.travel));
      }
      plane_center = location + plane_normal * height;
      frame = {true, location, plane_normal, plane_center};
      const float3 d = state.direction_symm;
      state.direction_symm = math::normalize(d - plane_normal * math::dot(d, plane_normal));
    }
    else {
      frame.valid = false;
    }
  }
  const float3 normal = tilt_apply_to_normal(plane_normal, cache, brush.tilt_strength_factor);
  const float sign = cache.bstrength < 0.0f ? -1.0f : 1.0f;
  const float offset = form ? 0.0f :
                              std::abs(
                                  brush_plane_offset_get(brush, *object.runtime->sculpt_session));
  const float3 center = plane_center + normal * cache.scale * (radius * offset * sign);
  const bool projected = brush.falloff_shape == PAINT_FALLOFF_SHAPE_TUBE;
  const float4x4 mat = calc_local_matrix(
      brush, cache, projected ? cache.view_normal_symm : normal, center, sign < 0);
  const IndexMask affected = bke::pbvh::search_nodes(
      tree, memory, [&](const bke::pbvh::Node &node) {
        if (node_fully_masked_or_hidden(node)) {
          return false;
        }
        return projected ?
                   node_in_box(mat, node.bounds(), float3(0), float3(1), false) :
                   (form ? node_in_box(mat, node.bounds()) : node_in_box_positive_z(mat, node.bounds()));
      });
  return {affected, center, normal};
}

}  // namespace blender::ed::sculpt_paint::brushes::clay
