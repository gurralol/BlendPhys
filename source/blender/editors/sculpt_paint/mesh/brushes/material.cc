/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edsculpt
 *
 * A sculpt dab uses a transient membrane in brush-radius units. It owns no
 * scene solver, animation history or modifier. Collect first, solve once across
 * PBVH boundaries, then publish through the ordinary deformation helpers.
 */

#include "editors/sculpt_paint/mesh/brushes/brushes.hh"

#include "DNA_brush_types.h"
#include "DNA_mesh_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"

#include "BKE_mesh.hh"
#include "BKE_object_types.hh"
#include "BKE_paint.hh"
#include "BKE_paint_bvh.hh"
#include "BKE_subdiv_ccg.hh"

#include "BLI_disjoint_set.hh"
#include "BLI_map.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_vector.hh"
#include "BLI_task.hh"

#include "editors/sculpt_paint/mesh/mesh_brush_common.hh"
#include "editors/sculpt_paint/mesh/sculpt_intern.hh"
#include "simulation/SIM_xpbd_contact.hh"
#include "simulation/SIM_xpbd_world.hh"

#include "bmesh.hh"

namespace blender::ed::sculpt_paint::brushes {

namespace {

struct Response {
  float stiffness, bending, retention;
};

static Response material_response(const BrushSculptSettings &settings)
{
  switch (settings.material) {
    case SCULPT_MATERIAL_WET_CLAY:
      return {0.15f, 0.08f, 0.6f};
    case SCULPT_MATERIAL_FIRM_CLAY:
      return {0.68f, 0.55f, 0.65f};
    case SCULPT_MATERIAL_WAX:
      return {0.78f, 0.7f, 0.4f};
    case SCULPT_MATERIAL_SKIN:
      return {0.84f, 0.3f, 0.8f};
    case SCULPT_MATERIAL_FAT:
      return {0.32f, 0.18f, 0.98f};
    case SCULPT_MATERIAL_MUSCLE:
      return {0.82f, 0.65f, 0.9f};
    case SCULPT_MATERIAL_RUBBER:
      return {0.92f, 0.72f, 1.0f};
    case SCULPT_MATERIAL_FABRIC:
      return {0.99f, 0.035f, 0.0f};
    default:
      return {settings.stiffness, settings.bending, settings.volume};
  }
}

struct Patch {
  Vector<float3> positions;
  Vector<float> weights;
  Map<intptr_t, int> indices;
  Vector<std::array<int, 3>> triangles;
  Vector<float3> translations;
  bool contact_enabled = false;
  Vector<int3> fixed_faces;
  float3 center;
  float radius;

  void add(const intptr_t key, const float3 &p, const float factor)
  {
    if (math::distance_squared(p, center) > 1.44f * radius * radius) {
      return;
    }
    const int index = indices.lookup_or_add(key, int(positions.size()));
    const float weight = std::clamp(factor, 0.0f, 1.0f);
    if (index == positions.size()) {
      positions.append(p);
      weights.append(weight);
    }
    else {
      weights[index] = std::min(weights[index], weight);
    }
  }

  void triangle(const intptr_t a, const intptr_t b, const intptr_t c)
  {
    const int i = indices.lookup_default(a, -1);
    const int j = indices.lookup_default(b, -1);
    const int k = indices.lookup_default(c, -1);
    if (i < 0 || j < 0 || k < 0) {
      return;
    }
    const float3 u = (positions[j] - positions[i]) / radius;
    const float3 v = (positions[k] - positions[i]) / radius;
    if (math::length_squared(math::cross(u, v)) > 1e-18f) {
      if (weights[i] + weights[j] + weights[k] > 0) {
        triangles.append({i, j, k});
      }
      else if (contact_enabled) {
        fixed_faces.append(int3(i, j, k));
      }
    }
  }

  float3 get(const intptr_t key) const
  {
    const int i = indices.lookup_default(key, -1);
    return i == -1 ? float3(0) : translations[i];
  }

  /* Discrete first variation of volume is proportional to the sum of incident
   * area vectors. Reduce across the entire footprint before touching the mesh. */
  void smooth(const BrushSculptSettings &settings, const StrokeCache &cache)
  {
    const int count = positions.size();
    Array<float3> normals(count, float3(0));
    Array<float> total(count, 0.0f);
    translations.resize(count);
    translations.fill(float3(0));
    for (const auto &face : triangles) {
      const auto [a, b, c] = face;
      const float3 n = math::cross(positions[b] - positions[a], positions[c] - positions[a]);
      for (const int v : face) {
        normals[v] += n;
      }
    }
    if (settings.boundary > 0) {
      Map<int2, int> incidence;
      for (const auto &face : triangles) {
        for (const int k : IndexRange(3)) {
          const int a = face[k], b = face[(k + 1) % 3];
          incidence.lookup_or_add(int2(std::min(a, b), std::max(a, b)), 0)++;
        }
      }
      Array<bool> boundary(count, false);
      for (const auto item : incidence.items()) {
        if (item.value == 1) {
          boundary[item.key.x] = boundary[item.key.y] = true;
        }
      }
      for (const int i : positions.index_range()) {
        if (boundary[i]) {
          weights[i] *= 1.0f - settings.boundary;
        }
      }
    }
    const int passes = 1 + std::clamp(settings.smoothing_passes, 0, 8);
    Array<float3> filtered(positions.as_span());
    Array<float3> first(count, float3(0));
    const float3 heading = math::normalize(cache.location_symm - cache.last_location_symm);
    for (const int pass : IndexRange(passes)) {
      translations.fill(float3(0));
      total.fill(0);
      const auto sample = [&](const int i, const int j) {
        if (weights[i] == 0.0f) {
          return;
        }
        const float3 delta = filtered[j] - filtered[i];
        const float3 n = math::normalize(normals[i]);
        const float alignment = std::clamp(math::dot(n, math::normalize(normals[j])), 0.0f, 1.0f);
        const float bend = 1.0f - alignment + math::square(math::dot(n, math::normalize(delta)));
        float weight = std::exp(-settings.edge * 24.0f * bend);
        if (settings.profile == SCULPT_FORM_DIRECTIONAL && !math::is_zero(heading)) {
          weight *= math::square(math::dot(math::normalize(delta), heading));
        }
        translations[i] += delta * weight;
        total[i] += weight;
      };
      for (const auto &face : triangles) {
        for (const int k : IndexRange(3)) {
          const int a = face[k], b = face[(k + 1) % 3];
          sample(a, b);
          sample(b, a);
        }
      }
      for (const int i : positions.index_range()) {
        if (total[i] > 1e-6f && weights[i] > 0) {
          const float3 change = translations[i] / total[i];
          if (pass == 0) {
            first[i] = change;
          }
          filtered[i] += change * (passes == 1 ? 1.0f : 0.55f);
        }
      }
    }
    double signed_sum = 0.0, area = 0.0;
    for (const int i : positions.index_range()) {
      if (total[i] <= 1e-6f || math::is_zero(normals[i])) {
        translations[i] = float3(0);
        continue;
      }
      const float3 n = math::normalize(normals[i]);
      const float3 mean = (filtered[i] - positions[i]) -
                          first[i] * (passes > 1 ? .55f * settings.detail : 0.0f);
      const float3 height = math::dot(mean, n) * n;
      const float3 target = settings.profile == SCULPT_FORM_RELAX ? mean - height : height;
      const float gain = std::min(1.0f, 2.0f * std::abs(cache.bstrength));
      translations[i] = target * (weights[i] * gain);
      signed_sum += math::dot(translations[i], normals[i]);
      area += weights[i] * math::length(normals[i]);
    }
    if (area > 0.0 && settings.volume > 0.0f) {
      const float bias = float(settings.volume * signed_sum / area);
      for (const int i : positions.index_range()) {
        translations[i] -= math::normalize(normals[i]) * (weights[i] * bias);
      }
    }
  }

  /* Use connected surface clusters on dense patches. A cell can contain
   * multiple components. Only union neighbors along real triangle edges,
   * and keep pinned particles separate from free ones. */
  bool reduce_solve(const BrushSculptSettings &settings,
                    const StrokeCache &cache,
                    const float3 &normal,
                    const float3 &gravity)
  {
    const int count = positions.size();
    if (count < 2500 || settings.self_contact > 0 || settings.profile == SCULPT_FORM_CONTACT) {
      return false;
    }
    DisjointSet<int> sets(count);
    Array<int3> cell(count);
    for (const int i : positions.index_range()) {
      cell[i] = int3(math::floor((positions[i] - center) * (15.0f / radius)));
    }
    for (const auto &face : triangles) {
      for (int j = 0; j < 3; j++) {
        const int a = face[j], b = face[(j + 1) % 3];
        if (cell[a] == cell[b] && (weights[a] > 0) == (weights[b] > 0)) {
          sets.join(a, b);
        }
      }
    }
    Patch low;
    low.radius = radius;
    low.center = center;
    Array<int> ids(count, -1), samples(count, 0);
    Array<bool> root_seen(count, false);
    for (const auto &face : triangles) {
      std::array<int, 3> tri;
      for (int j = 0; j < 3; j++) {
        const int i = face[j];
        const int root = sets.find_root(i);
        if (ids[root] == -1) {
          ids[root] = low.positions.size();
          low.positions.append(float3(0));
          low.weights.append(0);
        }
        const int id = ids[root];
        if (!root_seen[i]) {
          low.positions[id] += positions[i] - center;
          low.weights[id] += weights[i];
          samples[id]++;
          root_seen[i] = true;
        }
        tri[j] = ids[i] = id;
      }
      if (tri[0] != tri[1] && tri[1] != tri[2] && tri[0] != tri[2]) {
        low.triangles.append(tri);
      }
    }
    if (low.triangles.is_empty() || low.positions.size() > count / 2) {
      return false;
    }
    for (const int i : low.positions.index_range()) {
      low.positions[i] = center + low.positions[i] / float(samples[i]);
      low.weights[i] /= samples[i];
    }
    for (const auto &face : low.triangles) {
      const auto [a, b, c] = face;
      if (math::length_squared(math::cross((low.positions[b] - low.positions[a]) / radius,
                                           (low.positions[c] - low.positions[a]) / radius)) <
          1e-18f)
      {
        return false;
      }
    }
    low.solve(settings, cache, normal, gravity, false);
    for (const int i : positions.index_range()) {
      if (ids[i] >= 0 && weights[i] > 0) {
        translations[i] = low.translations[ids[i]];
      }
    }
    /* Prolong through one-ring neighbors without blurring the actual surface. */
    Array<float3> sum(count);
    for (int step = 0; step < 3; step++) {
      sum.fill(float3(0));
      samples.fill(0);
      for (const auto &face : triangles) {
        const auto [a, b, c] = face;
        const float3 avg = translations[a] + translations[b] + translations[c];
        for (const int i : face) {
          sum[i] += avg;
          samples[i] += 3;
        }
      }
      for (const int i : positions.index_range()) {
        if (weights[i] > 0 && samples[i]) {
          translations[i] = sum[i] / float(samples[i]);
        }
      }
    }
    for (const int i : positions.index_range()) {
      if (ids[i] >= 0 && weights[i] > 0) {
        translations[i] *= std::min(1.0f, weights[i] / std::max(1e-6f, low.weights[ids[i]]));
      }
    }
    return true;
  }

  void solve(const BrushSculptSettings &settings,
             const StrokeCache &cache,
             const float3 &normal,
             const float3 &gravity,
             bool allow_reduce = true)
  {
    const int count = positions.size();
    translations.resize(count);
    translations.fill(float3(0));
    if (triangles.is_empty()) {
      return;
    }
    if (allow_reduce && reduce_solve(settings, cache, normal, gravity)) {
      return;
    }
    xpbd::Particles particles;
    particles.rest.reinitialize(count);
    particles.positions.reinitialize(count);
    particles.previous.reinitialize(count);
    particles.inverse_masses.reinitialize(count);
    const Response material = material_response(settings);
    const float sign = cache.bstrength < 0.0f ? -1.0f : 1.0f;
    const float travel = std::min(cache.clay.travel, 0.3f);
    const float response = sign * cache.clay.strength * (1.0f - 0.55f * material.stiffness);
    const float3 motion = (cache.location_symm - cache.last_location_symm) / radius;
    const float3 direction = math::is_zero(cache.clay.direction_symm) ? math::orthogonal(normal) :
                                                                        cache.clay.direction_symm;
    const float3 across = math::normalize(math::cross(normal, direction));
    Vector<float> hits(count, 0.0f);
    if (settings.profile == SCULPT_FORM_CONTACT) {
      contact_distances(cache, normal, positions, weights, hits);
    }
    for (const int i : positions.index_range()) {
      const float3 p = (positions[i] - center) / radius;
      const float3 tangent = p - normal * math::dot(p, normal);
      const float side = math::dot(across, p);
      const float w = weights[i];
      float3 push(0);
      switch (settings.profile) {
        case SCULPT_FORM_TISSUE:
          push = -normal * (2.5f * w * w);
          break;
        case SCULPT_FORM_COMPRESS:
          push = tangent * 1.6f - normal * 1.3f;
          break;
        case SCULPT_FORM_GATHER:
          push = -tangent * 2.0f;
          break;
        case SCULPT_FORM_FOLD:
          push = normal * std::exp(-22.0f * side * side) - across * (side * 3.0f);
          break;
        case SCULPT_FORM_STRETCH:
          push = 2.0f * tangent;
          break;
        case SCULPT_FORM_SETTLE:
          push = gravity;
          break;
        case SCULPT_FORM_CONTACT:
          push = -normal * std::clamp(hits[i] / radius, -1.0f, 1.0f) * 4.0f;
          break;
        default:
          break;
      }
      float3 delta = push * (travel * settings.depth * 3.0f);
      if (settings.profile == SCULPT_FORM_FLESH_GRAB && !cache.first_time &&
          math::length_squared(motion) < 1.0f)
      {
        delta = motion * (settings.depth * 5.0f);
      }
      const float fibers = std::max(settings.anisotropy,
                                    settings.material == SCULPT_MATERIAL_MUSCLE ? .6f : 0.0f);
      delta -= fibers * across * math::dot(delta, across);
      delta *= cache.clay.depth;
      particles.rest[i] = particles.previous[i] = double3(p);
      particles.positions[i] = double3(p + delta * (response * w));
      particles.inverse_masses[i] = w;
    }
    xpbd::TriangleStretchSet stretch;
    xpbd::HingeBendingSet bending;
    xpbd::build_membrane(particles,
                         triangles,
                         0.001 + 3.0 * math::square(1.0 - material.stiffness),
                         0.001 + 5.0 * math::square(1.0 - material.bending),
                         stretch,
                         bending);
    /* Area-weighted first variation of volume, redistributed over a soft rim. */
    Array<double> areas(count, 0.0);
    for (const auto &face : triangles) {
      const auto [a, b, c] = face;
      const double area = math::length(math::cross(particles.rest[b] - particles.rest[a],
                                                   particles.rest[c] - particles.rest[a]));
      areas[a] += area;
      areas[b] += area;
      areas[c] += area;
    }
    stretch.begin_substep();
    bending.begin_substep();
    for (const int pass : IndexRange(4)) {
      UNUSED_VARS(pass);
      stretch.solve(particles, 1.0);
      bending.solve(particles, 1.0);
      if (material.retention > 0 && settings.profile != SCULPT_FORM_CONTACT &&
          settings.profile != SCULPT_FORM_SETTLE && settings.profile != SCULPT_FORM_FLESH_GRAB)
      {
        double signed_sum = 0.0;
        double rim = 0.0;
        for (const int i : positions.index_range()) {
          const double w = weights[i];
          signed_sum += areas[i] *
                        math::dot(particles.positions[i] - particles.rest[i], double3(normal));
          rim += areas[i] * w * math::square(1.0 - w);
        }
        const double correction = std::clamp(signed_sum / std::max(rim, 1e-12), -0.5, 0.5);
        for (const int i : positions.index_range()) {
          const double w = weights[i];
          particles.positions[i] -= double3(normal) * (0.5 * material.retention * correction * w *
                                                       math::square(1.0 - w));
        }
      }
    }
    if (settings.self_contact > 0) {
      xpbd::contact::Frame frame({}, {});
      xpbd::contact::Surface surface;
      surface.self_faces.reserve(triangles.size());
      for (const auto &face : triangles) {
        surface.self_faces.append(int3(face[0], face[1], face[2]));
      }
      surface.self_faces.extend(fixed_faces.as_span());
      xpbd::contact::Settings contact{};
      contact.self_distance = settings.self_contact;
      contact.self_impulse_clamp = .1;
      contact.quality = 2;
      /* Keep existing folds at their original separation. There is no
       * persistent simulation state outside the current brush footprint. */
      Array<int> pieces(count, 0);
      frame.solve(surface,
                  contact,
                  particles.rest,
                  particles.previous,
                  particles.inverse_masses,
                  pieces,
                  particles.positions,
                  1.0,
                  [&](MutableSpan<double3> corrections, MutableSpan<int> counts, double limit) {
                    xpbd::contact::apply_average(
                        IndexRange(count), corrections, counts, particles.positions, limit);
                  });
    }
    for (const int i : positions.index_range()) {
      const float3 delta(particles.positions[i] - particles.rest[i]);
      const float length = math::length(delta);
      if (weights[i] > 0.0f && std::isfinite(length)) {
        translations[i] = delta * (radius * std::min(1.0f, 0.25f / std::max(length, 1e-8f)));
      }
    }
  }
};

/* Duplicate samples of the same Multires point share one particle. */
static int grid_key(const SubdivCCG &ccg, const CCGKey &key, const int index)
{
  const SubdivCCGCoord coord = SubdivCCGCoord::from_index(key, index);
  if (coord.x > 0 && coord.y > 0 && coord.x < key.grid_size - 1 && coord.y < key.grid_size - 1) {
    return index;
  }
  SubdivCCGNeighbors neighbors;
  BKE_subdiv_ccg_neighbor_coords_get(ccg, coord, true, neighbors);
  int result = index;
  for (const SubdivCCGCoord &other : neighbors.duplicates()) {
    result = std::min(result, other.to_index(key));
  }
  return result;
}

}  // namespace

void do_material_brush(const Depsgraph &depsgraph,
                       const Sculpt &sd,
                       Object &object,
                       const IndexMask &mask,
                       const float3 &normal)
{
  SculptSession &ss = *object.runtime->sculpt_session;
  bke::pbvh::Tree &tree = *bke::object::pbvh_get(object);
  const Brush &brush = *BKE_paint_brush_for_read(&sd.paint);
  const StrokeCache &cache = *ss.cache;
  Patch patch;
  patch.contact_enabled = brush.sculpt_settings.self_contact > 0;
  patch.center = cache.location_symm;
  patch.radius = cache.radius;
  const auto solve = [&]() {
    const float3 down = math::normalize(
        math::transform_direction(object.world_to_object(), float3(0, 0, -1)));
    if (brush.sculpt_brush_type == SCULPT_BRUSH_TYPE_SMOOTH) {
      patch.smooth(brush.sculpt_settings, cache);
    }
    else {
      patch.solve(brush.sculpt_settings, cache, normal, down);
    }
  };
  Vector<float> factors, distances;
  Vector<float3> positions, translations;
  switch (tree.type()) {
    case bke::pbvh::Type::Mesh: {
      const Mesh &mesh = *id_cast<Mesh *>(object.data);
      const MeshAttributeData attrs(mesh);
      const PositionDeformData data(depsgraph, object);
      const Span<float3> normals = bke::pbvh::vert_normals_eval(depsgraph, object);
      auto nodes = tree.nodes<bke::pbvh::MeshNode>();
      mask.foreach_index([&](const int i) {
        const Span<int> verts = nodes[i].verts();
        factors.resize(verts.size());
        distances.resize(verts.size());
        calc_factors_common_mesh_indexed(
            depsgraph, brush, object, attrs, data.eval, normals, nodes[i], factors, distances);
        for (const int j : verts.index_range()) {
          patch.add(verts[j], data.eval[verts[j]], factors[j]);
        }
      });
      const OffsetIndices faces = mesh.faces();
      const Span<int> corners = mesh.corner_verts();
      /* Regular mesh connectivity and face visibility cannot change during
       * this brush stroke. Keep the bounded cache on the stroke, never the ID. */
      auto &connectivity = ss.cache->material_triangles;
      mask.foreach_index([&](const int i) {
        if (connectivity.size() >= 256 && !connectivity.contains(i)) {
          connectivity.clear();
        }
        const auto &triangles = connectivity.lookup_or_add_cb(i, [&]() {
          Vector<int3> tris;
          for (const int face : nodes[i].faces()) {
            if (!attrs.hide_poly.is_empty() && attrs.hide_poly[face]) {
              continue;
            }
            const Span<int> v = corners.slice(faces[face]);
            for (int j = 2; j < v.size(); j++) {
              tris.append(int3(v[0], v[j - 1], v[j]));
            }
          }
          return tris;
        });
        for (const int3 tri : triangles) {
          patch.triangle(tri.x, tri.y, tri.z);
        }
      });
      solve();
      mask.foreach_index([&](const int i) {
        const Span<int> verts = nodes[i].verts();
        translations.resize(verts.size());
        for (const int j : verts.index_range()) {
          translations[j] = patch.get(verts[j]);
        }
        clip_and_lock_translations(sd, ss, data.eval, verts, translations);
        data.deform(translations, verts);
        bke::pbvh::update_node_bounds_mesh(data.eval, nodes[i]);
      });
      break;
    }
    case bke::pbvh::Type::Grids: {
      SubdivCCG &ccg = *ss.subdiv_ccg;
      const CCGKey key = BKE_subdiv_ccg_key_top_level(ccg);
      auto nodes = tree.nodes<bke::pbvh::GridsNode>();
      Map<int, int> keys;
      mask.foreach_index([&](const int i) {
        const Span<int> grids = nodes[i].grids();
        gather_grids_positions(ccg, grids, positions);
        calc_factors_common_grids(
            depsgraph, brush, object, positions, nodes[i], factors, distances);
        int j = 0;
        for (const int grid : grids) {
          for (const int k : IndexRange(ccg.grid_area)) {
            const int index = grid * ccg.grid_area + k;
            const int id = grid_key(ccg, key, index);
            keys.add(index, id);
            patch.add(id, positions[j], factors[j]);
            j++;
          }
        }
      });
      const int size = ccg.grid_size;
      mask.foreach_index([&](const int i) {
        for (const int grid : nodes[i].grids()) {
          for (int y = 0; y + 1 < size; y++) {
            for (int x = 0; x + 1 < size; x++) {
              const int j = grid * ccg.grid_area + y * size + x;
              patch.triangle(keys.lookup(j), keys.lookup(j + 1), keys.lookup(j + size + 1));
              patch.triangle(keys.lookup(j), keys.lookup(j + size + 1), keys.lookup(j + size));
            }
          }
        }
      });
      solve();
      mask.foreach_index([&](const int i) {
        const Span<int> grids = nodes[i].grids();
        gather_grids_positions(ccg, grids, positions);
        translations.clear();
        for (const int grid : grids) {
          for (const int k : IndexRange(ccg.grid_area)) {
            translations.append(patch.get(keys.lookup(grid * ccg.grid_area + k)));
          }
        }
        clip_and_lock_translations(sd, ss, positions, translations);
        apply_translations(translations, grids, ccg);
        bke::pbvh::update_node_bounds_grids(ccg.grid_area, ccg.positions, nodes[i]);
      });
      break;
    }
    case bke::pbvh::Type::BMesh: {
      auto nodes = tree.nodes<bke::pbvh::BMeshNode>();
      mask.foreach_index([&](const int i) {
        const auto &verts = BKE_pbvh_bmesh_node_unique_verts(&nodes[i]);
        gather_bmesh_positions(verts, positions);
        calc_factors_common_bmesh(
            depsgraph, brush, object, positions, nodes[i], factors, distances);
        int j = 0;
        for (const BMVert *vert : verts) {
          patch.add(intptr_t(vert), positions[j], factors[j]);
          j++;
        }
      });
      mask.foreach_index([&](const int i) {
        for (const BMFace *face : BKE_pbvh_bmesh_node_faces(&nodes[i])) {
          if (!BM_elem_flag_test(face, BM_ELEM_HIDDEN)) {
            const BMLoop *l = BM_FACE_FIRST_LOOP(face);
            patch.triangle(intptr_t(l->v), intptr_t(l->next->v), intptr_t(l->prev->v));
          }
        }
      });
      solve();
      mask.foreach_index([&](const int i) {
        const auto &verts = BKE_pbvh_bmesh_node_unique_verts(&nodes[i]);
        gather_bmesh_positions(verts, positions);
        translations.clear();
        for (const BMVert *vert : verts) {
          translations.append(patch.get(intptr_t(vert)));
        }
        clip_and_lock_translations(sd, ss, positions, translations);
        apply_translations(translations, verts);
        bke::pbvh::update_node_bounds_bmesh(nodes[i]);
      });
      break;
    }
  }
  tree.tag_positions_changed(mask);
  tree.flush_bounds_to_parents();
}

}  // namespace blender::ed::sculpt_paint::brushes
