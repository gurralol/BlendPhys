/* SPDX-FileCopyrightText: 2023 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup modifiers
 */

#include <algorithm>
#include <array>
#include <memory>
#include <numeric>
#include <utility>
#include <vector>

#include "BKE_deform.hh"
#include "BLI_math_vector.hh"
#include "BLI_polyfill_2d.hh"
#include "DNA_meshdata_types.h"
#include "MOD_util.hh"

#include "BLI_utildefines.hh"

#include "BLT_translation.hh"

#include "DNA_screen_types.h"

#include "BKE_mesh.hh"
#include "BKE_modifier.hh"

#include "UI_interface_layout.hh"
#include "UI_resources.hh"

#include "RNA_prototypes.hh"
#include "RNA_types.hh"

#include "bmesh.hh"
#include "bmesh_tools.hh"

#include "MOD_ui_common.hh"

namespace blender {

namespace {

using Face = std::array<int, 4>; /* -1 in the last slot denotes a triangle. */
struct Cap {
  std::vector<float3> interior;
  std::vector<Face> faces;
};

/* Project onto the dominant plane, recentered and scaled to the rim. Choose the axes so the
 * cap winding (opposite the incident faces) is counterclockwise in this projection. */
struct Projection {
  double3 origin;
  int x, y;
  double scale;

  float2 operator()(const float3 &p) const
  {
    return float2((p[x] - origin[x]) / scale, (p[y] - origin[y]) / scale);
  }
};

static double turn(const float2 &a, const float2 &b, const float2 &c)
{
  return (double(b.x) - a.x) * (double(c.y) - a.y) - (double(b.y) - a.y) * (double(c.x) - a.x);
}

static bool project_rim(const std::vector<BMVert *> &rim, Projection &proj, std::vector<float2> &p)
{
  proj.origin = double3(rim.front()->co);
  double3 normal(0);
  proj.scale = 0;
  double3 previous = double3(rim.back()->co) - proj.origin;
  for (const BMVert *v : rim) {
    const double3 current = double3(v->co) - proj.origin;
    normal += math::cross(previous, current);
    proj.scale = std::max(proj.scale, math::length(current));
    previous = current;
  }
  const int axis = math::dominant_axis(normal);
  if (std::abs(normal[axis]) <= 1e-12 * proj.scale * proj.scale) {
    return false;
  }
  proj.x = (axis + 1) % 3;
  proj.y = (axis + 2) % 3;
  if (normal[axis] < 0) {
    std::swap(proj.x, proj.y);
  }
  for (const BMVert *v : rim) {
    p.push_back(proj(v->co));
  }
  /* A folded or self-touching rim has no unambiguous interior in this projection. */
  const int n = int(p.size());
  std::vector<int> order(n);
  std::iota(order.begin(), order.end(), 0);
  const auto left = [&](int i) { return std::min(p[i].x, p[(i + 1) % n].x); };
  std::sort(order.begin(), order.end(), [&](int a, int b) { return left(a) < left(b); });
  for (int k = 0; k < n; k++) {
    const int i = order[k];
    const float2 a = p[i], b = p[(i + 1) % n];
    if (a == b) {
      return false;
    }
    for (int m = k + 1; m < n && left(order[m]) <= std::max(a.x, b.x); m++) {
      const int j = order[m];
      if ((i + 1) % n == j || (j + 1) % n == i) {
        continue;
      }
      const float2 c = p[j], d = p[(j + 1) % n];
      if (std::max(a.y, b.y) < std::min(c.y, d.y) || std::max(c.y, d.y) < std::min(a.y, b.y)) {
        continue;
      }
      if (turn(a, b, c) * turn(a, b, d) <= 0 && turn(c, d, a) * turn(c, d, b) <= 0) {
        return false;
      }
    }
  }
  return true;
}

static Cap triangulate(const std::vector<float2> &p)
{
  Array<uint3> tris(p.size() - 2);
  BLI_polyfill_calc(reinterpret_cast<const float (*)[2]>(p.data()),
                    uint(p.size()),
                    0,
                    reinterpret_cast<uint(*)[3]>(tris.data()));
  Cap cap;
  for (const uint3 &t : tris) {
    Face f = {int(t.x), int(t.y), int(t.z), -1};
    if (turn(p[f[0]], p[f[1]], p[f[2]]) < 0) {
      std::swap(f[0], f[1]);
    }
    cap.faces.push_back(f);
  }
  return cap;
}

static Cap fan_from_center(int n, const float3 &center)
{
  Cap cap;
  cap.interior.push_back(center);
  cap.faces.reserve(n);
  for (int i = 0; i < n; i++) {
    cap.faces.push_back({i, (i + 1) % n, n, -1});
  }
  return cap;
}

/* Intersect the inward half-planes of all rim edges. Any point strictly inside this
 * kernel sees the entire boundary, including the reflex corners of a concave rim. */
static Cap fan_cap(const std::vector<BMVert *> &rim, const std::vector<float2> &p)
{
  const int n = int(rim.size());
  double2 sum(0);
  for (const float2 &point : p) {
    sum += double2(point);
  }
  const float2 mean(sum / double(n));
  bool mean_visible = true;
  for (int i = 0; i < n; i++) {
    if (turn(p[i], p[(i + 1) % n], mean) <= 1e-12) {
      mean_visible = false;
      break;
    }
  }
  if (mean_visible) {
    double3 center(0);
    for (const BMVert *v : rim) {
      center += double3(v->co);
    }
    return fan_from_center(n, float3(center / double(n)));
  }
  std::vector<float2> kernel = {{-2, -2}, {2, -2}, {2, 2}, {-2, 2}};
  for (int i = 0; i < n && !kernel.empty(); i++) {
    std::vector<float2> clipped;
    float2 prev = kernel.back();
    const float2 a = p[i], b = p[(i + 1) % n];
    double before = turn(a, b, prev);
    for (const float2 &point : kernel) {
      const double after = turn(a, b, point);
      if ((before > 0) != (after > 0)) {
        clipped.push_back(math::interpolate(prev, point, float(before / (before - after))));
      }
      if (after > 0) {
        clipped.push_back(point);
      }
      prev = point;
      before = after;
    }
    kernel = std::move(clipped);
  }
  if (kernel.size() < 3) {
    return {};
  }
  const float2 center = std::accumulate(kernel.begin(), kernel.end(), float2(0)) /
                        float(kernel.size());
  /* Lift the projected center onto the triangulated rim surface for non-planar openings. */
  for (const Face &f : triangulate(p).faces) {
    const double area = turn(p[f[0]], p[f[1]], p[f[2]]);
    if (area <= 0) {
      continue;
    }
    const double a = turn(p[f[1]], p[f[2]], center) / area;
    const double b = turn(p[f[2]], p[f[0]], center) / area;
    const double c = 1 - a - b;
    if (std::min({a, b, c}) < -1e-6) {
      continue;
    }
    return fan_from_center(n,
                           float3(double3(rim[f[0]]->co) * a + double3(rim[f[1]]->co) * b +
                                  double3(rim[f[2]]->co) * c));
  }
  return {};
}

/* Grid Fill searches for connecting rails. Isolate the rim so that paths elsewhere in the
 * input mesh cannot become rails and an unsuitable grid can be discarded atomically. */
static Cap grid_cap(const std::vector<BMVert *> &rim, const std::vector<int> &ids)
{
  const int n = int(ids.size());
  if (n == 4) {
    return {{}, {{ids[0], ids[1], ids[2], ids[3]}}};
  }
  /* Grid size grows quadratically with perimeter. Use the linear-size triangle fallback
   * for dense scan boundaries that would otherwise allocate millions of grid cells. */
  const int span = n / 4;
  if (int64_t(span) * (n / 2 - span) > 1000000) {
    return {};
  }
  BMeshCreateParams params{};
  params.use_toolflags = true;
  std::unique_ptr<BMesh, decltype(&BM_mesh_free)> grid(
      BM_mesh_create(&bm_mesh_allocsize_default, &params), BM_mesh_free);
  std::vector<BMVert *> verts;
  for (int id : ids) {
    verts.push_back(BM_vert_create(grid.get(), rim[id]->co, nullptr, BM_CREATE_NOP));
  }
  for (int i = 0; i < n; i++) {
    BMEdge *e = BM_edge_create(grid.get(), verts[i], verts[(i + 1) % n], nullptr, BM_CREATE_NOP);
    if ((i % (n / 2)) < span) {
      BM_elem_flag_enable(e, BM_ELEM_TAG);
    }
  }
  BMO_op_callf(grid.get(), 0, "grid_fill edges=%he use_interp_simple=%b", BM_ELEM_TAG, true);
  if (grid->totface != span * (n / 2 - span)) {
    return {};
  }
  BM_mesh_elem_index_ensure(grid.get(), BM_VERT);
  Array<int> indices(grid->totvert, -1);
  for (int i = 0; i < n; i++) {
    indices[BM_elem_index_get(verts[i])] = ids[i];
  }
  Cap cap;
  BMIter iter;
  BMVert *v;
  BM_ITER_MESH (v, &iter, grid.get(), BM_VERTS_OF_MESH) {
    int &id = indices[BM_elem_index_get(v)];
    if (id == -1) {
      id = int(rim.size() + cap.interior.size());
      cap.interior.emplace_back(v->co);
    }
  }
  const BMEdge *first = BM_edge_exists(verts[0], verts[1]);
  if (!first || !BM_edge_is_boundary(first)) {
    return {};
  }
  const bool reverse = first->l->v != verts[0];
  BMFace *face;
  BM_ITER_MESH (face, &iter, grid.get(), BM_FACES_OF_MESH) {
    if (face->len != 4) {
      return {};
    }
    Face f;
    const BMLoop *l = BM_FACE_FIRST_LOOP(face);
    for (int &id : f) {
      id = indices[BM_elem_index_get(l->v)];
      l = reverse ? l->prev : l->next;
    }
    cap.faces.push_back(f);
  }
  return cap;
}

/* A sheet's exterior perimeter is also a closed loop. A cap folding flat back onto
 * its incident face would cover existing geometry, even with a different tessellation. */
static bool overlaps_neighbor(BMVert *a, BMVert *b, const float3 &inside, double scale)
{
  const BMFace *neighbor = BM_edge_exists(a, b)->l->f;
  const double3 origin(a->co);
  const double3 normal = math::normalize(
      math::cross(double3(b->co) - origin, double3(inside) - origin));
  if (math::dot(normal, double3(neighbor->no)) >= 0) {
    return false;
  }
  const BMLoop *first = BM_FACE_FIRST_LOOP(neighbor), *l = first;
  do {
    if (std::abs(math::dot(normal, double3(l->v->co) - origin)) > 1e-8 * scale) {
      return false;
    }
  } while ((l = l->next) != first);
  return true;
}

static bool valid_cap(const Cap &cap,
                      const std::vector<BMVert *> &rim,
                      const std::vector<float2> &boundary,
                      const Projection &proj)
{
  std::vector<float2> p = boundary;
  for (const float3 &co : cap.interior) {
    p.push_back(proj(co));
  }
  const int n = int(rim.size());
  for (const Face &f : cap.faces) {
    const int size = f[3] < 0 ? 3 : 4;
    for (int i = 0; i < size; i++) {
      const int a = f[i], b = f[(i + 1) % size], c = f[(i + 2) % size];
      if (!(turn(p[a], p[b], p[c]) > 1e-12)) {
        return false;
      }
      if (a < n && b == (a + 1) % n &&
          overlaps_neighbor(
              rim[a], rim[b], c < n ? float3(rim[c]->co) : cap.interior[c - n], proj.scale))
      {
        return false;
      }
      if (a < n && b < n && (a + 1) % n != b && (b + 1) % n != a && BM_edge_exists(rim[a], rim[b]))
      {
        return false;
      }
    }
  }
  return !cap.faces.empty();
}

static bool fill_rim(BMesh *bm, const std::vector<BMVert *> &rim, PolyfillMode mode)
{
  const int n = int(rim.size());
  Projection proj;
  std::vector<float2> p;
  if (BM_face_exists(rim.data(), n) || !project_rim(rim, proj, p)) {
    return false;
  }
  Cap cap;
  if (mode == MOD_POLYFILL_FAN) {
    cap = fan_cap(rim, p);
  }
  else {
    Cap triangles = triangulate(p);
    if (mode == MOD_POLYFILL_QUADS && n >= 4) {
      std::vector<int> ids(n);
      std::iota(ids.begin(), ids.end(), 0);
      if (n % 2 == 0) {
        cap = grid_cap(rim, ids);
      }
      else {
        /* Only clip an ear certified by the triangulation. */
        for (const Face &f : triangles.faces) {
          for (int j = 0; j < 3; j++) {
            const int a = f[j], b = f[(j + 1) % 3], c = f[(j + 2) % 3];
            if ((a + 1) % n == b && (b + 1) % n == c) {
              ids.erase(ids.begin() + b);
              cap = grid_cap(rim, ids);
              if (!cap.faces.empty()) {
                cap.faces.push_back(f);
              }
              break;
            }
          }
          if (int(ids.size()) != n) {
            break;
          }
        }
      }
    }
    if (!valid_cap(cap, rim, p, proj)) {
      cap = std::move(triangles);
    }
  }
  if (!valid_cap(cap, rim, p, proj)) {
    return false;
  }
  const BMFace *neighbor = BM_edge_exists(rim[0], rim[1])->l->f;
  std::vector<BMVert *> vertices = rim;
  for (const float3 &co : cap.interior) {
    vertices.push_back(BM_vert_create(bm, co, nullptr, BM_CREATE_NOP));
  }
  for (const Face &indices : cap.faces) {
    BMVert *corners[4];
    const int count = indices[3] < 0 ? 3 : 4;
    for (int i = 0; i < count; i++) {
      corners[i] = vertices[indices[i]];
    }
    BMFace *face = BM_face_create_verts(bm, corners, count, nullptr, BM_CREATE_NOP, true);
    face->mat_nr = neighbor->mat_nr;
    BM_elem_flag_set(face, BM_ELEM_SMOOTH, BM_elem_flag_test(neighbor, BM_ELEM_SMOOTH));
    BM_face_normal_update(face);
  }
  return true;
}

}  // namespace

static Mesh *modify_mesh(ModifierData *md, const ModifierEvalContext *ctx, Mesh *mesh)
{
  const auto *data = reinterpret_cast<const PolyfillModifierData *>(md);
  const MDeformVert *weights = nullptr;
  int group = -1;
  if (data->defgrp_name[0]) {
    MOD_get_vgroup(ctx->object, mesh, data->defgrp_name, &weights, &group);
    if (group < 0) {
      BKE_modifier_set_warning(
          ctx->object, md, "Vertex group '%s' was not found", data->defgrp_name);
      return mesh;
    }
    if (!weights) {
      return mesh;
    }
  }

  BMeshCreateParams create{};
  BMeshFromMeshParams from_mesh{};
  from_mesh.calc_face_normal = true;
  CustomData_MeshMasks mask{};
  mask.vmask = mask.emask = mask.pmask = CD_MASK_ORIGINDEX;
  from_mesh.cd_mask_extra = mask;
  std::unique_ptr<BMesh, decltype(&BM_mesh_free)> bm(
      BKE_mesh_to_bmesh_ex(mesh, &create, &from_mesh), BM_mesh_free);
  BM_mesh_elem_index_ensure(bm.get(), BM_VERT);

  /* Freeze directed boundary connectivity before generating any cap geometry. */
  Array<BMVert *> next(mesh->verts_num, nullptr);
  Array<int> degree(mesh->verts_num, 0);
  BMIter iter;
  BMEdge *e;
  BM_ITER_MESH (e, &iter, bm.get(), BM_EDGES_OF_MESH) {
    if (BM_edge_is_boundary(e)) {
      BMVert *a = e->l->next->v, *b = e->l->v;
      degree[BM_elem_index_get(a)]++;
      degree[BM_elem_index_get(b)]++;
      next[BM_elem_index_get(a)] = b;
    }
  }
  bool changed = false;
  int skipped = 0;
  /* Iterate original vertex indices only, in deterministic order. */
  BM_mesh_elem_table_ensure(bm.get(), BM_VERT);
  Array<BMVert *> original(Span<BMVert *>(bm->vtable, mesh->verts_num));
  for (BMVert *start : original) {
    BMVert *v = start;
    std::vector<BMVert *> rim;
    bool selected = true;
    do {
      const int i = BM_elem_index_get(v);
      if (degree[i] != 2 || !next[i]) {
        break;
      }
      rim.push_back(v);
      selected &= group < 0 || BKE_defvert_find_weight(&weights[i], group) > 0;
      v = std::exchange(next[i], nullptr);
    } while (v != start);
    if (selected && v == start && rim.size() >= 3) {
      if (fill_rim(bm.get(), rim, data->fill_mode)) {
        changed = true;
      }
      else {
        skipped++;
      }
    }
  }
  if (skipped) {
    BKE_modifier_set_warning(
        ctx->object, md, "Could not build a valid cap for %d boundary loop(s)", skipped);
  }
  return changed ? BKE_mesh_from_bmesh_for_eval_nomain(bm.get(), &mask, mesh) : mesh;
}

static void init_data(ModifierData *md)
{
  auto *data = reinterpret_cast<PolyfillModifierData *>(md);
  INIT_DEFAULT_STRUCT_AFTER(data, modifier);
  md->mode |= eModifierMode_Editmode;
}

static void required_data_mask(ModifierData *md, CustomData_MeshMasks *mask)
{
  if (reinterpret_cast<PolyfillModifierData *>(md)->defgrp_name[0]) {
    mask->vmask |= CD_MASK_MDEFORMVERT;
  }
}

static void panel_draw(const bContext * /*C*/, Panel *panel)
{
  ui::Layout &layout = *panel->layout;
  PointerRNA ob_ptr;
  PointerRNA *ptr = modifier_panel_get_property_pointers(panel, &ob_ptr);
  layout.use_property_split_set(true);
  layout.prop(ptr, "fill_mode", UI_ITEM_NONE, std::nullopt, ICON_NONE);
  modifier_vgroup_ui(layout, ptr, &ob_ptr, "vertex_group", std::nullopt, std::nullopt);
  modifier_error_message_draw(layout, ptr);
}

static void panel_register(ARegionType *region_type)
{
  modifier_panel_register(region_type, eModifierType_Polyfill, panel_draw);
}
ModifierTypeInfo modifierType_Polyfill = {
    /*idname*/ "Polyfill",
    /*name*/ N_("Polyfill"),
    /*struct_name*/ "PolyfillModifierData",
    /*struct_size*/ sizeof(PolyfillModifierData),
    /*srna*/ &RNA_PolyfillModifier,
    /*type*/ ModifierTypeType::Constructive,
    /*flags*/ eModifierTypeFlag_AcceptsMesh | eModifierTypeFlag_SupportsEditmode |
        eModifierTypeFlag_SupportsMapping | eModifierTypeFlag_EnableInEditmode,

    /*icon*/ ICON_MOD_TRIANGULATE,

    /*copy_data*/ BKE_modifier_copydata_generic,

    /*deform_verts*/ nullptr,
    /*deform_matrices*/ nullptr,
    /*deform_verts_EM*/ nullptr,
    /*deform_matrices_EM*/ nullptr,
    /*modify_mesh*/ modify_mesh,
    /*modify_geometry_set*/ nullptr,

    /*init_data*/ init_data,
    /*required_data_mask*/ required_data_mask,
    /*free_data*/ nullptr,
    /*is_disabled*/ nullptr,
    /*update_depsgraph*/ nullptr,
    /*depends_on_time*/ nullptr,
    /*depends_on_normals*/ nullptr,
    /*foreach_ID_link*/ nullptr,
    /*foreach_tex_link*/ nullptr,
    /*free_runtime_data*/ nullptr,
    /*panel_register*/ panel_register,
    /*blend_write*/ nullptr,
    /*blend_read*/ nullptr,
    /*foreach_cache*/ nullptr,
    /*foreach_working_space_color*/ nullptr,
};

}  // namespace blender
