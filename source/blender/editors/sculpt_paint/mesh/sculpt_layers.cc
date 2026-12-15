/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edsculpt
 *
 * The current mesh or Multires displacement grids are the materialized composite.
 * Native brushes, render, file IO and PBVH undo all see that same geometry. Capture
 * the residual in the active layer at a stack operation, never scan the mesh per dab.
 * Store sparse displacement triples and metadata in a versioned mesh ID group.
 */

#include "BLI_kdtree.hh"
#include "BLI_math_vector.hh"

#include "BKE_bvhutils.hh"
#include "BKE_collection.hh"
#include "BKE_key.hh"
#include "BKE_lib_id.hh"
#include "BKE_material.hh"
#include "BKE_mesh_remesh_voxel.hh"
#include "BLI_hash_mm3.hh"
#include "BLI_string.hh"
#include "BLI_task.hh"
#include "DNA_key_types.h"
#include "DNA_meshdata_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"
#include "modifiers/intern/MOD_remesh_uniform.hh"

#include "BKE_attribute.hh"
#include "BKE_context.hh"
#include "BKE_customdata.hh"
#include "BKE_idprop.hh"
#include "BKE_mesh.hh"
#include "BKE_modifier.hh"
#include "BKE_multires.hh"
#include "BKE_object.hh"
#include "BKE_object_types.hh"
#include "BKE_paint.hh"
#include "BKE_paint_bvh.hh"
#include "BKE_paint_types.hh"
#include "BKE_report.hh"
#include "DNA_modifier_types.h"
#include "ED_sculpt_layers.hh"

#include "DEG_depsgraph.hh"
#include "DEG_depsgraph_build.hh"
#include "RNA_access.hh"
#include "RNA_define.hh"
#include "RNA_prototypes.hh"
#include "UI_interface.hh"
#include "UI_interface_c.hh"
#include "UI_interface_layout.hh"
#include "WM_api.hh"
#include "WM_types.hh"

#include "bmesh.hh"
#include "bmesh_tools.hh"
#include "sculpt_intern.hh"
#include "sculpt_layer_undo.hh"

namespace blender::ed::sculpt_paint {

namespace layers {

static constexpr char key[] = "_bp_sculpt_layers";
enum Action {
  Add,
  Select,
  Edit,
  Visibility,
  Lock,
  Duplicate,
  Remove,
  Bake,
  Mask,
  Unmask,
  Up,
  Down,
  Solo,
  Merge,
  Erase,
  Adaptive,
  Uniform,
  Voxel,
  Keys,
  BakedCopy,
  Mirror,
  SmoothLayer,
  GroupVisibility,
  Height
};

static IDProperty *stack_of(const Mesh &mesh)
{
  IDProperty *stack = IDP_GetPropertyFromGroup_null(mesh.id.properties, key);
  return stack && stack->type == IDP_GROUP ? stack : nullptr;
}

static int integer(const IDProperty &group, const StringRef name, int fallback = 0)
{
  return IDP_group_lookup_int(group, name).value_or(fallback);
}

template<typename T> static void store(IDProperty &group, const StringRef name, const T &value)
{
  IDP_ReplaceInGroup(&group, bke::idprop::create(name, value).release());
}

static std::string topology_key(const Mesh &mesh)
{
  uint64_t hash = mesh.verts_num;
  /* Independent blocks allow deterministic parallel hashing on dense meshes. */
  auto mix = [&](Span<int> data) {
    constexpr int block = 16384;
    Array<uint32_t> chunks((data.size() + block - 1) / block);
    threading::parallel_for(chunks.index_range(), 4, [&](IndexRange range) {
      for (const int i : range) {
        const auto part = data.drop_front(i * block).take_front(
            std::min<int64_t>(block, data.size() - i * block));
        chunks[i] = BLI_hash_mm3(
            reinterpret_cast<const unsigned char *>(part.data()), part.size_in_bytes(), i);
      }
    });
    hash = (hash ^ data.size()) * 1099511628211ULL;
    for (const uint32_t chunk : chunks) {
      hash = (hash ^ chunk) * 1099511628211ULL;
    }
  };
  mix(mesh.face_offsets());
  mix(mesh.corner_verts());
  mix(mesh.edges().cast<int>());
  return std::to_string(hash);
}

static bool topology_matches(const Mesh &mesh, const IDProperty &stack)
{
  const auto saved = IDP_group_lookup_string(stack, "topology");
  return !saved || *saved == topology_key(mesh);
}

static IDProperty *layer(const IDProperty &stack, int id)
{
  return IDP_GetPropertyTypeFromGroup(&stack, "layer_" + std::to_string(id), IDP_GROUP);
}

static Span<int> indices(const IDProperty &group, StringRef name)
{
  IDProperty *p = IDP_GetPropertyTypeFromGroup(&group, name, IDP_ARRAY);
  return p && p->subtype == IDP_INT ? Span<int>(IDP_array_int_get(p), p->len) : Span<int>();
}

static float gain(const IDProperty &stack, const int id)
{
  const IDProperty *item = layer(stack, id);
  const int solo = integer(stack, "solo");
  if (!item || integer(*item, "group_hidden") || integer(*item, "hidden") || (solo && solo != id))
  {
    return 0;
  }
  const float value = IDP_group_lookup_float(*item, "influence").value_or(1.0f);
  return std::isfinite(value) ? std::clamp(value, -2.0f, 2.0f) : 0.0f;
}

struct Surface {
  Mesh &mesh;
  MDisps *grids = nullptr;
  int area = 0;
  Array<float3> grid_storage;
  Span<float3> current;

  explicit Surface(Mesh &mesh) : mesh(mesh) {}

  bool bind_grids()
  {
    grids = static_cast<MDisps *>(
        CustomData_get_layer_for_write(&mesh.corner_data, CD_MDISPS, mesh.corners_num));
    if (!grids || !mesh.corners_num || grids[0].totdisp <= 0) {
      return false;
    }
    area = grids[0].totdisp;
    if (int64_t(area) * mesh.corners_num > INT_MAX / 3) {
      return false;
    }
    for (const int i : IndexRange(mesh.corners_num)) {
      if (grids[i].totdisp != area || !grids[i].disps) {
        return false;
      }
    }
    return true;
  }

  bool read(Object &ob, Scene &scene, bool force_grids = false)
  {
    if (force_grids || BKE_sculpt_multires_active(&scene, &ob)) {
      multires_flush_sculpt_updates(&ob);
      if (!bind_grids()) {
        return false;
      }
      grid_storage.reinitialize(area * mesh.corners_num);
      current = grid_storage;
      for (const int i : IndexRange(mesh.corners_num)) {
        for (const int j : IndexRange(area)) {
          grid_storage[i * area + j] = float3(grids[i].disps[j]);
        }
      }
    }
    else {
      current = mesh.vert_positions();
    }
    return !current.is_empty() && current.size() <= INT_MAX / 3;
  }

  void publish(bContext *C, Object &ob, const Span<float3> result)
  {
    if (grids) {
      for (int i = 0; i < mesh.corners_num; i++) {
        for (const int j : IndexRange(area)) {
          const float3 &v = result[i * area + j];
          std::copy_n(&v.x, 3, grids[i].disps[j]);
        }
      }
    }
    /* Keep the native sculpt tree alive on undeformed meshes. Tag every leaf
     * touching a changed point, including shared boundary vertices. */
    if (!grids && BKE_sculptsession_use_pbvh_draw(&ob, CTX_wm_region_view3d(C))) {
      bke::pbvh::Tree &tree = *bke::object::pbvh_get(ob);
      if (tree.type() == bke::pbvh::Type::Mesh) {
        const Span<bke::pbvh::MeshNode> nodes = tree.nodes<bke::pbvh::MeshNode>();
        IndexMaskMemory memory;
        const IndexMask leaves = bke::pbvh::all_leaf_nodes(tree, memory);
        const IndexMask dirty = IndexMask::from_predicate(
            leaves,
            memory,
            [&](const int i) {
              for (const int v : nodes[i].all_verts()) {
                if (current[v] != result[v]) {
                  return true;
                }
              }
              return false;
            },
            exec_mode::grain_size(8));
        mesh.vert_positions_for_write().copy_from(result);
        mesh.tag_positions_changed();
        tree.tag_positions_changed(dirty);
        tree.update_bounds_mesh(mesh.vert_positions());
        bke::pbvh::store_bounds_orig(tree);
        DEG_id_tag_update(&ob.id, ID_RECALC_SHADING);
        WM_main_add_notifier(NC_GEOM | ND_DATA, &mesh.id);
        return;
      }
    }
    if (!grids) {
      mesh.vert_positions_for_write().copy_from(result);
      mesh.tag_positions_changed();
    }
    BKE_sculptsession_free_pbvh(ob);
    DEG_id_tag_update(&mesh.id, ID_RECALC_GEOMETRY);
    DEG_id_tag_update(&ob.id, ID_RECALC_GEOMETRY);
    WM_main_add_notifier(NC_GEOM | ND_DATA, &mesh.id);
  }
};

/* Geometry undo normally records positions alone. Keep layer metadata in
 * the same history, and swap only the points that actually changed. The
 * immutable rest surface travels with the active stack instead of being
 * copied into each undo record. */
struct Change final : undo::LayerChange {
  IDProperty *saved = nullptr;
  Vector<int2> runs;
  bool share_channels = false;

  /* Only metadata changes can borrow immutable channels. Offset capture is
   * complete before the undo record is created. */
  static void move_channels(IDProperty &from, IDProperty &to)
  {
    for (const int id : indices(from, "order")) {
      IDProperty *src = layer(from, id);
      IDProperty *dst = layer(to, id);
      if (!src || !dst) {
        continue;
      }
      for (const char *name : {"indices", "offsets", "mask"}) {
        if (IDProperty *data = IDP_GetPropertyFromGroup(src, name)) {
          IDP_RemoveFromGroup(src, data);
          IDP_ReplaceInGroup(dst, data);
        }
      }
    }
  }
  Vector<float3> positions;
  int area = 0;
  int count = 0;

  explicit Change(IDProperty *stack, const bool keep_basis, bool share = false)
      : share_channels(share)
  {
    if (!stack) {
      return;
    }
    IDProperty *basis = IDP_GetPropertyFromGroup(stack, "basis");
    if (basis && !keep_basis) {
      IDP_RemoveFromGroup(stack, basis);
    }
    struct Detached {
      IDProperty *item, *data;
    };
    Vector<Detached> borrowed;
    if (share_channels) {
      for (const int id : indices(*stack, "order")) {
        IDProperty *item = layer(*stack, id);
        for (const char *name : {"indices", "offsets", "mask"}) {
          if (IDProperty *data = IDP_GetPropertyFromGroup(item, name)) {
            IDP_RemoveFromGroup(item, data);
            borrowed.append({item, data});
          }
        }
      }
    }
    saved = IDP_CopyProperty(stack);
    for (const Detached &pair : borrowed) {
      IDP_AddToGroup(pair.item, pair.data);
    }
    bytes += sizeof(Change) + sizeof(IDProperty) * indices(*stack, "order").size();
    if (basis && !keep_basis) {
      IDP_AddToGroup(stack, basis);
    }
    if (share_channels) {
      return;
    }
    for (const int id : indices(*stack, "order")) {
      if (const IDProperty *item = layer(*stack, id)) {
        bytes += indices(*item, "indices").size() * (sizeof(int) + sizeof(float3));
        if (const IDProperty *mask = IDP_GetPropertyFromGroup(item, "mask")) {
          bytes += sizeof(float) * mask->len;
        }
      }
    }
    if (basis && keep_basis) {
      bytes += sizeof(float) * basis->len;
    }
  }

  ~Change() override
  {
    if (saved) {
      IDP_FreeProperty(saved);
    }
  }

  void record(const Surface &surface, const Span<float3> result)
  {
    area = surface.area;
    count = result.size();
    for (const int i : result.index_range()) {
      if (surface.current[i] != result[i]) {
        if (runs.is_empty() || runs.last().x + runs.last().y != i) {
          runs.append(int2(i, 1));
        }
        else {
          runs.last().y++;
        }
        positions.append(surface.current[i]);
      }
    }
    bytes += runs.capacity() * sizeof(int2) + positions.capacity() * sizeof(float3);
  }

  void swap_state(bContext *C, Object &object) override
  {
    Mesh &mesh = *id_cast<Mesh *>(object.data);
    Surface surface(mesh);
    if (!runs.is_empty() && (!surface.read(object, *CTX_data_scene(C)) || surface.area != area ||
                             surface.current.size() != count))
    {
      return;
    }
    IDProperty *root = IDP_EnsureProperties(&mesh.id);
    IDProperty *current = stack_of(mesh);
    if (current && saved && !IDP_GetPropertyFromGroup(saved, "basis")) {
      IDProperty *basis = IDP_GetPropertyFromGroup(current, "basis");
      if (!basis) {
        return;
      }
      IDP_RemoveFromGroup(current, basis);
      IDP_AddToGroup(saved, basis);
      if (share_channels) {
        move_channels(*current, *saved);
      }
    }
    if (current) {
      IDP_RemoveFromGroup(root, current);
    }
    if (saved) {
      IDP_AddToGroup(root, saved);
    }
    saved = current;
    if (!runs.is_empty()) {
      Array<float3> result(surface.current);
      int j = 0;
      for (const int2 run : runs) {
        for (const int i : IndexRange(run.x, run.y)) {
          std::swap(positions[j++], result[i]);
        }
      }
      surface.publish(C, object, result);
    }
    WM_main_add_notifier(NC_GEOM | ND_DATA, &mesh.id);
  }
};

static void encode(IDProperty &item, const Span<float3> delta)
{
  Vector<int> ids;
  Vector<float> values;
  for (const int i : delta.index_range()) {
    if (!math::is_zero(delta[i])) {
      ids.append(i);
      values.extend(Span<float>(&delta[i].x, 3));
    }
  }
  store(item, "indices", ids.as_span());
  store(item, "offsets", values.as_span());
}

static void decode(const IDProperty &item, MutableSpan<float3> delta)
{
  delta.fill(float3(0));
  const Span<int> ids = indices(item, "indices");
  if (ids.size() > delta.size()) {
    return;
  }
  const auto values = IDP_group_lookup_float_array(item, "offsets", int(3 * ids.size()));
  if (!values) {
    return;
  }
  for (const int j : ids.index_range()) {
    if (delta.index_range().contains(ids[j])) {
      delta[ids[j]] = float3(values->data() + 3 * j);
    }
  }
}

static void composite(const IDProperty &stack,
                      const Span<float3> basis,
                      const Span<int> order,
                      MutableSpan<float3> result,
                      const IDProperty *pending = nullptr)
{
  const int active = integer(stack, "active");
  result.copy_from(basis);
  for (const int id : order) {
    const float weight = gain(stack, id);
    if (weight == 0.0f) {
      continue;
    }
    const IDProperty &item = *layer(stack, id);
    const IDProperty &channel = pending && id == active ? *pending : item;
    const Span<int> ids = indices(channel, "indices");
    const auto offsets = IDP_group_lookup_float_array(channel, "offsets", int(3 * ids.size()));
    const bool replace = integer(item, "replace");
    const auto mask = IDP_group_lookup_float_array(item, "mask", int(result.size()));
    if (!offsets) {
      continue;
    }
    for (const int j : ids.index_range()) {
      const int i = ids[j];
      if (!result.index_range().contains(i)) {
        continue;
      }
      const float factor = weight * (mask ? (*mask)[i] : 1.0f);
      const float3 delta(offsets->data() + 3 * j);
      if (replace) {
        result[i] += (basis[i] - result[i]) * std::min(std::abs(factor), 1.0f);
      }
      result[i] += factor * delta;
    }
  }
}

static void capture(IDProperty &stack,
                    const Span<int> order,
                    const Span<float3> basis,
                    const Span<float3> current,
                    MutableSpan<float3> scratch,
                    IDProperty *pending = nullptr)
{
  const int active = integer(stack, "active");
  const float weight = gain(stack, active);
  if (std::abs(weight) < 1e-5f) {
    return;
  }
  IDProperty &item = *layer(stack, active);
  if (integer(item, "locked")) {
    return;
  }
  composite(stack, basis, order, scratch);
  /* Stream the common additive case in cache-sized blocks. Keep the existing
   * sorted sparse entries, skipping untouched blocks without expanding an
   * entire dense layer or allocating a per-vertex influence vector. */
  const bool simple = !IDP_GetPropertyFromGroup(&item, "mask") &&
                      std::none_of(order.begin(), order.end(), [&](const int id) {
                        return integer(*layer(stack, id), "replace") != 0;
                      });
  if (simple) {
    const Span<int> previous = indices(item, "indices");
    const auto offsets = IDP_group_lookup_float_array(item, "offsets", int(3 * previous.size()));
    if (!previous.is_empty() && (!offsets || previous.size() > current.size())) {
      return;
    }
    Vector<int> ids;
    Vector<float> values;
    int j = 0;
    bool changed = false;
    for (int first = 0; first < current.size(); first += 1024) {
      const int end = std::min(int(current.size()), first + 1024);
      if (memcmp(current.data() + first, scratch.data() + first, sizeof(float3) * (end - first)) ==
          0)
      {
        const int start = j;
        while (j < previous.size() && previous[j] < end) {
          j++;
        }
        if (j > start) {
          ids.extend(previous.slice(start, j - start));
          values.extend(offsets->slice(3 * start, 3 * (j - start)));
        }
        continue;
      }
      changed = true;
      for (int i = first; i < end; i++) {
        float3 delta = (current[i] - scratch[i]) / weight;
        if (j < previous.size() && previous[j] == i) {
          delta += float3(offsets->data() + 3 * j);
          j++;
        }
        if (!math::is_zero(delta)) {
          ids.append(i);
          values.extend(Span<float>(&delta.x, 3));
        }
      }
    }
    if (changed) {
      store(pending ? *pending : item, "indices", ids.as_span());
      store(pending ? *pending : item, "offsets", values.as_span());
    }
    return;
  }
  Array<float3> delta(current.size());
  decode(item, delta);
  const auto mask = IDP_group_lookup_float_array(item, "mask", int(current.size()));
  Array<float> scale(current.size(), weight);
  bool after = false;
  for (const int id : order) {
    const IDProperty &upper = *layer(stack, id);
    if (after && integer(upper, "replace")) {
      const auto coverage = IDP_group_lookup_float_array(upper, "mask", int(current.size()));
      for (const int i : indices(upper, "indices")) {
        if (current.index_range().contains(i)) {
          scale[i] *= 1.0f -
                      std::min(1.0f,
                               std::abs(gain(stack, id)) * (coverage ? (*coverage)[i] : 1.0f));
        }
      }
    }
    after |= id == active;
  }
  Array<float3> lower;
  if (integer(item, "replace")) {
    lower.reinitialize(current.size());
    composite(stack, basis, order.take_front(order.first_index(active)), lower);
  }
  for (const int i : current.index_range()) {
    const float effective = scale[i] * (mask ? (*mask)[i] : 1.0f);
    if (std::abs(effective) > 1e-5f && current[i] != scratch[i]) {
      if (!lower.is_empty() && math::is_zero(delta[i])) {
        const float factor = weight * (mask ? (*mask)[i] : 1.0f);
        delta[i] = (lower[i] - basis[i]) * (std::min(std::abs(factor), 1.0f) / factor);
      }
      delta[i] += (current[i] - scratch[i]) / effective;
    }
  }
  encode(pending ? *pending : item, delta);
}

/* Sample the stored highest-level sculpt mask at a displacement grid point.
 * Paint grids may be at a different level from the MDisps array. */
static float sample_grid(Span<float> values, const int size, const int i, const int out_size)
{
  const float scale = float(size - 1) / (out_size - 1);
  const float x = (i % out_size) * scale, y = (i / out_size) * scale;
  const int a = std::min(int(x), size - 2), b = std::min(int(y), size - 2);
  const int j = a + b * size;
  return math::interpolate(math::interpolate(values[j], values[j + 1], x - a),
                           math::interpolate(values[j + size], values[j + size + 1], x - a),
                           y - b);
}

static bool grid_mask(const Surface &surface, MutableSpan<float> values)
{
  const Mesh &mesh = surface.mesh;
  const auto *mask = static_cast<const GridPaintMask *>(
      CustomData_get_layer(&mesh.corner_data, CD_GRID_PAINT_MASK));
  if (!mask) {
    return false;
  }
  const int out_size = int(std::sqrt(surface.area));
  for (const int g : IndexRange(mesh.corners_num)) {
    if (!mask[g].data || mask[g].level == 0 || mask[g].level > 15) {
      return false;
    }
    const int size = (1 << (mask[g].level - 1)) + 1;
    for (const int i : IndexRange(surface.area)) {
      values[g * surface.area + i] = sample_grid(
          Span<float>(mask[g].data, size * size), size, i, out_size);
    }
  }
  return true;
}

/* Subdivide each channel with Blender's Multires reshape, so the resulting
 * offsets live in the new tangent frames. Do all fallible work on local copies
 * before changing the source. */
static bool refine_channel(Object &ob,
                           MultiresModifierData &modifier,
                           MultiresSubdivideModeType mode,
                           const Span<float3> input,
                           const int area,
                           MutableSpan<float3> output)
{
  Mesh *mesh = BKE_mesh_copy_for_eval(*id_cast<Mesh *>(ob.data));
  Object *copy = id_cast<Object *>(BKE_id_copy_ex(nullptr, &ob.id, nullptr, LIB_ID_COPY_LOCALIZE));
  copy->data = &mesh->id;
  copy->mode = OB_MODE_OBJECT;
  auto *mmd = reinterpret_cast<MultiresModifierData *>(
      BKE_modifiers_findby_name(copy, modifier.modifier.name));
  auto *grids = static_cast<MDisps *>(
      CustomData_get_layer_for_write(&mesh->corner_data, CD_MDISPS, mesh->corners_num));
  bool ok = grids && mmd;
  if (ok) {
    for (const int g : IndexRange(mesh->corners_num)) {
      for (const int i : IndexRange(area)) {
        std::copy_n(&input[g * area + i].x, 3, grids[g].disps[i]);
      }
    }
    multiresModifier_subdivide(copy, mmd, mode);
    const auto *refined = static_cast<const MDisps *>(
        CustomData_get_layer(&mesh->corner_data, CD_MDISPS));
    const int new_area = output.size() / mesh->corners_num;
    ok = refined && mmd->totlvl == modifier.totlvl + 1;
    for (int g = 0; ok && g < mesh->corners_num; g++) {
      ok = refined[g].totdisp == new_area && refined[g].disps;
      for (int i = 0; ok && i < new_area; i++) {
        const float3 value(refined[g].disps[i]);
        ok = std::isfinite(math::length_squared(value));
        output[g * new_area + i] = value;
      }
    }
  }
  BKE_id_free(nullptr, copy);
  BKE_id_free(nullptr, mesh);
  return ok;
}

static bool refine(Scene &scene,
                   Object &ob,
                   MultiresModifierData &modifier,
                   MultiresSubdivideModeType mode,
                   ReportList *reports)
{
  Mesh &mesh = *id_cast<Mesh *>(ob.data);
  IDProperty *stack = stack_of(mesh);
  if (!stack) {
    multiresModifier_subdivide(&ob, &modifier, mode);
    return true;
  }
  const int area = integer(*stack, "grid_area");
  const int width = int(std::sqrt(std::max(area, 0)));
  const int next_width = 2 * width - 1;
  const int64_t total = int64_t(next_width) * next_width * mesh.corners_num;
  if (width < 2 || width * width != area || total <= 0 || total > INT_MAX / 3 || mesh.id.us != 1 ||
      integer(*stack, "version") != 1)
  {
    BKE_report(
        reports, RPT_ERROR, "Requires a single-user Multires stack at its original resolution");
    return false;
  }
  Surface surface(mesh);
  if (!surface.read(ob, scene, true) || surface.area != area) {
    BKE_report(
        reports, RPT_ERROR, "Restore the layered Multires grid resolution before subdividing");
    return false;
  }
  const Span<int> order = indices(*stack, "order");
  const auto stored = IDP_group_lookup_float_array(*stack, "basis", 3 * surface.current.size());
  if (!stored || !order.contains(integer(*stack, "active"))) {
    return false;
  }
  for (const int id : order) {
    if (!layer(*stack, id) || integer(*layer(*stack, id), "replace")) {
      BKE_report(reports, RPT_ERROR, "Convert Replace layers to additive before subdividing");
      return false;
    }
  }
  const Span<float3> basis = stored->cast<float3>();
  Array<float3> scratch(basis.size());
  capture(*stack, order, basis, surface.current, scratch);
  std::unique_ptr<IDProperty, bke::idprop::IDPropertyDeleter> next(IDP_CopyProperty(stack));
  Array<float3> rest(total), result(total);
  if (!refine_channel(ob, modifier, mode, basis, area, rest)) {
    return false;
  }
  store(*next, "basis", rest.as_span().cast<float>());
  store(*next, "grid_area", next_width * next_width);
  for (const int id : order) {
    IDProperty &item = *layer(*next, id);
    decode(item, scratch);
    for (const int i : basis.index_range()) {
      scratch[i] += basis[i];
    }
    if (!refine_channel(ob, modifier, mode, scratch, area, result)) {
      return false;
    }
    for (const int i : result.index_range()) {
      result[i] -= rest[i];
    }
    encode(item, result);
    const auto mask = IDP_group_lookup_float_array(item, "mask", basis.size());
    if (mask) {
      Array<float> coverage(total);
      const int new_area = next_width * next_width;
      for (const int g : IndexRange(mesh.corners_num)) {
        for (const int i : IndexRange(new_area)) {
          coverage[g * new_area + i] = sample_grid(
              mask->slice(g * area, area), width, i, next_width);
        }
      }
      store(item, "mask", coverage.as_span());
    }
  }
  const int level = modifier.totlvl;
  multiresModifier_subdivide(&ob, &modifier, mode);
  if (modifier.totlvl != level + 1) {
    return false;
  }
  /* Recompose using the new masks, which can differ slightly from
   * subdivision of an already masked surface. */
  composite(*next, rest, order, result);
  Surface refined(mesh);
  if (!refined.read(ob, scene, true) || refined.current.size() != total) {
    return false;
  }
  for (const int g : IndexRange(mesh.corners_num)) {
    for (const int i : IndexRange(refined.area)) {
      std::copy_n(&result[g * refined.area + i].x, 3, refined.grids[g].disps[i]);
    }
  }
  IDP_ReplaceInGroup(mesh.id.properties, next.release());
  DEG_id_tag_update(&mesh.id, ID_RECALC_GEOMETRY);
  return true;
}

/* One local refinement pass. Keep original vertices, boundaries, face set
 * borders and masked endpoints. Mirror protection across matching vertices. */
static Mesh *adaptive_copy(Mesh &mesh, Object &source, ReportList *reports)
{
  const auto attrs = mesh.attributes();
  const auto hidden = *attrs.lookup_or_default<bool>(".hide_vert", bke::AttrDomain::Point, false);
  const auto mask = *attrs.lookup_or_default<float>(".sculpt_mask", bke::AttrDomain::Point, 0.0f);
  const auto groups = *attrs.lookup_or_default<int>(".sculpt_face_set", bke::AttrDomain::Face, 0);
  const auto coords = mesh.vert_positions();
  const auto normals = mesh.vert_normals();
  Array<bool> protect(coords.size());
  for (const int i : coords.index_range()) {
    protect[i] = hidden[i] || mask[i] > 0;
  }
  const int symmetry = mesh_symmetry_xyz_get(source);
  if (symmetry) {
    KDTree<float3> *tree = kdtree_new<float3>(coords.size());
    for (const int i : coords.index_range()) {
      kdtree_insert(tree, i, coords[i]);
    }
    kdtree_balance(tree);
    for (const int i : coords.index_range()) {
      if (!protect[i]) {
        continue;
      }
      for (int pass = 1; pass <= symmetry; pass++) {
        if ((pass & symmetry) != pass) {
          continue;
        }
        const float3 p = coords[i] *
                         float3(pass & 1 ? -1 : 1, pass & 2 ? -1 : 1, pass & 4 ? -1 : 1);
        const int j = kdtree_find_nearest<float3>(tree, p, nullptr);
        if (j >= 0 &&
            math::distance_squared(p, coords[j]) < 1e-6f * math::square(mesh.remesh_voxel_size))
        {
          protect[j] = true;
        }
      }
    }
    kdtree_free(tree);
  }
  BMeshCreateParams create{};
  BMeshFromMeshParams params{};
  params.calc_face_normal = true;
  BMesh *bm = BKE_mesh_to_bmesh_ex(&mesh, &create, &params);
  BM_mesh_elem_index_ensure(bm, BM_VERT | BM_FACE);
  BMIter iter;
  BMEdge *edge;
  Vector<BMEdge *> edges;
  BM_ITER_MESH (edge, &iter, bm, BM_EDGES_OF_MESH) {
    if (!BM_edge_is_manifold(edge) || BM_elem_flag_test(edge, BM_ELEM_SEAM)) {
      continue;
    }
    const int a = BM_elem_index_get(edge->v1), b = BM_elem_index_get(edge->v2);
    const int f = BM_elem_index_get(edge->l->f), g = BM_elem_index_get(edge->l->radial_next->f);
    if (protect[a] || protect[b] || groups[f] != groups[g]) {
      continue;
    }
    const float bend = std::clamp(1.0f - math::dot(normals[a], normals[b]), 0.0f, 1.0f);
    const float target = mesh.remesh_voxel_size / (1.0f + 2.0f * std::sqrt(bend));
    if (math::distance_squared(coords[a], coords[b]) > target * target) {
      edges.append(edge);
    }
  }
  if (edges.is_empty()) {
    BM_mesh_free(bm);
    BKE_report(reports, RPT_WARNING, "No eligible edges. Decrease size or clear the sculpt mask");
    return nullptr;
  }
  for (BMEdge *e : edges) {
    BM_elem_flag_enable(e->l->f, BM_ELEM_TAG);
    BM_elem_flag_enable(e->l->radial_next->f, BM_ELEM_TAG);
    BM_edge_split(bm, e, e->v1, nullptr, .5f);
  }
  BM_mesh_triangulate(bm,
                      MOD_TRIANGULATE_QUAD_BEAUTY,
                      MOD_TRIANGULATE_NGON_BEAUTY,
                      4,
                      true,
                      nullptr,
                      nullptr,
                      nullptr);
  Mesh *result = BKE_mesh_from_bmesh_for_eval_nomain(bm, nullptr, &mesh);
  BM_mesh_free(bm);
  return result;
}

/* Copy the mesh first. Animation, rig and modifier ownership stay with the
 * source. Temporary point attributes use Blender's barycentric remesh transfer. */
static wmOperatorStatus copy_result(bContext *C,
                                    wmOperator *op,
                                    Object &source,
                                    const int action,
                                    const IDProperty &stack,
                                    const Span<float3> basis,
                                    const Span<int> order)
{
  Main *bmain = CTX_data_main(C);
  Mesh &mesh = *id_cast<Mesh *>(source.data);
  Mesh *result = nullptr;
  if (ELEM(action, Voxel, Uniform, Adaptive)) {
    if (mesh.remesh_voxel_size <= 0.0f || mesh.faces_num == 0) {
      BKE_report(op->reports, RPT_ERROR, "Set a positive voxel size and use a closed surface");
      return OPERATOR_CANCELLED;
    }
    Mesh *rest = BKE_mesh_copy_for_eval(mesh);
    rest->vert_positions_for_write().copy_from(basis);
    rest->tag_positions_changed();
    Mesh *remeshed = nullptr;
    if (action == Adaptive) {
      remeshed = adaptive_copy(*rest, source, op->reports);
    }
    else if (action == Uniform) {
      ModifierData report{};
      report.type = eModifierType_Remesh;
      STRNCPY(report.name, "Uniform Sculpt Copy");
      const float size = mesh.remesh_voxel_size;
      remeshed = remesh_uniform_triangles(
          *rest, size, size * .25f, float(M_PI_4), &source, report, "Size", {false, true});
      if (report.error) {
        BKE_report(op->reports, remeshed ? RPT_WARNING : RPT_ERROR, report.error);
        MEM_delete(report.error);
      }
    }
    else {
      remeshed = BKE_mesh_remesh_voxel(
          rest, mesh.remesh_voxel_size, mesh.remesh_voxel_adaptivity, 0.0f, op->reports);
    }
    if (!remeshed || !remeshed->verts_num) {
      BKE_id_free(nullptr, rest);
      if (remeshed) {
        BKE_id_free(nullptr, remeshed);
      }
      return OPERATOR_CANCELLED;
    }
    auto attributes = rest->attributes_for_write();
    const auto reject = [&](const char *reason) {
      BKE_id_free(nullptr, rest);
      BKE_id_free(nullptr, remeshed);
      BKE_report(op->reports, RPT_ERROR, reason);
      return OPERATOR_CANCELLED;
    };
    for (const int id : order) {
      const std::string name = ".bp_transfer_" + std::to_string(id);
      if (attributes.contains(name) || attributes.contains(name + "_mask")) {
        return reject("Rename the conflicting layer transfer attribute before remeshing");
      }
    }
    const char *metric = "Sculpt Transfer Error";
    if (attributes.contains(metric)) {
      attributes.remove(metric);
    }
    bke::BVHTreeFromMesh tree = rest->bvh_corner_tris();
    if (!tree.tree) {
      return reject("No source triangles for layer transfer");
    }
    const Span<float3> coords = remeshed->vert_positions();
    Array<float> error(coords.size());
    const float limit = 2.0f * mesh.remesh_voxel_size;
    threading::parallel_for(coords.index_range(), 512, [&](IndexRange range) {
      for (const int i : range) {
        BVHTreeNearest hit{};
        hit.index = -1;
        hit.dist_sq = limit * limit;
        const int index = BLI_bvhtree_find_nearest(
            tree.tree, coords[i], &hit, tree.nearest_callback, &tree);
        error[i] = index == -1 ? -1.0f : std::sqrt(hit.dist_sq) / limit;
      }
    });
    if (error.as_span().contains(-1.0f)) {
      return reject("Layer projection exceeds two target lengths. Reduce size or adaptivity");
    }

    Array<float3> delta(basis.size());
    for (const int id : order) {
      const IDProperty &item = *layer(stack, id);
      decode(item, delta);
      const std::string name = ".bp_transfer_" + std::to_string(id);
      bke::SpanAttributeWriter<float3> offsets = attributes.lookup_or_add_for_write_span<float3>(
          name, bke::AttrDomain::Point);
      offsets.span.copy_from(delta);
      offsets.finish();
      const auto mask = IDP_group_lookup_float_array(item, "mask", int(basis.size()));
      if (mask) {
        bke::SpanAttributeWriter<float> coverage = attributes.lookup_or_add_for_write_span<float>(
            name + "_mask", bke::AttrDomain::Point);
        coverage.span.copy_from(*mask);
        coverage.finish();
      }
    }
    bke::mesh_remesh_reproject_attributes(*rest, *remeshed);
    BKE_id_free(nullptr, rest);
    result = id_cast<Mesh *>(BKE_id_copy(bmain, &mesh.id));
    BKE_mesh_nomain_to_mesh(remeshed, result, nullptr);
    if (!stack_of(*result)) {
      BKE_id_free(bmain, result);
      BKE_report(op->reports, RPT_ERROR, "Remeshed copy lost layer data");
      return OPERATOR_CANCELLED;
    }
    IDProperty &dest = *stack_of(*result);
    const Array<float3> new_basis(result->vert_positions());
    store(dest, "basis", new_basis.as_span().cast<float>());
    store(dest, "topology", StringRefNull(topology_key(*result)));
    auto transferred = result->attributes_for_write();
    auto quality = transferred.lookup_or_add_for_write_span<float>(metric, bke::AttrDomain::Point);
    quality.span.copy_from(error);
    quality.finish();
    for (const int id : order) {
      IDProperty &item = *layer(dest, id);
      const std::string name = ".bp_transfer_" + std::to_string(id);
      {
        const VArraySpan<float3> offsets = *transferred.lookup<float3>(name);
        if (offsets.size() != result->verts_num) {
          BKE_id_free(bmain, result);
          BKE_report(op->reports, RPT_ERROR, "Layer projection failed");
          return OPERATOR_CANCELLED;
        }
        encode(item, offsets);
        const VArraySpan<float> coverage = *transferred.lookup<float>(name + "_mask");
        if (!coverage.is_empty()) {
          store(item, "mask", Span<float>(coverage));
        }
      }
      transferred.remove(name);
      transferred.remove(name + "_mask");
    }
    composite(dest, new_basis, order, result->vert_positions_for_write());
    result->tag_positions_changed();
  }
  else {
    result = id_cast<Mesh *>(BKE_id_copy(bmain, &mesh.id));
    IDP_FreeFromGroup(result->id.properties, stack_of(*result));
  }
  const char *name = action == Adaptive ? "Refined Layers" :
                     action == Uniform  ? "Triangle Layers" :
                     action == Voxel    ? "Remeshed Layers" :
                     action == Keys     ? "Sculpt Keys" :
                                          "Baked Sculpt";
  Object *copy = BKE_object_add_only_object(bmain, OB_MESH, name);
  copy->data = &result->id;
  BKE_object_apply_mat4(copy, source.object_to_world().ptr(), false, false);
  float dims[3];
  BKE_object_dimensions_get(&source, dims);
  copy->loc[0] += 1.1f * dims[0];
  BKE_object_materials_sync_length(bmain, copy, &result->id);
  if (action == Keys) {
    result->vert_positions_for_write().copy_from(basis);
    result->tag_positions_changed();
    BKE_object_shapekey_insert(bmain, copy, "Basis", false);
    Array<float3> delta(basis.size());
    for (const int id : order) {
      const IDProperty &item = *layer(stack, id);
      const auto label = IDP_group_lookup_string(item, "name");
      KeyBlock *block = BKE_object_shapekey_insert(
          bmain, copy, label ? label->c_str() : "Layer", false);
      decode(item, delta);
      const auto mask = IDP_group_lookup_float_array(item, "mask", int(basis.size()));
      auto *coords = static_cast<float3 *>(block->data);
      for (const int i : basis.index_range()) {
        coords[i] = basis[i] + delta[i] * (mask ? (*mask)[i] : 1.0f);
      }
      block->slidermin = -2.0f;
      block->slidermax = 2.0f;
      block->curval = gain(stack, id);
    }
  }
  BKE_collection_object_add_from(bmain, CTX_data_scene(C), &source, copy);
  DEG_relations_tag_update(bmain);
  DEG_id_tag_update(&copy->id, ID_RECALC_TRANSFORM | ID_RECALC_GEOMETRY);
  WM_main_add_notifier(NC_SCENE | ND_OB_ACTIVE, CTX_data_scene(C));
  return OPERATOR_FINISHED;
}

static bool poll(bContext *C)
{
  if (!sculpt_mode_poll(C)) {
    return false;
  }
  Object *ob = CTX_data_active_object(C);
  Mesh &mesh = *id_cast<Mesh *>(ob->data);
  return !ob->runtime->sculpt_session->bm && !mesh.key && !ID_IS_LINKED(&mesh.id) &&
         mesh.id.us == 1;
}

/* Numeric buttons write the percentage through RNA. Keep the pre-drag surface separate
 * from the live mesh, including any stroke still waiting to be captured. */
struct InfluenceDrag {
  Object &object;
  Mesh &mesh;
  IDProperty &stack;
  Vector<int> order;
  Vector<float> initial;
  Vector<float> last;
  Array<float3> original;
  Array<float3> result;
  int area = 0;
  std::unique_ptr<Change> change;
  /* Capture into separate channels so cancellation leaves the stored stroke data intact. */
  std::unique_ptr<IDProperty, bke::idprop::IDPropertyDeleter> pending;

  InfluenceDrag(Object &ob, Mesh &mesh, IDProperty &stack)
      : object(ob), mesh(mesh), stack(stack), order(indices(stack, "order"))
  {
  }

  void begin(Scene &scene)
  {
    bool valid = true;
    for (const int id : order) {
      IDProperty *item = layer(stack, id);
      valid &= item != nullptr;
      initial.append(item ? IDP_group_lookup_float(*item, "influence").value_or(1.0f) : 0.0f);
    }
    last = initial;
    Surface surface(mesh);
    if (!valid || !surface.read(object, scene) || integer(stack, "grid_area") != surface.area ||
        integer(stack, "version") != 1 || !topology_matches(mesh, stack) ||
        !order.contains(integer(stack, "active")))
    {
      return;
    }
    const auto basis = IDP_group_lookup_float_array(stack, "basis", 3 * surface.current.size());
    if (!basis) {
      return;
    }
    area = surface.area;
    original = area ? std::move(surface.grid_storage) : Array<float3>(surface.current);
    result.reinitialize(original.size());
    pending = bke::idprop::create_group("pending");
    capture(stack, order, basis->cast<float3>(), original, result, pending.get());
    if (!IDP_GetPropertyFromGroup(pending.get(), "indices")) {
      pending.reset();
    }
    change = std::make_unique<Change>(&stack, false, true);
  }

  void update(bContext *C)
  {
    bool changed = false;
    for (const int i : order.index_range()) {
      IDProperty *item = layer(stack, order[i]);
      IDProperty *prop = item ? IDP_GetPropertyTypeFromGroup(item, "influence", IDP_FLOAT) : nullptr;
      if (!prop) {
        continue;
      }
      /* Esc restores the UI percentage. Undo any float round-trip at the starting value. */
      if (!change || IDP_float_get(prop) == initial[i] * 100.0f / 100.0f) {
        IDP_float_set(prop, initial[i]);
      }
      changed |= last[i] != IDP_float_get(prop);
      last[i] = IDP_float_get(prop);
    }
    if (!changed) {
      return;
    }
    Surface surface(mesh);
    if (area) {
      if (!surface.bind_grids() || surface.area != area ||
          mesh.corners_num * area != original.size())
      {
        return;
      }
    }
    else {
      surface.current = mesh.vert_positions();
      if (surface.current.size() != original.size()) {
        return;
      }
    }
    if (last == initial) {
      surface.publish(C, object, original);
      return;
    }
    const auto basis = IDP_group_lookup_float_array(stack, "basis", 3 * original.size());
    composite(stack, basis->cast<float3>(), order, result, pending.get());
    surface.publish(C, object, result);
  }

  void finish(bContext *C)
  {
    update(C);
    if (!change || last == initial) {
      return;
    }
    if (pending) {
      IDProperty &active = *layer(stack, integer(stack, "active"));
      for (const char *name : {"indices", "offsets"}) {
        IDProperty *channel = IDP_GetPropertyFromGroup(pending.get(), name);
        IDP_RemoveFromGroup(pending.get(), channel);
        IDP_ReplaceInGroup(&active, channel);
      }
    }
    Surface before(mesh);
    before.area = area;
    before.current = original;
    change->record(before, result);
    undo::push_layer_change(*CTX_data_scene(C), object, nullptr, std::move(change));
  }
};

static void *influence_begin(bContext *C, const ui::BlockInteraction_Params *params, void *arg)
{
  Object &ob = *static_cast<Object *>(arg);
  Mesh &mesh = *id_cast<Mesh *>(ob.data);
  IDProperty *stack = stack_of(mesh);
  /* Other numeric buttons share the same panel block. Layer controls use negative IDs. */
  if (!stack || !params->unique_retval_ids_len || params->unique_retval_ids[0] >= 0) {
    return nullptr;
  }
  auto drag = std::make_unique<InfluenceDrag>(ob, mesh, *stack);
  drag->begin(*CTX_data_scene(C));
  return drag.release();
}

static void influence_update(bContext *C, const ui::BlockInteraction_Params *, void *, void *data)
{
  if (auto *drag = static_cast<InfluenceDrag *>(data)) {
    drag->update(C);
  }
}

static void influence_end(bContext *C, const ui::BlockInteraction_Params *, void *, void *data)
{
  if (std::unique_ptr<InfluenceDrag> drag{static_cast<InfluenceDrag *>(data)}) {
    drag->finish(C);
  }
}

static wmOperatorStatus execute(bContext *C, wmOperator *op)
{
  Object &ob = *CTX_data_active_object(C);
  Scene &scene = *CTX_data_scene(C);
  Mesh &mesh = *id_cast<Mesh *>(ob.data);
  const int action = RNA_enum_get(op->ptr, "action");
  IDProperty *stack = stack_of(mesh);
  if (!stack && !ELEM(action, Add, Height)) {
    return OPERATOR_CANCELLED;
  }
  if (action == Bake) {
    auto change = std::make_unique<Change>(stack, true);
    IDP_FreeFromGroup(mesh.id.properties, stack);
    DEG_id_tag_update(&mesh.id, ID_RECALC_GEOMETRY);
    WM_main_add_notifier(NC_GEOM | ND_DATA, &mesh.id);
    undo::push_layer_change(scene, ob, op, std::move(change));
    return OPERATOR_FINISHED;
  }
  Surface surface(mesh);
  if (!surface.read(ob, scene)) {
    BKE_report(op->reports, RPT_ERROR, "Initialize the sculpt surface before adding a layer");
    return OPERATOR_CANCELLED;
  }
  const int count = surface.current.size();
  if (surface.grids && ELEM(action, Adaptive, Uniform, Voxel, Keys, BakedCopy, Mirror, Height)) {
    BKE_report(op->reports, RPT_ERROR, "This operation needs a regular mesh mask");
    return OPERATOR_CANCELLED;
  }
  Array<float3> height;
  if (action == Height) {
    const std::string source = RNA_string_get(op->ptr, "attribute");
    const auto attr = mesh.attributes().lookup<float>(source, bke::AttrDomain::Point);
    if (!attr) {
      return OPERATOR_CANCELLED;
    }
    const float scale = RNA_float_get(op->ptr, "height_scale");
    const Span<float3> normals = mesh.vert_normals();
    const VArraySpan<float> mask = *mesh.attributes().lookup_or_default<float>(
        ".sculpt_mask", bke::AttrDomain::Point, 0.0f);
    const VArraySpan<bool> hidden = *mesh.attributes().lookup_or_default<bool>(
        ".hide_vert", bke::AttrDomain::Point, false);
    height.reinitialize(count);
    for (const int i : height.index_range()) {
      const float value = attr.varray[i];
      height[i] = hidden[i] || !std::isfinite(value) ?
                      float3(0) :
                      normals[i] * (value * scale * (1.0f - mask[i]));
    }
  }
  if (!stack) {
    IDProperty *root = IDP_EnsureProperties(&mesh.id);
    if (IDP_GetPropertyFromGroup(root, key)) {
      return OPERATOR_CANCELLED;
    }
    stack = bke::idprop::create_group(key).release();
    IDP_AddToGroup(root, stack);
    store(*stack, "version", 1);
    store(*stack, "grid_area", surface.area);
    store(*stack, "basis", surface.current.cast<float>());
  }
  const auto data = IDP_group_lookup_float_array(*stack, "basis", 3 * count);
  if (!data || !topology_matches(mesh, *stack) || integer(*stack, "version") != 1 ||
      integer(*stack, "grid_area") != surface.area)
  {
    BKE_report(
        op->reports, RPT_ERROR, "Sculpt layer topology changed, restore it or bake the stack");
    return OPERATOR_CANCELLED;
  }
  if (!IDP_group_lookup_string(*stack, "topology")) {
    store(*stack, "topology", StringRefNull(topology_key(mesh)));
  }
  const Span<float3> basis = data->cast<float3>();
  Vector<int> order(indices(*stack, "order"));
  int active = integer(*stack, "active");
  const int target = RNA_int_get(op->ptr, "layer");
  const int id = target == 0 ? active : target;
  if ((!order.is_empty() && !order.contains(active)) ||
      (!ELEM(action, Add, Height) && !order.contains(id)))
  {
    return OPERATOR_CANCELLED;
  }
  for (const int index : order) {
    if (!layer(*stack, index)) {
      return OPERATOR_CANCELLED;
    }
  }
  Array<float3> result(count);
  const int pos = order.as_span().first_index_try(id);
  IDProperty *item = layer(*stack, id);
  if ((action == Merge && pos < 1) || (action == Down && pos == 0) ||
      (action == Up && pos + 1 >= order.size()))
  {
    return OPERATOR_CANCELLED;
  }
  if (item && integer(*item, "locked") &&
      ELEM(action, Merge, Remove, Erase, Mask, Unmask, Mirror, SmoothLayer))
  {
    BKE_report(op->reports, RPT_WARNING, "Unlock this layer first");
    return OPERATOR_CANCELLED;
  }
  if (action == Merge &&
      (integer(*layer(*stack, order[pos - 1]), "locked") || integer(*stack, "solo") ||
       integer(*item, "replace") || integer(*layer(*stack, order[pos - 1]), "replace")))
  {
    BKE_report(
        op->reports, RPT_WARNING, "Merging needs unlocked additive layers outside solo mode");
    return OPERATOR_CANCELLED;
  }
  if (!order.is_empty()) {
    capture(*stack, order, basis, surface.current, result);
  }

  if (ELEM(action, Keys, Adaptive, Uniform, Voxel, BakedCopy)) {
    if (action == Keys) {
      for (const int index : order) {
        if (integer(*layer(*stack, index), "replace")) {
          BKE_report(op->reports, RPT_ERROR, "Shape key conversion requires additive layers");
          return OPERATOR_CANCELLED;
        }
      }
    }
    return copy_result(C, op, ob, action, *stack, basis, order);
  }
  auto change = std::make_unique<Change>(
      order.is_empty() ? nullptr : stack,
      action == Remove && order.size() == 1,
      ELEM(action, Select, Edit, Visibility, Lock, GroupVisibility, Solo, Up, Down));
  if (ELEM(action, Add, Duplicate, Height)) {
    const int next = integer(*stack, "next", 1);
    const std::string name = "layer_" + std::to_string(next);
    IDProperty *created = bke::idprop::create_group(name).release();
    if (action == Duplicate) {
      IDP_MergeGroup(created, item, true);
    }
    else {
      store(*created, "influence", 1.0f);
      if (action == Height) {
        encode(*created, height);
      }
    }
    const std::string label = RNA_string_get(op->ptr, "name");
    store(
        *created, "name", StringRefNull(label.empty() ? "Layer " + std::to_string(next) : label));
    IDP_AddToGroup(stack, created);
    order.append(next);
    active = next;
    store(*stack, "next", next + 1);
    store(*stack, "solo", 0);
  }
  else if (action == Select) {
    active = id;
    if (integer(*stack, "solo")) {
      store(*stack, "solo", id);
    }
  }
  else if (action == Edit) {
    const std::string label = RNA_string_get(op->ptr, "name");
    if (!label.empty()) {
      store(*item, "name", StringRefNull(label));
    }
    if (RNA_struct_property_is_set(op->ptr, "group")) {
      const std::string group = RNA_string_get(op->ptr, "group");
      int hidden = 0;
      for (const int index : order) {
        const IDProperty &other = *layer(*stack, index);
        if (!group.empty() && IDP_group_lookup_string(other, "group").value_or("") == group) {
          hidden = integer(other, "group_hidden");
          break;
        }
      }
      store(*item, "group", StringRefNull(group));
      store(*item, "group_hidden", hidden);
    }
    store(*item, "influence", RNA_float_get(op->ptr, "influence"));
    store(*item, "replace", int(RNA_boolean_get(op->ptr, "replace")));
  }
  else if (action == Visibility || action == Lock) {
    const char *prop = action == Visibility ? "hidden" : "locked";
    store(*item, prop, int(!integer(*item, prop)));
  }
  else if (action == GroupVisibility) {
    const std::string group = IDP_group_lookup_string(*item, "group").value_or("");
    const int hidden = !integer(*item, "group_hidden");
    for (const int index : order) {
      IDProperty &other = *layer(*stack, index);
      if (!group.empty() && IDP_group_lookup_string(other, "group").value_or("") == group) {
        store(other, "group_hidden", hidden);
      }
    }
  }
  else if (action == Mirror) {
    KDTree<float3> *tree = kdtree_new<float3>(count);
    for (const int i : basis.index_range()) {
      kdtree_insert(tree, i, basis[i]);
    }
    kdtree_balance(tree);
    const auto mask = IDP_group_lookup_float_array(*item, "mask", count);
    Array<float> coverage(mask ? count : 0);
    Array<float3> delta(count);
    decode(*item, delta);
    const float3 flip(-1, 1, 1);
    for (const int i : basis.index_range()) {
      const int j = kdtree_find_nearest<float3>(tree, flip * basis[i], nullptr);
      result[i] = delta[j] * flip;
      if (mask) {
        coverage[i] = (*mask)[j];
      }
    }
    kdtree_free(tree);
    encode(*item, result);
    if (mask) {
      store(*item, "mask", coverage.as_span());
    }
  }
  else if (action == Solo) {
    store(*stack, "solo", integer(*stack, "solo") == id ? 0 : id);
    active = id;
  }
  else if (action == Up || action == Down) {
    std::swap(order[pos], order[pos + (action == Up ? 1 : -1)]);
  }
  else if (action == SmoothLayer) {
    Array<float3> delta(count);
    decode(*item, delta);
    result.as_mutable_span().copy_from(delta);
    if (surface.grids) {
      /* Grid border samples are shared between tangent frames. Preserve
       * them exactly, including the shared corner of all incident grids. */
      const int width = int(std::sqrt(surface.area));
      if (width * width != surface.area || width < 3) {
        BKE_report(op->reports, RPT_WARNING, "Subdivide before smoothing grid interiors");
        return OPERATOR_CANCELLED;
      }
      Array<float> mask(count, 0.0f);
      if (!grid_mask(surface, mask)) {
        mask.fill(0.0f);
      }
      threading::parallel_for(IndexRange(mesh.corners_num), 128, [&](IndexRange range) {
        for (const int g : range) {
          for (int y = 1; y < width - 1; y++) {
            for (int x = 1; x < width - 1; x++) {
              const int i = g * surface.area + y * width + x;
              result[i] = delta[i] * .5f + .125f * (delta[i - 1] + delta[i + 1] +
                                                    delta[i - width] + delta[i + width]);
              result[i] = math::interpolate(result[i], delta[i], mask[i]);
            }
          }
        }
      });
    }
    else {
      const auto hidden = *mesh.attributes().lookup_or_default<bool>(
          ".hide_vert", bke::AttrDomain::Point, false);
      const auto mask = *mesh.attributes().lookup_or_default<float>(
          ".sculpt_mask", bke::AttrDomain::Point, 0.0f);
      Array<int> degree(count, 0);
      result.fill(float3(0));
      for (const int2 edge : mesh.edges()) {
        if (!hidden[edge.x] && !hidden[edge.y]) {
          result[edge.x] += delta[edge.y];
          result[edge.y] += delta[edge.x];
          degree[edge.x]++;
          degree[edge.y]++;
        }
      }
      for (const int i : result.index_range()) {
        result[i] = degree[i] ? math::interpolate(
                                    delta[i], result[i] / float(degree[i]), .5f * (1 - mask[i])) :
                                delta[i];
      }
    }
    encode(*item, result);
  }
  else if (action == Mask || action == Erase) {
    Array<float> mask(count, 0.0f);
    if (surface.grids) {
      if (!grid_mask(surface, mask)) {
        BKE_report(op->reports, RPT_ERROR, "Paint a Multires mask first");
        return OPERATOR_CANCELLED;
      }
    }
    else {
      mesh.attributes()
          .lookup_or_default<float>(".sculpt_mask", bke::AttrDomain::Point, 0.0f)
          .varray.materialize(mask);
    }
    if (action == Mask) {
      store(*item, "mask", mask.as_span());
    }
    else {
      decode(*item, result);
      for (const int i : result.index_range()) {
        result[i] *= 1.0f - mask[i];
      }
      encode(*item, result);
    }
  }
  else if (action == Unmask) {
    if (IDProperty *mask = IDP_GetPropertyFromGroup(item, "mask")) {
      IDP_FreeFromGroup(item, mask);
    }
  }
  else if (action == Remove || action == Merge) {
    if (action == Merge) {
      IDProperty &below = *layer(*stack, order[pos - 1]);
      composite(*stack, basis, order.as_span().slice(pos - 1, 2), result);
      for (const int i : result.index_range()) {
        result[i] -= basis[i];
      }
      encode(below, result);
      store(below, "hidden", 0);
      store(below, "group_hidden", 0);
      store(below, "group", StringRefNull(""));
      store(below, "influence", 1.0f);
      if (IDProperty *mask = IDP_GetPropertyFromGroup(&below, "mask")) {
        IDP_FreeFromGroup(&below, mask);
      }
    }
    order.remove(pos);
    IDP_FreeFromGroup(stack, item);
    if (active == id) {
      active = order.is_empty() ? 0 : order[std::max(pos - 1, 0)];
    }
    store(*stack, "solo", 0);
  }
  store(*stack, "active", active);
  store(*stack, "order", order.as_span());
  composite(*stack, basis, order, result);
  change->record(surface, result);
  surface.publish(C, ob, result);
  if (order.is_empty()) {
    IDP_FreeFromGroup(mesh.id.properties, stack);
  }
  undo::push_layer_change(scene, ob, op, std::move(change));
  return OPERATOR_FINISHED;
}

static wmOperatorStatus invoke(bContext *C, wmOperator *op, const wmEvent *event)
{
  const int action = RNA_enum_get(op->ptr, "action");
  if (action == Edit) {
    return WM_operator_props_dialog_popup(C, op, 320, "Sculpt Layer", "Apply");
  }
  if (action == Bake || action == Remove) {
    return WM_operator_confirm(C, op, event);
  }
  return execute(C, op);
}

}  // namespace layers

void ui_template_sculpt_layer_influence(bContext &C, ui::Layout &layout, const int id)
{
  if (!layers::poll(&C)) {
    return;
  }
  Object *ob = CTX_data_active_object(&C);
  IDProperty *stack = layers::stack_of(*id_cast<Mesh *>(ob->data));
  IDProperty *item = stack ? layers::layer(*stack, id) : nullptr;
  IDProperty *value = item ? IDP_GetPropertyTypeFromGroup(item, "influence", IDP_FLOAT) : nullptr;
  if (!value) {
    return;
  }
  ui::Block *block = layout.block();
  PointerRNA ptr = RNA_pointer_create_discrete(nullptr, RNA_SculptLayerInfluence, value);
  ui::Button *but = ui::uiDefButR(block,
                                  ui::ButtonType::Num,
                                  "",
                                  0,
                                  0,
                                  5 * UI_UNIT_X,
                                  UI_UNIT_Y,
                                  &ptr,
                                  "value",
                                  -1,
                                  -200,
                                  200,
                                  std::nullopt);
  ui::button_retval_set(but, -id);
  ui::button_flag_disable(but, ui::BUT_UNDO);
  ui::BlockInteraction_CallbackData callbacks{
      layers::influence_begin, layers::influence_end, layers::influence_update, ob};
  ui::block_interaction_set(block, &callbacks);
}

bool subdivide_sculpt_layers(Scene &scene,
                             Object &ob,
                             MultiresModifierData &modifier,
                             MultiresSubdivideModeType mode,
                             ReportList *reports)
{
  return layers::refine(scene, ob, modifier, mode, reports);
}

bool protect_sculpt_layers(const Object &object, ReportList *reports)
{
  if (object.type == OB_MESH && layers::stack_of(*id_cast<const Mesh *>(object.data))) {
    BKE_report(reports,
               RPT_ERROR,
               "Bake sculpt layers or use an independent copy before changing topology");
    return true;
  }
  return false;
}

bool has_sculpt_stack(const Mesh &mesh)
{
  return layers::stack_of(mesh) != nullptr;
}

bool sculpt_layer_writable(const Object &object, ReportList *reports)
{
  const Mesh &mesh = *id_cast<const Mesh *>(object.data);
  const IDProperty *stack = layers::stack_of(mesh);
  if (!stack) {
    return true;
  }
  const int area = layers::integer(*stack, "grid_area");
  const MDisps *grids = static_cast<const MDisps *>(
      CustomData_get_layer(&mesh.corner_data, CD_MDISPS));
  const bool on_grids = object.runtime->sculpt_session->subdiv_ccg != nullptr;
  const int64_t count = area ? int64_t(mesh.corners_num) * area : mesh.verts_num;
  if (!layers::topology_matches(mesh, *stack) || bool(area) != on_grids || count <= 0 ||
      count > INT_MAX / 3 || layers::integer(*stack, "version") != 1 ||
      (area && (!grids || grids[0].totdisp != area)) ||
      !IDP_group_lookup_float_array(*stack, "basis", int(3 * count)))
  {
    BKE_report(reports, RPT_ERROR, "Restore the original topology or bake the sculpt layers");
    return false;
  }
  const int active = layers::integer(*stack, "active");
  const IDProperty *item = layers::layer(*stack, active);
  if (!item || mesh.key || layers::integer(*item, "locked") ||
      std::abs(layers::gain(*stack, active)) < 1e-5f || IDP_GetPropertyFromGroup(item, "mask"))
  {
    BKE_report(reports, RPT_ERROR, "Select a visible unlocked layer without a layer mask");
    return false;
  }
  return true;
}

void SCULPT_OT_layer_edit(wmOperatorType *ot)
{
  using namespace layers;
  static const EnumPropertyItem actions[] = {
      {Height, "HEIGHT", 0, "Paint Height", "Project signed height along surface normals"},
      {Add, "ADD", 0, "Add", "Create a new sculpt layer"},
      {Select, "SELECT", 0, "Select", "Make this the active layer"},
      {Edit, "EDIT", 0, "Properties", "Change name, influence or blending"},
      {Visibility, "VISIBILITY", 0, "Visibility", "Toggle visibility"},
      {Lock, "LOCK", 0, "Lock", "Prevent edits"},
      {Duplicate, "DUPLICATE", 0, "Duplicate", "Duplicate the layer"},
      {Remove, "REMOVE", 0, "Remove", "Remove this layer and its displacement"},
      {Bake, "BAKE", 0, "Bake", "Keep visible geometry and discard the stack"},
      {Mask, "MASK", 0, "Mask", "Use the sculpt mask as layer coverage"},
      {Unmask, "UNMASK", 0, "Unmask", "Clear layer coverage"},
      {Up, "UP", 0, "Move Up", ""},
      {Down, "DOWN", 0, "Move Down", ""},
      {Solo, "SOLO", 0, "Solo", "Isolate this layer"},
      {Merge, "MERGE", 0, "Merge Down", "Combine two additive layers"},
      {Adaptive,
       "ADAPTIVE",
       0,
       "Refine Copy",
       "Split long unmasked edges on a copy, with smaller targets on curved surfaces"},
      {Uniform,
       "UNIFORM",
       0,
       "Uniform Copy",
       "Create a feature preserving triangle copy with transferred sculpt layers"},
      {Voxel, "VOXEL", 0, "Voxel Copy", "Remesh the basis and project layer offsets onto a copy"},
      {Keys, "KEYS", 0, "Shape Key Copy", "Convert independent additive layers on a new object"},
      {BakedCopy, "COPY", 0, "Baked Copy", "Make a separate mesh suitable for Dyntopo"},
      {Mirror,
       "MIRROR",
       0,
       "Flip X",
       "Reflect offsets and coverage using the nearest rest position"},
      {GroupVisibility, "GROUP", 0, "Group", "Toggle all layers with this group name"},
      {SmoothLayer,
       "SMOOTH",
       0,
       "Smooth Layer",
       "Soften the active displacement, protecting masked points and grid seams"},
      {Erase, "ERASE", 0, "Erase Masked", "Erase active layer displacement where masked"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  ot->name = "Sculpt Layer";
  ot->idname = "SCULPT_OT_layer_edit";
  ot->description = "Edit non-destructive sculpt displacements";
  ot->poll = layers::poll;
  ot->exec = layers::execute;
  ot->invoke = layers::invoke;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_enum(ot->srna, "action", actions, Add, "Action", "");
  RNA_def_int(ot->srna, "layer", 0, 0, INT_MAX, "Layer", "", 0, INT_MAX);
  RNA_def_string(ot->srna, "name", nullptr, 64, "Name", "");
  RNA_def_property_flag(RNA_def_string(ot->srna, "attribute", nullptr, 64, "Attribute", ""),
                        PROP_HIDDEN);
  RNA_def_property_flag(
      RNA_def_float(ot->srna, "height_scale", 1, -FLT_MAX, FLT_MAX, "Height Scale", "", -1, 1),
      PROP_HIDDEN);
  RNA_def_string(
      ot->srna, "group", nullptr, 64, "Group", "Layers with the same group share visibility");
  RNA_def_property_flag(
      RNA_def_float(ot->srna, "influence", 1, -2, 2, "Influence", "", -1, 1), PROP_HIDDEN);
  RNA_def_boolean(
      ot->srna, "replace", false, "Replace", "Replace lower relief on affected points");
  RNA_def_property_flag(RNA_struct_type_find_property(ot->srna, "action"), PROP_HIDDEN);
  RNA_def_property_flag(RNA_struct_type_find_property(ot->srna, "layer"), PROP_HIDDEN);
}

}  // namespace blender::ed::sculpt_paint
