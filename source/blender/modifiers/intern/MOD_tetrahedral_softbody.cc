/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup modifiers
 *
 * Feeds a tetrahedral mesh, its pins, colliders and force fields to the XPBD solver in
 * `SIM_xpbd_world.hh`, and stores the result in Blender's point cache.
 */

#include <algorithm>
#include <cmath>
#include <cstring>
#include <iterator>
#include <optional>

#include "BLI_array.hh"
#include "BLI_listbase.h"
#include "BLI_math_matrix.h"
#include "BLI_math_matrix.hh"
#include "BLI_math_vector.hh"
#include "BLI_rand.h"

#include "BKE_deform.hh"
#include "BKE_effect.h"
#include "BKE_lib_id.hh"
#include "BKE_lib_query.hh"
#include "BKE_mesh.hh"
#include "BKE_modifier.hh"
#include "BKE_object_types.hh"
#include "BKE_pointcache.h"
#include "BKE_unit.hh"
#include "BLO_read_write.hh"
#include "BLT_translation.hh"
#include "DEG_depsgraph_build.hh"
#include "DEG_depsgraph_physics.hh"
#include "DEG_depsgraph_query.hh"
#include "DNA_meshdata_types.h"
#include "DNA_object_force_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"
#include "DNA_screen_types.h"
#include "GEO_mesh_tetrahedra.hh"
#include "MEM_guardedalloc.h"
#include "MOD_tetrahedral_collision.hh"
#include "MOD_ui_common.hh"
#include "RNA_prototypes.hh"
#include "RNA_types.hh"
#include "SIM_xpbd_world.hh"
#include "UI_interface_layout.hh"
#include "UI_resources.hh"

namespace blender {

namespace collision = tetrahedral_collision;
namespace contact = xpbd::contact;

static xpbd::MaterialProperty material_property(const Mesh &mesh,
                                                const char *group_name,
                                                const double base,
                                                const double full_weight)
{
  xpbd::MaterialProperty result{base, {}};
  if (!group_name[0] || base == full_weight) {
    return result;
  }
  const int group = BKE_id_defgroup_name_index(&mesh.id, group_name);
  if (group >= 0) {
    const Span<MDeformVert> vertices = mesh.deform_verts();
    result.per_vertex.reinitialize(vertices.size());
    for (const int i : vertices.index_range()) {
      const double weight = std::clamp(BKE_defvert_find_weight(&vertices[i], group), 0.0f, 1.0f);
      result.per_vertex[i] = std::lerp(base, full_weight, weight);
    }
  }
  return result;
}

/* Force fields are recorded at each frame like pins and colliders, so a replay pushes the body
 * exactly as the first run did. Blender's own field code evaluates the recorded copies. */
namespace force_fields {

/** One field object as it was at a recorded frame. */
struct Field final : xpbd::FieldRecord {
  PartDeflect settings;
  /* Blender reads the transform of point, plane and line fields through an object. This is a
   * private stand-in for the evaluated field object, which doesn't outlive its frame. */
  bke::ObjectRuntime runtime;
  Object object;

  Field(const PartDeflect &pd, const float4x4 &object_to_world) : settings(without_ids(pd))
  {
    runtime.object_to_world = object_to_world;
    object.runtime = &runtime;
  }
  Field(const Field &) = delete;
  Field &operator=(const Field &) = delete;

  bool matches(const PartDeflect &pd, const float4x4 &object_to_world) const
  {
    const PartDeflect other = without_ids(pd);
    return runtime.object_to_world == object_to_world &&
           std::memcmp(&settings, &other, sizeof(PartDeflect)) == 0;
  }

 private:
  /* Texture and flow source fields are not supported, and evaluated IDs may be freed. */
  static PartDeflect without_ids(const PartDeflect &pd)
  {
    PartDeflect result = pd;
    result.tex = nullptr;
    result.f_source = nullptr;
    return result;
  }
};

/** Every field acts at full strength, like Blender's default field weights. */
static EffectorWeights full_weights()
{
  EffectorWeights weights{};
  std::fill(std::begin(weights.weight), std::end(weights.weight), 1.0f);
  weights.global_gravity = 1.0f;
  return weights;
}

/** The checks #BKE_effectors_create makes for fields that move points. */
static bool is_relevant(const PartDeflect &pd)
{
  if (pd.forcefield == PFIELD_NULL || !(pd.flag & PFIELD_DO_LOCATION)) {
    return false;
  }
  if (pd.forcefield == PFIELD_TEXTURE) {
    return pd.tex != nullptr && pd.f_strength != 0.0f;
  }
  if (pd.f_strength != 0.0f || pd.f_noise > 0.0f || pd.f_flow != 0.0f) {
    return true;
  }
  switch (pd.forcefield) {
    case PFIELD_VORTEX:
      return pd.shape != PFIELD_SHAPE_POINT;
    case PFIELD_DRAG:
      return pd.f_damp != 0.0f;
    default:
      return false;
  }
}

/**
 * Record the scene's force fields, keyed by the field object's session UID. A field that did
 * not change keeps its earlier record.
 */
static xpbd::Fields sample(const ModifierEvalContext &ctx,
                           const xpbd::Fields &known,
                           bool &r_unsupported)
{
  xpbd::Fields result;
  const ListBaseT<EffectorRelation> *relations = DEG_get_effector_relations(ctx.depsgraph,
                                                                            nullptr);
  if (!relations) {
    return result;
  }
  for (const EffectorRelation &relation : *relations) {
    if (relation.psys) {
      /* Particle systems that act as fields need their particles at every recorded frame. */
      r_unsupported = true;
      continue;
    }
    const Object *object = DEG_get_evaluated(ctx.depsgraph, relation.ob);
    if (object == ctx.object || !object->pd || !is_relevant(*object->pd)) {
      continue;
    }
    const PartDeflect &pd = *object->pd;
    if (ELEM(pd.forcefield, PFIELD_GUIDE, PFIELD_BOID)) {
      /* These steer particles. They don't push other bodies. */
      continue;
    }
    if (ELEM(pd.shape, PFIELD_SHAPE_SURFACE, PFIELD_SHAPE_POINTS) ||
        ELEM(pd.forcefield, PFIELD_TEXTURE, PFIELD_FLUIDFLOW))
    {
      r_unsupported = true;
      continue;
    }
    const unsigned int id = DEG_get_original(object)->id.session_uid;
    const auto found = known.find(id);
    /* Every record in the history was made here. */
    if (found != known.end() &&
        static_cast<const Field &>(*found->second).matches(pd, object->object_to_world()))
    {
      result.emplace(id, found->second);
      continue;
    }
    result.emplace(id, std::make_shared<const Field>(pd, object->object_to_world()));
  }
  return result;
}

/** Blender's field evaluation of the records of one frame. */
class Evaluator final : public xpbd::FieldEvaluator {
  Vector<EffectorCache> caches_;
  ListBaseT<EffectorCache> list_ = {nullptr, nullptr};
  EffectorWeights weights_ = full_weights();
  double meters_per_unit_;

 public:
  Evaluator(const xpbd::Fields &fields,
            Depsgraph *depsgraph,
            Scene *scene,
            const double meters_per_unit)
      : meters_per_unit_(meters_per_unit)
  {
    caches_.reserve(fields.size());
    for (const auto &item : fields) {
      const Field &field = static_cast<const Field &>(*item.second);
      EffectorCache cache{};
      cache.depsgraph = depsgraph;
      cache.scene = scene;
      cache.ob = const_cast<Object *>(&field.object);
      cache.pd = const_cast<PartDeflect *>(&field.settings);
      cache.frame = -1;
      caches_.append(cache);
    }
    /* The reserved storage doesn't move, so the list can link its elements. */
    for (EffectorCache &cache : caches_) {
      BLI_addtail(&list_, &cache);
    }
  }

  /* The part of a field that acts along surfaces is Blender's wind force, set by the field's
   * Wind Factor. The solver presses it on the faces that meet the air. */
  bool evaluate(const Span<double3> positions,
                const Span<double3> velocities,
                const uint32_t tick,
                MutableSpan<double3> r_body,
                MutableSpan<double3> r_air) override
  {
    for (EffectorCache &cache : caches_) {
      cache.rng = BLI_rng_new(uint32_t(cache.pd->seed) + tick);
    }
    bool has_air = false;
    for (const int vertex : positions.index_range()) {
      /* Blender's fields work in scene units per second, as for particles of unit mass. */
      float3 location(positions[vertex] / meters_per_unit_);
      float3 velocity(velocities[vertex] / meters_per_unit_);
      EffectedPoint point{};
      point.loc = location;
      point.vel = velocity;
      point.index = vertex;
      point.vel_to_sec = 1.0f;
      point.vel_to_frame = 1.0f;
      point.charge = 1.0f;
      float3 force(0.0f);
      float3 wind_force(0.0f);
      BKE_effectors_apply(&list_, nullptr, &weights_, &point, force, wind_force, nullptr);
      r_body[vertex] = double3(force) * meters_per_unit_;
      r_air[vertex] = double3(wind_force) * meters_per_unit_;
      has_air = has_air || !math::is_zero(wind_force);
    }
    for (EffectorCache &cache : caches_) {
      BLI_rng_free(cache.rng);
      cache.rng = nullptr;
    }
    return has_air;
  }
};

}  // namespace force_fields

struct TetSoftbodyCache : xpbd::World {
  /* Runtime history belongs to one editable cache slot. */
  const PointCache *slot;
  /** The mesh triangles the body was built from. Those that belong to no cell are cloth. */
  Array<int3> triangles;
};

/* The volume's cells, or none for a mesh without Tetrahedralize data, which is all cloth. */
static std::optional<Vector<tetrahedralize::Cell>> read_cells(const Mesh &mesh)
{
  const bke::AttributeAccessor attributes = mesh.attributes();
  if (!attributes.contains(tetrahedralize::cell_ab_attribute) &&
      !attributes.contains(tetrahedralize::cell_cd_attribute) &&
      !attributes.contains(tetrahedralize::center_attribute))
  {
    return Vector<tetrahedralize::Cell>();
  }
  return tetrahedralize::read_cells(mesh);
}

static Array<int3> mesh_triangles(const Mesh &mesh)
{
  const Span<int3> corner_tris = mesh.corner_tris();
  const Span<int> corner_verts = mesh.corner_verts();
  Array<int3> result(corner_tris.size());
  for (const int i : corner_tris.index_range()) {
    const int3 &tri = corner_tris[i];
    result[i] = int3(corner_verts[tri.x], corner_verts[tri.y], corner_verts[tri.z]);
  }
  return result;
}

static Array<double3> gather_pins(const Span<double3> positions, const Span<int> pins)
{
  Array<double3> result(pins.size());
  for (const int i : pins.index_range()) {
    result[i] = positions[pins[i]];
  }
  return result;
}

static void free_runtime_data(void *runtime)
{
  MEM_delete(static_cast<TetSoftbodyCache *>(runtime));
}

static void clear_runtime(ModifierData *md)
{
  free_runtime_data(md->runtime);
  md->runtime = nullptr;
}

static void free_data(ModifierData *md)
{
  auto *data = reinterpret_cast<TetrahedralSoftbodyModifierData *>(md);
  clear_runtime(md);
  data->pin_groups.free_no_destruct();
  if (!(md->flag & eModifierFlag_SharedCaches)) {
    BKE_ptcache_free_list(&data->ptcaches);
  }
  data->ptcaches.clear_no_delete();
  data->point_cache = nullptr;
}

static void init_data(ModifierData *md)
{
  auto *data = reinterpret_cast<TetrahedralSoftbodyModifierData *>(md);
  INIT_DEFAULT_STRUCT_AFTER(data, modifier);
  BLI_addtail(&data->pin_groups, MEM_new<TetrahedralSoftbodyPinGroup>(__func__));
  data->point_cache = BKE_ptcache_add(&data->ptcaches);
}

static void copy_data(const ModifierData *md, ModifierData *target, const int flag)
{
  const auto *source = reinterpret_cast<const TetrahedralSoftbodyModifierData *>(md);
  auto *copy = reinterpret_cast<TetrahedralSoftbodyModifierData *>(target);
  BKE_modifier_copydata_generic(md, target, flag);
  BLI_duplicatelist(&copy->pin_groups, &source->pin_groups);
  if (flag & LIB_ID_COPY_SET_COPIED_ON_WRITE) {
    target->flag |= eModifierFlag_SharedCaches;
  }
  else {
    target->flag &= ~eModifierFlag_SharedCaches;
    const int active = BLI_findindex(&source->ptcaches, source->point_cache);
    BKE_ptcache_copy_list(&copy->ptcaches, &source->ptcaches, flag);
    copy->point_cache = static_cast<PointCache *>(BLI_findlink(&copy->ptcaches, active));
  }
}

static void blend_write(BlendWriter *writer, const ID * /*owner*/, const ModifierData *md)
{
  const auto *data = reinterpret_cast<const TetrahedralSoftbodyModifierData *>(md);
  writer->write_struct(data);
  writer->write_struct_list(&data->pin_groups);
  BKE_ptcache_blend_write(writer, &const_cast<TetrahedralSoftbodyModifierData *>(data)->ptcaches);
}

static void blend_read(BlendDataReader *reader, ModifierData *md)
{
  auto *data = reinterpret_cast<TetrahedralSoftbodyModifierData *>(md);
  BLO_read_struct_list(reader, TetrahedralSoftbodyPinGroup, &data->pin_groups);
  if (data->ptcaches.first) {
    BKE_ptcache_blend_read_data(reader, &data->ptcaches, &data->point_cache, false);
  }
  else {
    /* Files from before the modifier used Blender's point cache. */
    data->point_cache = BKE_ptcache_add(&data->ptcaches);
  }
  /* Older BlendPhys files have zeroes for all three new fields. Density is always positive
   * in files that store these settings, even when friction is zero or the floor is off. */
  if (data->density == 0.0f) {
    const TetrahedralSoftbodyModifierData defaults{};
    data->density = defaults.density;
    data->floor_friction = defaults.floor_friction;
    data->use_floor = defaults.use_floor;
  }
  /* Quality is positive in every file with scene collision settings. Retain floor-only
   * playback in older scenes, including those that already contain Cloth colliders. */
  if (data->collision_quality == 0) {
    const TetrahedralSoftbodyModifierData defaults{};
    data->collision_quality = defaults.collision_quality;
    data->distance_min = defaults.distance_min;
    data->self_distance_min = defaults.self_distance_min;
    data->self_friction = defaults.self_friction;
    data->use_collision = false;
  }
  /* Cloth density is positive in every file with cloth settings. */
  if (data->cloth_density == 0.0f) {
    const TetrahedralSoftbodyModifierData defaults{};
    data->cloth_density = defaults.cloth_density;
    data->cloth_stretch_compliance = defaults.cloth_stretch_compliance;
    data->cloth_bending_compliance = defaults.cloth_bending_compliance;
  }
  /* Density at full weight is positive in every file with property weights. */
  if (data->density_max == 0.0f) {
    data->density_max = data->density;
    data->shear_compliance_max = data->edge_compliance;
    data->volume_compliance_max = data->volume_compliance;
    data->damping_max = data->damping;
  }
}

static void required_data_mask(ModifierData *md, CustomData_MeshMasks *mask)
{
  const auto *data = reinterpret_cast<const TetrahedralSoftbodyModifierData *>(md);
  const bool has_pin_group = std::any_of(
      data->pin_groups.begin(),
      data->pin_groups.end(),
      [](const TetrahedralSoftbodyPinGroup &pin) { return pin.vertex_group[0] != '\0'; });
  if (has_pin_group || data->vertex_group_object_collisions[0] ||
      data->vertex_group_self_collisions[0] || data->vertex_group_density[0] ||
      data->vertex_group_shear[0] || data->vertex_group_volume[0] || data->vertex_group_damping[0])
  {
    mask->vmask |= CD_MASK_MDEFORMVERT;
  }
}

static void deform_verts(ModifierData *md,
                         const ModifierEvalContext *ctx,
                         Mesh *mesh,
                         MutableSpan<float3> positions)
{
  auto *data = reinterpret_cast<TetrahedralSoftbodyModifierData *>(md);
  Scene &scene = *DEG_get_evaluated_scene(ctx->depsgraph);
  if (!mesh || positions.size() != mesh->verts_num) {
    BKE_modifier_set_error(ctx->object, md, "Place Tetrahedralize above this modifier");
    clear_runtime(md);
    return;
  }

  PointCache &point_cache = *data->point_cache;
  const float scene_time = DEG_get_ctime(ctx->depsgraph);
  TetrahedralSoftbodyCacheFrame frame{positions};
  PTCacheID pid;
  BKE_ptcache_id_from_tetrahedral_softbody(&pid, ctx->object, data, &frame);
  int start, end;
  BKE_ptcache_id_time(&pid, &scene, scene_time, &start, &end, nullptr);
  if (scene_time < start || end < start) {
    return;
  }
  const double time = std::min(scene_time, float(end));
  const int whole_frame = int(std::floor(time));
  /* Preserve the timestep used to tune centimeter-scale contact at 60 fps. */
  const int steps_per_second = 60 * std::clamp(data->substeps, 1, 32);
  const double steps_per_frame = steps_per_second * double(scene.r.frs_sec_base) / scene.r.frs_sec;
  auto *cache = static_cast<TetSoftbodyCache *>(md->runtime);
  const bool timing_changed = cache && cache->steps_per_frame != steps_per_frame;
  std::optional<xpbd::SkinSettings> skin;
  if (data->use_skin) {
    skin = xpbd::SkinSettings{data->skin_stretch_compliance, data->skin_bending_compliance};
  }
  const bool skin_changed = cache && cache->bodies[0].skin != skin;
  const bool baked = point_cache.flag & PTCACHE_BAKED;
  if (baked || (scene_time > end && !timing_changed && !skin_changed &&
                !(point_cache.flag & PTCACHE_OUTDATED) && BKE_ptcache_id_exist(&pid, end)))
  {
    /* Replay the final evaluated local positions, including animated pins. No solver state,
     * rest mesh or collider sampling is needed, even on the first evaluation after loading. */
    Array<float3> cached(positions.size());
    frame.positions = cached;
    if (BKE_ptcache_read(&pid, time, false) && frame.has_positions && !frame.error) {
      positions.copy_from(cached);
    }
    else {
      BKE_modifier_set_error(
          ctx->object, md, "%s", frame.error ? frame.error : "Cannot read the cached tetrahedral mesh");
    }
    if (baked) {
      clear_runtime(md);
    }
    return;
  }

  if (cache && (cache->slot != &point_cache ||
                ((point_cache.flag & PTCACHE_BAKING) && time == start))) {
    clear_runtime(md);
    cache = nullptr;
  }
  const float4x4 &object_to_world = ctx->object->object_to_world();
  float4x4 world_to_object;
  if (!invert_m4_m4(world_to_object.ptr(), object_to_world.ptr())) {
    BKE_modifier_set_error(ctx->object, md, "The object transform must be invertible");
    clear_runtime(md);
    return;
  }

  const double meters_per_unit = BKE_unit_value_scale(scene.unit, B_UNIT_LENGTH, 1.0);
  const double3 gravity = (scene.physics_settings.flag & PHYS_GLOBAL_GRAVITY) ?
                              double3(scene.physics_settings.gravity) :
                              double3(0);
  const xpbd::WorldSettings world_settings{
      1.0 / steps_per_second, gravity * meters_per_unit, start};
  xpbd::BodySettings body_settings{
      material_property(*mesh, data->vertex_group_density, data->density, data->density_max),
      material_property(
          *mesh, data->vertex_group_shear, data->edge_compliance, data->shear_compliance_max),
      material_property(
          *mesh, data->vertex_group_volume, data->volume_compliance, data->volume_compliance_max),
      material_property(*mesh, data->vertex_group_damping, data->damping, data->damping_max),
      data->floor_height * meters_per_unit,
      data->floor_friction,
      data->use_floor != 0,
      std::clamp(data->iterations, 1, 32),
      {data->cloth_density, data->cloth_stretch_compliance, data->cloth_bending_compliance},
  };

  const auto cells = read_cells(*mesh);
  if (!cells) {
    BKE_modifier_set_error(ctx->object, md, "Invalid tetrahedral connectivity");
    clear_runtime(md);
    return;
  }
  Array<int3> triangles = mesh_triangles(*mesh);

  const double4x4 local_to_world(object_to_world);
  Array<double3> input(positions.size());
  for (const int i : input.index_range()) {
    input[i] = math::transform_point(local_to_world, double3(positions[i])) * meters_per_unit;
  }

  Vector<int> pins;
  Array<double> strengths(positions.size(), -1.0);
  const Span<MDeformVert> weights = mesh->deform_verts();
  bool has_target_group = false;
  for (const TetrahedralSoftbodyPinGroup &pin : data->pin_groups) {
    const int group = pin.vertex_group[0] ?
                          BKE_id_defgroup_name_index(&mesh->id, pin.vertex_group) :
                          -1;
    if (group < 0) {
      continue;
    }
    has_target_group = true;
    for (const int i : weights.index_range()) {
      if (BKE_defvert_find_weight(&weights[i], group) > 0.0f) {
        strengths[i] = std::max(strengths[i], double(std::clamp(pin.strength, 0.0f, 1.0f)));
      }
    }
  }
  for (const int i : strengths.index_range()) {
    if (strengths[i] >= 0.0) {
      /* Retain candidates even at zero strength: release and reattachment must not reset
       * the rest state or erase the body's velocity. Overlapping groups use the maximum. */
      pins.append(i);
    }
  }
  Array<double> pin_strengths(pins.size());
  for (const int i : pins.index_range()) {
    pin_strengths[i] = strengths[pins[i]];
  }
  /* The modifier's body is the only body in its world, so its points start at index 0 and
   * the body's world indices match the mesh's vertex indices. */
  const xpbd::Body *body = cache ? &cache->bodies[0] : nullptr;
  contact::Surface surface = collision::surface_from_mesh(*mesh, *data);
  const xpbd::FrameInputs empty{};
  const xpbd::FrameInputs &known = cache && int(time) >= cache->settings.start_frame ?
                                       cache->inputs_at(int(time)) :
                                       empty;
  bool unsupported_fields = false;
  const xpbd::FrameInputs inputs{
      {xpbd::BodyInputs{gather_pins(input, pins),
                        std::move(pin_strengths),
                        {std::clamp(data->collision_quality, 1, 32),
                         data->distance_min * meters_per_unit,
                         data->impulse_clamp,
                         data->self_distance_min * meters_per_unit,
                         data->self_friction * 0.01,
                         data->self_impulse_clamp}}},
      collision::sample_colliders(*ctx, *data, meters_per_unit, known.colliders),
      force_fields::sample(*ctx, known.fields, unsupported_fields)};
  if (unsupported_fields) {
    BKE_modifier_set_warning(ctx->object,
                             md,
                             "Surface, Every Point, Texture, Fluid Flow and particle force fields "
                             "are ignored");
  }
  /* With a target group the upstream pose is animated input. Capture the material reference
   * at the start of the run and allow editing that pose at the start frame. */
  const bool can_write = DEG_is_active(ctx->depsgraph);
  if (!body || !(cache->settings == world_settings) || !(body->settings == body_settings) ||
      cache->particles.rest.size() != input.size() || !(body->surface == surface) ||
      pins.as_span() != body->pins.as_span() ||
      ((!has_target_group || time == world_settings.start_frame) &&
       input.as_span() != cache->particles.rest.as_span()) ||
      triangles.as_span() != cache->triangles.as_span() ||
      !std::equal(cells->begin(),
                  cells->end(),
                  body->volume->cells.begin(),
                  body->volume->cells.end(),
                  [](const tetrahedralize::Cell &a, const xpbd::Tetrahedron &b) {
                    return a == b.vertices;
                  }))
  {
    if (can_write && (cache || time == start || (point_cache.flag & PTCACHE_OUTDATED))) {
      BKE_ptcache_id_clear(&pid, PTCACHE_CLEAR_ALL, 0);
    }
    clear_runtime(md);
    cache = MEM_new<TetSoftbodyCache>(__func__);
    cache->slot = &point_cache;
    md->runtime = cache;
    cache->settings = world_settings;
    cache->steps_per_frame = steps_per_frame;
    const std::optional<int> added = xpbd::add_deformable_body(
        *cache, std::move(body_settings), input, *cells, triangles, pins, std::move(surface));
    if (!added) {
      BKE_modifier_set_error(ctx->object,
                             md,
                             cells->is_empty() && triangles.is_empty() ?
                                 "Expected tetrahedra from Tetrahedralize, or faces for cloth" :
                                 "Every vertex needs a non-degenerate tetrahedron or face");
      clear_runtime(md);
      return;
    }
    cache->triangles = std::move(triangles);
    xpbd::set_skin(*cache, cache->bodies[*added], skin);
    cache->reset();
    cache->history_end = cache->frame;
    cache->history.emplace(cache->frame, inputs);
  }
  else if (timing_changed || skin_changed) {
    /* Keep the original rest mesh and replay the recorded pin, collider and field
     * trajectories. */
    if (skin_changed) {
      xpbd::set_skin(*cache, cache->bodies[0], skin);
    }
    cache->steps_per_frame = steps_per_frame;
    cache->reset();
    if (can_write) {
      BKE_ptcache_id_clear(&pid, PTCACHE_CLEAR_ALL, 0);
    }
  }
  else if (time == whole_frame && whole_frame <= cache->history_end) {
    const xpbd::FrameInputs &saved = cache->inputs_at(whole_frame);
    if (saved == inputs) {
      if (!(point_cache.flag & PTCACHE_REDO_NEEDED) && BKE_ptcache_id_exist(&pid, whole_frame) &&
          BKE_ptcache_read(&pid, time, false) == PTCACHE_READ_EXACT && frame.has_positions &&
          !frame.error)
      {
        return;
      }
    }
    else if (can_write) {
      const bool body_edit = !std::equal(
          saved.bodies.begin(),
          saved.bodies.end(),
          inputs.bodies.begin(),
          inputs.bodies.end(),
          [](const xpbd::BodyInputs &a, const xpbd::BodyInputs &b) {
            return a.collision == b.collision && a.pin_strengths == b.pin_strengths;
          });
      if (body_edit || saved.colliders != inputs.colliders || saved.fields != inputs.fields) {
        BKE_ptcache_id_clear(&pid, PTCACHE_CLEAR_ALL, 0);
      }
      else {
        BKE_ptcache_id_clear(&pid, PTCACHE_CLEAR_AFTER, whole_frame - 1);
        point_cache.last_exact = std::min(point_cache.last_exact, whole_frame - 1);
      }
    }
  }

  /* The depsgraph and scene are only valid during this evaluation. */
  cache->fields = [depsgraph = ctx->depsgraph, scene = &scene, meters_per_unit](
                      const xpbd::Fields &fields) -> std::unique_ptr<xpbd::FieldEvaluator> {
    return std::make_unique<force_fields::Evaluator>(fields, depsgraph, scene, meters_per_unit);
  };
  xpbd::advance_to_frame(*cache, time, inputs);

  xpbd::Particles &particles = cache->particles;
  const double sample_step = cache->step_at_frame(time);
  Array<double3> sampled_positions;
  if (sample_step > std::floor(cache->step_at_frame(cache->frame))) {
    /* Only the positions and velocities carry over into the next tick. Keep the sampled
     * positions for output and restore the solver to its last completed tick. */
    sampled_positions = particles.positions;
    Array<double3> saved_velocities = particles.velocities;
    xpbd::advance(*cache, time, inputs, true);
    std::swap(particles.positions, sampled_positions);
    particles.velocities = std::move(saved_velocities);
  }

  const Array<double3> &output = sampled_positions.is_empty() ? particles.positions :
                                                                sampled_positions;
  const double4x4 world_to_local(world_to_object);
  for (const int i : positions.index_range()) {
    input[i] = math::transform_point(world_to_local, output[i] / meters_per_unit);
    const float3 local(input[i]);
    if (!std::isfinite(local.x) || !std::isfinite(local.y) || !std::isfinite(local.z)) {
      BKE_modifier_set_error(ctx->object, md, "The tetrahedral simulation diverged");
      clear_runtime(md);
      return;
    }
  }
  for (const int i : positions.index_range()) {
    if (strengths[i] < 1.0) {
      positions[i] = float3(input[i]);
    }
  }
  if (can_write && time == whole_frame) {
    /* A fresh solver can replace an existing frame after a file load or Delete Bake.
     * Discard its old continuation before appending to the native point cache. */
    if ((point_cache.flag & PTCACHE_OUTDATED) || BKE_ptcache_id_exist(&pid, whole_frame)) {
      BKE_ptcache_id_clear(&pid, PTCACHE_CLEAR_AFTER, whole_frame - 1);
      point_cache.last_exact = std::min(point_cache.last_exact, whole_frame - 1);
      point_cache.flag &= ~PTCACHE_OUTDATED;
    }
    BKE_ptcache_validate(&point_cache, whole_frame);
    BKE_ptcache_write(&pid, whole_frame);
  }
}

static bool depends_on_time(Scene * /*scene*/, ModifierData * /*md*/)
{
  return true;
}

static void update_depsgraph(ModifierData *md, const ModifierUpdateDepsgraphContext *ctx)
{
  const auto *data = reinterpret_cast<const TetrahedralSoftbodyModifierData *>(md);
  if (data->use_collision) {
    DEG_add_collision_relations(ctx->node,
                                ctx->object,
                                data->collision_collection,
                                eModifierType_Collision,
                                nullptr,
                                "Tetrahedral Soft Body Collision",
                                false);
  }
  EffectorWeights weights = force_fields::full_weights();
  DEG_add_forcefield_relations(
      ctx->node, ctx->object, &weights, false, PFIELD_NULL, "Tetrahedral Soft Body Field");
  DEG_add_depends_on_transform_relation(ctx->node, "Tetrahedral Soft Body");
}

static void foreach_ID_link(ModifierData *md, Object *object, IDWalkFunc walk, void *user_data)
{
  auto *data = reinterpret_cast<TetrahedralSoftbodyModifierData *>(md);
  walk(user_data, object, reinterpret_cast<ID **>(&data->collision_collection), IDWALK_CB_NOP);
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
    /*flags*/ eModifierTypeFlag_AcceptsMesh | eModifierTypeFlag_Single |
        eModifierTypeFlag_UsesPointCache,
    /*icon*/ ICON_MOD_SOFT,

    /*copy_data*/ copy_data,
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
    /*foreach_ID_link*/ foreach_ID_link,
    /*foreach_tex_link*/ nullptr,
    /*free_runtime_data*/ free_runtime_data,
    /*panel_register*/ panel_register,
    /*blend_write*/ blend_write,
    /*blend_read*/ blend_read,
    /*foreach_cache*/ nullptr,
    /*foreach_working_space_color*/ nullptr,
};

}  // namespace blender
