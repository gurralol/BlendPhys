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

#include "BKE_action.hh"
#include "BKE_collision.h"
#include "BKE_deform.hh"
#include "BKE_effect.h"
#include "BKE_lib_id.hh"
#include "BKE_lib_query.hh"
#include "BKE_mesh.hh"
#include "BKE_modifier.hh"
#include "BKE_object.hh"
#include "BKE_object_types.hh"
#include "BKE_pointcache.h"
#include "BKE_unit.hh"
#include "BLO_read_write.hh"
#include "BLT_translation.hh"
#include "DEG_depsgraph_build.hh"
#include "DEG_depsgraph_physics.hh"
#include "DEG_depsgraph_query.hh"
#include "DNA_action_types.h"
#include "DNA_armature_types.h"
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

/** An attachment of a body, before it is bound to a surface. */
struct AttachmentSpec {
  /** The attached vertices, in the body's own indices. */
  Vector<int> points;
  /** The session UID of the target body's object. */
  unsigned int target;
  double strength;
  double max_distance;
  bool operator==(const AttachmentSpec &) const = default;
};

/** What a world body was built from, in the body's own vertex indices. */
struct BodyKey {
  /** The session UID of the body's original object. */
  unsigned int object;
  Vector<tetrahedralize::Cell> cells;
  /** The mesh triangles. Those that belong to no cell are cloth. */
  Array<int3> triangles;
  /** Edges of no face or cell. */
  Vector<int2> strands;
  Vector<int> pins;
  contact::Surface surface;
  Vector<AttachmentSpec> attachments;
};

/**
 * The world of a soft body object. Its first body is the object itself, followed by the other
 * soft bodies that are set to simulate with it.
 */
struct TetSoftbodyCache : xpbd::World {
  /* Runtime history belongs to one editable cache slot. */
  const PointCache *slot;
  Vector<BodyKey> keys;
  /**
   * What the members read: each body's object (session UID) and points, and each body's
   * positions in its own object's local space at the last evaluated time. Blender's point
   * cache stores the same frame for a shared world.
   */
  Vector<unsigned int> output_objects;
  Vector<IndexRange> output_ranges;
  Array<float3> output;
  double output_time = -1.0;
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
  data->attachments.free_no_destruct();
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
  BLI_duplicatelist(&copy->attachments, &source->attachments);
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
  writer->write_struct_list(&data->attachments);
  BKE_ptcache_blend_write(writer, &const_cast<TetrahedralSoftbodyModifierData *>(data)->ptcaches);
}

static void blend_read(BlendDataReader *reader, ModifierData *md)
{
  auto *data = reinterpret_cast<TetrahedralSoftbodyModifierData *>(md);
  BLO_read_struct_list(reader, TetrahedralSoftbodyPinGroup, &data->pin_groups);
  BLO_read_struct_list(reader, TetrahedralSoftbodyAttachment, &data->attachments);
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
  /* Strand density is positive in every file with strand settings. */
  if (data->strand_density == 0.0f) {
    const TetrahedralSoftbodyModifierData defaults{};
    data->strand_density = defaults.strand_density;
    data->strand_stretch_compliance = defaults.strand_stretch_compliance;
    data->strand_bending_compliance = defaults.strand_bending_compliance;
    data->strand_radius = defaults.strand_radius;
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
  const bool has_attachment = !BLI_listbase_is_empty(&data->attachments);
  if (has_pin_group || has_attachment || data->vertex_group_object_collisions[0] ||
      data->vertex_group_self_collisions[0] || data->vertex_group_density[0] ||
      data->vertex_group_shear[0] || data->vertex_group_volume[0] || data->vertex_group_damping[0])
  {
    mask->vmask |= CD_MASK_MDEFORMVERT;
  }
}

/** One body of a world, read from its object and its soft body modifier. */
struct BodySource {
  const Object *object;
  BodyKey key;
  xpbd::BodySettings settings;
  std::optional<xpbd::SkinSettings> skin;
  /** World-space positions in meters at this time. */
  Array<double3> input;
  /** Pin strength per vertex, or -1 for vertices that no pin group holds. */
  Array<double> strengths;
  bool has_target_group = false;
  /** Fully pinned points follow a driver or a bone. Otherwise they keep their input. */
  bool has_driver = false;
  xpbd::BodyInputs inputs;
};

static unsigned int original_uid(const Object &object)
{
  return DEG_get_original_id(&object.id)->session_uid;
}

static std::optional<xpbd::SkinSettings> skin_settings(const TetrahedralSoftbodyModifierData &data)
{
  if (!data.use_skin) {
    return std::nullopt;
  }
  return xpbd::SkinSettings{data.skin_stretch_compliance, data.skin_bending_compliance};
}

/**
 * Read a body from its mesh and the positions the mesh has at this point of the modifier
 * stack. Returns an error message for a mesh the solver can't use.
 */
static const char *read_body(const Depsgraph &depsgraph,
                             const Object &object,
                             const Mesh &mesh,
                             const Span<float3> positions,
                             const TetrahedralSoftbodyModifierData &data,
                             const double meters_per_unit,
                             BodySource &r_body)
{
  r_body.object = &object;
  r_body.key.object = original_uid(object);
  r_body.has_driver = data.driver_object != nullptr;
  r_body.settings = xpbd::BodySettings{
      material_property(mesh, data.vertex_group_density, data.density, data.density_max),
      material_property(
          mesh, data.vertex_group_shear, data.edge_compliance, data.shear_compliance_max),
      material_property(
          mesh, data.vertex_group_volume, data.volume_compliance, data.volume_compliance_max),
      material_property(mesh, data.vertex_group_damping, data.damping, data.damping_max),
      data.floor_height * meters_per_unit,
      data.floor_friction,
      data.use_floor != 0,
      std::clamp(data.iterations, 1, 32),
      {data.cloth_density, data.cloth_stretch_compliance, data.cloth_bending_compliance},
      {data.strand_density,
       data.strand_stretch_compliance,
       data.strand_bending_compliance,
       data.strand_radius * meters_per_unit},
  };
  auto cells = read_cells(mesh);
  if (!cells) {
    return "Invalid tetrahedral connectivity";
  }
  r_body.key.cells = std::move(*cells);
  r_body.key.triangles = mesh_triangles(mesh);
  /* Edges of no face are strands, except the interior cell edges Tetrahedralize keeps. */
  Array<bool> in_cell(mesh.verts_num, false);
  for (const tetrahedralize::Cell &cell : r_body.key.cells) {
    for (const int vertex : cell) {
      in_cell[vertex] = true;
    }
  }
  const Span<int2> edges = mesh.edges();
  mesh.loose_edges().foreach_index([&](const int edge) {
    const int2 &vertices = edges[edge];
    if (!in_cell[vertices.x] && !in_cell[vertices.y]) {
      r_body.key.strands.append(vertices);
    }
  });

  const double4x4 local_to_world(object.object_to_world());
  r_body.input.reinitialize(positions.size());
  for (const int i : positions.index_range()) {
    r_body.input[i] = math::transform_point(local_to_world, double3(positions[i])) *
                      meters_per_unit;
  }

  Vector<int> &pins = r_body.key.pins;
  Array<double> &strengths = r_body.strengths;
  strengths = Array<double>(positions.size(), -1.0);
  const Span<MDeformVert> weights = mesh.deform_verts();
  for (const TetrahedralSoftbodyPinGroup &pin : data.pin_groups) {
    const int group = pin.vertex_group[0] ?
                          BKE_id_defgroup_name_index(&mesh.id, pin.vertex_group) :
                          -1;
    if (group < 0) {
      continue;
    }
    r_body.has_target_group = true;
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
  /* With a driver, the pins follow its evaluated mesh, for example as its rig deforms it.
   * Otherwise they hold on to this body's own positions at this time. */
  Array<double3> targets;
  if (data.driver_object) {
    const Object *driver = DEG_get_evaluated(&depsgraph, DEG_get_original(data.driver_object));
    const Mesh *driver_mesh = driver ? BKE_object_get_evaluated_mesh(driver) : nullptr;
    if (!driver_mesh || driver_mesh->verts_num != positions.size()) {
      return "The driver needs the same vertices as this body";
    }
    const double4x4 driver_to_world(driver->object_to_world());
    const Span<float3> driver_positions = driver_mesh->vert_positions();
    targets.reinitialize(pins.size());
    for (const int i : pins.index_range()) {
      targets[i] = math::transform_point(driver_to_world, double3(driver_positions[pins[i]])) *
                   meters_per_unit;
    }
  }
  else {
    targets = gather_pins(r_body.input, pins);
  }
  /* A pin group with an armature follows one of its bones, as if fully weighted to it. */
  for (const TetrahedralSoftbodyPinGroup &pin : data.pin_groups) {
    const int group = pin.vertex_group[0] ?
                          BKE_id_defgroup_name_index(&mesh.id, pin.vertex_group) :
                          -1;
    if (group < 0 || !pin.object || !pin.bone[0]) {
      continue;
    }
    const Object *armature = DEG_get_evaluated(&depsgraph, DEG_get_original(pin.object));
    const bPoseChannel *channel = armature && armature->pose ?
                                      BKE_pose_channel_find_name(armature->pose, pin.bone) :
                                      nullptr;
    const Bone *bone = channel ? channel->bone_get(*armature) : nullptr;
    if (!bone) {
      return "A pin group's bone was not found";
    }
    const float4x4 bone_deform = armature->object_to_world() *
                                 float4x4(channel->pose_mat) *
                                 math::invert(float4x4(bone->arm_mat)) *
                                 armature->world_to_object();
    const double4x4 deform(bone_deform);
    for (const int i : pins.index_range()) {
      if (BKE_defvert_find_weight(&weights[pins[i]], group) > 0.0f) {
        targets[i] = math::transform_point(deform, r_body.input[pins[i]] / meters_per_unit) *
                     meters_per_unit;
      }
    }
    r_body.has_driver = true;
  }
  for (const TetrahedralSoftbodyAttachment &attachment : data.attachments) {
    const int group = attachment.vertex_group[0] ?
                          BKE_id_defgroup_name_index(&mesh.id, attachment.vertex_group) :
                          -1;
    if (group < 0) {
      continue;
    }
    AttachmentSpec spec;
    for (const int i : weights.index_range()) {
      if (BKE_defvert_find_weight(&weights[i], group) > 0.0f) {
        spec.points.append(i);
      }
    }
    spec.target = attachment.target ? original_uid(*attachment.target) : r_body.key.object;
    spec.strength = std::clamp(attachment.strength, 0.0f, 1.0f);
    spec.max_distance = attachment.max_distance * meters_per_unit;
    r_body.key.attachments.append(std::move(spec));
  }
  r_body.key.surface = collision::surface_from_mesh(mesh, data, r_body.key.strands);
  /* Strands keep their radius on top of the body's contact distances. */
  const double radius = r_body.key.strands.is_empty() ? 0.0 :
                                                         data.strand_radius * meters_per_unit;
  r_body.skin = skin_settings(data);
  r_body.inputs = xpbd::BodyInputs{std::move(targets),
                                   std::move(pin_strengths),
                                   {std::clamp(data.collision_quality, 1, 32),
                                    data.distance_min * meters_per_unit + radius,
                                    data.impulse_clamp,
                                    data.self_distance_min * meters_per_unit + radius,
                                    data.self_friction * 0.01,
                                    data.self_impulse_clamp}};
  return nullptr;
}

static const TetrahedralSoftbodyModifierData *find_softbody(const Object &object)
{
  return reinterpret_cast<const TetrahedralSoftbodyModifierData *>(
      BKE_modifiers_findby_type(&object, eModifierType_TetrahedralSoftbody));
}

/** The soft bodies that are set to simulate in the world of \a host, in a stable order. */
static Vector<Object *> world_members(const ModifierEvalContext &ctx)
{
  Vector<Object *> result;
  uint count = 0;
  Object **objects = BKE_collision_objects_create(
      ctx.depsgraph, ctx.object, nullptr, &count, eModifierType_TetrahedralSoftbody);
  const Scene *scene = DEG_get_evaluated_scene(ctx.depsgraph);
  const int mode = (ctx.flag & MOD_APPLY_RENDER) ? eModifierMode_Render : eModifierMode_Realtime;
  const unsigned int host = original_uid(*ctx.object);
  for (Object *object : Span(objects, count)) {
    const TetrahedralSoftbodyModifierData *member = find_softbody(*object);
    if (object->type == OB_MESH && member && member->world_object &&
        original_uid(*member->world_object) == host &&
        BKE_modifier_is_enabled(scene, const_cast<ModifierData *>(&member->modifier), mode))
    {
      result.append(object);
    }
  }
  BKE_collision_objects_free(objects);
  return result;
}

/* A member of another body's world copies its result from that body's world. */
static void deform_member(ModifierData *md,
                          const ModifierEvalContext *ctx,
                          MutableSpan<float3> positions,
                          const TetrahedralSoftbodyModifierData &data)
{
  clear_runtime(md);
  const Object *host = DEG_get_evaluated(ctx->depsgraph,
                                         DEG_get_original(data.world_object));
  const TetrahedralSoftbodyModifierData *host_data = host ? find_softbody(*host) : nullptr;
  const auto *world = host_data ? static_cast<const TetSoftbodyCache *>(host_data->modifier.runtime) :
                                  nullptr;
  if (!world || world->output_time < 0.0) {
    /* Before the world's start frame, or before it has been simulated. */
    return;
  }
  const int64_t body = world->output_objects.first_index_of_try(original_uid(*ctx->object));
  if (body == -1) {
    BKE_modifier_set_warning(ctx->object, md, "Not simulated by the Simulate With object yet");
    return;
  }
  const IndexRange points = world->output_ranges[body];
  if (points.size() != positions.size()) {
    BKE_modifier_set_error(ctx->object,
                           md,
                           "The world reads this object's own mesh. Apply the modifiers above "
                           "this one");
    return;
  }
  positions.copy_from(world->output.as_span().slice(points));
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
  if (data->world_object) {
    deform_member(md, ctx, positions, *data);
    return;
  }
  auto *cache = static_cast<TetSoftbodyCache *>(md->runtime);
  if (cache) {
    cache->output_time = -1.0;
  }
  const Vector<Object *> members = world_members(*ctx);
  const bool shared = !members.is_empty();
  /* The world's bodies and their points: this object first, then the members. */
  Vector<unsigned int> layout_objects = {original_uid(*ctx->object)};
  Vector<IndexRange> layout_ranges = {positions.index_range()};
  for (const Object *member : members) {
    const Mesh *member_mesh = DEG_get_evaluated(
        ctx->depsgraph, reinterpret_cast<Mesh *>(DEG_get_original(member)->data));
    layout_objects.append(original_uid(*member));
    layout_ranges.append(IndexRange(layout_ranges.last().one_after_last(), member_mesh->verts_num));
  }
  const float4x4 &object_to_world = ctx->object->object_to_world();
  /* Give the members their positions from a frame that holds every body in its own object's
   * local space, as Blender's point cache does for a shared world. */
  const auto publish = [&](const Span<float3> frame_positions, const double frame_time) {
    cache->output_objects = layout_objects;
    cache->output_ranges = layout_ranges;
    cache->output = frame_positions;
    cache->output_time = frame_time;
  };

  PointCache &point_cache = *data->point_cache;
  const float scene_time = DEG_get_ctime(ctx->depsgraph);
  /* A shared world caches every body's points, this object's first. */
  Array<float3> world_frame(shared ? layout_ranges.last().one_after_last() : 0);
  TetrahedralSoftbodyCacheFrame frame{shared ? MutableSpan<float3>(world_frame) : positions};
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
  const bool timing_changed = cache && cache->steps_per_frame != steps_per_frame;
  const bool skin_changed = cache && !cache->bodies.is_empty() &&
                            cache->bodies[0].skin != skin_settings(*data);
  const bool baked = point_cache.flag & PTCACHE_BAKED;
  if (baked || (scene_time > end && !timing_changed && !skin_changed &&
                !(point_cache.flag & PTCACHE_OUTDATED) && BKE_ptcache_id_exist(&pid, end)))
  {
    /* Replay the final evaluated local positions, including animated pins. No solver state,
     * rest mesh or collider sampling is needed, even on the first evaluation after loading. */
    Array<float3> cached(frame.positions.size());
    frame.positions = cached;
    const bool read = BKE_ptcache_read(&pid, time, false) && frame.has_positions &&
                      !frame.error;
    if (read) {
      positions.copy_from(cached.as_span().take_front(positions.size()));
    }
    else {
      BKE_modifier_set_error(
          ctx->object, md, "%s", frame.error ? frame.error : "Cannot read the cached tetrahedral mesh");
    }
    if (baked) {
      /* A baked world needs no solver, only what its members read. */
      clear_runtime(md);
      cache = nullptr;
      if (shared) {
        cache = MEM_new<TetSoftbodyCache>(__func__);
        cache->slot = &point_cache;
        cache->steps_per_frame = steps_per_frame;
        md->runtime = cache;
      }
    }
    if (shared && read && cache) {
      publish(cached, time);
    }
    return;
  }

  if (cache && (cache->slot != &point_cache ||
                ((point_cache.flag & PTCACHE_BAKING) && time == start))) {
    clear_runtime(md);
    cache = nullptr;
  }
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

  /* This object is the first body, followed by the members. */
  Array<BodySource> sources(1 + members.size());
  if (const char *error = read_body(*ctx->depsgraph,
                                    *ctx->object,
                                    *mesh,
                                    positions,
                                    *data,
                                    meters_per_unit,
                                    sources[0]))
  {
    BKE_modifier_set_error(ctx->object, md, "%s", error);
    clear_runtime(md);
    return;
  }
  for (const int i : members.index_range()) {
    const Object &member = *members[i];
    /* The member's own mesh data, evaluated before the member's modifiers. */
    Mesh *member_data = reinterpret_cast<Mesh *>(DEG_get_original(members[i])->data);
    const Mesh *member_mesh = DEG_get_evaluated(ctx->depsgraph, member_data);
    if (const char *error = read_body(*ctx->depsgraph,
                                      member,
                                      *member_mesh,
                                      member_mesh->vert_positions(),
                                      *find_softbody(member),
                                      meters_per_unit,
                                      sources[1 + i]))
    {
      BKE_modifier_set_error(ctx->object, md, "%s: %s", member.id.name + 2, error);
      clear_runtime(md);
      return;
    }
  }

  const xpbd::FrameInputs empty{};
  const xpbd::FrameInputs &known = cache && int(time) >= cache->settings.start_frame ?
                                       cache->inputs_at(int(time)) :
                                       empty;
  bool unsupported_fields = false;
  xpbd::FrameInputs inputs{{},
                           collision::sample_colliders(*ctx, *data, meters_per_unit, known.colliders),
                           force_fields::sample(*ctx, known.fields, unsupported_fields)};
  for (const BodySource &source : sources) {
    inputs.bodies.append(source.inputs);
  }
  if (unsupported_fields) {
    BKE_modifier_set_warning(ctx->object,
                             md,
                             "Surface, Every Point, Texture, Fluid Flow and particle force fields "
                             "are ignored");
  }
  /* With a target group the upstream pose is animated input. Capture the material reference
   * at the start of the run and allow editing that pose at the start frame. */
  const auto world_matches = [&]() {
    if (!cache || !(cache->settings == world_settings) ||
        cache->bodies.size() != sources.size())
    {
      return false;
    }
    for (const int b : sources.index_range()) {
      const BodySource &source = sources[b];
      const BodyKey &key = cache->keys[b];
      const xpbd::Body &body = cache->bodies[b];
      if (key.object != source.key.object || !(body.settings == source.settings) ||
          body.points.size() != source.input.size() || !(key.surface == source.key.surface) ||
          key.pins.as_span() != source.key.pins.as_span() ||
          key.triangles.as_span() != source.key.triangles.as_span() ||
          key.cells.as_span() != source.key.cells.as_span() ||
          key.attachments.as_span() != source.key.attachments.as_span() ||
          key.strands.as_span() != source.key.strands.as_span())
      {
        return false;
      }
      if ((!source.has_target_group || time == world_settings.start_frame) &&
          cache->particles.rest.as_span().slice(body.points) != source.input.as_span())
      {
        return false;
      }
    }
    return true;
  };
  const bool can_write = DEG_is_active(ctx->depsgraph);
  if (!world_matches()) {
    if (can_write && (cache || time == start || (point_cache.flag & PTCACHE_OUTDATED))) {
      BKE_ptcache_id_clear(&pid, PTCACHE_CLEAR_ALL, 0);
    }
    clear_runtime(md);
    cache = MEM_new<TetSoftbodyCache>(__func__);
    cache->slot = &point_cache;
    md->runtime = cache;
    cache->settings = world_settings;
    cache->steps_per_frame = steps_per_frame;
    for (BodySource &source : sources) {
      const std::optional<int> added = xpbd::add_deformable_body(*cache,
                                                                 source.settings,
                                                                 source.input,
                                                                 source.key.cells,
                                                                 source.key.triangles,
                                                                 source.key.strands,
                                                                 source.key.pins,
                                                                 source.key.surface);
      if (!added) {
        const char *error = source.key.cells.is_empty() && source.key.triangles.is_empty() ?
                                "Expected tetrahedra from Tetrahedralize, or faces for cloth" :
                                "Every vertex needs a tetrahedron, face or strand edge";
        if (source.object == ctx->object) {
          BKE_modifier_set_error(ctx->object, md, "%s", error);
        }
        else {
          BKE_modifier_set_error(ctx->object, md, "%s: %s", source.object->id.name + 2, error);
        }
        clear_runtime(md);
        return;
      }
      xpbd::set_skin(*cache, cache->bodies[*added], source.skin);
      cache->keys.append(source.key);
    }
    /* Bind attachments once every body of the world is in place. */
    for (const int b : sources.index_range()) {
      for (const AttachmentSpec &spec : sources[b].key.attachments) {
        const int64_t target = layout_objects.first_index_of_try(spec.target);
        if (target == -1) {
          BKE_modifier_set_warning(ctx->object,
                                   md,
                                   "%s: An attachment's target does not simulate in this world",
                                   sources[b].object->id.name + 2);
          continue;
        }
        const int64_t offset = cache->bodies[b].points.start();
        Array<int> points(spec.points.size());
        for (const int i : points.index_range()) {
          points[i] = int(spec.points[i] + offset);
        }
        xpbd::add_attachments(*cache,
                              cache->bodies[b],
                              points,
                              cache->bodies[target],
                              spec.max_distance,
                              spec.strength);
      }
    }
    cache->reset();
    cache->history_end = cache->frame;
    cache->history.emplace(cache->frame, inputs);
  }
  else if (timing_changed ||
           std::any_of(sources.index_range().begin(), sources.index_range().end(), [&](int b) {
             return cache->bodies[b].skin != sources[b].skin;
           }))
  {
    /* Keep the original rest mesh and replay the recorded pin, collider and field
     * trajectories. */
    for (const int b : sources.index_range()) {
      if (cache->bodies[b].skin != sources[b].skin) {
        xpbd::set_skin(*cache, cache->bodies[b], sources[b].skin);
      }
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
        if (shared) {
          positions.copy_from(world_frame.as_span().take_front(positions.size()));
          publish(world_frame, time);
        }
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
  for (const double3 &position : output) {
    if (!std::isfinite(position.x) || !std::isfinite(position.y) || !std::isfinite(position.z)) {
      BKE_modifier_set_error(ctx->object, md, "The tetrahedral simulation diverged");
      clear_runtime(md);
      return;
    }
  }
  /* This object is the world's first body, so its points come first. */
  const Span<double> strengths = sources[0].strengths;
  const double4x4 world_to_local(world_to_object);
  for (const int i : positions.index_range()) {
    if (strengths[i] < 1.0 || sources[0].has_driver) {
      positions[i] = float3(math::transform_point(world_to_local, output[i] / meters_per_unit));
    }
  }
  if (shared) {
    /* Each member's points in its own local space, like a body on its own would output. */
    world_frame.as_mutable_span().take_front(positions.size()).copy_from(positions);
    for (const int m : members.index_range()) {
      const BodySource &source = sources[1 + m];
      const IndexRange points = layout_ranges[1 + m];
      const Mesh *member_mesh = DEG_get_evaluated(
          ctx->depsgraph, reinterpret_cast<Mesh *>(DEG_get_original(members[m])->data));
      const Span<float3> rest = member_mesh->vert_positions();
      float4x4 member_to_object;
      if (!invert_m4_m4(member_to_object.ptr(), members[m]->object_to_world().ptr())) {
        BKE_modifier_set_error(ctx->object,
                               md,
                               "%s: The object transform must be invertible",
                               members[m]->id.name + 2);
        clear_runtime(md);
        return;
      }
      const double4x4 member_local(member_to_object);
      for (const int i : points.index_range()) {
        world_frame[points[i]] = source.strengths[i] < 1.0 || source.has_driver ?
                                     float3(math::transform_point(
                                         member_local, output[points[i]] / meters_per_unit)) :
                                     rest[i];
      }
    }
    publish(world_frame, time);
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

static bool is_world_member(Object * /*object*/, ModifierData *md)
{
  return md && reinterpret_cast<const TetrahedralSoftbodyModifierData *>(md)->world_object;
}

/* Whoever simulates a body reads its driver's evaluated mesh and its pin groups' bones. */
static void add_driver_relations(DepsNodeHandle *node, Object * /*object*/, ModifierData *md)
{
  const auto *data = reinterpret_cast<const TetrahedralSoftbodyModifierData *>(md);
  if (!data) {
    return;
  }
  if (data->driver_object) {
    DEG_add_object_relation(
        node, data->driver_object, DEG_OB_COMP_GEOMETRY, "Tetrahedral Soft Body Driver");
    DEG_add_object_relation(
        node, data->driver_object, DEG_OB_COMP_TRANSFORM, "Tetrahedral Soft Body Driver");
  }
  for (const TetrahedralSoftbodyPinGroup &pin : data->pin_groups) {
    if (pin.object && pin.object->type == OB_ARMATURE) {
      DEG_add_object_relation(
          node, pin.object, DEG_OB_COMP_EVAL_POSE, "Tetrahedral Soft Body Pin Bone");
      DEG_add_object_relation(
          node, pin.object, DEG_OB_COMP_TRANSFORM, "Tetrahedral Soft Body Pin Bone");
    }
  }
}

static void update_depsgraph(ModifierData *md, const ModifierUpdateDepsgraphContext *ctx)
{
  const auto *data = reinterpret_cast<const TetrahedralSoftbodyModifierData *>(md);
  if (data->world_object) {
    /* The world object simulates this body and its colliders and fields. */
    DEG_add_object_relation(
        ctx->node, data->world_object, DEG_OB_COMP_GEOMETRY, "Tetrahedral Soft Body World");
    DEG_add_depends_on_transform_relation(ctx->node, "Tetrahedral Soft Body");
    return;
  }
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
  DEG_add_world_member_relations(ctx->node,
                                 ctx->object,
                                 eModifierType_TetrahedralSoftbody,
                                 is_world_member,
                                 add_driver_relations,
                                 "Tetrahedral Soft Body Member");
  add_driver_relations(ctx->node, ctx->object, md);
  DEG_add_depends_on_transform_relation(ctx->node, "Tetrahedral Soft Body");
}

static void foreach_ID_link(ModifierData *md, Object *object, IDWalkFunc walk, void *user_data)
{
  auto *data = reinterpret_cast<TetrahedralSoftbodyModifierData *>(md);
  walk(user_data, object, reinterpret_cast<ID **>(&data->collision_collection), IDWALK_CB_NOP);
  walk(user_data, object, reinterpret_cast<ID **>(&data->world_object), IDWALK_CB_NOP);
  walk(user_data, object, reinterpret_cast<ID **>(&data->driver_object), IDWALK_CB_NOP);
  for (TetrahedralSoftbodyPinGroup &pin : data->pin_groups) {
    walk(user_data, object, reinterpret_cast<ID **>(&pin.object), IDWALK_CB_NOP);
  }
  for (TetrahedralSoftbodyAttachment &attachment : data->attachments) {
    walk(user_data, object, reinterpret_cast<ID **>(&attachment.target), IDWALK_CB_NOP);
  }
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
