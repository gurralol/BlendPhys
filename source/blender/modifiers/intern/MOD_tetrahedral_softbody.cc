/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup modifiers
 */

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <iterator>
#include <map>
#include <numbers>
#include <optional>

#include "BLI_array.hh"
#include "BLI_listbase.h"
#include "BLI_map.hh"
#include "BLI_math_matrix.h"
#include "BLI_math_matrix.hh"
#include "BLI_math_vector.hh"
#include "BLI_ordered_edge.hh"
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
#include "UI_interface_layout.hh"
#include "UI_resources.hh"

namespace blender {

namespace contact = tetrahedral_collision;

struct MaterialProperty {
  double base;
  Array<double> per_vertex;

  double operator[](const int vertex) const
  {
    return per_vertex.is_empty() ? base : per_vertex[vertex];
  }

  double cell_mean(const std::array<int, 4> &vertices) const
  {
    if (per_vertex.is_empty()) {
      return base;
    }
    const auto [a, b, c, d] = vertices;
    return (per_vertex[a] + per_vertex[b] + per_vertex[c] + per_vertex[d]) * 0.25;
  }

  bool operator==(const MaterialProperty &) const = default;
};

static MaterialProperty material_property(const Mesh &mesh,
                                          const char *group_name,
                                          const double base,
                                          const double full_weight)
{
  MaterialProperty result{base, {}};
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

static MaterialProperty damping_factors(const MaterialProperty &damping, const double dt)
{
  MaterialProperty decay{std::exp(-damping.base * dt), Array<double>(damping.per_vertex.size())};
  for (const int i : decay.per_vertex.index_range()) {
    decay.per_vertex[i] = std::exp(-damping.per_vertex[i] * dt);
  }
  return decay;
}

struct TetSoftbodySettings {
  double step_seconds;
  MaterialProperty density;
  MaterialProperty shear_compliance;
  MaterialProperty volume_compliance;
  MaterialProperty damping;
  double floor_height;
  double floor_friction;
  bool use_floor;
  double3 gravity;
  int iterations;
  int start_frame;
  /** The solver works in meters. Force fields are evaluated in scene units. */
  double meters_per_unit;

  bool operator==(const TetSoftbodySettings &) const = default;
};

struct TetSoftbodyConstraint {
  std::array<int, 4> vertices;
  double inverse_rest_determinant;
  double shear_compliance;
  double volume_compliance;
  double3x3 rest_inverse;
  double shear_lambda = 0.0;
  double volume_lambda = 0.0;
};

struct SkinSettings {
  double stretch_compliance;
  double bending_compliance;

  bool operator==(const SkinSettings &) const = default;
};

struct SkinTriangle {
  std::array<int, 3> vertices;
  /** Nonzero entries of the inverse rest edge matrix in a local tangent frame. */
  double inv_x, inv_xy, inv_y;
  double compliance;
  double lambda = 0.0;
};

struct SkinHinge {
  /** Shared edge followed by the two opposite vertices. */
  std::array<int, 4> vertices;
  double rest_angle;
  double compliance;
  double lambda = 0.0;
};

/* Force fields are recorded at each frame like pins and colliders, so a replay pushes the body
 * exactly as the first run did. Blender's own field code evaluates the recorded copies. */
namespace force_fields {

/** One field object as it was at a recorded frame. */
struct Field {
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

/** Keyed by the field object's session UID. Unchanged fields share one record. */
using Fields = std::map<unsigned int, std::shared_ptr<const Field>>;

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

/** Record the scene's force fields. A field that did not change keeps its earlier record. */
static Fields sample(const ModifierEvalContext &ctx, const Fields &known, bool &r_unsupported)
{
  Fields result;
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
    if (found != known.end() && found->second->matches(pd, object->object_to_world())) {
      result.emplace(id, found->second);
      continue;
    }
    result.emplace(id, std::make_shared<const Field>(pd, object->object_to_world()));
  }
  return result;
}

}  // namespace force_fields

struct TetSoftbodyRuntime {
  TetSoftbodySettings settings;
  Array<double3> rest;
  Array<double3> positions;
  Array<double3> previous;
  Array<double3> velocities;
  Array<double> inverse_masses;
  Array<double> unpinned_inverse_masses;
  MaterialProperty substep_decay;
  Vector<int> pins;
  contact::Surface surface;
  Array<TetSoftbodyConstraint> tetrahedra;
  std::optional<SkinSettings> skin;
  Vector<SkinTriangle> skin_triangles;
  Vector<SkinHinge> skin_hinges;
  Vector<int> cells_touching_skin;
  /** Faces used by exactly one cell, wound so that their normals point out of the body. */
  Vector<int3> boundary_faces;
  double steps_per_frame;
  int frame = 0;

  double step_at_frame(const double sample_frame) const
  {
    return (sample_frame - settings.start_frame) * steps_per_frame;
  }

  void reset()
  {
    positions.as_mutable_span().copy_from(rest);
    velocities.fill(double3(0));
    frame = settings.start_frame;
  }
};

struct FrameInputs {
  Array<double3> pins;
  Array<double> pin_strengths;
  contact::Colliders colliders;
  contact::Settings collision;
  force_fields::Fields fields;
  bool operator==(const FrameInputs &) const = default;
};

struct TetSoftbodyCache {
  /* Runtime history belongs to one editable cache slot. */
  const PointCache *slot;
  TetSoftbodyRuntime sim;
  /* Only retain inputs when they change. Static colliders share one immutable surface. */
  std::map<int, FrameInputs> history;
  int history_end;
  /* Set at the start of each evaluation for field evaluation, and only valid during it. */
  Depsgraph *depsgraph = nullptr;
  Scene *scene = nullptr;

  const FrameInputs &inputs_at(const int frame) const
  {
    return std::prev(history.upper_bound(frame))->second;
  }

  contact::Colliders colliders_at(const double frame) const
  {
    const int whole = int(std::floor(frame));
    const contact::Colliders &from = inputs_at(whole).colliders;
    return frame == whole ?
               from :
               contact::interpolate(from, inputs_at(whole + 1).colliders, frame - whole);
  }
};

namespace force_fields {

/**
 * Wind pressure in N/m^2 on a surface facing the wind, per m/s^2 of field value. A sheet of
 * 1 kg/m^2 facing the wind accelerates at the field's value. Heavier bodies accelerate less.
 */
constexpr double wind_areal_density = 1.0;

/** The recorded fields of one frame, in the form Blender's field evaluation reads. */
class Frame {
  Vector<EffectorCache> caches_;
  ListBaseT<EffectorCache> list_ = {nullptr, nullptr};
  EffectorWeights weights_ = full_weights();

 public:
  Frame(const Fields &fields, Depsgraph *depsgraph, Scene *scene)
  {
    caches_.reserve(fields.size());
    for (const auto &item : fields) {
      const Field &field = *item.second;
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
  Frame(const Frame &) = delete;
  Frame &operator=(const Frame &) = delete;

  bool is_empty() const
  {
    return caches_.is_empty();
  }

  /**
   * Add one solver tick of field acceleration to the velocities of movable vertices.
   * - The part of a field that acts along surfaces (all of it for Wind, by its Wind Factor)
   *   pushes the boundary faces that face the oncoming air, in proportion to their area.
   * - The rest accelerates every vertex equally, like gravity.
   * Noise is seeded from the tick, so a replay draws the same values.
   */
  void push(const Span<double3> positions,
            MutableSpan<double3> velocities,
            const Span<double> inverse_masses,
            const Span<int3> boundary_faces,
            const double meters_per_unit,
            const double dt,
            const uint32_t tick)
  {
    if (this->is_empty()) {
      return;
    }
    for (EffectorCache &cache : caches_) {
      cache.rng = BLI_rng_new(uint32_t(cache.pd->seed) + tick);
    }
    Array<double3> wind(positions.size());
    bool has_wind = false;
    for (const int vertex : positions.index_range()) {
      /* Blender's fields work in scene units per second, as for particles of unit mass. */
      float3 location(positions[vertex] / meters_per_unit);
      float3 velocity(velocities[vertex] / meters_per_unit);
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
      wind[vertex] = double3(wind_force) * meters_per_unit;
      has_wind = has_wind || !math::is_zero(wind_force);
      if (inverse_masses[vertex] != 0.0) {
        velocities[vertex] += double3(force) * (meters_per_unit * dt);
      }
    }
    if (has_wind) {
      for (const int3 &face : boundary_faces) {
        const double3 normal = math::cross(positions[face.y] - positions[face.x],
                                           positions[face.z] - positions[face.x]);
        const double3 air = (wind[face.x] + wind[face.y] + wind[face.z]) / 3.0;
        /* Twice the face area times the oncoming air along the outward normal. */
        const double flux = math::dot(air, normal);
        const double length = math::length(normal);
        if (flux >= 0.0 || length == 0.0) {
          continue;
        }
        const double3 force = normal * (wind_areal_density * flux / (2.0 * length));
        for (const int vertex : {face.x, face.y, face.z}) {
          velocities[vertex] += force * (inverse_masses[vertex] * dt / 3.0);
        }
      }
    }
    for (EffectorCache &cache : caches_) {
      BLI_rng_free(cache.rng);
      cache.rng = nullptr;
    }
  }
};

}  // namespace force_fields

static double3x3 edge_matrix(const Span<double3> positions, const std::array<int, 4> &vertices)
{
  const auto [a, b, c, d] = vertices;
  return {positions[b] - positions[a], positions[c] - positions[a], positions[d] - positions[a]};
}

static bool initialize_constraints(TetSoftbodyRuntime &sim)
{
  /* World positions are in meters. Lump the nodal densities (kg/m^3) onto the four vertices. */
  sim.inverse_masses.fill(0.0);
  /* Disconnected islands can have opposite winding after a reflection. Check winding
   * wherever cells share a vertex, which also detects an inverted cell within an island. */
  Array<int8_t> vertex_orientation(sim.rest.size(), 0);
  for (TetSoftbodyConstraint &tet : sim.tetrahedra) {
    const double3x3 edges = edge_matrix(sim.rest, tet.vertices);
    const double3 bc = math::cross(edges[1], edges[2]);
    const double det = math::dot(edges[0], bc);
    const double volume = std::abs(det) / 6.0;
    if (!(volume > 0.0) || !std::isfinite(1.0 / volume)) {
      return false;
    }
    const int8_t orientation = det < 0.0 ? -1 : 1;
    tet.inverse_rest_determinant = 1.0 / det;
    /* Sample the linearly interpolated compliances at the rest centroid. */
    tet.shear_compliance = 2.0 * sim.settings.shear_compliance.cell_mean(tet.vertices) / volume;
    tet.volume_compliance = sim.settings.volume_compliance.cell_mean(tet.vertices) / volume;
    tet.rest_inverse = math::transpose(double3x3(
                           bc, math::cross(edges[2], edges[0]), math::cross(edges[0], edges[1]))) *
                       tet.inverse_rest_determinant;
    for (const int vertex : tet.vertices) {
      if (vertex_orientation[vertex] == -orientation) {
        return false;
      }
      vertex_orientation[vertex] = orientation;
      sim.inverse_masses[vertex] += sim.settings.density[vertex] * volume / 4.0;
    }
  }
  for (double &mass : sim.inverse_masses) {
    if (!(mass > 0.0) || !std::isfinite(mass)) {
      return false;
    }
    mass = 1.0 / mass;
  }
  sim.unpinned_inverse_masses = sim.inverse_masses;
  return true;
}

/* Find the material boundary from the cell table, independently of displayed faces. Each face
 * is wound so that its normal points away from the fourth vertex of its cell. */
static void set_boundary_faces(TetSoftbodyRuntime &sim)
{
  struct CellFace {
    std::array<int, 3> key;
    int3 face;
  };
  Vector<CellFace> faces;
  faces.reserve(4 * sim.tetrahedra.size());
  for (const TetSoftbodyConstraint &tet : sim.tetrahedra) {
    const auto &v = tet.vertices;
    for (const int i : IndexRange(4)) {
      int3 face(v[i], v[(i + 1) % 4], v[(i + 2) % 4]);
      const double3 &a = sim.rest[face.x];
      const double3 normal = math::cross(sim.rest[face.y] - a, sim.rest[face.z] - a);
      if (math::dot(normal, sim.rest[v[(i + 3) % 4]] - a) > 0.0) {
        std::swap(face.y, face.z);
      }
      std::array<int, 3> key = {face.x, face.y, face.z};
      std::sort(key.begin(), key.end());
      faces.append({key, face});
    }
  }
  std::sort(faces.begin(), faces.end(), [](const CellFace &a, const CellFace &b) {
    return a.key < b.key;
  });
  sim.boundary_faces.clear();
  for (int64_t i = 0; i < faces.size();) {
    int64_t next = i + 1;
    while (next < faces.size() && faces[next].key == faces[i].key) {
      next++;
    }
    if (next - i == 1) {
      sim.boundary_faces.append(faces[i].face);
    }
    i = next;
  }
}

template<size_t Size>
static void project_constraint(TetSoftbodyRuntime &sim,
                               const std::array<int, Size> &vertices,
                               const std::array<double3, Size> &gradients,
                               const double value,
                               const double alpha,
                               double &lambda)
{
  double denominator = alpha;
  for (const int i : IndexRange(Size)) {
    denominator += sim.inverse_masses[vertices[i]] * math::length_squared(gradients[i]);
  }
  if (denominator == 0.0) {
    return;
  }
  const double step = -(value + alpha * lambda) / denominator;
  lambda += step;
  for (const int i : IndexRange(Size)) {
    sim.positions[vertices[i]] += gradients[i] * (step * sim.inverse_masses[vertices[i]]);
  }
}

static std::array<double3, 4> tet_gradients(const double3x3 &gradient)
{
  return {-gradient[0] - gradient[1] - gradient[2], gradient[0], gradient[1], gradient[2]};
}

static void solve_material(TetSoftbodyRuntime &sim,
                           TetSoftbodyConstraint &tet,
                           const double inverse_dt_squared)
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
                       tet_gradients(gradient),
                       shear,
                       tet.shear_compliance * inverse_dt_squared,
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
                     tet_gradients(gradient),
                     volume_ratio - 1.0,
                     tet.volume_compliance * inverse_dt_squared,
                     tet.volume_lambda);
}

static double hinge_angle(const double3 &edge_direction, const double3 &n1, const double3 &n2)
{
  return std::atan2(math::dot(edge_direction, math::cross(n1, n2)), math::dot(n1, n2));
}

static void set_skin(TetSoftbodyRuntime &sim, const std::optional<SkinSettings> &settings)
{
  sim.skin = settings;
  sim.skin_triangles.clear_and_shrink();
  sim.skin_hinges.clear_and_shrink();
  sim.cells_touching_skin.clear_and_shrink();
  if (!settings) {
    return;
  }
  /* A face shared by two cells is internal. Compute the material boundary once from the
   * cell table, independently of displayed faces and collision exclusions. */
  using Face = std::array<int, 3>;
  Vector<Face> faces;
  faces.reserve(4 * sim.tetrahedra.size());
  for (const TetSoftbodyConstraint &tet : sim.tetrahedra) {
    for (const int i : IndexRange(4)) {
      Face face = {tet.vertices[i], tet.vertices[(i + 1) % 4], tet.vertices[(i + 2) % 4]};
      std::sort(face.begin(), face.end());
      faces.append(face);
    }
  }
  std::sort(faces.begin(), faces.end());
  Map<OrderedEdge, int2> opposite_vertices;
  Array<bool> movable_skin_vertex(sim.rest.size(), false);
  for (auto first = faces.begin(); first != faces.end();) {
    const Face &face = *first++;
    if (first != faces.end() && *first == face) {
      first = std::find_if(first, faces.end(), [&](const Face &other) { return other != face; });
      continue;
    }
    const auto [a, b, c] = face;
    const double3 ab = sim.rest[b] - sim.rest[a];
    const double3 ac = sim.rest[c] - sim.rest[a];
    const double length = math::length(ab);
    const double twice_area = math::length(math::cross(ab, ac));
    sim.skin_triangles.append({face,
                               1.0 / length,
                               -math::dot(ab, ac) / (length * twice_area),
                               length / twice_area,
                               2.0 * settings->stretch_compliance / twice_area});
    for (const int i : IndexRange(3)) {
      movable_skin_vertex[face[i]] = sim.inverse_masses[face[i]] > 0.0;
      const OrderedEdge edge(face[i], face[(i + 1) % 3]);
      int2 &pair = opposite_vertices.lookup_or_add(edge, int2(-1));
      const int opposite = face[(i + 2) % 3];
      if (pair.x == -1) {
        pair.x = opposite;
      }
      else {
        /* More than two incident boundary triangles do not define a unique hinge. */
        pair.y = pair.y == -1 ? opposite : -2;
      }
    }
  }
  for (const int i : sim.tetrahedra.index_range()) {
    const auto &vertices = sim.tetrahedra[i].vertices;
    if (std::any_of(
            vertices.begin(), vertices.end(), [&](int v) { return movable_skin_vertex[v]; }))
    {
      sim.cells_touching_skin.append(i);
    }
  }
  for (const auto item : opposite_vertices.items()) {
    const int c = item.value.x, d = item.value.y;
    if (d < 0) {
      continue;
    }
    const auto [a, b] = item.key;
    const double3 e = sim.rest[b] - sim.rest[a];
    const double3 n1 = math::cross(e, sim.rest[c] - sim.rest[a]);
    const double3 n2 = math::cross(sim.rest[d] - sim.rest[a], e);
    const double length = math::length(e);
    /* Discrete shell bending weight 3 L^2 / (A1 + A2), evaluated in the rest pose. */
    const double inverse_weight = (math::length(n1) + math::length(n2)) / (6.0 * length * length);
    sim.skin_hinges.append({{a, b, c, d},
                            hinge_angle(e / length, n1, n2),
                            settings->bending_compliance * inverse_weight});
  }
}

static void solve_skin_stretch(TetSoftbodyRuntime &sim, SkinTriangle &tri, const double inv_dt2)
{
  const auto [a, b, c] = tri.vertices;
  const double3 ab = sim.positions[b] - sim.positions[a];
  const double3 ac = sim.positions[c] - sim.positions[a];
  const double3 u = ab * tri.inv_x;
  const double3 v = ab * tri.inv_xy + ac * tri.inv_y;
  /* Frobenius norm of the in-plane Green strain. Its rest-area-weighted squared energy
   * penalizes stretch and shear equally in every orientation of the tangent frame. */
  const double xx = 0.5 * (math::dot(u, u) - 1.0);
  const double yy = 0.5 * (math::dot(v, v) - 1.0);
  const double xy = 0.5 * math::dot(u, v);
  const double strain = std::sqrt(xx * xx + yy * yy + 2.0 * xy * xy);
  if (strain <= 1e-12) {
    return;
  }
  const double3 du = (xx * u + xy * v) / strain;
  const double3 dv = (xy * u + yy * v) / strain;
  const double3 gb = du * tri.inv_x + dv * tri.inv_xy;
  const double3 gc = dv * tri.inv_y;
  project_constraint(
      sim, tri.vertices, {-gb - gc, gb, gc}, strain, tri.compliance * inv_dt2, tri.lambda);
}

static void solve_skin_bending(TetSoftbodyRuntime &sim, SkinHinge &hinge, const double inv_dt2)
{
  const auto [a, b, c, d] = hinge.vertices;
  const double3 e = sim.positions[b] - sim.positions[a];
  const double3 ac = sim.positions[c] - sim.positions[a];
  const double3 ad = sim.positions[d] - sim.positions[a];
  const double3 n1 = math::cross(e, ac);
  const double3 n2 = math::cross(ad, e);
  const double l2 = math::length_squared(e);
  const double n1_sq = math::length_squared(n1), n2_sq = math::length_squared(n2);
  if (l2 == 0.0 || n1_sq == 0.0 || n2_sq == 0.0) {
    return;
  }
  const double length = std::sqrt(l2);
  const double angle = hinge_angle(e / length, n1, n2);
  const double delta = std::remainder(angle - hinge.rest_angle, 2.0 * std::numbers::pi);
  const double3 gc = n1 * (-length / n1_sq);
  const double3 gd = n2 * (-length / n2_sq);
  const double3 gb = -(math::dot(ac, e) * gc + math::dot(ad, e) * gd) / l2;
  project_constraint(sim,
                     hinge.vertices,
                     {-gb - gc - gd, gb, gc, gd},
                     delta,
                     hinge.compliance * inv_dt2,
                     hinge.lambda);
}

/* A membrane can pull neighboring surface vertices across a very soft cell during contact.
 * The elastic bulk constraint is compliant even at zero volume. Give severely compressed
 * cells a unilateral orientation constraint, retaining their ordinary material everywhere else. */
static void preserve_cell_orientation(TetSoftbodyRuntime &sim, const TetSoftbodyConstraint &tet)
{
  const double3x3 edges = edge_matrix(sim.positions, tet.vertices);
  const double3 gb = math::cross(edges[1], edges[2]) * tet.inverse_rest_determinant;
  const double ratio = math::dot(edges[0], gb);
  constexpr double min_ratio = 0.05;
  if (ratio >= min_ratio) {
    return;
  }
  const double3 gc = math::cross(edges[2], edges[0]) * tet.inverse_rest_determinant;
  const double3 gd = math::cross(edges[0], edges[1]) * tet.inverse_rest_determinant;
  double lambda = 0.0;
  project_constraint(
      sim, tet.vertices, {-gb - gc - gd, gb, gc, gd}, ratio - min_ratio, 0.0, lambda);
}

static void advance_substep(TetSoftbodyRuntime &sim,
                            const double dt,
                            const Span<double3> from_targets,
                            const Span<double> from_strengths,
                            const FrameInputs &inputs,
                            const double target_fraction,
                            const contact::Frame &colliders,
                            force_fields::Frame &fields,
                            const uint32_t tick)
{
  const TetSoftbodySettings &settings = sim.settings;
  const contact::Settings &collision = inputs.collision;
  const double inverse_dt_squared = 1.0 / (dt * dt);
  Array<double> strengths(sim.pins.size());
  Array<double3> targets(sim.pins.size());
  Array<double3> pin_lambdas(sim.pins.size(), double3(0));
  for (const int i : sim.pins.index_range()) {
    strengths[i] = std::lerp(from_strengths[i], inputs.pin_strengths[i], target_fraction);
    targets[i] = math::interpolate(from_targets[i], inputs.pins[i], target_fraction);
    const int vertex = sim.pins[i];
    sim.inverse_masses[vertex] = strengths[i] >= 1.0 ? 0.0 : sim.unpinned_inverse_masses[vertex];
  }
  fields.push(sim.positions,
              sim.velocities,
              sim.inverse_masses,
              sim.boundary_faces,
              settings.meters_per_unit,
              dt,
              tick);
  sim.previous.as_mutable_span().copy_from(sim.positions);
  for (const int vertex : sim.positions.index_range()) {
    if (sim.inverse_masses[vertex] == 0.0) {
      continue;
    }
    sim.velocities[vertex] += settings.gravity * dt;
    sim.positions[vertex] += sim.velocities[vertex] * dt;
  }
  for (const int i : inputs.pins.index_range()) {
    if (strengths[i] >= 1.0) {
      sim.positions[sim.pins[i]] = targets[i];
    }
  }
  for (TetSoftbodyConstraint &tet : sim.tetrahedra) {
    tet.shear_lambda = 0.0;
    tet.volume_lambda = 0.0;
  }
  for (SkinTriangle &triangle : sim.skin_triangles) {
    triangle.lambda = 0.0;
  }
  for (SkinHinge &hinge : sim.skin_hinges) {
    hinge.lambda = 0.0;
  }

  const int quality = colliders.has_contacts(sim.surface) ? collision.quality : 0;
  const int passes = std::max(settings.iterations, quality);
  for (const int i : IndexRange(passes)) {
    /* Interleave material and contact passes, and finish both on the last pass. */
    if ((i + 1) * settings.iterations / passes != i * settings.iterations / passes) {
      for (SkinTriangle &triangle : sim.skin_triangles) {
        solve_skin_stretch(sim, triangle, inverse_dt_squared);
      }
      for (SkinHinge &hinge : sim.skin_hinges) {
        solve_skin_bending(sim, hinge, inverse_dt_squared);
      }
      /* Let the volume respond to surface corrections before projecting contacts. */
      for (TetSoftbodyConstraint &tet : sim.tetrahedra) {
        solve_material(sim, tet, inverse_dt_squared);
      }
      for (const int pin : sim.pins.index_range()) {
        const double strength = strengths[pin];
        if (strength <= 0.0 || strength >= 1.0) {
          continue;
        }
        const int vertex = sim.pins[pin];
        const double weight = sim.inverse_masses[vertex];
        /* A normalized XPBD attachment: at 60 Hz, strength is the correction fraction
         * of an isolated particle. Compliance keeps it independent of solver iterations
         * and the substep duration. The endpoints are exactly free and kinematic. */
        const double alpha = weight * (1.0 - strength) / strength *
                             (inverse_dt_squared / (60.0 * 60.0));
        const double3 correction = -(sim.positions[vertex] - targets[pin] +
                                     alpha * pin_lambdas[pin]) /
                                   (weight + alpha);
        pin_lambdas[pin] += correction;
        sim.positions[vertex] += weight * correction;
      }
    }
    if ((i + 1) * quality / passes != i * quality / passes) {
      colliders.solve(
          sim.surface, collision, sim.rest, sim.previous, sim.inverse_masses, sim.positions, dt);
    }
    for (const int cell : sim.cells_touching_skin) {
      preserve_cell_orientation(sim, sim.tetrahedra[cell]);
    }
    if (!settings.use_floor) {
      continue;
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
        const double2 correction = slip *
                                   std::min(1.0, settings.floor_friction * penetration / distance);
        position.x -= correction.x;
        position.y -= correction.y;
      }
    }
  }

  std::optional<MaterialProperty> partial_decay;
  const MaterialProperty &decay = dt == settings.step_seconds ?
                                      sim.substep_decay :
                                      partial_decay.emplace(damping_factors(settings.damping, dt));
  for (const int vertex : sim.positions.index_range()) {
    const double3 &position = sim.positions[vertex];
    double3 velocity = (position - sim.previous[vertex]) / dt;
    if (settings.use_floor && position.z == settings.floor_height) {
      /* Inelastic contact. The stored strain provides the rebound. */
      velocity.z = 0.0;
    }
    sim.velocities[vertex] = velocity * decay[vertex];
  }
}

static void advance(TetSoftbodyRuntime &sim,
                    const TetSoftbodyCache &cache,
                    const double time,
                    const FrameInputs &inputs,
                    const bool sample_remainder = false)
{
  /* The persistent state lives on a fixed grid measured from the cache start. A frame may
   * contain zero, one or several ticks. Only an output sample may take a final short step. */
  const double start = sim.step_at_frame(sim.frame);
  const double end = sim.step_at_frame(time);
  const double stop = sample_remainder ? end : std::floor(end);
  double step = std::floor(start);
  if (step >= stop) {
    return;
  }
  const FrameInputs &from = cache.inputs_at(sim.frame);
  contact::Frame colliders(from.colliders, inputs.colliders);
  /* Like cloth, use the fields of the frame being solved for all of its ticks. */
  force_fields::Frame fields(inputs.fields, cache.depsgraph, cache.scene);
  const auto fraction_at = [&](const double tick) {
    return end == start ? 1.0 : std::clamp((tick - start) / (end - start), 0.0, 1.0);
  };
  while (step < stop) {
    const double next = std::min(step + 1.0, stop);
    const double factor = fraction_at(next);
    const double dt = (next - step) * sim.settings.step_seconds;
    const uint32_t tick = uint32_t(int64_t(step));
    if (step < start && !inputs.colliders.empty()) {
      /* A tick can straddle scene frames. Sweep from the pose at its actual start. */
      const double frame = sim.settings.start_frame + step / sim.steps_per_frame;
      const contact::Colliders previous = cache.colliders_at(frame);
      const contact::Colliders current = contact::interpolate(
          from.colliders, inputs.colliders, factor);
      contact::Frame crossing(previous, current);
      crossing.set_substep(0.0, 1.0);
      advance_substep(
          sim, dt, from.pins, from.pin_strengths, inputs, factor, crossing, fields, tick);
    }
    else {
      colliders.set_substep(fraction_at(step), factor);
      advance_substep(
          sim, dt, from.pins, from.pin_strengths, inputs, factor, colliders, fields, tick);
    }
    step = next;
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

/* A static collider or field may be moved, added or removed while paused after impact.
 * Replaying just the last frame would leave a body that already fell through the old empty
 * space there, or was pushed by the old field. Preserve animated samples and pin poses when
 * replacing a static input. */
template<typename Samples>
static void update_static_samples(TetSoftbodyCache &cache,
                                  const int frame,
                                  Samples FrameInputs::*member,
                                  const Samples &edited)
{
  const Samples before = cache.inputs_at(frame).*member;
  const auto end = cache.history.upper_bound(frame);
  const auto replace = [&](const unsigned int id, const typename Samples::mapped_type &pose) {
    const auto original = before.find(id);
    for (auto it = cache.history.begin(); it != end; ++it) {
      const Samples &samples = it->second.*member;
      const auto sample = samples.find(id);
      if ((sample == samples.end()) != (original == before.end()) ||
          (sample != samples.end() && sample->second != original->second))
      {
        return;
      }
    }
    for (auto it = cache.history.begin(); it != end; ++it) {
      if (pose) {
        (it->second.*member)[id] = pose;
      }
      else {
        (it->second.*member).erase(id);
      }
    }
  };
  for (const auto &[id, pose] : edited) {
    const auto original = before.find(id);
    if (original == before.end() || original->second != pose) {
      replace(id, pose);
    }
  }
  for (const auto &[id, pose] : before) {
    if (!edited.contains(id)) {
      replace(id, nullptr);
    }
  }
}

static void advance_to_frame(TetSoftbodyCache &cache, const double time, const FrameInputs &inputs)
{
  TetSoftbodyRuntime &sim = cache.sim;
  const int whole_frame = int(std::floor(time));
  /* Re-solve after a rig or collider edit at a previously evaluated frame. */
  if (time == whole_frame && whole_frame <= cache.history_end &&
      !(cache.inputs_at(whole_frame) == inputs))
  {
    const contact::Settings previous = cache.inputs_at(whole_frame).collision;
    const Array<double> previous_strengths = cache.inputs_at(whole_frame).pin_strengths;
    if (previous_strengths != inputs.pin_strengths) {
      /* Treat an edited constant strength as a new setup, while preserving recorded fades
       * on other vertices. Normal animated playback simply appends a new frame below. */
      const auto end = cache.history.upper_bound(whole_frame);
      for (const int pin : previous_strengths.index_range()) {
        if (previous_strengths[pin] != inputs.pin_strengths[pin] &&
            std::all_of(cache.history.begin(), end, [&](const auto &entry) {
              return entry.second.pin_strengths[pin] == previous_strengths[pin];
            }))
        {
          for (auto it = cache.history.begin(); it != end; ++it) {
            it->second.pin_strengths[pin] = inputs.pin_strengths[pin];
          }
        }
      }
      sim.reset();
    }
    if (previous != inputs.collision) {
      /* Replaying after a static property edit should also reproduce the earlier impact.
       * A channel with recorded animation retains its earlier samples. */
      const auto end = cache.history.upper_bound(whole_frame);
      const auto update_channel = [&](auto member) {
        if (previous.*member == inputs.collision.*member ||
            !std::all_of(cache.history.begin(), end, [&](const auto &entry) {
              return entry.second.collision.*member == previous.*member;
            }))
        {
          return;
        }
        for (auto it = cache.history.begin(); it != end; ++it) {
          it->second.collision.*member = inputs.collision.*member;
        }
      };
      update_channel(&contact::Settings::quality);
      update_channel(&contact::Settings::distance);
      update_channel(&contact::Settings::impulse_clamp);
      update_channel(&contact::Settings::self_distance);
      update_channel(&contact::Settings::self_friction);
      update_channel(&contact::Settings::self_impulse_clamp);
      sim.reset();
    }
    if (cache.inputs_at(whole_frame).colliders != inputs.colliders) {
      update_static_samples(cache, whole_frame, &FrameInputs::colliders, inputs.colliders);
      sim.reset();
    }
    if (cache.inputs_at(whole_frame).fields != inputs.fields) {
      update_static_samples(cache, whole_frame, &FrameInputs::fields, inputs.fields);
      sim.reset();
    }
    cache.history.erase(cache.history.lower_bound(whole_frame), cache.history.end());
    cache.history_end = std::max(sim.settings.start_frame, whole_frame - 1);
    if (whole_frame == sim.settings.start_frame) {
      cache.history.emplace(whole_frame, inputs);
    }
  }
  if (whole_frame < sim.frame || sim.frame > cache.history_end) {
    sim.reset();
  }
  while (sim.frame < std::min(whole_frame, cache.history_end)) {
    advance(sim, cache, sim.frame + 1, cache.inputs_at(sim.frame + 1));
    sim.frame++;
  }
  while (sim.frame < whole_frame) {
    /* The depsgraph supplies one pose per evaluation. Interpolate across any skipped frames. */
    const FrameInputs &from = cache.inputs_at(sim.frame);
    if (!(from == inputs)) {
      const double factor = 1.0 / (time - sim.frame);
      /* Fields are not interpolated. Skipped frames use the fields of the evaluated frame. */
      FrameInputs next{inputs.pins,
                       inputs.pin_strengths,
                       contact::interpolate(from.colliders, inputs.colliders, factor),
                       inputs.collision,
                       inputs.fields};
      for (const int i : next.pins.index_range()) {
        next.pins[i] = math::interpolate(from.pins[i], inputs.pins[i], factor);
        next.pin_strengths[i] = std::lerp(from.pin_strengths[i], inputs.pin_strengths[i], factor);
      }
      advance(sim, cache, sim.frame + 1, next);
      cache.history.emplace(sim.frame + 1, std::move(next));
    }
    else {
      advance(sim, cache, sim.frame + 1, from);
    }
    sim.frame++;
    cache.history_end = sim.frame;
  }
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
  const bool timing_changed = cache && cache->sim.steps_per_frame != steps_per_frame;
  std::optional<SkinSettings> skin;
  if (data->use_skin) {
    skin = SkinSettings{data->skin_stretch_compliance, data->skin_bending_compliance};
  }
  const bool skin_changed = cache && cache->sim.skin != skin;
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
  TetSoftbodySettings settings{
      1.0 / steps_per_second,
      material_property(*mesh, data->vertex_group_density, data->density, data->density_max),
      material_property(
          *mesh, data->vertex_group_shear, data->edge_compliance, data->shear_compliance_max),
      material_property(
          *mesh, data->vertex_group_volume, data->volume_compliance, data->volume_compliance_max),
      material_property(*mesh, data->vertex_group_damping, data->damping, data->damping_max),
      data->floor_height * meters_per_unit,
      data->floor_friction,
      data->use_floor != 0,
      gravity * meters_per_unit,
      std::clamp(data->iterations, 1, 32),
      start,
      meters_per_unit,
  };

  const auto cells = tetrahedralize::read_cells(*mesh);
  if (!cells) {
    BKE_modifier_set_error(ctx->object, md, "Invalid tetrahedral connectivity");
    clear_runtime(md);
    return;
  }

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
  TetSoftbodyRuntime *sim = cache ? &cache->sim : nullptr;
  contact::Surface surface = contact::surface_from_mesh(*mesh, *data);
  const FrameInputs empty{};
  const FrameInputs &known = cache && int(time) >= cache->sim.settings.start_frame ?
                                 cache->inputs_at(int(time)) :
                                 empty;
  bool unsupported_fields = false;
  const FrameInputs inputs{
      gather_pins(input, pins),
      std::move(pin_strengths),
      contact::sample_colliders(*ctx, *data, meters_per_unit, known.colliders),
      {std::clamp(data->collision_quality, 1, 32),
       data->distance_min * meters_per_unit,
       data->impulse_clamp,
       data->self_distance_min * meters_per_unit,
       data->self_friction * 0.01,
       data->self_impulse_clamp},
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
  if (!sim || !(sim->settings == settings) || sim->rest.size() != input.size() ||
      !(sim->surface == surface) || pins.as_span() != sim->pins.as_span() ||
      ((!has_target_group || time == settings.start_frame) &&
       input.as_span() != sim->rest.as_span()) ||
      !std::equal(cells->begin(),
                  cells->end(),
                  sim->tetrahedra.begin(),
                  sim->tetrahedra.end(),
                  [](const tetrahedralize::Cell &a, const TetSoftbodyConstraint &b) {
                    return a == b.vertices;
                  }))
  {
    if (can_write && (sim || time == start || (point_cache.flag & PTCACHE_OUTDATED))) {
      BKE_ptcache_id_clear(&pid, PTCACHE_CLEAR_ALL, 0);
    }
    clear_runtime(md);
    cache = MEM_new<TetSoftbodyCache>(__func__);
    cache->slot = &point_cache;
    md->runtime = cache;
    sim = &cache->sim;
    sim->settings = std::move(settings);
    sim->steps_per_frame = steps_per_frame;
    sim->substep_decay = damping_factors(sim->settings.damping, sim->settings.step_seconds);
    sim->rest = input;
    sim->pins = std::move(pins);
    sim->surface = std::move(surface);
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
      clear_runtime(md);
      return;
    }
    set_skin(*sim, skin);
    set_boundary_faces(*sim);
    sim->reset();
    cache->history_end = sim->frame;
    cache->history.emplace(sim->frame, inputs);
  }
  else if (timing_changed || skin_changed) {
    /* Keep the original rest mesh and replay the recorded pin, collider and field
     * trajectories. */
    if (skin_changed) {
      set_skin(*sim, skin);
    }
    sim->steps_per_frame = steps_per_frame;
    sim->reset();
    if (can_write) {
      BKE_ptcache_id_clear(&pid, PTCACHE_CLEAR_ALL, 0);
    }
  }
  else if (time == whole_frame && whole_frame <= cache->history_end) {
    const FrameInputs &saved = cache->inputs_at(whole_frame);
    if (saved == inputs) {
      if (!(point_cache.flag & PTCACHE_REDO_NEEDED) && BKE_ptcache_id_exist(&pid, whole_frame) &&
          BKE_ptcache_read(&pid, time, false) == PTCACHE_READ_EXACT && frame.has_positions &&
          !frame.error)
      {
        return;
      }
    }
    else if (can_write) {
      if (saved.colliders != inputs.colliders || saved.collision != inputs.collision ||
          saved.pin_strengths != inputs.pin_strengths || saved.fields != inputs.fields)
      {
        BKE_ptcache_id_clear(&pid, PTCACHE_CLEAR_ALL, 0);
      }
      else {
        BKE_ptcache_id_clear(&pid, PTCACHE_CLEAR_AFTER, whole_frame - 1);
        point_cache.last_exact = std::min(point_cache.last_exact, whole_frame - 1);
      }
    }
  }

  cache->depsgraph = ctx->depsgraph;
  cache->scene = &scene;
  advance_to_frame(*cache, time, inputs);

  const double sample_step = sim->step_at_frame(time);
  Array<double3> sampled_positions;
  if (sample_step > std::floor(sim->step_at_frame(sim->frame))) {
    /* Only the positions and velocities carry over into the next tick. Keep the sampled
     * positions for output and restore the solver to its last completed tick. */
    sampled_positions = sim->positions;
    Array<double3> saved_velocities = sim->velocities;
    advance(*sim, *cache, time, inputs, true);
    std::swap(sim->positions, sampled_positions);
    sim->velocities = std::move(saved_velocities);
  }

  const Array<double3> &output = sampled_positions.is_empty() ? sim->positions : sampled_positions;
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
