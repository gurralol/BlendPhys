/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup sim
 *
 * An XPBD world, independent of Blender's data structures.
 *
 * A world holds the points of all its deformable bodies in one set of particle arrays, so that
 * constraints and contacts can join points of different bodies. Each body owns a range of
 * points and the constraint sets its type adds, which every material pass solves in order.
 *
 * Positions are world-space meters. The world advances on a fixed grid of ticks measured from
 * the start frame. Inputs that can be animated (pin targets, colliders and force fields) are
 * recorded per frame in a history, so the run can be replayed exactly after a setting changes.
 */

#pragma once

#include <array>
#include <cmath>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>

#include "BLI_array.hh"
#include "BLI_index_range.hh"
#include "BLI_math_matrix_types.hh"
#include "BLI_math_vector_types.hh"
#include "BLI_span.hh"
#include "BLI_task.hh"
#include "BLI_vector.hh"

#include "SIM_xpbd_contact.hh"
#include "SIM_xpbd_fabric.hh"
#include "SIM_xpbd_rigid_world.hh"

/* Made through Blender's rigid body API, see `RBI_api.h`. */
struct rbCollisionShape;
struct rbConstraint;
struct rbRigidBody;

namespace blender::xpbd {

/** A material setting with an optional value per point of a body. */
struct MaterialProperty {
  double base;
  Array<double> per_vertex;

  /** \param vertex: The point's index within its body. */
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

/** The velocity kept after \a dt seconds of each point's damping. */
MaterialProperty damping_factors(const MaterialProperty &damping, double dt);

/** The points of every deformable body in a world. */
struct Particles {
  Array<double3> rest;
  Array<double3> positions;
  Array<double3> previous;
  Array<double3> velocities;
  /** Zero for points that a full-strength pin holds in place during the current tick. */
  Array<double> inverse_masses;
  Array<double> unpinned_inverse_masses;
  /**
   * Points joined by cells or cloth triangles share a piece. Each body has its own pieces.
   * Contact between different pieces always keeps the full gap.
   */
  Array<int> pieces;
};

/**
 * Groups of constraints that share no point. The constraints of one group are solved at the
 * same time, which gives the same result whatever the number of threads.
 */
struct Coloring {
  /** Constraint indices, grouped by color. */
  Array<int> order;
  /** Where each color starts in #order, followed by the end. */
  Array<int> offsets = {0};
  /** Constraints that found no free color are in a last group, solved one at a time. */
  bool last_is_serial = false;

  /** Call \a fn with each constraint index, one color after another. */
  template<typename Fn> void for_each(const Fn &fn, const int grain_size = 256) const
  {
    const int colors = int(offsets.size()) - 1;
    for (const int color : IndexRange(colors)) {
      const IndexRange range = IndexRange::from_begin_end(offsets[color], offsets[color + 1]);
      if (last_is_serial && color == colors - 1) {
        for (const int i : range) {
          fn(order[i]);
        }
        continue;
      }
      threading::parallel_for(range, grain_size, [&](const IndexRange chunk) {
        for (const int i : chunk) {
          fn(order[i]);
        }
      });
    }
  }
};

/**
 * Color constraints greedily, in their order.
 * \param points: The point indices of each constraint, \a stride per constraint.
 */
Coloring color_constraints(Span<int> points, int stride);

/**
 * Constraints of one kind on a body. Each material pass solves every set of a body once, in
 * the body's order. Constraints refer to points by their index in the world.
 */
class ConstraintSet {
 public:
  enum class Kind { Volume, Stretch, Bending, Attachment, Strand };
  virtual ~ConstraintSet() = default;
  virtual Kind kind() const = 0;
  /** Forget the multipliers accumulated during the previous tick. */
  virtual void begin_substep() = 0;
  virtual void solve(Particles &particles, double inverse_dt_squared) = 0;
};

struct PlasticStrain {
  double3x3 deviator = double3x3::zero();
  double dilation = 0.0;
};

struct Tetrahedron {
  std::array<int, 4> vertices;
  double inverse_rest_determinant;
  double shear_compliance;
  double volume_compliance;
  double3x3 rest_inverse;
  double shear_lambda = 0.0;
  double volume_lambda = 0.0;
  /** Rest-space barycentric vector of a unit fiber, and inverse axial rigidity. */
  double3 fiber = double3(0);
  double fiber_compliance = 0.0;
  double fiber_lambda = 0.0;
  double plastic_rate = 0.0;
};

/** The volume of a tetrahedral body: shear and volume constraints for each cell. */
class TetrahedronSet final : public ConstraintSet {
 public:
  Kind kind() const override { return Kind::Volume; }
  Array<Tetrahedron> cells;
  struct Pressure {
    Vector<int> cells;
    Vector<int> points;
    double rest_volume = 0;
    double compliance = 0;
    double lambda = 0;
  };
  Vector<Pressure> pressure;
  Array<double3> volume_gradients;
  int point_start = 0;
  std::optional<double> floor;
  Array<PlasticStrain> plastic;
  void evolve_plasticity(const Particles &particles, double dt, double yield, double recovery);
  double contraction = 0.0;
  Coloring coloring;
  /** Cells protected from inversion by membrane or sliding attachment forces. */
  Vector<int> orientation_cells;
  /** Colors #orientation_cells. */
  Coloring orientation_coloring;

  /** Call after changing #cells or #orientation_cells. */
  void update_coloring();
  void begin_substep() override;
  void solve(Particles &particles, double inverse_dt_squared) override;
  /** Run after each pass, once contacts have moved the surface. */
  void preserve_orientation(Particles &particles) const;
};

struct SkinSettings {
  double stretch_compliance;
  double bending_compliance;
  double shear = 1.0;

  bool operator==(const SkinSettings &) const = default;
};

struct SkinTriangle {
  std::array<int, 3> vertices;
  /** Nonzero entries of the inverse rest edge matrix in a local tangent frame. */
  double inv_x, inv_xy, inv_y;
  Fabric fabric{};
  double direction_lambda[3] = {};
  double shear = 1.0;
  double compliance;
  double lambda = 0.0;
};

struct SkinHinge {
  /** Shared edge followed by the two opposite vertices. */
  std::array<int, 4> vertices;
  double rest_angle;
  double compliance;
  double relaxation_time = 0.0;
  double lambda = 0.0;
};

struct ClothFitTriangle {
  double weight = 1.0;
  /** U components of the two rest edges, expressed as combinations of those edges. */
  double4 u_projection = double4(0);
  /** Stiffness multipliers for stretch, compression, shear and bending. */
  double4 stiffness = double4(1);
  bool operator==(const ClothFitTriangle &) const = default;
};

/** In-plane stretch and shear of a membrane, one constraint per triangle. */
class TriangleStretchSet final : public ConstraintSet {
 public:
  Kind kind() const override { return Kind::Stretch; }
  Vector<SkinTriangle> triangles;
  Coloring coloring;
  Vector<ClothFitTriangle> fit_triangles;
  double2 fit = double2(0);

  void set_fit(Span<double3> rest, double2 shrink);

  /** Call after changing #triangles. */
  void update_coloring();
  void begin_substep() override;
  void solve(Particles &particles, double inverse_dt_squared) override;
};

/** Bending of a membrane across each edge shared by exactly two of its triangles. */
class HingeBendingSet final : public ConstraintSet {
 public:
  Kind kind() const override { return Kind::Bending; }
  Vector<SkinHinge> hinges;
  Coloring coloring;

  /** Call after changing #hinges. */
  void update_coloring();
  void begin_substep() override;
  void solve(Particles &particles, double inverse_dt_squared) override;
};

/** Build constraints for a non-degenerate triangulated patch in particle rest space. */
void build_membrane(const Particles &sim,
                    const Span<std::array<int, 3>> faces,
                    const double stretch_compliance,
                    const double bending_compliance,
                    TriangleStretchSet &stretch,
                    HingeBendingSet &bending);

struct PatchSettings {
  double stiffness = 0.0;
  double falloff = 0.0;
  double capacity = 0.0;
  double duration = 0.0;

  bool enabled() const { return stiffness > 0 || capacity > 0; }
  bool operator==(const PatchSettings &) const = default;
};

/** One share of a patch. Damage persists between ticks and is replayed with the world. */
struct Binding {
  double stiffness = 0.0;
  double capacity = 0.0;
  double duration = 0.0;
  double damage = 0.0;

  double compliance(double strength, double weight, double inv_dt2) const;
  void release(double force, double dt);
  void assign(const PatchSettings &settings, double share);
};

/** A point held to a point on a triangle, for example of another body's surface. */
struct Attachment {
  int point;
  std::array<int, 3> triangle;
  /** Barycentric weights of the held-to point on the triangle. */
  double3 weights;
  /** The distance at rest. Zero holds the point onto the surface. */
  double rest_length;
  /** Zero lets go, one holds rigidly, with the same scale as pin strength. */
  double strength;
  double3 lambda = double3(0);
  Binding binding;
};

/** Geometry selected at bind, used to display a link on the evaluated frame. */
struct AttachmentPreviewAnchor {
  int point;
  int3 triangle;
  double3 weights;
  int slider = -1;
};

struct SurfaceAnchor {
  int face;
  double3 weights;
};

struct SlideSurface {
  int target_body;
  Vector<int3> faces;
  /** Across the edge opposite each corner, or -1 at an open or ambiguous edge. */
  Array<int3> neighbors;
  /** One normal per connected fan, split at open and ambiguous edges. Only used for smoothing. */
  Array<int3> corner_fans;
  Array<double3> normals, previous_normals;
  void build_neighbors();
  void build_corner_fans();
};

struct SurfaceSlider {
  int point, surface, target_body;
  SurfaceAnchor bind;
  double gap, frequency, settle, smoothing;
  Binding binding;
};

struct SlideState {
  SurfaceAnchor current;
  double3 normal_lambda = double3(0);
  /** Resting spot followed by the entry point of each face crossed since then. */
  Vector<SurfaceAnchor> path;
  /** Greatest recoverable material excursion since the last return to rest. */
  double peak = 0;
  double3 lambda = double3(0);
};

/** A finite-length link whose preferred direction turns with the bound triangle. */
struct PivotAttachment {
  int point, target_body;
  int3 triangle;
  double3 weights, local_direction;
  double radius, strength, stiffness, damping;
  double bend_lambda = 0, length_lambda = 0;
  Binding binding;
};

struct SlideSettings {
  double frequency;
  double smoothing;
  /** Slide and settle weights in source selection order. */
  Span<float2> weights;
};

/**
 * A point held rigidly to a point on a triangle, as a part of the triangle: it follows the
 * triangle, and whatever moves it moves the triangle's points by their masses. A light cloth
 * point on heavy flesh then passes its pull on in one pass, where an attachment between the two
 * would converge slowly across the mass ratio.
 */
struct Embedding {
  int point;
  int3 triangle;
  double3 weights;
  /**
   * The point's offset at rest from its place on the triangle, in the triangle's frame, or in
   * world space for a triangle with no area, like a strand's edge.
   */
  double3 offset;
  bool turns_with_triangle;
  /** Where it was last placed. */
  double3 placed = double3(0);
};

/** Attachments of a body. Both the point and the triangle move, by their masses. */
class AttachmentSet final : public ConstraintSet {
 public:
  Kind kind() const override { return Kind::Attachment; }
  Vector<Attachment> attachments;
  bool has_patch = false;
  Coloring coloring;

  /** Call after changing #attachments. */
  void update_coloring();
  void begin_substep() override;
  void solve(Particles &particles, double inverse_dt_squared) override;
};

/** A material frame on a chain of edges. Angle is the spin about the
 * tangent relative to a rotation-minimizing frame starting at the root. */
struct RodSegment {
  int edge;
  double length, fraction;
  double inv_inertia, twist_compliance;
  double2 rest_bend = double2(0);
  double2 bend_compliance = double2(0);
  double2 bend_lambda = double2(0);
  double twist_lambda = 0.0;
  double start_angle = 0.0;
};

struct RodChain {
  Vector<int> points;
  Vector<RodSegment> segments;
  double3 tangent, normal;
  int spin_start;
};

struct GuideLink {
  int a, b;
  double target;
  double lambda = 0.0;
};

struct Body;

struct StrandEdge {
  int2 vertices;
  double rest_length;
  double compliance;
  double lambda = 0.0;
};

/** The two edges of a strand that meet at a point, held near their rest angle. */
struct StrandBend {
  /** The neighbors of the bend's point, then the point. */
  int3 vertices;
  /** The point's distance from the triangle's centroid at rest. Zero for a straight strand. */
  double rest_height;
  double compliance;
  double3 lambda = double3(0);
};

/**
 * The strands of a body: stretching along each edge, and bending after Kelager et al., "A
 * Triangle Bending Constraint Model for Position-Based Dynamics". Each bend keeps its point's
 * distance from the centroid of the point and its two neighbors, which works on straight strands
 * too.
 *
 * Gauss-Seidel passes barely stiffen a long strand, because bending along a chain of points
 * converges in a number of passes that grows with the fourth power of its length. So each chain
 * of edges between ends and branch points is solved at once, as one banded linear system, after
 * Deul et al., "Direct Position-Based Solver for Stiff Rods". A loop is cut open at one point,
 * and the edge and two bends across the cut are solved one at a time after the chains.
 */
class StrandSet final : public ConstraintSet {
 public:
  Kind kind() const override { return Kind::Strand; }
  struct Route {
    int2 edge;
    double3 first, last;
    double interior_length;
  };
  Vector<int> routed_eyelets; /* Sorted by component and rest material coordinate. */
  Vector<Route> routes; /* One stretch row per occupied material edge. */
  Vector<StrandEdge> edges;
  Vector<StrandBend> bends;
  bool oriented = false;
  double rest_twist = 0.0;
  Vector<RodChain> rods;
  Vector<GuideLink> clumps;
  Vector<double2> spin;
  void build_rods(Particles &sim, const Body &body);
  void predict_spin(double dt, double roll, double twist);
  void finish_spin(double dt, double damping);
  void solve_rods(Particles &sim, double inv_dt2);
  /** The constraints of each chain in order along it: edge i as i, and bend i as -1 - i. */
  Vector<int> chain_constraints;
  /** Where each chain starts in #chain_constraints, followed by the end. */
  Vector<int> chain_offsets = {0};
  /** Colors the chains by their end points, which chains meeting at a branch share. */
  Coloring chain_coloring;
  /** The constraints across the cut of each loop, encoded like #chain_constraints. */
  Vector<int> loop_closures;
  Coloring closure_coloring;

  /** Call after changing #edges or #bends. Finds the chains and loops, and colors them. */
  void update_chains();
  void begin_substep() override;
  void solve(Particles &particles, double inverse_dt_squared) override;
};

/** Strands, such as a necklace or a cord: edges of a body that belong to no face or cell. */
struct StrandSettings {
  /** Mass per length in kg/m. */
  double density;
  /** The inverse of the axial stiffness EA, in 1/N. */
  double stretch_compliance;
  /** The inverse of the bending stiffness EI, in 1/(N m^2). */
  double bending_compliance;
  /** For wind. Contacts add it to the body's distances. */
  double radius;

  bool oriented = false;
  double tip_ratio = 1.0, root_scale = 1.0, cross_scale = 1.0, torsion = 1000.0;
  double clumping = 0.0;
  int clump_size = 4;
  bool operator==(const StrandSettings &) const = default;
};

/** A sheet of cloth: the triangles of a body that belong to no cell. */
struct ShellSettings {
  /** Mass per area in kg/m^2. */
  double density;
  /** Inverse membrane modulus (m/N), as for the skin. */
  double stretch_compliance;
  /** Inverse bending rigidity (1/(N m)), as for the skin. */
  double bending_compliance;
  /** Kelvin-Voigt bending viscosity divided by rigidity, in seconds. */
  double bending_relaxation = 0.0;
  bool directional = false;
  double weft = 0.0, shear = 0.0, compression = 0.0, weft_bending = 0.0;
  double stretch_time = 0.0, compression_time = 0.0, shear_time = 0.0;

  bool operator==(const ShellSettings &) const = default;
};

struct BodySettings {
  /** Indexed by the point's index within the body. */
  MaterialProperty density;
  MaterialProperty shear_compliance;
  MaterialProperty volume_compliance;
  MaterialProperty damping;
  double floor_height;
  double floor_friction;
  bool use_floor;
  int iterations;
  ShellSettings shell;
  StrandSettings strand;
  /**
   * The damping ratio of each pin, in the order of #Body::pins: zero leaves the pin's spring
   * undamped, and one damps it critically. Empty when no pin is damped.
   */
  Array<double> pin_damping;
  double3 fiber_direction = double3(0, 0, 1);
  double fiber_modulus = 0.0;
  MaterialProperty plasticity{0.0, {}};
  double yield_strain = 0.1;
  double recovery_rate = 0.0;
  Vector<int2> stitches;
  double sewing_force = 0.0;
  double pressure_scale = 0.0;
  double target_volume = -1.0;

  bool operator==(const BodySettings &) const = default;
};

/**
 * A deformable body: a range of the world's points and the constraints its type adds. Cells
 * make a volume, and triangles that belong to no cell make a sheet of cloth. A point can be
 * part of both, which attaches the cloth to the volume.
 */
struct Body {
  BodySettings settings;
  IndexRange points;
  /** The velocity kept after one full tick, per point of the body. */
  MaterialProperty substep_decay;
  /** World indices of the points that pin groups can hold. */
  Vector<int> pins;
  /** Collision faces in world indices. */
  contact::Surface surface;
  /** Faces used by exactly one cell, wound so that their normals point out of the body. */
  Vector<int3> boundary_faces;
  /** Triangles that belong to no cell. Wind pushes them from either side. */
  Vector<int3> shell_faces;
  Array<double> seam_lambda;
  Array<double3> pressure_gradient;
  double reference_volume = 0.0;
  double pressure_sign = 1.0;
  double pressure_lambda = 0.0;
  /** Strand edges. Wind pushes on their width. */
  Vector<int2> strand_edges;
  StrandSet *routed_strand = nullptr;
  StrandSet *rod_set = nullptr;
  std::optional<SkinSettings> skin;
  /** Solved in this order in each material pass, followed by the pins. */
  Vector<std::unique_ptr<ConstraintSet>> constraints;
  /** The body's volume, owned by #constraints. It has no cells for a body of only cloth. */
  TetrahedronSet *volume = nullptr;
  /** The skin's sets in #constraints, if there is a skin. */
  ConstraintSet *skin_stretch = nullptr;
  ConstraintSet *skin_bending = nullptr;
  TriangleStretchSet *cloth_stretch = nullptr;
  /** The body's attachments in #constraints, if it has any. */
  AttachmentSet *attachments = nullptr;
};

/** A force field as it was at one recorded frame. The host defines what it holds. */
class FieldRecord {
 public:
  virtual ~FieldRecord() = default;
};

/** Keyed by a stable field ID. An unchanged field keeps sharing one record. */
using Fields = std::map<unsigned int, std::shared_ptr<const FieldRecord>>;

/** Evaluates the recorded fields of one frame. */
class FieldEvaluator {
 public:
  virtual ~FieldEvaluator() = default;

  /**
   * Fill \a r_body with the acceleration that acts on every point like gravity, and \a r_air
   * with the acceleration of the air that presses on surfaces facing it, in m/s^2. Return
   * whether any air value is nonzero. Noise should be seeded from \a tick, so that a replay
   * draws the same values.
   */
  virtual bool evaluate(Span<double3> positions,
                        Span<double3> velocities,
                        uint32_t tick,
                        MutableSpan<double3> r_body,
                        MutableSpan<double3> r_air) = 0;
};

using FieldEvaluatorFactory = std::function<std::unique_ptr<FieldEvaluator>(const Fields &)>;

/** The inputs of one body that can change from frame to frame. */
struct BodyInputs {
  /** Target positions of the body's pins, in the order of #Body::pins. */
  Array<double3> pins;
  Array<double> pin_strengths;
  contact::Settings collision;
  /** Fractional reductions in the original U and V rest lengths. */
  double2 cloth_fit = double2(0);
  double root_roll = 0.0, rest_twist = 0.0;
  double tightness = 0.0;
  double pressure = 0.0;
  double contraction = 0.0;
  Vector<double3> guides;
  bool operator==(const BodyInputs &) const = default;
};

/** The pose of a rigid body at a frame: its animation, which moves the kinematic ones. */
struct RigidInputs {
  double3 location = double3(0);
  /** A unit quaternion as W, X, Y, Z. */
  double4 rotation = double4(1.0, 0.0, 0.0, 0.0);
  bool operator==(const RigidInputs &) const = default;
};

/** Everything that can change from frame to frame. */
struct FrameInputs {
  /** In the order of #World::bodies. */
  Vector<BodyInputs> bodies;
  contact::Colliders colliders;
  Fields fields;
  /** In the order of #RigidContents::members. */
  Vector<RigidInputs> rigid;
  bool operator==(const FrameInputs &) const = default;
};

/** A rigid body in a world of deformable bodies. Blender's rigid body code makes it. */
struct RigidMember {
  /** Owned, like #body. */
  rbCollisionShape *shape = nullptr;
  rbRigidBody *body = nullptr;
  /** The pose at the start frame. */
  double3 rest_position = double3(0);
  rigid::Rotation rest_rotation;
  /** Moved by its animation rather than simulated: passive and animated bodies. */
  bool kinematic = false;
  /** Contact with the deformable bodies, which need their own checkbox on as well. */
  bool use_collision = true;
  unsigned int object = 0;
};

/** A point of a deformable body held to a point fixed on a rigid body. Both move. */
struct RigidAttachment {
  int member;
  /** World indices and barycentric weights of the held surface point. */
  int3 points;
  /** The held point on the rigid body, in its frame. */
  double3 local;
  /** Zero lets go, one holds rigidly, as for the attachments between deformable bodies. */
  double strength;
  double lambda = 0.0;
  double3 weights = {1, 0, 0};
  Binding binding;
};

/**
 * A jiggle bone in a world: a capsule body held at its head to its parent bone, turned toward
 * its animated pose by a spring, as the jiggle solver of its rig does on its own. Its entry in
 * #FrameInputs::rigid is the bone's animated head and rotation.
 */
struct JiggleLink {
  int member;
  /** The link of the parent bone when that is a jiggle bone too, else -1: the parent follows its
   * animation. */
  int parent = -1;
  /** In meters. */
  double length = 0.0;
  double stiffness = 0.0;
  double max_angle = M_PI;
  double max_twist = M_PI;
  bool use_frequency = false;
  bool hinge = false;
  /** Per second, see #rigid::damp_swing. */
  double damping = 0.0;
  /** The bone's animated head and rotation during the current substep. */
  double3 head = double3(0);
  rigid::Rotation rotation;
  /** The animated head and rotation of the previous substep, once there was one. */
  double3 previous_head = double3(0);
  rigid::Rotation previous_rotation;
  bool has_previous = false;
  /** Of the swing limit, or of the hinge's two parts. */
  std::array<double, 2> lambdas = {};
  /** The follow spring's angular impulse summed over the current substep. */
  double3 turned = double3(0);
};

/** The rotation from a capsule body's frame, along Z, to its bone's frame, along Y. */
rigid::Rotation jiggle_body_to_bone();

/** The rigid bodies of a world and the joints between them. */
struct RigidContents {
  rigid::RigidWorld world;
  Vector<RigidMember> members;
  /** Owned joints between members. */
  Vector<rbConstraint *> joints;
  Vector<RigidAttachment> attachments;
  struct BodyAttachment {
    int a, b;
    double3 local_a, local_b;
    double strength;
    double lambda = 0.0;
    Binding binding;
  };
  Vector<BodyAttachment> body_attachments;
  int attachment_iterations = 1;
  /** In parent before child order. */
  Vector<JiggleLink> jiggle;
  /** Pairs of a member and a deformable body that don't touch, because one is attached to the
   * other, like a bone glued inside its flesh. */
  Vector<int2> no_contact;
  /** The points of each deformable body that can touch a rigid body, found on first use. */
  Vector<Vector<int>> contact_points;
  /** Loaded rigid samples in (body, member, sample) traversal order. Retain the
   * supporting face and its side while the sample stays in its contact patch. */
  struct Support {
    std::array<int, 3> key;
    int face;
    double side;
  };
  Vector<Support> supports;

  RigidContents() = default;
  RigidContents(const RigidContents &) = delete;
  RigidContents &operator=(const RigidContents &) = delete;
  ~RigidContents();

  rigid::RigidBody &body(int member) const;
};

/** Put every rigid body back at its pose at the start frame, at rest. */
void reset_rigid(RigidContents &rigid);

/** A point of a deformable body against a rigid body, or a point of a rigid body against a
 * collision face of a deformable body. */
struct SoftRigidContact {
  int member;
  /** The deformable body's point, or its face. */
  int point = -1;
  int face = -1;
  int body;
  /** On the rigid body, in its frame, for face contacts. */
  int sample = -1;
  double distance;
  double friction;
  double side = 0.0;
  /** Entry plane in rigid-local coordinates for a complete crossing in one tick. */
  double3 entry_normal = double3(0);
  double entry_offset = 0.0;
  double lambda_normal = 0.0;
  double lambda_tangent = 0.0;
};

struct World;

/** Contacts between the deformable and rigid bodies of a world, after the substep's motion. */
Vector<SoftRigidContact> find_soft_rigid_contacts(World &world,
                                                  const FrameInputs &inputs,
                                                  double dt);
/** One pass over those contacts, moving both sides by their masses. */
void solve_soft_rigid_contacts(World &world, MutableSpan<SoftRigidContact> contacts);
/**
 * After the velocities, drop the separation that projecting the contacts added, so that a rigid
 * body rests on a deformable one instead of bouncing on it.
 */
void solve_soft_rigid_velocities(World &world, Span<SoftRigidContact> contacts);
/** One pass over the attachments between deformable points and rigid bodies. */
void solve_rigid_attachments(World &world, double inverse_dt_squared);
/** One pass over the jiggle bones' joints and springs. */
void solve_jiggle_links(World &world, double inverse_dt_squared);
/** After the velocities: each jiggle bone's damping, of its motion relative to its animation. */
void damp_jiggle_links(World &world, double dt);

/**
 * A capsule body made through the rigid body API: along Z, \a length between the centers of its
 * caps. Its pose is the one it rests in.
 */
RigidMember make_capsule_member(double radius,
                                double length,
                                double mass,
                                const double3 &position,
                                const rigid::Rotation &rotation);

/** The pins of one body during one tick. */
struct PinTick {
  Array<double> strengths;
  Array<double3> targets;
  Array<double3> lambdas;
  /** How fast each target moves during the tick, if the body damps its pins. */
  Array<double3> target_velocities;
};

class DeviceSolver : public rigid::Device {
 public:
  virtual ~DeviceSolver() = default;
  virtual bool predict(World &world, Span<PinTick> pins, double dt) = 0;
  virtual bool solve_materials(Particles &particles, Body &body, double inverse_dt_squared,
                               bool first_pass, std::string &error) = 0;
  virtual void invalidate_materials() = 0;
  virtual bool finish_pass(World &world) = 0;
  virtual bool update_velocities(World &world, double dt) = 0;
  /**
   * Publish the particles (positions, velocities and the positions at the start of the substep)
   * before an operation can read or mutate them on the CPU. They stay on the device between
   * substeps otherwise, until the frame is done.
   */
  virtual bool host_positions(World &world) = 0;
  virtual bool embed(World &world, bool carry) = 0;
  virtual bool contacts(World &world, const FrameInputs &inputs, const contact::Frame &colliders,
                        Span<int> attached_to, int body, double dt) = 0;
  /**
   * Whether contacts since the last call found more hits than the device had room for, so the
   * frame must be solved again from where it started. The room grows to fit them.
   */
  virtual bool contacts_overflowed(World &world, bool &overflowed) = 0;
};

std::unique_ptr<DeviceSolver> create_cuda_solver(std::string &error);

enum class Device { Auto, CPU, CUDA };

struct WorldSettings {
  double step_seconds;
  double3 gravity;
  int start_frame;
  Device device = Device::Auto;

  bool operator==(const WorldSettings &) const = default;
};

/** Ordered world particle indices. A closed chain repeats its first vertex at the end. */
struct StrandEyelet {
  Vector<int> chain;
  int body, guide, bind_edge;
  double bind_fraction;
  double smoothness;
  bool routed;
};

struct EyeletPosition {
  int edge;
  double fraction;
};

struct World {
  bool diagnostics = false;
  Vector<contact::Diagnostic> contact_samples;
  Vector<int> residual_points;
  double max_attachment_force = 0.0;
  WorldSettings settings;
  std::unique_ptr<DeviceSolver> device_solver;
  std::unique_ptr<rigid::Device> rigid_device;
  std::string device_error;
  Particles particles;
  Vector<Body> bodies;
  double steps_per_frame;
  int frame = 0;

  /** Rigid bodies that share the world, or null. */
  std::unique_ptr<RigidContents> rigid;
  /** Points held rigidly to triangles, from the attachments at full strength. */
  Vector<Embedding> embeddings;
  /** One persistent sticking face per particle, in world face order plus one.
   * Zero releases the anchor. A contact pass rebuilds the active set. */
  Array<int> sticking_faces;
  /** Derived from the rest bindings. Built once after all attachments have been added. */
  Array<int> membrane_bindings;
  Array<bool> embedded_membranes;
  Vector<StrandEyelet> eyelets;
  Vector<EyeletPosition> eyelet_positions;
  const char *bind_eyelet(int body, int guide, const double3 &origin, Span<int> selection,
                          bool unrestricted, double max_distance, double smoothness, bool routed);
  void prepare_routes(int body, const FrameInputs &from, const FrameInputs &to, double fraction);
  void solve_eyelets(const FrameInputs &from, const FrameInputs &to, double fraction);
  Vector<SlideSurface> slide_surfaces;
  Vector<PivotAttachment> pivots;
  void solve_pivots(double dt, bool first_pass);
  Vector<SurfaceSlider> sliders;
  Vector<SlideState> slide_states;

  void reset_sliders();
  void solve_sliders(double dt, bool first_pass);
  void settle_sliders();

  /* Only retain inputs when they change. Static colliders share one immutable surface. */
  std::map<int, FrameInputs> history;
  int history_end;
  /** Creates evaluators for recorded fields. The host may replace it before each advance. */
  FieldEvaluatorFactory fields;

  double step_at_frame(const double sample_frame) const
  {
    return (sample_frame - settings.start_frame) * steps_per_frame;
  }

  Vector<double> save_damage();
  void restore_damage(Span<double> snapshot);
  void release_bindings(double dt);

  using SpinSnapshot = Vector<Vector<double2>>;

  SpinSnapshot save_spin() const
  {
    SpinSnapshot result;
    for (const Body &body : bodies) {
      if (body.rod_set) {
        result.append(body.rod_set->spin);
      }
    }
    return result;
  }

  void restore_spin(const SpinSnapshot &snapshot)
  {
    int i = 0;
    for (Body &body : bodies) {
      if (body.rod_set) {
        body.rod_set->spin = snapshot[i++];
      }
    }
  }

  using PlasticSnapshot = Vector<Array<PlasticStrain>>;

  PlasticSnapshot save_plasticity() const
  {
    PlasticSnapshot snapshot;
    for (const Body &body : bodies) {
      if (body.volume && !body.volume->plastic.is_empty()) {
        snapshot.append(body.volume->plastic);
      }
    }
    return snapshot;
  }

  void restore_plasticity(const PlasticSnapshot &snapshot)
  {
    int i = 0;
    for (Body &body : bodies) {
      if (body.volume && !body.volume->plastic.is_empty()) {
        body.volume->plastic = snapshot[i++];
      }
    }
  }

  /** A checkpoint contains history-dependent values only. Topology, immutable rest
   * data, device handles and animated input samples stay with their owning world. */
  struct Checkpoint {
    Array<double3> positions, velocities;
    Array<int> sticking;
    Vector<double> damage;
    SpinSnapshot spin;
    PlasticSnapshot plastic;
    Vector<EyeletPosition> eyelets;
    Vector<SlideState> sliders;
    struct RigidState {
      rigid::Body state;
      double3 velocity_before, angular_velocity_before, force;
      bool sleeping;
      double still_time;
    };
    Vector<RigidState> bodies;
    Vector<RigidContents::Support> supports;
    Vector<JiggleLink> jiggle;
    Vector<bool> broken;
  };
  std::map<int, Checkpoint> checkpoints;
  Checkpoint snapshot();
  void restore(Checkpoint state);
  void remember_frame();
  void rewind_to(int target);
  int last_checkpoint = 0;

  /** Return every body to its rest pose at the start frame. */
  void reset(bool discard_checkpoints = true)
  {
    if (discard_checkpoints) {
      checkpoints.clear();
    }
    last_checkpoint = 0;
    if (device_solver) {
      device_solver->invalidate_materials();
    }
    particles.positions.as_mutable_span().copy_from(particles.rest);
    particles.velocities.fill(double3(0));
    sticking_faces = {};
    contact_samples.clear();
    residual_points.clear();
    max_attachment_force = 0;
    for (Body &body : bodies) {
      if (body.volume) {
        body.volume->plastic.fill(PlasticStrain{});
      }
      if (body.rod_set) {
        body.rod_set->spin.as_mutable_span().fill(double2(0));
      }
    }
    restore_damage({});
    reset_sliders();
    eyelet_positions.clear();
    for (const StrandEyelet &eyelet : eyelets) {
      eyelet_positions.append({eyelet.bind_edge, eyelet.bind_fraction});
    }
    if (rigid) {
      reset_rigid(*rigid);
    }
    frame = settings.start_frame;
  }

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

/**
 * Add a deformable body at the end of the world's points, with its masses, cell rest shapes,
 * boundary and cloth. The world's settings must be set first.
 * \param rest: The body's rest positions.
 * \param cells, triangles, strands, pins, surface: Point indices within the body. Triangles
 * that are a face of a cell are part of the volume. The others become cloth. Strands are edges
 * of a necklace, cord or hair.
 * \return The body's index, or nothing for a degenerate cell, an island with mixed winding, or
 * a point that belongs to neither a cell, a cloth triangle nor a strand.
 */
std::optional<int> add_deformable_body(World &world,
                                       BodySettings settings,
                                       Span<double3> rest,
                                       Span<std::array<int, 4>> cells,
                                       Span<int3> triangles,
                                       Span<int2> strands,
                                       Span<int> pins,
                                       contact::Surface surface,
                                       bool kinematic_surface = false,
                                       Span<ClothFitTriangle> fit_triangles = {});

/** Bind rigid anchors to the nearest points of an animated or simulated surface at rest. */
void add_rigid_surface_attachments(World &world, int member, Span<double3> anchors,
                                   const Body &target, double max_distance, double strength);

/** Add or remove the membrane on the body's material boundary. */
void set_skin(World &world, Body &body, const std::optional<SkinSettings> &settings,
              const bool sliding_volume);

/**
 * Give each embedded point the inverse mass of its place on its triangle, from the inverse masses
 * of the triangle's points, which pins may have changed.
 */
void update_embedded_masses(World &world);
/** Put the embedded points on their triangles. */
void place_embedded(World &world);
void place_embedded(World &world, Span<int> indices);
double3 embedded_position(Span<double3> positions, const Embedding &embedding);
void solve_embedded_membrane(World &world,
                             ConstraintSet &set,
                             Span<int> bindings,
                             double inverse_dt_squared);
/**
 * Move the points of each embedded point's triangle by their masses, so that the place on the
 * triangle moves as far as the point did since it was placed, then place the points again.
 */
void carry_embedded(World &world);
void carry_embedded(World &world, Span<int> indices);

/**
 * Hold \a points of \a body to the nearest point of \a target's surface at rest: its boundary
 * faces, cloth triangles and strand edges. Points farther than \a max_distance stay free. When
 * the target is the body itself, a point skips its neighbors and the points within twice
 * \a max_distance of it along the body's edges, so it attaches to another piece or to a part of
 * its own piece that is folded back or far along it, such as the other end of a necklace. At
 * full strength, a point that isn't pinned is embedded in its triangle instead, and its mass is
 * added to the triangle's points.
 * \param points: World point indices.
 * \return The number of points that were attached.
 */
int add_attachments(World &world,
                    Body &body,
                    Span<int> points,
                    const Body &target,
                    double max_distance,
                    double strength,
                    const SlideSettings *slide = nullptr,
                    Vector<AttachmentPreviewAnchor> *preview = nullptr,
                    Span<float2> bend_weights = {},
                    const PatchSettings &patch = {});

/** Source area or length, reduced radially and normalized over the matched points. */
Array<double> patch_shares(const Particles &sim,
                           const Body &body,
                           Span<int> points,
                           double falloff);

/**
 * Advance from the world's current frame towards \a time. Only whole ticks are taken, unless
 * \a sample_remainder adds a final short tick for an output sample between ticks.
 */
void advance(World &world, double time, const FrameInputs &inputs, bool sample_remainder = false);

/**
 * Bring the world to \a time, replaying recorded frames where needed. Differing inputs at a
 * recorded frame replace the history from that frame. A static collider or field that changed
 * is replaced in the whole history, so the run is re-solved as if it had always been there.
 */
void advance_to_frame(World &world, double time, const FrameInputs &inputs);

}  // namespace blender::xpbd
