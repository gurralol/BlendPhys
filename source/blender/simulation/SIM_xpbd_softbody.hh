/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup sim
 *
 * An XPBD solver for tetrahedral soft bodies, independent of Blender's data structures.
 *
 * Positions are world-space meters. The solver advances on a fixed grid of ticks measured from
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

#include "BLI_array.hh"
#include "BLI_math_matrix_types.hh"
#include "BLI_math_vector_types.hh"
#include "BLI_span.hh"
#include "BLI_vector.hh"

#include "SIM_xpbd_contact.hh"

namespace blender::xpbd {

/** A material setting with an optional value per vertex. */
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

/** The velocity kept after \a dt seconds of each vertex's damping. */
MaterialProperty damping_factors(const MaterialProperty &damping, double dt);

struct SoftBodySettings {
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

  bool operator==(const SoftBodySettings &) const = default;
};

struct Tetrahedron {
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

/** The state of one tetrahedral body. */
struct SoftBody {
  SoftBodySettings settings;
  Array<double3> rest;
  Array<double3> positions;
  Array<double3> previous;
  Array<double3> velocities;
  Array<double> inverse_masses;
  Array<double> unpinned_inverse_masses;
  MaterialProperty substep_decay;
  Vector<int> pins;
  contact::Surface surface;
  Array<Tetrahedron> tetrahedra;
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
   * Fill \a r_body with the acceleration that acts on every vertex like gravity, and \a r_air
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

/** Everything that can change from frame to frame. */
struct FrameInputs {
  Array<double3> pins;
  Array<double> pin_strengths;
  contact::Colliders colliders;
  contact::Settings collision;
  Fields fields;
  bool operator==(const FrameInputs &) const = default;
};

/** A body and the inputs recorded for it so far. */
struct Simulation {
  SoftBody body;
  /* Only retain inputs when they change. Static colliders share one immutable surface. */
  std::map<int, FrameInputs> history;
  int history_end;
  /** Creates evaluators for recorded fields. The host may replace it before each advance. */
  FieldEvaluatorFactory fields;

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
 * Lump the masses onto the vertices and set up the cells' rest shapes and the boundary faces.
 * Expects the rest positions, cells and settings. Returns false for a degenerate cell, or an
 * island with mixed winding.
 */
bool initialize(SoftBody &body);

/** Add or remove the membrane on the body's material boundary. */
void set_skin(SoftBody &body, const std::optional<SkinSettings> &settings);

/**
 * Advance from the body's current frame towards \a time. Only whole ticks are taken, unless
 * \a sample_remainder adds a final short tick for an output sample between ticks.
 */
void advance(SoftBody &body,
             const Simulation &simulation,
             double time,
             const FrameInputs &inputs,
             bool sample_remainder = false);

/**
 * Bring the simulation to \a time, replaying recorded frames where needed. Differing inputs
 * at a recorded frame replace the history from that frame. A static collider or field that
 * changed is replaced in the whole history, so the run is re-solved as if it had always been
 * there.
 */
void advance_to_frame(Simulation &simulation, double time, const FrameInputs &inputs);

}  // namespace blender::xpbd
