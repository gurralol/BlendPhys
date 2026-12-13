/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup sim
 *
 * Contacts for the XPBD solver: a body's surface against moving collider surfaces, and against
 * itself. Plain data only, so any host can feed it.
 */

#pragma once

#include <map>
#include <memory>

#include "BLI_array.hh"
#include "BLI_function_ref.hh"
#include "BLI_index_range.hh"
#include "BLI_kdopbvh.hh"
#include "BLI_math_vector_types.hh"
#include "BLI_span.hh"
#include "BLI_vector.hh"

namespace blender::xpbd::contact {

/** Quantized rest areas for weighting contact corrections, shared by CPU and CUDA. */
Array<int> face_area_weights(Span<int3> faces, Span<double3> rest);

struct Filter {
  unsigned int object = 0;
  int layers = 1;
  int exclusion = 0;
  unsigned int pair = 0;
  bool enabled = false;
  int fabric_layer = -1;

  bool operator==(const Filter &) const = default;
};

/** A veto wins over an explicit inclusion. Never bypass an attachment or
 * a body's collision switch, both of which are handled by the caller. */
inline bool accepts(const Filter &a, const Filter &b)
{
  const bool ab = a.pair && a.pair == b.object;
  const bool ba = b.pair && b.pair == a.object;
  if (ab || ba) {
    return (!ab || a.enabled) && (!ba || b.enabled);
  }
  return (a.layers & b.layers) != 0 && (!a.exclusion || a.exclusion != b.exclusion);
}

inline int layer_order(const Filter &a, const Filter &b)
{
  return a.fabric_layer < 0 || b.fabric_layer < 0 ? 0 : a.fabric_layer - b.fabric_layer;
}

struct Settings {
  int quality;
  double distance, impulse_clamp;
  double self_distance, self_friction, self_impulse_clamp;
  double static_friction;
  Filter filter;
  bool operator==(const Settings &) const = default;
};

/** The body's triangles that collide with colliders, and with each other. */
struct Surface {
  Vector<int3> object_faces, self_faces;
  /**
   * For a closed volume, the object faces wound so that their normals point out of it, in the
   * same order. Other bodies then always stay on their outside, even after slipping a little
   * into it. Empty for cloth and strands.
   */
  Vector<int3> outward_faces;
  bool operator==(const Surface &) const = default;
};

using Tree = std::unique_ptr<BVHTree, BVHTreeDeleter>;

/**
 * A tree over the triangles, padded by \a margin. With \a previous positions, each box also
 * covers the triangle's earlier position.
 */
Tree surface_tree(Span<int3> faces, Span<double3> positions, Span<double3> previous, double margin);

/* Immutable samples can be shared between evaluations, including during a backward seek. */
struct Collider {
  Array<double3> positions;
  std::shared_ptr<const Array<int3>> faces;
  /**
   * The same faces wound so that their normals point out, when they close a volume, else null.
   * A point that is pushed into a closed collider then still knows the side it belongs on.
   */
  std::shared_ptr<const Array<int3>> outward;
  double thickness, friction;
  bool closed = false;
  Tree tree;
};

/** Whether every oriented edge has exactly one reverse edge. */
bool is_closed_surface(Span<int3> faces);
/** Orient a closed sample at these positions, sharing the faces when already outward. */
std::shared_ptr<const Array<int3>> orient_sample(const std::shared_ptr<const Array<int3>> &faces,
                                                 Span<double3> positions);
/** Keyed by a stable collider ID. An unchanged collider keeps sharing one sample. */
using Colliders = std::map<unsigned int, std::shared_ptr<const Collider>>;

Colliders interpolate(const Colliders &from, const Colliders &to, double factor);

/**
 * Moves points by the contact corrections summed for them, then clears the sums. Each body
 * type has its own rule. A rigid body will sum the corrections of all its points into one.
 * \param counts: The number of contacts that contributed to each point's sum.
 */
using ApplyCorrections = FunctionRef<void(
    MutableSpan<double3> corrections, MutableSpan<int> counts, double max_displacement)>;

/**
 * The rule for deformable bodies: each point of \a points moves by its average correction,
 * limited to \a max_displacement when that is positive.
 */
void apply_average(IndexRange points,
                   MutableSpan<double3> corrections,
                   MutableSpan<int> counts,
                   MutableSpan<double3> positions,
                   double max_displacement);

/**
 * How many times the contacts between bodies are projected in each of their passes. Points take
 * part in several contacts at once, as a point and as a corner of faces, and one averaged
 * projection leaves part of the overlap. Under a steady load, like two bodies pressed together,
 * that rest would add up over the ticks.
 */
constexpr int between_sweeps = 8;
double mix_friction(double a, double b);

/** Sampled normal and tangential corrections before averaging. */
struct Diagnostic {
  double3 point, normal, tangent;
  double penetration;
};

/** One body's collision faces and settings, for contact between the bodies of a world. */
struct BodyFaces {
  /** In world point indices. */
  Span<int3> faces;
  double distance;
  double friction, static_friction;
  /** The same faces wound outward, for a closed volume, else empty. */
  Span<int3> outward = {};
  Filter filter;
};

/** Topology and broad-phase storage shared by contact passes in one substep.
 * A new substep starts with empty trees, including on replay. */
struct BetweenCache {
  Array<Tree> trees;
  Vector<int3> faces, wound, closed_faces;
  Vector<int> owners, weights, first_face;
};

/**
 * Collide the faces of different bodies with each other. Both sides move, by their masses, and
 * keep the larger of the two distances. Bodies that start a tick closer than that separate at
 * a limited speed. Calls \a apply after each of a few sweeps over the contacts, with no
 * displacement limit.
 * \param attached_to: For each point, the index in \a bodies of the body it is attached to, or
 * -1. The attachment holds such a point at its distance from that body, so the two don't collide.
 */
void solve_between_bodies(BetweenCache &cache,
                          Span<BodyFaces> bodies,
                          Span<double3> rest,
                          Span<double3> previous,
                          Span<double> inverse_masses,
                          Span<int> pieces,
                          Span<int> attached_to,
                          Array<int> &sticking_faces,
                          MutableSpan<double3> positions,
                          double dt,
                          ApplyCorrections apply,
                          Vector<Diagnostic> *diagnostics = nullptr);

/* One swept tree per moving collider covers the whole frame. Static colliders reuse their tree. */
class Frame {
 public:
  struct Motion {
    std::shared_ptr<const Array<int3>> outward;
    const Collider *from, *to;
    Tree swept;
    Array<double3> previous, current;
  };

 private:
  Vector<Motion> colliders_;

 public:
  Frame(const Colliders &from, const Colliders &to);
  Span<Motion> motions() const { return colliders_; }
  bool has_contacts(const Surface &surface) const
  {
    return !surface.self_faces.is_empty() ||
           (!colliders_.is_empty() && !surface.object_faces.is_empty());
  }
  void set_substep(double start, double end);
  /**
   * Collide one body's surface with the colliders, then with itself.
   * \param pieces: The connected piece of each point. Self contact within one piece keeps
   * no more gap than the features had at rest. Between pieces it keeps the full distance.
   */
  void solve(const Surface &surface,
             const Settings &settings,
             Span<double3> rest,
             Span<double3> previous,
             Span<double> inverse_masses,
             Span<int> pieces,
             MutableSpan<double3> positions,
             double dt,
             ApplyCorrections apply,
             Vector<Diagnostic> *diagnostics = nullptr) const;
};

}  // namespace blender::xpbd::contact
