/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include <map>
#include <memory>

#include "BLI_array.hh"
#include "BLI_kdopbvh.hh"
#include "BLI_vector.hh"

namespace blender {
struct Mesh;
struct ModifierEvalContext;
struct TetrahedralSoftbodyModifierData;
}  // namespace blender

namespace blender::tetrahedral_collision {

struct Settings {
  int quality;
  double distance, impulse_clamp;
  double self_distance, self_friction, self_impulse_clamp;
  bool operator==(const Settings &) const = default;
};

struct Surface {
  Vector<int3> object_faces, self_faces;
  bool operator==(const Surface &) const = default;
};

Surface surface_from_mesh(const Mesh &mesh, const TetrahedralSoftbodyModifierData &data);

using Tree = std::unique_ptr<BVHTree, BVHTreeDeleter>;

/* Immutable samples can be shared between evaluations, including during a backward seek. */
struct Collider {
  Array<double3> positions;
  std::shared_ptr<const Array<int3>> faces;
  double thickness, friction;
  Tree tree;
};
using Colliders = std::map<unsigned int, std::shared_ptr<const Collider>>;

Colliders sample_colliders(const ModifierEvalContext &ctx,
                           const TetrahedralSoftbodyModifierData &data,
                           double meters_per_unit,
                           const Colliders &known);
Colliders interpolate(const Colliders &from, const Colliders &to, double factor);

/* One swept tree per moving collider covers the whole frame. Static colliders reuse their tree. */
class Frame {
 private:
  struct Motion {
    const Collider *from, *to;
    Tree swept;
    Array<double3> previous, current;
  };
  Vector<Motion> colliders_;

 public:
  Frame(const Colliders &from, const Colliders &to);
  bool has_contacts(const Surface &surface) const
  {
    return !surface.self_faces.is_empty() ||
           (!colliders_.is_empty() && !surface.object_faces.is_empty());
  }
  void set_substep(double start, double end);
  void solve(const Surface &surface,
             const Settings &settings,
             Span<double3> rest,
             Span<double3> previous,
             Span<double> inverse_masses,
             MutableSpan<double3> positions,
             double dt) const;
};

}  // namespace blender::tetrahedral_collision
