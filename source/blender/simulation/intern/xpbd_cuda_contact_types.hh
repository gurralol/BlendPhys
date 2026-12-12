/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include "xpbd_cuda_material.hh"

struct CudaFace {
  int v[3];
  int closed;
  int area_weight = 1;
};

struct CudaBounds {
  CudaVec low, high;
};

/** Faces that the broad phase tests as one box. */
constexpr int cuda_contact_tile = 16;

/** A run of up to #cuda_contact_tile faces. */
struct CudaTile {
  int first, size;
};

struct CudaFacePairGroup {
  int first_a, size_a, first_b, size_b;
  /** The first tile of each face range, and how many tiles it has. */
  int tile_a, tiles_a, tile_b, tiles_b;
  int owner_a, owner_b;
  int external, self;
  int layer_order;
  double broad_margin, distance, friction, static_friction, push_out;
};

/** Tiles of one group whose boxes overlap, so their faces are tested pair by pair. */
struct CudaTilePair {
  int group, a, b;
};

struct CudaPointMeta {
  CudaVec rest;
  double clamp;
  int piece, attached;
};

struct CudaContact {
  int group, face_a, face_b, feature, vertex[4];
  double weights[4], clearance, denominator, friction, share;
  CudaVec normal;
  /* A negative depth denotes a pinched point. Keep the least deep face per point. */
  double pinch_depth;
  int area_weight;
  double load;
  CudaVec tangent;
};

/**
 * Corrections are summed as integers in units of 2^-40 m, so that the sum is the same in
 * whichever order the contacts arrive. Each term is limited to 1024 m.
 */
constexpr double cuda_contact_fixed_scale = 1099511627776.0;
constexpr double cuda_contact_fixed_limit = 1024.0;
