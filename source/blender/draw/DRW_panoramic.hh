/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup draw
 *
 * Panoramic camera views for editor tools. When Workbench shows the 3D viewport through a
 * panoramic camera, overlays use the camera's projection. Tools that draw or measure in screen
 * space use this to match what the viewport shows.
 */

#pragma once

#include "BLI_math_vector_types.hh"

namespace blender {

struct ARegion;
struct Scene;
struct View3D;

/**
 * Position in region pixels of the world-space point \a co, when the 3D view shows a panorama
 * through a panoramic camera (Solid mode, or Rendered with Workbench).
 * Returns false when the view isn't panoramic or the point can't be projected.
 * \param r_in_projection: Optional, false when the point is outside of the camera's projection
 * (for example outside of a fisheye's image circle), where the viewport shows nothing.
 */
bool DRW_view3d_panoramic_project(const Scene *scene,
                                  const View3D *v3d,
                                  const ARegion *region,
                                  const float3 &co,
                                  float2 &r_region_co,
                                  bool *r_in_projection = nullptr);

/**
 * World-space direction from the camera that the panorama shows at \a region_co (in region
 * pixels). Returns false when the view isn't panoramic or the position is outside of the
 * projection.
 */
bool DRW_view3d_panoramic_unproject(const Scene *scene,
                                    const View3D *v3d,
                                    const ARegion *region,
                                    const float2 &region_co,
                                    float3 &r_dir);

}  // namespace blender
