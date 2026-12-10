/* SPDX-FileCopyrightText: 2016 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup draw_engine
 */

#pragma once

#include "DRW_render.hh"

namespace blender {

struct Camera;
struct RegionView3D;
struct RenderData;
struct RenderEngineType;
struct Scene;
struct View3D;

namespace workbench_pano {
struct WorkbenchCameraData;
}

extern RenderEngineType DRW_engine_viewport_workbench_type;

namespace workbench {

struct Engine : public DrawEngine::Pointer {
  DrawEngine *create_instance() final;

  static void free_static();
};

/**
 * Camera that Workbench shows the viewport through as a panorama, or null. That is when looking
 * through a panoramic camera in Solid mode, or in Rendered mode with Workbench as the render
 * engine, including viewport renders. Wireframe mode stays a perspective view.
 * The overlay engine uses it to draw overlays with the same projection.
 */
const Camera *viewport_panoramic_camera_get(const DRWContext &ctx);
const Camera *viewport_panoramic_camera_get(const Scene *scene,
                                            const View3D *v3d,
                                            const RegionView3D *rv3d);

/**
 * Fill the projection of a panoramic camera. `uv_scale_bias` maps film UVs to camera frame UVs
 * (`xy` scale, `zw` bias), like `RegionView3D::viewcamtexcofac` does for the viewport.
 */
void panoramic_camera_data_set(workbench_pano::WorkbenchCameraData &data,
                               const Camera &cam,
                               const RenderData &r,
                               const float4x4 &viewmat,
                               const float4x4 &winmat,
                               const float4 &uv_scale_bias);

}  // namespace workbench
}  // namespace blender
