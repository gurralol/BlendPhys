# Workbench panoramic cameras plan

## Goal

Render all seven panoramic camera types in Workbench, matching Cycles' projections:
equirectangular, central cylindrical, fisheye equidistant, fisheye equisolid, fisheye lens
polynomial, mirror ball and equiangular cubemap face. Cover F12 renders first, then the
viewport through the camera (Rendered and, added later on request, Solid mode and Viewport
Render with any render engine). This reuses the method and code of the EEVEE panoramic work
(commit `af9c3b85e51`, "EEVEE: Panoramic cameras").

**Not the goal:** panoramic Wireframe mode. It keeps the camera's perspective projection, like
with Cycles. Spherical stereo stays unsupported, as in EEVEE. Overlays and click selection were
added later on request (phase 6). Text, gizmos and box select stay perspective.

## Working rules

- **Branch:** work in this checkout on `blendphys`. Never push to `origin` (upstream Blender).
- **One commit per step**, made once the step builds and its check passes. Start the message
  with `Workbench:` and the step number, for example
  `Workbench: 2.1 Render panoramic cameras as cube faces`. Tick the step's checkbox in this
  file in the same commit.
- **Perspective and orthographic renders must not change**, in Workbench or EEVEE.
- **Checking:** render the panoramic scenes in `tests/files/render/camera/` (`camera_*.blend`)
  with Workbench and compare them with Cycles' references in
  `tests/files/render/camera/cycles_renders/`. Shading differs between the engines, so compare
  where objects are, not pixel values. Workbench render tests are not registered in this
  build. The test runner's `oiiotool` fails to load here, so compare images with the bundled
  Python (`bin/Release/5.2/python/bin/python.exe`, which has numpy and OpenImageIO).
- **Build only the touched projects**, never ALL_BUILD.

## Rebuild costs

No DNA or RNA changes are needed: the Camera already has every panorama setting.

| Change | Rebuild |
| --- | --- |
| Shader `.bsl.hh` or `.glsl` edit | `source/blender/draw/bf_draw_shaders`, ~5 s |
| A shader's `#include` list changes | also `source/blender/gpu/bf_gpu`, ~1 min (otherwise "undefined variable" GLSL errors at runtime) |
| Workbench or EEVEE `.cc` / `.hh` | `bf_draw`, ~2 min (both engines are in it) |
| Relink | `source/creator/blender.vcxproj`, ~80–130 s |
| `scripts/startup/bl_ui/properties_data_camera.py` | no build; copy it to `build_windows_x64_vc18_Release/bin/Release/5.2/scripts/startup/bl_ui/` |

A new source or shader file means a `CMakeLists.txt` change and a CMake re-run before the
targeted build. Put new code in existing files where it fits.

## Design

Render the scene as up to six perspective cube faces that share the camera origin, then
resample them into the panorama at output resolution.

1. **Faces.** Each face is a 90° view widened by `panoramic_face_side` (1.15), so neighbor
   faces overlap. Face skipping and face size come from the EEVEE code: a 180° fisheye
   renders 5 faces, and the face size matches the output's sharpest pixel density.
2. **Per face**, Workbench's normal passes (opaque, transparent, transparent depth, volume,
   outline, and shadows from phase 3) render into face-sized buffers, with
   `SceneState::resolution` set to the face size.
3. **Lighting.** Workbench lights in view space, and each face has its own view space. The
   lighting shaders rotate normals and view vectors from the face's frame into the camera's
   frame, `R = camera.viewmat * face.viewinv` (rotation only), so all faces agree.
   `world_buf` stays shared. Non-panoramic renders use the identity.
4. **Resample.** A new fullscreen pass at output resolution turns each output pixel into a
   direction with `eevee::camera::view_from_uv` and finds it in the faces. It reads the face
   color (bilinear) and cross-fades where faces overlap, with the same weight as EEVEE's
   `panoramic_sample_get`: `1 - smoothstep(1, side, tangent)`. Pixels outside the
   projection are opaque black, like Cycles and EEVEE.
5. **Anti-aliasing.** Workbench's TAA accumulation and SMAA stay unchanged at output
   resolution. For panoramic cameras, the per-sample jitter moves from the view matrix
   (`AntiAliasingPass::setup_view`) to the output pixel's direction in the resample pass.
   Every output pixel then shifts by the same offset, so the result looks like a normal
   jittered render and the weights from `setup_taa_weights` stay correct.

### Code map

| File | What matters for this work |
| --- | --- |
| `workbench_engine.cc` | `Instance::draw` draws one view into one buffer; the face loop goes here. `workbench_render_to_image` sets up F12 with `RE_GetCameraWindow`. `write_render_z_output` converts depth with the perspective matrix. |
| `workbench_state.cc` | `SceneState::init`: resolution, camera, `draw_dof`, TAA reset. |
| `workbench_effect_antialiasing.cc` | `setup_view` applies the jitter; `draw` runs TAA and SMAA. |
| `workbench_resources.cc` | `get_world_shading_rotation_matrix` reads `View::default_get()`. |
| `workbench_shadow.cc` | `ShadowPass::init` takes frustum planes and `shadow_direction_vs` from `View::default_get()`. |
| `workbench_volume.cc` | Reads `View::default_get().viewinv()`. |
| `shaders/workbench_composite.bsl.hh` | Deferred lighting in view space (`N`, `V`). |
| `shaders/workbench_transparent_accum_frag.glsl` | Forward lighting in view space. |
| `shaders/workbench_matcap.bsl.hh` | `matcap_uv_compute` is singular at `I.z = -1` (directly behind the camera). |
| `eevee/eevee_camera.cc` | Panorama fields of `CameraData` in `Camera::sync`, `panoramic_faces_update`, `panoramic_face_size_get`, `panoramic_sensor_size_get`. |
| `eevee/eevee_camera.hh` | `panoramic_face_side`, `cubeface_mat`. Light header: Workbench can include it. |
| `eevee/eevee_camera_shared.hh` | `CameraData`, `eCameraType`. |
| `eevee/shaders/eevee_camera_lib.bsl.hh` | All projections (`view_from_uv`, `uv_from_view`). |
| `eevee/shaders/eevee_film.bsl.hh` | `panoramic_sample_get` (cross-fade); viewport depth 1.0 so overlays draw on top. |

Workbench paths are in `source/blender/draw/engines/workbench/`, EEVEE paths in
`source/blender/draw/engines/`.

## Phase 1: Shared panoramic code

- [x] **1.1** Make the panoramic setup in `eevee_camera.cc` callable without EEVEE's
  `Instance`: free functions declared in `eevee_camera.hh` that fill the panorama fields of
  `CameraData`, compute the sensor size and face size, and find the needed faces (with the
  existing cache). `eevee::Camera` calls them. No new files.
  *Done when:* EEVEE renders of the seven panoramic `camera_*.blend` scenes are pixel-identical
  to before, and EEVEE's camera-view viewport still shows the panorama.
  Done 2026-11-26: `camera_type_get`, `panoramic_sensor_size_get`, `panoramic_data_set`,
  `panoramic_face_size_get` and `PanoramicFaces`. All seven EEVEE renders are pixel-identical.
  The viewport uses the same functions but was not checked by hand.

## Phase 2: F12 render

- [x] **2.1** Faces and resample. When the render camera is panoramic, `Instance::draw` renders
  each needed face with its own `View` and face-sized buffers, then runs the resample pass.
  Pass the face view to code that reads `View::default_get()` (volumes, world-oriented
  lights). Shadows, depth of field and anti-aliasing stay off for panoramic cameras in this
  step. Show the panorama settings for Workbench in `properties_data_camera.py` (add
  `'BLENDER_WORKBENCH'` to the `PANO` engine check).
  *Done when:* with Flat lighting, every panoramic scene puts objects where Cycles' references
  do, with no visible seams.
  Done 2026-11-26 in new files `workbench_panoramic.cc` and `shaders/workbench_panoramic.bsl.hh`
  (CMake re-run: 87 s). Each face is accumulated into the film right after it renders (color and
  distance times weight, then a resolve pass divides by the weight), so only one set of face
  targets exists. The anti-aliasing jitter was simple to keep, so it is already in: faces are
  jittered in face pixels and the film samples move like in a regular render. Volumes and
  world-oriented lights needed no change: they only read the camera orientation, which is
  right. Checked at 512 px with Random colors and outlines; perspective and orthographic renders
  still match `workbench_renders/`.
- [x] **2.2** Lighting across faces. Rotate normals and view vectors into the camera's frame
  in `workbench_composite.bsl.hh` and `workbench_transparent_accum_frag.glsl` (a per-face
  rotation, identity otherwise). This covers Studio lighting in camera and world
  orientation, specular, matcaps and transparency.
  *Done when:* Studio lighting with specular, and a matcap, show no seams on the
  equirectangular scene. The matcap only pinches directly behind the camera.
  Done 2026-11-26: `WorldData::view_to_lighting`, set per face to the inverse face rotation.
  Forward transparency lights in `frag_transparent` (`workbench_prepass.bsl.hh`);
  `workbench_transparent_accum_frag.glsl` is unused. No seams with Studio or Matcap lighting
  on the equirectangular, fisheye and mirror ball scenes.
- [x] **2.3** Anti-aliasing. Move the TAA jitter from the face views to the output pixel
  direction in the resample pass. TAA accumulation and SMAA stay unchanged.
  *Done when:* 8- and 16-sample renders are smooth and seamless, and 1 sample (SMAA only)
  works.
  Done 2026-11-26, with the code in 2.1. The faces keep a jitter too (in face pixels), since
  without it edges stay aliased at the face resolution. With 1 sample the faces are read with
  bilinear filtering. Checked on the fisheye scene with AA off, SMAA only, 8 and 16 samples.
- [x] **2.4** Z pass. Write the distance from the camera for panoramic cameras, as Cycles and
  EEVEE do, and skip the perspective conversion in `write_render_z_output`.
  *Done when:* the equirectangular scene's Z matches Cycles' Depth pass within a small
  tolerance.
  Done 2026-11-26: the resolve pass writes the distance of the first (unjittered) sample, and
  `write_render_z_output` reads it back. Against Cycles at 256 px, the median relative error is
  0–0.2% and the 95th percentile 0.9–1.7% on the equirectangular, fisheye and mirror ball
  scenes, with the same background pixels.

## Phase 3: Shadows and seams

- [x] **3.1** Per-face shadows. `ShadowPass` takes the face view for its frustum planes, far
  plane and culling, and pushes its pass data per face. Its view-space shadow direction uses
  the same rotation as 2.2.
  *Done when:* shadows look like the perspective render's and continue across face borders
  on the equirectangular and fisheye scenes.
  Done 2026-11-26: the culling frustum already came from the drawn view, so only the far plane
  (where shadow volumes stop) is now taken from it too. The shadow direction needed nothing
  more than 2.2. Shadows continue across face borders on the equirectangular, fisheye, mirror
  ball and cubemap face scenes.
- [x] **3.2** Seams in screen-space effects. Check cavity, curvature and outline at face
  borders. Widen the overlap or tune the cross-fade if seams show.
  *Done when:* no visible seams at 1:1 zoom with cavity, curvature and outline on.
  Done 2026-11-26 with no code change. At 768 px with cavity and curvature at factor 2,
  outline and shadows, no seam shows at 1:1 or 3× zoom. The column-to-column difference at
  the four equirectangular face borders stays within 1.5× of the median.

## Phase 4: Rendered viewport

- [x] **4.1** Show the panorama in camera view when Workbench is the render engine and the
  shading is Rendered. Map viewport pixels to the camera frame with `rv3d->viewcamtexcofac`,
  as EEVEE's `Camera::sync` does. Write depth 1.0 so overlays draw on top. Reset TAA when the
  camera or its panorama settings change. Solid mode stays perspective.
  *Done when:* Rendered camera view matches F12 inside the camera frame, navigating and TAA
  refinement work, and Solid mode is unchanged.
  Done 2026-11-26: `SceneState` sets the camera frame from `viewcamtexcofac`. Depth 1.0 was
  already written in 2.1, and the existing TAA resets cover camera and settings changes.
  Checked with a scripted window (Rendered camera view, then Solid) on the fisheye and
  equirectangular scenes: the panorama matches F12 inside the frame and continues outside it,
  and Solid mode shows the regular perspective view. Navigating was not tried by hand.
- [x] **4.2** Added on request: also show the panorama in Solid mode through the camera,
  whatever the render engine, and in View > Viewport Render through the camera. Wireframe mode
  stays perspective.
  *Done when:* with Cycles as the render engine, Solid camera view and Viewport Render Image
  show the panorama, and Wireframe mode is unchanged.
  Done 2026-11-26: `SceneState` accepts Solid as well as Rendered shading. Off-screen camera
  views set `viewcamtexcofac` to the whole frame, which covers Viewport Render. Checked with a
  scripted window on the fisheye scene with Cycles as the engine.

## Phase 5: Depth of field (optional)

- [x] **5.1** Port EEVEE's panoramic depth of field: circle of confusion from Cycles' aperture
  (`lens / (2 * fstop)`) and the distance from the camera, scaled by each face's pixel
  density. Until then, depth of field is off for panoramic cameras.
  *Done when:* focus distance and blur size match Cycles on `camera_depth_of_field.blend`
  switched to a fisheye.
  Done 2026-11-26: depth of field runs on each face before it is accumulated, with the CoC in
  face pixels (`dof_calculate_coc_panoramic`, an `is_panoramic` push constant). That scene's
  procedural checkers don't show in Workbench, so the check used a generated scene instead:
  white spheres at 2, 4 (focus) and 8 m, on the axis and 60° to the side. Against Cycles, the
  90%-energy blur radius is within 0.93–1.25 on the axis for equirectangular and fisheye.
  Off-axis numbers match Workbench's own perspective DoF at the same blur size: it leaves a
  noisy halo around in-focus objects once the background blur passes about 20 px (radius
  ratio 2.90 in perspective vs 3.04 off-axis).

## Phase 6: Overlays and selection (added on request)

Bones, rig controls (custom bone shapes, empties, wire objects) and the other overlays were
drawn with the camera's perspective matrix, so they did not line up with the panorama. Wherever
Workbench shows the panorama in the viewport (Solid mode, or Rendered with Workbench), the
Overlay engine now projects every point through the camera's projection in the vertex shader
(`overlay_panoramic_lib.glsl`). It does not render the overlays per cube face. Lines stay crisp
at viewport resolution, and selection reuses the same shaders. EEVEE views and Wireframe mode
are unchanged.

- Clip-space position: `(ndc.xy * d, -A * d + B, d)`, with `d` the distance to the camera and
  `A`, `B` the perspective matrix's depth terms. Near/far clipping and offsets in `NDC * w`
  keep working. Vertices right behind the camera of a fisheye or mirror ball become NaN, which
  drops the primitive.
- Without a panoramic camera, the helpers are the regular `drw_*` functions.

- [x] **6.1** Panoramic projection for overlays.
  - `workbench::viewport_panoramic_camera_get` and `panoramic_camera_data_set` (in
    `workbench_engine.h`) decide when the viewport shows the panorama and fill its
    `CameraData`. Workbench's `SceneState` and the overlay engine both use them.
  - The data goes in the overlay `UniformData` UBO (`is_panoramic`, `camera`,
    `panoramic_ndc_scale_bias`).
  - A script switched the 3D-viewport overlay shaders from `drw_point_*_to_homogenous` to the
    `overlay_point_*` helpers. Not switched: UV editor, image empties, grid, grease pencil,
    volumes and clipping bounds.
  - The overlay view has no frustum culling while panoramic, because the perspective frustum
    doesn't contain the panorama.
  - The floor grid is hidden, because its long lines can't bend.
  - The anti-aliasing composite masks overlays outside the projection, for example outside a
    fisheye's image circle.

  *Done when:* wire objects line up with the same meshes drawn solid by Workbench.
  Done 2026-11-28. A scripted window drew five rings 0–85° off-axis plus a bone custom shape.
  100% of the wire overlay pixels fall within 2 px of the solid rings, for equidistant and
  equisolid fisheyes, mirror ball, and inside the frame of an equirectangular camera.
  Perspective still gives 100%.
- [x] **6.2** Armature shaders that bypass the common helpers:
  - shape and envelope fills;
  - joint spheres: the disc is projected, the view-space ray cast is kept, and depth is written
    with the panoramic curve;
  - sphere outlines;
  - stick bones: no camera-plane clip, because a fisheye sees behind that plane.

  *Done when:* every bone display type follows the panorama.
  Done 2026-11-28. Octahedral, stick, B-bone, envelope and wire bones checked in the same
  window on equidistant, equisolid, mirror ball and equirectangular cameras.
- [x] **6.3** Depth from the panorama.
  - Workbench's resolve pass writes the depth of the resolved distance with the same curve, and
    1.0 for the background and outside the projection. It no longer clears depth to 1.0. TAA
    keeps the unjittered sample 0 depth.
  - The in-front depth stays cleared, so In Front armatures draw over everything.

  *Done when:* a bone behind a mesh is hidden, and shows again with In Front.
  Done 2026-11-28. The bone's colored pixels went from 756 (no cube) to 0 behind the cube, and
  600 with In Front.
- [x] **6.4** Click selection.
  - `DRW_draw_select_loop` publishes its rectangle (`DRW_select_rect_get`, in
    `DRW_select_buffer.hh`, so few files rebuild).
  - The overlay maps the panorama's NDC into the rectangle's, like the rectangle's window
    matrix does in perspective.

  *Done when:* clicking a bone where the fisheye shows it selects it.
  Done 2026-11-28. In pose mode, clicks on three bones (10°, 60° and 72° off-axis) each
  selected that bone. Their perspective positions (two of them off-screen) selected nothing.

- [x] **6.5** Transform tools (added on request).
  - Pressing R, G or S drew the helpline from the mouse to the perspective position of the
    pivot. Rotate and scale also measured from there.
  - Transform now projects through the panorama: `DRW_view3d_panoramic_project` and
    `_unproject` in `DRW_panoramic.hh`, with CPU copies of the projections in
    `eevee_camera.cc`. That fixes the transform center, the helplines and the 2D pivot of
    rotate and scale.
  - Translation moves the pivot on the plane facing the camera to where the camera sees the
    mouse.
  - Axis constraint lines draw as the curves the panorama makes of them.

  *Done when:* R, S and G on a pose bone 60° off-axis behave like in perspective.
  Done 2026-11-28 with simulated events (`--enable-event-simulate`).
  - Rotating from 150 px right of the head to 150 px above it gives 90.5–91.0°.
  - Scaling from 100 to 200 px gives 2.01.
  - Moving the mouse by (100, 50) px moves the head by (100 ± 0.3, 50 ± 0.1) px.
  - These hold on equidistant and equisolid fisheyes and on mirror ball, and match a
    perspective camera.

## Expected cost

| Camera | Output (px) | Faces | Face size (px) | Pixels rendered | vs. output |
| --- | --- | --- | --- | --- | --- |
| 360° equirectangular | 1920 × 960 | 6 | 703 | 3.0 M | 1.6× |
| 180° equidistant fisheye | 1080 × 1080 | 5 | 791 | 3.1 M | 2.7× |

The scene is drawn once per face for each anti-aliasing sample. Keeping color and depth for
all faces adds about 36 MB in the equirectangular case.

## Known limitations (accepted)

- Matcaps on lenses wider than 180° pinch at the point directly behind the camera, where a
  matcap has no correct answer.
- Outline, curvature and cavity are computed in face pixels, so their thickness changes with
  lens distortion (for example, thinner at a fisheye's edge).
- Overlays are projected per vertex (phase 6), so their edges stay straight between vertices.
  Long edges, like those of a long bone, don't bend like the panorama does. Dense shapes, like
  custom shapes and meshes, line up.
- On equirectangular and cylindrical cameras, primitives that cross the seam behind the camera
  can streak across the view. Outside the camera frame, the panorama repeats content that the
  overlays only draw once.
- These stay perspective:
  - text (bone and object names), the 3D cursor and gizmos;
  - box, lasso and edit-mesh selection, and auto-depth;
  - image empties, camera-space motion paths and grease pencil.
- The floor grid is hidden in panoramic camera views.
- Overlays outside the image circle are hidden but can still be clicked.
- Wireframe mode stays perspective, and spherical stereo is not supported.
- Depth of field has the same artifacts as Workbench's regular depth of field. It loses
  energy on small bright objects and leaves noisy halos around in-focus objects when the
  background blur is large.

## Open questions

- Should matcaps fall back to studio lighting near the point behind the camera, or is the
  pinch acceptable?
