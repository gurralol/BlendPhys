# DLSS viewport denoising and Cycles viewport animation

BlendPhys 5.2.4 uses the Blender 5.3 viewport implementation of DLSS Ray Reconstruction.
Deliver one commit per step, with its checkbox and verification results in the same commit.

- [x] **1. Backport interactive DLSS.** Use upstream `e1fa0c2805` and applicable fixes.
  Reuse the viewport motion vectors and upscaling already in this checkout. Build with
  `WITH_DLSS=ON` and point `DLSS_SDK_ROOT` at the SDK headers. The NVIDIA driver supplies
  the runtime. Check DLSS in the interactive viewport on RTX, including camera and object
  motion. Verify a DLSS-disabled build and its existing viewport denoisers.
- [x] **2. Capture completed Cycles viewport animation frames.** Use a persistent capture
  session for Rendered shading in an active 3D view. The ordinary offscreen path passes
  a null draw context and skips the external engine. Use the existing output resolution,
  projection, overlays, color management and file writer. Synchronize each evaluated frame,
  wait for its completed sampling and selected denoiser, then read back that frame.
  Require a positive viewport sample limit. Make cancellation responsive and restore the
  viewport after success, error or cancellation. Carry motion and denoising history
  between consecutive frames and reset history for the first frame, camera switches and
  gaps. Support the View menu and `bpy.ops.render.opengl(animation=True)`.
- [x] **3. Reuse the rendered viewport for playblasts.** Keep a compatible single-view
  Cycles scene and its GPU resources resident during export. Pause interactive updates
  while the capture drives the engine and restore the viewport on completion or Escape.
  Preserve the output resolution and sample count. Reset DLSS history at discontinuities
  and collect scene changes across skipped frames.

## Exporting a playblast

Select Cycles and GPU Compute. Enable the RTX device in Preferences → System.
In Render Properties → Sampling → Viewport, set a positive sample limit, enable
Denoise and select DLSS. Set the frame range, resolution, file format and output path
in Output Properties. Switch the 3D Viewport to Rendered shading and choose
**View → Render Playblast**. Camera view exports the camera frame. A free view exports
its current perspective. Escape cancels the running playblast.

## Verification

Step 1 passed on Windows x64, RTX 4070, driver 621.47, CUDA 13.5, OptiX 9.1 and
DLSS SDK headers v310.9.16. Both Release INSTALL builds completed. With DLSS enabled,
Cycles loaded the driver-provided Ray Reconstruction implementation and finished eight
viewport samples. Area screenshots showed the emissive marker before and after camera
and object motion. The same pixel checks passed for OIDN and OptiX with DLSS disabled.

Step 2 passed on the same RTX 4070 in the DLSS-enabled Release build.

- Exported 210 × 90 PNGs at 50% output scale and 16 viewport samples. With denoising
  off, OIDN and DLSS, the moving marker stayed within two pixels of its projected camera
  position across four frames and a camera cut. DLSS met the same two-pixel tolerance in
  free perspective. A pinned soft body visibly stretched over the sequence.
- The capture trace showed completion before readback, history reuse on consecutive
  frames and a reset on camera cuts and skipped files. The existing file retained its
  timestamp. Stereo produced distinct left and right images, and the overlay toggle
  changed the exported pixels.
- Verified zero-sample rejection, including an animated change to zero. Escape during a
  100,000-sample frame restored the timeline with no partial output. A second menu-mode
  export succeeded. The H.264 movie reopened with four frames at the requested size.
- Solid, Material Preview and EEVEE Rendered animation smoke tests passed. The CPU UI
  regression `test_render.cycles_viewport_animation` exercises both the Python operator
  and the Render Playblast menu command and checks the exported camera frames.

Step 3 was measured on a copy of a 944-object character scene using a warmed OptiX
viewport, the RTX 4070, DLSS Balanced, four samples and 768 × 768 movie output.
The same six-frame menu export took 26.0 seconds before the change and 1.76 seconds
afterward. The first frame completed in approximately 20.5 seconds and 0.53 seconds,
respectively. The exported movie reopened with six frames. With the viewport returned
to timeline playback, 29 frame advances took 2.11 seconds. The playblast waits for
four completed samples at each exported frame.

The CPU menu regression passed at a viewport pixel size of 2× and picked up animation
edits between exports. GPU checks passed for camera cuts, skipped frames, stereo,
overlays, deformation, cancellation and another export from the same viewport.
