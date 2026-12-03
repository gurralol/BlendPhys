# DLSS viewport denoising and Cycles viewport animation

BlendPhys 5.2.4 uses the Blender 5.3 viewport implementation of DLSS Ray Reconstruction.
Deliver one commit per step, with its checkbox and verification results in the same commit.

- [x] **1. Backport interactive DLSS.** Use upstream `e1fa0c2805` and applicable fixes.
  Reuse the viewport motion vectors and upscaling already in this checkout. Build with
  `WITH_DLSS=ON` and point `DLSS_SDK_ROOT` at the SDK headers. The NVIDIA driver supplies
  the runtime. Check DLSS in the interactive viewport on RTX, including camera and object
  motion. Verify a DLSS-disabled build and its existing viewport denoisers.
- [ ] **2. Capture completed Cycles viewport animation frames.** Use a persistent capture
  session for Rendered shading in an active 3D view. The ordinary offscreen path passes
  a null draw context and skips the external engine. Use the existing output resolution,
  projection, overlays, color management and file writer. Synchronize each evaluated frame,
  wait for its completed sampling and selected denoiser, then read back that frame.
  Require a positive viewport sample limit. Make cancellation responsive and restore the
  viewport after success, error or cancellation. Carry motion and denoising history
  between consecutive frames and reset history for the first frame, camera switches and
  gaps. Support the View menu and `bpy.ops.render.opengl(animation=True)`.

## Verification

Step 1 passed on Windows x64, RTX 4070, driver 621.47, CUDA 13.5, OptiX 9.1 and
DLSS SDK headers v310.9.16. Both Release INSTALL builds completed. With DLSS enabled,
Cycles loaded the driver-provided Ray Reconstruction implementation and finished eight
viewport samples. Area screenshots showed the emissive marker before and after camera
and object motion. The same pixel checks passed for OIDN and OptiX with DLSS disabled.

- Capture PNGs with a moving marker in camera view and free perspective. Use an aspect
  ratio different from the viewport and an output percentage below 100%. Check dimensions,
  framing and the marker position in each image.
- Compare denoising off, OIDN and DLSS with 16 viewport samples. Include a deforming soft
  body and a camera cut. Verify frame identity, completion and history reuse/reset with a
  diagnostic trace, and inspect pixels for stale frames or ghosting.
- Check zero samples, cancellation during a slow frame and a subsequent clean export.
  Smoke-test the existing Solid, Material Preview and EEVEE animation paths.
