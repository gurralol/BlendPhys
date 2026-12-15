# Portable Windows releases

Target Blender 5.3.1 feature parity on Windows x64 and ARM64. Use the same source
commit for both ZIPs. Keep CPU-only operation available. Do not drop features to
work around build failures. Record each step and its verification in the same commit.

- [x] 1. Embed multi-generation CUDA physics kernels, try compatible devices in
  order, and preserve explicit CUDA errors and Automatic CPU fallback.
  Local checks passed for bf_simulation and a dual SM 75/89 fatbin with PTX.
  Windows toolkits and hardware execution remain release verification items.
- [x] 2. Configure native Windows builds using Blender's pinned libraries and
  release SDK versions. Require CUDA physics, Cycles CUDA, OptiX, DLSS and the
  upstream platform backends including HIP/HIPRT and oneAPI on x64.
  Verified vendor manifests and inspected SDK contents. The public AMD ROCm 7.1.1
  Windows archive provides HIP 7.1.52802 instead of buildbot 7.1.51803. Pin its
  checksum and require every HIP and HIPRT architecture. Hardware parity pending.
- [x] 3. Package the complete portable installation, licenses, instructions and
  checksums. Validate extracted archives without developer tools in the runtime path.
  Local 5.3.1 checks passed for brush loading, modifiers, DLSS build flag, CPU
  render, Automatic CPU fallback and replay. Native ZIP checks belong to step 5.
- [x] 4. Automate manual builds, independent testing, and gated GitHub prereleases.
  Update the download instructions. Never publish from a partial build.
- [x] 4.1. Use NEON loads for half conversion on ARM64. MSVC treats the
  vector intrinsics as macros and splits braced initializer arguments.
  CUDA 12.9.1 also compiled all nine legacy physics targets on Linux.
- [ ] 5. Build and verify both Windows packages. Publish v5.3.1-beta.1 from the
  tested main commit and verify the downloads.
- [ ] 6. Before stable, collect hardware validation for older CUDA, RTX 20/30,
  RTX 40/50, AMD HIP/HIPRT, Intel oneAPI, integrated graphics and native ARM64.
  Check actual device use, simulation parity, contacts, replay, denoising and
  rendered playblasts. Rebuild as a new candidate if binaries change.

## Building and testing

Dispatch Portable Windows on main. Leave publish off for a rehearsal. Each job
uses a fresh native Visual Studio environment, Python 3.11+, CMake and Ninja.
The publish job accepts only unused 5.3.1-beta.N versions and checks that main
still points to the tested commit. Both archives and checksums must pass.

For a dedicated runner, use a shallow clone with runtime LFS files, initialize
the matching lib/windows_x64 or lib/windows_arm64 submodule and its LFS files,
then run these commands from a native MSVC 14.44 developer prompt. Use a new
work directory for each build. Substitute arm64 for x64 on Windows on Arm.

```bat
python build_files/windows/portable/build.py x64 C:\bp
python build_files/windows/portable/package.py pack x64 5.3.1-beta.1 C:\bp
python build_files/windows/portable/package.py test x64 5.3.1-beta.1 C:\bp
```

For hardware validation, run the packaged executable with --background
--factory-startup --python-exit-code 1 --python tests/python/modeling/modifiers/physics_device_cuda.py
on NVIDIA devices. Run the full WITH_XPBD_CUDA_TESTS suite on a GPU build.
Compare CPU and GPU rendering with upstream 5.3.1 on the same host. Verify
actual device selection, OptiX denoising and the interactive checks in
[the DLSS plan](DLSS_PLAN.md). Record Windows version, GPU, driver, archive
hash and results for each system before promoting a candidate.
