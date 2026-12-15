<!--
Keep this document short & concise,
linking to external resources instead of including content in-line.
See 'release/text/readme.html' for the end user read-me.
-->

# BlendPhys

BlendPhys is a version of Blender focused on simulating realistic muscle, fat and skin tissue.
It's an unofficial fork of Blender 5.3.1 (upstream commit `6dba84d904e6`), not made by or affiliated with the Blender Foundation.

## What it adds

- **Character physics on one solver.** Flesh, cloth, strands, rigid props and jiggle bones
  simulate together in one XPBD solver, with contact and attachments between all of them, also
  between characters. Settings are in physical units, with presets for fat, flesh, muscle,
  rubber and common fabrics. [PHYSICS_GUIDE.md](PHYSICS_GUIDE.md) shows how to set up a
  character.
- **New modifiers:** Tetrahedralize, Tetrahedral Soft Body, Strand and Deform Points, and a
  Uniform Triangles mode for Remesh.
- **Sculpting** carries a mesh's tetrahedral interior along with the brushes.
- **Folders for shape keys.**
- **Panoramic cameras in EEVEE and Workbench:** all seven of Cycles' panoramic types, with depth
  of field, and motion blur in EEVEE.

Files that use BlendPhys features lose them when opened in regular Blender.

## Download and build

- [Windows portable releases](https://github.com/gurralol/BlendPhys/releases) use separate x64
  and ARM64 ZIPs. Select x64 for Intel or AMD PCs and ARM64 for Windows on Arm.
  Extract the whole ZIP to a writable folder and launch `BlendPhys.exe`. The `portable/`
  folder keeps preferences separate from regular Blender. Prereleases are for testing.
  See the [Windows build and validation plan](docs/plans/WINDOWS_RELEASE_PLAN.md).
- To build from source, clone this repository and follow Blender's
  [build instructions](https://developer.blender.org/docs/handbook/building_blender/). The
  precompiled libraries still come from Blender's servers.

### Build on Kubuntu (x86-64)

For a smaller download, clone only the latest commit and skip the Git LFS test data.
The separate `git lfs pull` step downloads the brushes, startup file, and other runtime assets.

```bash
sudo apt update
sudo apt install git git-lfs python3
git lfs install
GIT_LFS_SKIP_SMUDGE=1 git clone --depth 1 https://github.com/gurralol/BlendPhys.git
cd BlendPhys
git lfs pull --exclude="tests/**"
python3 build_files/build_environment/install_linux_packages.py
git submodule update --init --checkout lib/linux_x64
```

To download the test data later, run `git lfs pull` from the checkout.
To fetch the full history of the cloned branch, run `git fetch --unshallow`.

Build in a directory next to the checkout, then launch BlendPhys.

```bash
make BUILD_DIR="$PWD/../build_blendphys_5_3_1"
../build_blendphys_5_3_1/bin/blender
```

For the RTX 4070 configuration, install CUDA Toolkit 13.0 Update 2 and a supported
host compiler. Fetch the OptiX 9.0 headers and the DLSS SDK headers. The following
builds the Cycles CUDA kernel for compute capability 8.9, the OptiX kernels and
the BlendPhys CUDA physics solver. DLSS Ray Reconstruction also requires a
compatible NVIDIA driver at runtime. Select the physics device in Scene settings.

```bash
git clone --branch v9.0.0 --depth 1 https://github.com/NVIDIA/optix-dev.git ../optix-dev
GIT_LFS_SKIP_SMUDGE=1 git clone --branch v310.9.16 --depth 1 --filter=blob:none --sparse https://github.com/NVIDIA/DLSS.git ../dlss
git -C ../dlss sparse-checkout set include
cmake -S . -B ../build_blendphys_5_3_1 \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$PWD/../build_blendphys_5_3_1/bin" \
  -DWITH_CYCLES=ON -DWITH_CYCLES_DEVICE_CUDA=ON -DWITH_CYCLES_DEVICE_OPTIX=ON \
  -DWITH_CYCLES_CUDA_BINARIES=ON -DCYCLES_CUDA_BINARIES_ARCH=sm_89 \
  -DOPTIX_ROOT_DIR="$PWD/../optix-dev" -DWITH_DLSS=ON -DDLSS_SDK_ROOT="$PWD/../dlss" \
  -DWITH_XPBD_CUDA=ON -DCUDAToolkit_ROOT=/usr/local/cuda-13.0 \
  -DCUDA_TOOLKIT_ROOT_DIR=/usr/local/cuda-13.0 -DCUDA_HOST_COMPILER=/usr/bin/g++-14
cmake --build ../build_blendphys_5_3_1 --target install --parallel
```

Adjust the toolkit and compiler paths for your installation. On distributions with
glibc 2.44, CUDA 13.0 also needs compatible C headers for its host compiler.
The install directory contains the executable and its supporting runtime files.

To check the build without opening a window, run this from the checkout. It prints
`['POLYFILL', 'VERTEX_GROUPS']` when both modifiers can be created.

```bash
../build_blendphys_5_3_1/bin/blender --background --factory-startup --python-exit-code 1 \
  --python-expr "import bpy; mods = bpy.context.active_object.modifiers; print([mods.new(t, t).type for t in ('POLYFILL', 'VERTEX_GROUPS')])"
```

## Development

The [development plans](docs/plans/) track implementation and testing for BlendPhys features.

## License

Like Blender as a whole, BlendPhys is licensed under the GNU General Public License, Version 3.
Individual files may have a different but compatible license. See [COPYING](COPYING) and
[blender.org/about/license](https://www.blender.org/about/license) for details.

## Based on Blender

Blender is the free and open source 3D creation suite.
It supports the entirety of the 3D pipeline—modeling, rigging, animation, simulation, rendering, compositing,
motion tracking and video editing.

### Project Pages

- [Main Website](https://www.blender.org)
- [Reference Manual](https://docs.blender.org/manual/en/latest/index.html)
- [User Community](https://www.blender.org/community/)

### Development

- [Build Instructions](https://developer.blender.org/docs/handbook/building_blender/)
- [Code Review & Bug Tracker](https://projects.blender.org)
- [Developer Forum](https://devtalk.blender.org)
- [Developer Documentation](https://developer.blender.org/docs/)
