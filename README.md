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

- Windows builds are on the [Releases](https://github.com/gurralol/BlendPhys/releases) page.
- To build from source, clone this repository and follow Blender's
  [build instructions](https://developer.blender.org/docs/handbook/building_blender/). The
  precompiled libraries still come from Blender's servers.

### Build on Kubuntu (x86-64)

For a fresh checkout, install the prerequisites, clone BlendPhys, and fetch the Linux libraries.

```bash
sudo apt update
sudo apt install git git-lfs python3
git lfs install
git clone https://github.com/gurralol/BlendPhys.git
cd BlendPhys
python3 build_files/build_environment/install_linux_packages.py
git submodule update --init --checkout lib/linux_x64
```

Build in a directory next to the checkout, then launch BlendPhys.

```bash
make BUILD_DIR="$PWD/../build_blendphys_5_3_1"
../build_blendphys_5_3_1/bin/blender
```

For Cycles with OptiX, point CMake at the NVIDIA SDK headers. This release was
integrated with the `v9.1.0` headers from NVIDIA's `optix-dev` repository.
Cycles CUDA and OptiX are separate from the optional XPBD CUDA solver.

```bash
git clone --branch v9.1.0 --depth 1 https://github.com/NVIDIA/optix-dev.git ../optix-dev
make BUILD_DIR="$PWD/../build_blendphys_5_3_1" \
  BUILD_CMAKE_ARGS="-DWITH_CYCLES_DEVICE_CUDA=ON -DWITH_CYCLES_DEVICE_OPTIX=ON -DOPTIX_ROOT_DIR=$PWD/../optix-dev"
```

To check the build without opening a window, run this from the checkout. It prints
`['POLYFILL', 'VERTEX_GROUPS']` when both modifiers can be created.

```bash
../build_blendphys_5_3_1/bin/blender --background --factory-startup --python-exit-code 1 \
  --python-expr "import bpy; mods = bpy.context.active_object.modifiers; print([mods.new(t, t).type for t in ('POLYFILL', 'VERTEX_GROUPS')])"
```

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
