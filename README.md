<!--
Keep this document short & concise,
linking to external resources instead of including content in-line.
See 'release/text/readme.html' for the end user read-me.
-->

# BlendPhys

BlendPhys is a version of Blender focused on simulating realistic muscle, fat and skin tissue.
It's an unofficial fork of Blender 5.2, not made by or affiliated with the Blender Foundation.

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
