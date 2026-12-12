/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include <string>

#include "BLI_math_matrix_types.hh"
#include "BLI_math_vector_types.hh"
#include "BKE_tetrahedralize_diagnostics.hh"
#include "GEO_mesh_tetrahedra.hh"

namespace blender {
struct ModifierData;
struct Object;
struct TetrahedralizeModifierData;
}

namespace blender::tetrahedralize {

double3x3 meshing_frame(const Object &object);

bool find_closed_surfaces(const Mesh &mesh, Array<int> &face_islands, int &islands_num);

/** Orient independently outward-wound walls as the boundary of the enclosed material. */
void orient_repaired_walls(Mesh &mesh);

/** Orient a mesh's closed walls, replace island IDs with material-domain IDs,
 * and return one local-space seed for each enclosed cavity in its owning domain. */
const char *group_shells(Mesh &mesh,
                         MutableSpan<int> face_groups,
                         int islands_num,
                         Vector<Vector<double3>> &holes,
                         MeshIssues *issues = nullptr);

/** Add full-weight vertex groups for the finished volume's exterior and enclosed cavity walls. */
void add_shell_vertex_groups(Mesh &mesh, bool detect_cavities);

/** Scale independent, one for a regular tetrahedron and zero at collapse. */
double mean_ratio(const std::array<double3, 4> &points);

Mesh *conform_mesh(const Mesh &surface,
                   const Object &object,
                   const TetrahedralizeModifierData &settings,
                   bool fixed_surface,
                   Span<double3> holes,
                   const char *&error,
                   MeshIssues *issues,
                   bool &r_sizing_fallback);

/**
 * Mirror a mesh across the plane where the object-space \a axis is zero, like the Mirror
 * modifier: the cells are mirrored with it, vertices exactly on the plane merge, the faces
 * between the two halves are removed and .L/.R vertex groups swap on the mirror image.
 * Returns a new mesh and leaves \a mesh as it is. Warnings go to \a md.
 */
Mesh *mirror_volume(Mesh *mesh, Object *ob, ModifierData *md, int axis);

/** Whether the mirror image of every vertex lies within \a tolerance of the surface. */
bool is_symmetric(const Mesh &mesh, int axis, float tolerance);

/**
 * Cut a closed surface where \a axis is zero, keep the positive side and close the cut with a
 * flat cap that faces the negative side. Points within \a tolerance of the plane are put on it.
 * Returns null with an error message when no closed surface is left.
 */
Mesh *cut_half(const Mesh &mesh,
               int axis,
               float tolerance,
               bool conform,
               std::string &r_error,
               MeshIssues *issues = nullptr);

/**
 * Put the vertices of surface faces lying within \a tolerance of a plane where one of \a axes
 * is zero exactly on that plane. Returns false if a cell no longer has a positive volume.
 */
bool snap_to_planes(Mesh &mesh, Span<int> axes, float tolerance, MeshIssues *issues = nullptr);

/** The first part of #snap_to_planes, for a surface without cells. */
void snap_faces_to_planes(Mesh &mesh, Span<int> axes, float tolerance);

/** Whether no vertex lies on the negative side of any of the planes. */
bool is_on_positive_side(const Mesh &mesh, Span<int> axes);

/** Mark the edges where a cap on a plane meets the rest of the surface sharp. */
void mark_cap_rims_sharp(Mesh &mesh, Span<int> axes);

/**
 * After mirroring, the rim of each cap is where a face meets its own mirror image. Make those
 * edges sharp only where that is a crease of more than \a feature_angle.
 */
void set_mirror_seam_sharpness(Mesh &mesh, Span<int> axes, float feature_angle);

/**
 * Reset the point attributes (vertex groups included) of points that are only on caps. Once
 * mirrored they are inside, and inside points start unpainted rather than taking values
 * blended from the rim.
 */
void clear_cap_points(Mesh &mesh, Span<int> axes);

/** An error message if the cells aren't a valid volume bounded by exactly the mesh's faces. */
const char *check_volume(const Mesh &mesh, MeshIssues *issues = nullptr);

}  // namespace blender::tetrahedralize
