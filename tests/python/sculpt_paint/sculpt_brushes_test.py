# SPDX-FileCopyrightText: 2025 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later */
"""
blender -b --factory-startup --python tests/python/sculpt_paint/sculpt_brushes_test.py -- --testdir tests/files/mesh_paint/
"""

__all__ = (
    "main",
)

import math
import os
import pathlib
import sys
import unittest

import bpy

sys.path.append(os.path.dirname(os.path.realpath(__file__)))
from modules.test_helpers import AttributeType, BackendType, COLOR_BACKEND_TYPES, MASK_BACKEND_TYPES, get_attribute_data, set_view3d_context_override, generate_stroke, generate_monkey

args = None


class MeshBrushTests(unittest.TestCase):
    """
    Test that none of the included brushes create NaN or inf valued vertices
    """

    def _initialize(self, backend):
        """
        Reset the file to the initial working state, unfortunately `setUp` does not work with subTest if using the
        latter as parameterized tests.
        """
        bpy.ops.wm.read_factory_settings(use_empty=True)
        bpy.ops.ed.undo_push()
        generate_monkey(backend)
        bpy.ops.sculpt.sculptmode_toggle()

    def _activate_brush(self, brush):
        """
        Activate a specified brush
        """
        result = bpy.ops.brush.asset_activate(
            asset_library_type='ESSENTIALS',
            relative_asset_identifier='brushes/essentials_brushes-mesh_sculpt.blend/Brush/{}'.format(brush))
        self.assertEqual({'FINISHED'}, result)

    def _check_stroke(self, backend, attribute, *, start_over_mesh=False, opts={}):
        """
        Compare the prior and post states of a brush stroke
        """
        if start_over_mesh:
            start_percent = (0.5, 0.5)
        else:
            start_percent = (0.0, 0.0)

        initial_data = get_attribute_data(backend, attribute)

        context_override = bpy.context.copy()
        set_view3d_context_override(context_override)
        with bpy.context.temp_override(**context_override):
            bpy.ops.sculpt.brush_stroke(
                stroke=generate_stroke(
                    context_override,
                    start_percent=start_percent),
                override_location=True, **opts)

        new_data = get_attribute_data(backend, attribute)

        # Note, depending on if the tests are run with asserts enabled or not, the test may fail before this point
        # inside blender itself.
        match attribute:
            case AttributeType.POSITION:
                all_valid = all([not math.isinf(pos) and not math.isnan(pos) for pos in new_data])
                any_different = any([orig != new for (orig, new) in zip(initial_data, new_data)])
                self.assertTrue(all_valid, "All position components should be rational values")
                self.assertTrue(any_different, "At least one position should be different from its original value")
            case AttributeType.MASK:
                all_valid = all([not math.isinf(mask) and not math.isnan(mask) for mask in new_data])
                any_different = any([orig != new for (orig, new) in zip(initial_data, new_data)])
                self.assertTrue(all_valid, "All mask values should be rational values")
                self.assertTrue(any_different, "At least one mask should be different from its original value")
            case AttributeType.FACE_SET:
                all_valid = all([face_set_id == 1 or face_set_id == 2 for face_set_id in new_data])
                any_different = any([orig != new for (orig, new) in zip(initial_data, new_data)])
                self.assertTrue(all_valid, "All face set values should be 1 or 2 valued")
                self.assertTrue(any_different, "At least one face set should be different from its original value")
            case AttributeType.COLOR:
                all_valid = all([not math.isinf(channel) and not math.isnan(channel) for channel in new_data])
                any_different = any([orig != new for (orig, new) in zip(initial_data, new_data)])
                self.assertTrue(all_valid, "All color components should be rational values")
                self.assertTrue(any_different,
                                "At least one color component should be different from its original value")
            case _:
                raise Exception("Invalid attribute type")

    def test_blob_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Blob")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_clay_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Clay")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_clay_strips_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Clay Strips")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_surface_clay_backends(self):
        for name in ("Soft Clay", "Clay Buildup"):
            for backend in BackendType:
                with self.subTest(name=name, backend=backend):
                    self._initialize(backend)
                    self._activate_brush(name)
                    self.assertTrue(bpy.context.tool_settings.sculpt.brush.use_clay_deposition)
                    self._check_stroke(backend, AttributeType.POSITION)

    def test_surface_clay_remesh(self):
        import numpy as np
        for name in ("Soft Clay", "Clay Buildup"):
            for dynamic in (False, True):
                with self.subTest(name=name, dynamic=dynamic):
                    bpy.ops.wm.read_factory_settings(use_empty=True)
                    bpy.ops.ed.undo_push()
                    bpy.ops.mesh.primitive_uv_sphere_add()
                    obj = bpy.context.object
                    obj.data.remesh_voxel_size = .055
                    bpy.ops.object.voxel_remesh()
                    bpy.ops.sculpt.sculptmode_toggle()
                    self._activate_brush(name)
                    if dynamic:
                        bpy.ops.sculpt.dynamic_topology_toggle()
                        self.assertTrue(obj.use_dynamic_topology_sculpting)
                    ctx = bpy.context.copy()
                    set_view3d_context_override(ctx)
                    with bpy.context.temp_override(**ctx):
                        bpy.ops.sculpt.brush_stroke(stroke=generate_stroke(ctx), override_location=True)
                    if dynamic:
                        bpy.ops.sculpt.dynamic_topology_toggle()
                    positions = get_attribute_data(BackendType.MESH, AttributeType.POSITION).reshape(-1, 3)
                    self.assertTrue(np.isfinite(positions).all())
                    self.assertGreater(np.linalg.norm(positions, axis=1).max(), 1.005)

    def test_surface_clay_response(self):
        import clay_compare
        for name in ("Soft Clay", "Clay Buildup"):
            with self.subTest(name=name):
                volumes = [clay_compare.run(name, spacing=s)[0]["volume"] for s in (2, 4, 8)]
                self.assertGreater(min(volumes), 0)
                self.assertLess(max(volumes) / min(volumes), 1.10)
                subtract, _ = clay_compare.run(name, invert=True)
                self.assertLess(subtract["volume"], 0)
                self.assertLessEqual(subtract["peak"], 1e-6)
                ramp, _ = clay_compare.run(name, path='ramp')
                self.assertGreater(ramp["valley"], ramp["ridge"])
                relief, _ = clay_compare.run(name, surface='relief', path='single')
                self.assertGreater(relief["valley"], relief["ridge"])
                projected, _ = clay_compare.run(name, surface='relief', path='single', projected=True)
                self.assertGreater(projected["valley"], projected["ridge"])
                repeated, _ = clay_compare.run(name, path='repeat')
                single, _ = clay_compare.run(name, path='single')
                self.assertGreater(repeated["volume"], single["volume"])

    def test_surface_clay_constraints(self):
        import clay_compare
        import numpy as np
        for name in ("Soft Clay", "Clay Buildup"):
            with self.subTest(name=name):
                _, masked = clay_compare.run(name, surface='masked', path='single')
                self.assertFalse(masked[:, :masked.shape[1] // 2].any())
                _, mirrored = clay_compare.run(name, path='mirror')
                np.testing.assert_allclose(mirrored, mirrored[:, ::-1], atol=1e-5)
                _, tap = clay_compare.run(name, path='tap')
                _, held = clay_compare.run(name, path='hold')
                np.testing.assert_allclose(tap, held, atol=1e-5)

    def test_clay_buildup_profile(self):
        import clay_compare
        import numpy as np

        def profile(name):
            _, height = clay_compare.run(name, path='single')
            brush = bpy.context.tool_settings.sculpt.brush
            section = height[:, height.shape[1] // 2]
            tip = (brush.sculpt_brush_type, brush.tip_roundness, brush.tip_scale_x,
                   brush.hardness, brush.curve_distance_falloff_preset)
            response = (brush.use_clay_deposition, brush.strength, brush.spacing, brush.plane_offset,
                        brush.normal_radius_factor, brush.area_radius_factor, brush.stabilize_plane,
                        brush.stabilize_normal, brush.clay_pressure_smoothing)
            return section / section.max(), tip, response, height.max()

        soft, _, soft_response, soft_peak = profile("Soft Clay")
        square, tip, response, peak = profile("Clay Buildup")
        strips, strips_tip, _, _ = profile("Clay Strips")
        self.assertEqual(response, soft_response)
        self.assertEqual(tip, strips_tip)
        self.assertAlmostEqual(peak / soft_peak, 1, delta=.15)
        # Compare actual stroke shoulders, independent of total volume.
        np.testing.assert_allclose(square, strips, atol=.12)
        self.assertGreater(np.count_nonzero(square >= .75), np.count_nonzero(soft >= .75))

        # A tap must deposit into the corners before the pen has a travel direction.
        _, tap = clay_compare.run("Clay Buildup", path='tap')
        ys, xs = np.nonzero(tap > tap.max() * .5)
        box_area = (np.ptp(xs) + 1) * (np.ptp(ys) + 1)
        self.assertGreater(len(xs) / box_area, .9)

    def test_surface_clay_overlap(self):
        import clay_compare
        for path in ('cross', 'parallel'):
            with self.subTest(path=path):
                stock, _ = clay_compare.run("Clay", path=path, strength=.24)
                soft, _ = clay_compare.run("Soft Clay", path=path)
                self.assertAlmostEqual(soft["volume"] / stock["volume"], 1, delta=.06)
                self.assertLess(soft["roughness"], .75 * stock["roughness"])

    def test_clay_thumb_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Clay Thumb")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_crease_polish_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Crease Polish")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_crease_sharp_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Crease Sharp")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_draw_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Draw")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_draw_sharp_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Draw Sharp")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_inflate_deflate_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Inflate/Deflate")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_fill_deepen_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Fill/Deepen")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_flatten_contrast_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Flatten/Contrast")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_plateau_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Plateau")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_scrape_multiplane_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Scrape Multiplane")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_scrape_fill_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Scrape/Fill")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_smooth_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Smooth")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_smooth_brush_invert_mode_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Smooth")
                self._check_stroke(backend, AttributeType.POSITION, opts={"mode": 'INVERT'})

    def test_trim_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Trim")
                self._check_stroke(backend, AttributeType.POSITION)

    @unittest.skip("Asserts in blender")
    def test_boundary_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Boundary")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_elastic_grab_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Elastic Grab")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_elastic_snake_hook_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Elastic Snake Hook")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_grab_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Grab")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_grab_2d_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Grab 2D")
                self._check_stroke(backend, AttributeType.POSITION)

    @unittest.skip("Test currently fails")
    def test_grab_silhouette_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Grab Silhouette")
                self._check_stroke(backend, AttributeType.POSITION, start_over_mesh=True)

    def test_nudge_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Nudge")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_pinch_magnify_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Pinch/Magnify")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_pose_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Pose")
                self._check_stroke(backend, AttributeType.POSITION, start_over_mesh=True)

    def test_pull_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Pull")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_relax_pinch_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Relax Pinch")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_relax_slide_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Relax Slide")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_relax_brush_smooth_mode_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Relax Slide")
                self._check_stroke(backend, AttributeType.POSITION, opts={"brush_toggle": 'SMOOTH'})

    def test_snake_hook_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Snake Hook")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_thumb_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Thumb")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_twist_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Twist")
                self._check_stroke(backend, AttributeType.POSITION, start_over_mesh=True)

    def test_mask_brush_creates_valid_data(self):
        for backend in MASK_BACKEND_TYPES:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Mask")
                self._check_stroke(backend, AttributeType.MASK)

    def test_mask_brush_smooth_mode_creates_valid_data(self):
        for backend in MASK_BACKEND_TYPES:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Mask")
                self._check_stroke(backend, AttributeType.MASK)

                self._check_stroke(backend, AttributeType.MASK, opts={"brush_toggle": 'SMOOTH'})

    def test_face_set_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Face Set Paint")
                self._check_stroke(backend, AttributeType.FACE_SET)

    def test_face_set_brush_smooth_mode_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Face Set Paint")
                self._check_stroke(backend, AttributeType.FACE_SET)

                self._check_stroke(backend, AttributeType.POSITION, opts={"brush_toggle": 'SMOOTH'})

    def test_airbrush_brush_creates_valid_data(self):
        for backend in COLOR_BACKEND_TYPES:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Airbrush")
                self._check_stroke(backend, AttributeType.COLOR)

    def test_blend_hard_brush_creates_valid_data(self):
        for backend in COLOR_BACKEND_TYPES:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Blend Hard")
                self._check_stroke(backend, AttributeType.COLOR)

    def test_blend_soft_brush_creates_valid_data(self):
        for backend in COLOR_BACKEND_TYPES:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Blend Soft")
                self._check_stroke(backend, AttributeType.COLOR)

    def test_blend_square_brush_creates_valid_data(self):
        for backend in COLOR_BACKEND_TYPES:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Blend Square")
                self._check_stroke(backend, AttributeType.COLOR)

    def test_paint_blend_brush_creates_valid_data(self):
        for backend in COLOR_BACKEND_TYPES:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Paint Blend")
                self._check_stroke(backend, AttributeType.COLOR)

    def test_paint_hard_brush_creates_valid_data(self):
        for backend in COLOR_BACKEND_TYPES:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Paint Hard")
                self._check_stroke(backend, AttributeType.COLOR)

    def test_paint_hard_pressure_brush_creates_valid_data(self):
        for backend in COLOR_BACKEND_TYPES:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Paint Hard Pressure")
                self._check_stroke(backend, AttributeType.COLOR)

    def test_paint_soft_brush_creates_valid_data(self):
        for backend in COLOR_BACKEND_TYPES:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Paint Soft")
                self._check_stroke(backend, AttributeType.COLOR)

    def test_paint_soft_pressure_brush_creates_valid_data(self):
        for backend in COLOR_BACKEND_TYPES:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Paint Soft Pressure")
                self._check_stroke(backend, AttributeType.COLOR)

    def test_paint_square_brush_creates_valid_data(self):
        for backend in COLOR_BACKEND_TYPES:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Paint Square")
                self._check_stroke(backend, AttributeType.COLOR)

    def test_sharpen_brush_creates_valid_data(self):
        for backend in COLOR_BACKEND_TYPES:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Paint Hard")
                self._check_stroke(backend, AttributeType.COLOR)

                self._activate_brush("Sharpen")
                self._check_stroke(backend, AttributeType.COLOR)

    def test_smear_brush_creates_valid_data(self):
        for backend in COLOR_BACKEND_TYPES:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Paint Hard")
                self._check_stroke(backend, AttributeType.COLOR)

                self._activate_brush("Smear")
                self._check_stroke(backend, AttributeType.COLOR)

    def test_blur_brush_creates_valid_data(self):
        for backend in COLOR_BACKEND_TYPES:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Paint Hard")
                self._check_stroke(backend, AttributeType.COLOR)

                self._activate_brush("Blur")
                self._check_stroke(backend, AttributeType.COLOR)

    @unittest.skip("Asserts in blender")
    def test_bend_boundary_cloth_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Bend Boundary Cloth")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_bend_twist_cloth_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Bend/Twist Cloth")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_drag_cloth_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Drag Cloth")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_expand_contract_cloth_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Expand/Contract Cloth")
                self._check_stroke(backend, AttributeType.POSITION)

    @unittest.skip("Test currently fails")
    def test_grab_cloth_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Grab Cloth")
                self._check_stroke(backend, AttributeType.POSITION, start_over_mesh=True)

    @unittest.skip("Brush has a typo currently in the name, 'Grab Planar Cloth '")
    def test_grab_planar_cloth_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Grab Planar Cloth")
                self._check_stroke(backend, AttributeType.POSITION, start_over_mesh=True)

    @unittest.skip("Test currently fails")
    def test_grab_random_cloth_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Grab Random Cloth")
                self._check_stroke(backend, AttributeType.POSITION, start_over_mesh=True)

    def test_inflate_cloth_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Inflate Cloth")
                self._check_stroke(backend, AttributeType.POSITION, start_over_mesh=True)

    def test_pinch_folds_cloth_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Pinch Folds Cloth")
                self._check_stroke(backend, AttributeType.POSITION, start_over_mesh=True)

    def test_pinch_point_cloth_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Pinch Point Cloth")
                self._check_stroke(backend, AttributeType.POSITION, start_over_mesh=True)

    def test_push_cloth_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Push Cloth")
                self._check_stroke(backend, AttributeType.POSITION, start_over_mesh=True)

    def test_stretch_move_cloth_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Stretch/Move Cloth")
                self._check_stroke(backend, AttributeType.POSITION, start_over_mesh=True)

    @unittest.skip("Asserts in blender")
    def test_twist_boundary_cloth_brush_creates_valid_data(self):
        for backend in BackendType:
            with self.subTest(backend):
                self._initialize(backend)
                self._activate_brush("Twist Boundary Cloth")
                self._check_stroke(backend, AttributeType.POSITION)

    def test_multires_smear_brush_creates_valid_data(self):
        self._initialize(BackendType.MULTIRES)
        self._activate_brush("Draw")
        self._check_stroke(BackendType.MULTIRES, AttributeType.POSITION)

        self._activate_brush("Smear Multires Displacement")
        self._check_stroke(BackendType.MULTIRES, AttributeType.POSITION)

    def test_multires_erase_brush_creates_valid_data(self):
        self._initialize(BackendType.MULTIRES)
        self._activate_brush("Draw")
        self._check_stroke(BackendType.MULTIRES, AttributeType.POSITION)

        self._activate_brush("Erase Multires Displacement")
        self._check_stroke(BackendType.MULTIRES, AttributeType.POSITION)


class TetrahedralBrushTests(unittest.TestCase):
    def _check_grab(self, method, brush_name):
        from bpy_extras.view3d_utils import location_3d_to_region_2d
        from mathutils import Vector

        bpy.ops.wm.read_factory_settings(use_empty=True)
        bpy.ops.mesh.primitive_cube_add()
        obj = bpy.context.object
        modifier = obj.modifiers.new("Volume", 'TETRAHEDRALIZE')
        modifier.method = method
        modifier.target_size = 0.6
        bpy.ops.object.modifier_apply(modifier=modifier.name)
        mesh = obj.data
        # An unrelated loose point can share the same space as the cage center.
        mesh.vertices.add(1)
        loose = len(mesh.vertices) - 1
        mesh.vertices[loose].co = (0, 0, 0)
        surface = {v for face in mesh.polygons for v in face.vertices}
        interior = sorted(set(range(loose)) - surface)
        self.assertGreater(len(interior), 1)
        pinned = interior.pop(0)
        core = min(interior, key=lambda v: mesh.vertices[v].co.length_squared)
        mask = mesh.attributes.new(".sculpt_mask", 'FLOAT', 'POINT')
        mask.data[pinned].value = 1.0
        mesh.use_mirror_x = False

        def positions():
            return [v.co.copy() for v in bpy.context.object.data.vertices]

        original = positions()
        override = bpy.context.copy()
        set_view3d_context_override(override)
        with bpy.context.temp_override(area=override["area"], region=override["region"]):
            bpy.ops.view3d.view_axis(type='FRONT')
            bpy.ops.view3d.view_selected()
            bpy.ops.ed.undo_push(message="Original cage")
            bpy.ops.sculpt.sculptmode_toggle()
            # Background Python operators leave their undo step for the caller to finalize.
            bpy.ops.ed.undo_push(message="Enter sculpt mode")
            result = bpy.ops.brush.asset_activate(
                asset_library_type='ESSENTIALS',
                relative_asset_identifier=f"brushes/essentials_brushes-mesh_sculpt.blend/Brush/{brush_name}")
            self.assertEqual(result, {'FINISHED'})
            sculpt = bpy.context.tool_settings.sculpt
            sculpt.unified_paint_settings.use_unified_size = False
            sculpt.brush.use_locked_size = 'SCENE'
            sculpt.brush.unprojected_size = 2.0
            start = location_3d_to_region_2d(
                bpy.context.region, bpy.context.region_data, Vector((0.15, -1, 0.2)))
            stroke = [dict(name="drag", location=(0, 0, 0), mouse=(0, 0),
                           size=1, x_tilt=0, y_tilt=0, mouse_event=(start.x + dx, start.y),
                           pressure=1.0, time=i * 0.02, is_start=(i == 0))
                      for i, dx in enumerate((0, 3, 8, 16))]
            backtrack = stroke + list(reversed(stroke[:-1]))
            bpy.ops.sculpt.brush_stroke(stroke=backtrack, override_location=True)
            bpy.ops.ed.undo_push(message="Return to stroke start")
            before_drag = positions()
            self.assertLess(max((a - b).length for a, b in zip(before_drag, original)), 1e-6)
            bpy.ops.sculpt.brush_stroke(stroke=stroke, override_location=True)
            bpy.ops.ed.undo_push(message="Grab cage")
            moved = positions()
            self.assertGreater(max((moved[v] - original[v]).length for v in surface), 1e-4)
            self.assertGreater((moved[core] - original[core]).length, 1e-4)
            cage = bpy.context.object.evaluated_get(bpy.context.evaluated_depsgraph_get())
            self.assertEqual(cage.data.vertices[core].co, moved[core])
            self.assertEqual(moved[pinned], original[pinned])
            self.assertEqual(moved[loose], original[loose])
            bpy.ops.ed.undo()
            self.assertEqual(positions(), before_drag)
            bpy.ops.ed.redo()
            self.assertEqual(positions(), moved)

    def test_interior_follows_grab(self):
        for method in ("RADIAL", "CONFORM"):
            for brush_name in ("Grab", "Elastic Grab"):
                with self.subTest(method=method, brush=brush_name):
                    self._check_grab(method, brush_name)


def main():
    global args
    import argparse

    argv = [sys.argv[0]]
    if '--' in sys.argv:
        argv += sys.argv[sys.argv.index('--') + 1:]

    parser = argparse.ArgumentParser()
    parser.add_argument('--testdir', required=True, type=pathlib.Path)

    args, remaining = parser.parse_known_args(argv)

    unittest.main(argv=remaining, verbosity=2)


if __name__ == "__main__":
    main()
