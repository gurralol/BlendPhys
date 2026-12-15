# SPDX-FileCopyrightText: 2025 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later
"""
blender -b --factory-startup --python tests/python/sculpt_paint/brush_asset_test.py
"""

import os
import sys
import unittest

import bpy


class AssetActivateTest(unittest.TestCase):
    def setUp(self):
        # Test case isn't specific to Sculpt Mode, but we need a paint mode in general.
        bpy.ops.object.mode_set(mode='SCULPT')
        bpy.ops.brush.asset_activate(
            asset_library_type='ESSENTIALS',
            relative_asset_identifier='brushes/essentials_brushes-mesh_sculpt.blend/Brush/Draw')

    def test_clay_essentials(self):
        directory = bpy.utils.system_resource('DATAFILES', path="assets/brushes")
        path = os.path.join(directory, "essentials_brushes-mesh_sculpt.blend")
        with bpy.data.libraries.load(path, assets_only=True) as (source, _):
            names = set(source.brushes)
            self.assertTrue({"Clay", "Clay Strips", "Clay Thumb"}.issubset(names))
            self.assertFalse({"Soft Clay", "Clay Buildup"}.intersection(names))

    def test_loads_essential_asset(self):
        result = bpy.ops.brush.asset_activate(
            asset_library_type='ESSENTIALS',
            relative_asset_identifier='brushes/essentials_brushes-mesh_sculpt.blend/Brush/Smooth')
        self.assertEqual({'FINISHED'}, result)

    def test_toggle_when_brush_differs_sets_specified_brush(self):
        """Test that using the 'Toggle' parameter when the brush is not active still activates the correct brush"""
        bpy.ops.brush.asset_activate(
            asset_library_type='ESSENTIALS',
            relative_asset_identifier='brushes/essentials_brushes-mesh_sculpt.blend/Brush/Mask',
            use_toggle=True)
        self.assertEqual(bpy.context.tool_settings.sculpt.brush.name, 'Mask')

    def test_toggle_when_brush_matches_sets_previous_brush(self):
        """Test that using the 'Toggle' parameter when the brush is active activates the previously activated brush"""
        bpy.ops.brush.asset_activate(
            asset_library_type='ESSENTIALS',
            relative_asset_identifier='brushes/essentials_brushes-mesh_sculpt.blend/Brush/Mask',
            use_toggle=True)
        self.assertEqual(bpy.context.tool_settings.sculpt.brush.name, 'Mask')
        bpy.ops.brush.asset_activate(
            asset_library_type='ESSENTIALS',
            relative_asset_identifier='brushes/essentials_brushes-mesh_sculpt.blend/Brush/Mask',
            use_toggle=True)
        self.assertEqual(bpy.context.tool_settings.sculpt.brush.name, 'Draw')


class AssetSaveAsTest(unittest.TestCase):
    def setUp(self):
        # Test case isn't specific to Sculpt Mode, but we need a paint mode in general.
        bpy.ops.object.mode_set(mode='SCULPT')

        bpy.ops.brush.asset_activate(
            asset_library_type='ESSENTIALS',
            relative_asset_identifier='brushes/essentials_brushes-mesh_sculpt.blend/Brush/Smooth')

    def test_clay_deposition_round_trip(self):
        import tempfile

        for name in ("Clay", "Clay Strips"):
            with self.subTest(name=name), tempfile.TemporaryDirectory() as directory:
                bpy.ops.brush.asset_activate(
                    asset_library_type='ESSENTIALS',
                    relative_asset_identifier="brushes/essentials_brushes-mesh_sculpt.blend/Brush/" + name)
                brush = bpy.context.tool_settings.sculpt.brush
                self.assertEqual(brush.name, name)
                self.assertFalse(brush.sculpt_capabilities.has_accumulate)
                self.assertFalse(brush.sculpt_capabilities.has_space_attenuation)
                self.assertGreater(brush.clay_normal_limit, 0)
                self.assertGreater(brush.clay_pressure_smoothing, 0)
                copy = brush.copy()
                filename = os.path.join(directory, "clay.blend")
                bpy.data.libraries.write(filename, {copy}, fake_user=True)
                with bpy.data.libraries.load(filename) as (source, dest):
                    dest.brushes = [copy.name]
                restored = dest.brushes[0]
                self.assertEqual(restored.sculpt_brush_type, brush.sculpt_brush_type)
                self.assertEqual(restored.clay_normal_limit, brush.clay_normal_limit)
                self.assertEqual(restored.clay_pressure_smoothing, brush.clay_pressure_smoothing)
                self.assertEqual(restored.stabilize_plane, brush.stabilize_plane)

    def test_primary_shelf_round_trip(self):
        import tempfile
        from bl_ui import sculpt_families as shelf

        ctx = bpy.context
        if not shelf.VIEW3D_MT_sculpt_primary.poll(ctx):
            bpy.ops.sculpt.primary_shelf()
        self.assertIsNone(shelf.active(ctx))
        self.assertEqual(ctx.tool_settings.sculpt.brush.name, "Smooth")
        bpy.ops.sculpt.choose_variant(variant="Palm Crease")
        bpy.ops.brush.asset_save_as(name="Custom Palm", asset_library_reference="LOCAL", catalog_path="")
        custom = ctx.tool_settings.sculpt.brush
        self.assertIsNone(shelf.active(ctx))
        custom.strength = .31
        custom.sculpt_settings.shift_mode = 'MICRO'
        bpy.ops.sculpt.primary_shelf()
        self.assertEqual(ctx.tool_settings.sculpt.brush, custom)
        self.assertFalse(shelf.VIEW3D_MT_sculpt_primary.poll(ctx))
        with tempfile.TemporaryDirectory() as directory:
            filename = os.path.join(directory, "custom.blend")
            bpy.ops.wm.save_as_mainfile(filepath=filename)
            bpy.ops.wm.open_mainfile(filepath=filename)
            self.assertFalse(shelf.VIEW3D_MT_sculpt_primary.poll(ctx))
            self.assertEqual(shelf.remembered(ctx.workspace, "Crease"), "Palm Crease")
            self.assertIsNone(shelf.active(ctx))
            restored = ctx.tool_settings.sculpt.brush
            self.assertEqual(restored.name, "Custom Palm")
            self.assertAlmostEqual(restored.strength, .31)
            self.assertEqual(restored.sculpt_settings.shift_mode, 'MICRO')
            bpy.ops.sculpt.primary_shelf()
            self.assertEqual(ctx.tool_settings.sculpt.brush, restored)
            bpy.ops.sculpt.choose_variant(family="Crease")
            self.assertEqual(shelf.active(ctx), "Palm Crease")

    def test_saves_asset_locally(self):
        """Test that saving an asset to the local creates a copy correctly"""
        result = bpy.ops.brush.asset_save_as(name="Local Copy", asset_library_reference="LOCAL", catalog_path="")
        self.assertEqual({'FINISHED'}, result)

        self.assertTrue("Local Copy" in bpy.data.brushes)
        local_brush = bpy.data.brushes["Local Copy"]
        self.assertEqual(local_brush.sculpt_brush_type, 'SMOOTH')
        self.assertGreaterEqual(local_brush.users, 1)


if __name__ == "__main__":
    # Drop all arguments before "--", or everything if the delimiter is absent. Keep the executable path.
    unittest.main(argv=sys.argv[:1] + (sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []))
