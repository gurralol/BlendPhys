# SPDX-FileCopyrightText: 2020-2023 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later

"""
blender -b --factory-startup --python tests/python/bl_animation_shapekey.py -- --testdir /tests/files/animation
"""
__all__ = (
    "main",
)

import unittest
import bpy
import pathlib
import sys
import tempfile


class ObjectShapekeyTest(unittest.TestCase):

    def setUp(self) -> None:
        bpy.ops.wm.read_homefile(use_factory_startup=True)
        self.cube = bpy.data.objects["Cube"]

    def test_evaluation_result(self):
        self.cube.data.vertices[0].co = (1, 1, 1)

        self.cube.shape_key_add(name="Base")
        key_1 = self.cube.shape_key_add(name="one")
        key_2 = self.cube.shape_key_add(name="two")
        key_1.data[0].co = (10, 10, 10)
        key_2.data[0].co = (2, 2, 2)

        key_1.value = 0.0
        key_2.value = 0.0
        depsgraph = bpy.context.evaluated_depsgraph_get()
        eval_cube = self.cube.evaluated_get(depsgraph)
        self.assertEqual(eval_cube.data.vertices[0].co[0], 1)
        self.assertEqual(eval_cube.data.vertices[0].co[1], 1)
        self.assertEqual(eval_cube.data.vertices[0].co[2], 1)

        key_1.value = 1.0
        depsgraph = bpy.context.evaluated_depsgraph_get()
        eval_cube = self.cube.evaluated_get(depsgraph)
        self.assertEqual(eval_cube.data.vertices[0].co[0], 10)
        self.assertEqual(eval_cube.data.vertices[0].co[1], 10)
        self.assertEqual(eval_cube.data.vertices[0].co[2], 10)

        key_2.value = 1.0
        depsgraph = bpy.context.evaluated_depsgraph_get()
        eval_cube = self.cube.evaluated_get(depsgraph)
        # Shapekeys are additive by default.
        self.assertEqual(eval_cube.data.vertices[0].co[0], 11)
        self.assertEqual(eval_cube.data.vertices[0].co[1], 11)
        self.assertEqual(eval_cube.data.vertices[0].co[2], 11)


class CurveShapekeyTest(unittest.TestCase):

    def setUp(self) -> None:
        bpy.ops.wm.read_homefile(use_factory_startup=True)
        self.curve_data = bpy.data.curves.new("curve_data", 'CURVE')
        self.curve_ob = bpy.data.objects.new("curve_ob", self.curve_data)
        self.bezier_spline = self.curve_data.splines.new('BEZIER')
        # Splines always have one point created by default.
        # If this is not the case, the shapekey indices in the test cases will break.
        self.assertEqual(len(self.bezier_spline.bezier_points), 1)

        # A single curve can contain both bezier and nurbs splines. Both can be
        # targeted by a single shapekey.
        self.nurbs_spline = self.curve_data.splines.new('NURBS')
        self.assertEqual(len(self.nurbs_spline.points), 1)

        bpy.context.collection.objects.link(self.curve_ob)
        bpy.context.view_layer.objects.active = self.curve_ob
        self.curve_ob.select_set(True)
        self.bezier_spline.bezier_points[0].co = (1, 1, 1)
        self.nurbs_spline.points[0].co = (2, 2, 2, 1)

    def test_evaluation_result(self):
        self.curve_ob.shape_key_add(name="Base")
        key_1 = self.curve_ob.shape_key_add(name="one")
        key_2 = self.curve_ob.shape_key_add(name="two")

        key_1.data[0].co = (10, 10, 10)
        key_2.data[0].co = (4, 4, 4)

        key_1.data[1].co = (5, 5, 5)
        key_2.data[1].co = (4, 4, 4)

        key_1.value = 0.0
        key_2.value = 0.0

        depsgraph = bpy.context.evaluated_depsgraph_get()
        bpy.ops.object.mode_set(mode='EDIT')
        eval_curve = self.curve_ob.evaluated_get(depsgraph)
        self.assertEqual(eval_curve.data.splines[0].bezier_points[0].co[0], 1)
        self.assertEqual(eval_curve.data.splines[0].bezier_points[0].co[1], 1)
        self.assertEqual(eval_curve.data.splines[0].bezier_points[0].co[2], 1)
        self.assertEqual(eval_curve.data.splines[1].points[0].co[0], 2)
        self.assertEqual(eval_curve.data.splines[1].points[0].co[1], 2)
        self.assertEqual(eval_curve.data.splines[1].points[0].co[2], 2)
        self.assertEqual(eval_curve.data.splines[1].points[0].co[3], 1)
        bpy.ops.object.mode_set(mode='OBJECT')

        # This test is incomplete and blocked by a bug in the python API.
        # For curves, it fails to return the evaluated coordinates. See #150973.


class LatticeShapekeyTest(unittest.TestCase):

    def setUp(self) -> None:
        bpy.ops.wm.read_homefile(use_factory_startup=True)
        self.lattice = bpy.data.lattices.new("lattice_data")
        self.lattice_ob = bpy.data.objects.new("lattice_ob", self.lattice)
        bpy.context.collection.objects.link(self.lattice_ob)

    def test_evaluation_result(self):
        self.lattice_ob.shape_key_add(name="Base")
        key_1 = self.lattice_ob.shape_key_add(name="one")
        key_2 = self.lattice_ob.shape_key_add(name="two")

        key_1.data[0].co = (10, 10, 10)
        key_2.data[0].co = (2, 2, 2)

        key_1.value = 0.0
        key_2.value = 0.0
        depsgraph = bpy.context.evaluated_depsgraph_get()
        eval_lattice = self.lattice_ob.evaluated_get(depsgraph)
        self.assertEqual(eval_lattice.data.points[0].co[0], -0.5)
        self.assertEqual(eval_lattice.data.points[0].co[1], -0.5)
        self.assertEqual(eval_lattice.data.points[0].co[2], -0.5)

        # Incomplete test, same issue as CurveShapekeyTest.


class ShapekeySelectionTest(unittest.TestCase):
    def setUp(self):
        bpy.ops.wm.read_homefile(use_factory_startup=True)
        self.cube = bpy.data.objects["Cube"]
        self.cube.shape_key_add(name="Base")
        self.key_1 = self.cube.shape_key_add(name="one")
        self.key_2 = self.cube.shape_key_add(name="two")
        self.key_3 = self.cube.shape_key_add(name="three")

    def test_shape_keys_selected(self):
        selected_keys = self.cube.shape_keys_selected()
        # None selected
        self.assertEqual(len(selected_keys), 0)

        # One shape key selected
        self.key_2.select = True
        selected_keys = self.cube.shape_keys_selected()
        self.assertEqual(selected_keys[0].name, "two")

        # All shape keys selected
        self.key_1.select = True
        self.key_3.select = True
        selected_keys = self.cube.shape_keys_selected()
        self.assertEqual(len(selected_keys), 3)
        self.assertEqual(selected_keys[0].name, "one")
        self.assertEqual(selected_keys[1].name, "two")
        self.assertEqual(selected_keys[2].name, "three")


class ShapekeyFolderTest(unittest.TestCase):
    def setUp(self):
        bpy.ops.wm.read_homefile(use_factory_startup=True)
        self.cube = bpy.context.object
        for name in ("Basis", "Blink", "Smile", "Squint"):
            self.cube.shape_key_add(name=name, from_mix=False)
        self.keys = self.cube.data.shape_keys
        self.cube.active_shape_key_index = 1
        for key in self.keys.key_blocks:
            key.select = key.name in {"Basis", "Blink", "Squint"}

    def test_folder_round_trip(self):
        cube = self.cube
        keys = self.keys
        squint = keys.key_blocks["Squint"]
        squint.relative_key = keys.key_blocks["Blink"]
        squint.data[0].co.x += 2.0
        squint.driver_add("value").driver.expression = "0.25"
        keys.key_blocks["Smile"].value = 0.0
        keys.key_blocks["Smile"].keyframe_insert("value", frame=1)
        keys.key_blocks["Smile"].value = 0.75
        keys.key_blocks["Smile"].keyframe_insert("value", frame=10)
        bpy.context.scene.frame_set(1)
        expected_order = keys.key_blocks.keys()
        expected_x = cube.data.vertices[0].co.x + 0.5

        bpy.ops.object.shape_key_folder_add(name="Eyes")
        folder = keys.folders["Eyes"]
        folder.is_collapsed = True
        with tempfile.TemporaryDirectory() as tmp:
            path = str(pathlib.Path(tmp) / "folders.blend")
            bpy.ops.wm.save_as_mainfile(filepath=path)
            bpy.ops.wm.open_mainfile(filepath=path)

            cube = bpy.context.object
            keys = cube.data.shape_keys
            folder = keys.folders["Eyes"]
            self.assertTrue(folder.is_collapsed)
            self.assertEqual(keys.key_blocks.keys(), expected_order)
            self.assertEqual([k.folder_id for k in keys.key_blocks],
                             [0, folder.identifier, 0, folder.identifier])
            self.assertEqual(cube.active_shape_key.name, "Blink")
            self.assertEqual(keys.key_blocks["Squint"].relative_key.name, "Blink")
            self.assertAlmostEqual(keys.key_blocks["Smile"].value, 0.0)
            bpy.context.scene.frame_set(10)
            cube_eval = cube.evaluated_get(bpy.context.evaluated_depsgraph_get())
            self.assertAlmostEqual(cube_eval.data.vertices[0].co.x, expected_x)
            self.assertAlmostEqual(cube_eval.data.shape_keys.key_blocks["Smile"].value, 0.75)

            # A mesh copy owns its folder list independently.
            copied_keys = cube.data.copy().shape_keys
            copied_keys.folders[0].name = "Copy"
            self.assertEqual(folder.name, "Eyes")
            self.assertEqual(copied_keys.key_blocks["Squint"].folder_id, folder.identifier)
            bpy.ops.object.shape_key_folder_remove(folder_id=folder.identifier)
            self.assertEqual(keys.key_blocks.keys(), expected_order)
            self.assertEqual(len(keys.folders), 0)
            self.assertTrue(all(key.folder_id == 0 for key in keys.key_blocks))
            self.assertEqual(copied_keys.folders[0].name, "Copy")

    def test_folder_mute(self):
        cube = self.cube
        keys = self.keys
        blinks = keys.key_blocks["Blink"]
        squint = keys.key_blocks["Squint"]
        smile = keys.key_blocks["Smile"]
        for key in (blinks, squint, smile):
            key.data[0].co.x += 1.0
            key.value = 1.0
        rest_x = keys.key_blocks["Basis"].data[0].co.x

        bpy.ops.object.shape_key_folder_add(name="Eyes")
        folder = keys.folders["Eyes"]
        self.assertEqual(blinks.folder_id, folder.identifier)
        self.assertEqual(squint.folder_id, folder.identifier)
        self.assertFalse(folder.mute)

        def evaluated_x():
            cube_eval = cube.evaluated_get(bpy.context.evaluated_depsgraph_get())
            return cube_eval.data.vertices[0].co.x

        self.assertAlmostEqual(evaluated_x(), rest_x + 3.0)

        folder.mute = True
        self.assertTrue(blinks.mute)
        self.assertTrue(squint.mute)
        self.assertFalse(smile.mute)
        self.assertAlmostEqual(evaluated_x(), rest_x + 1.0)

        # A partly enabled folder reads as muted; enabling it enables every key.
        blinks.mute = False
        self.assertTrue(folder.mute)
        folder.mute = False
        self.assertFalse(blinks.mute)
        self.assertFalse(squint.mute)
        self.assertAlmostEqual(evaluated_x(), rest_x + 3.0)

        # Adding a folder needs a selection and moves it in, so move it back out to get an empty one.
        for key in keys.key_blocks:
            key.select = key.name == "Blink"
        cube.active_shape_key_index = keys.key_blocks.find("Blink")
        bpy.ops.object.shape_key_folder_add(name="Empty")
        bpy.ops.object.shape_key_folder_assign(folder_id=folder.identifier)
        empty = keys.folders["Empty"]
        self.assertEqual(sum(k.folder_id == empty.identifier for k in keys.key_blocks), 0)
        self.assertFalse(empty.mute)
        empty.mute = True
        self.assertFalse(empty.mute)

    def test_reassign_absolute_keys(self):
        keys = self.keys
        keys.use_relative = False
        original_frames = [(key.name, key.frame) for key in keys.key_blocks]
        bpy.ops.object.shape_key_folder_add(name="Face")
        first = keys.folders[0]
        bpy.ops.object.shape_key_folder_add(name="Face")
        second = keys.folders[1]
        self.assertNotEqual(first.name, second.name)
        self.assertNotEqual(first.identifier, second.identifier)
        self.assertEqual(keys.key_blocks["Squint"].folder_id, second.identifier)
        keys.key_blocks["Squint"].select = False
        bpy.ops.object.shape_key_folder_assign(folder_id=first.identifier)
        self.assertEqual(keys.key_blocks["Blink"].folder_id, first.identifier)
        bpy.ops.object.shape_key_folder_assign(folder_id=0)
        self.assertEqual(keys.key_blocks["Blink"].folder_id, 0)
        self.assertEqual(keys.key_blocks["Squint"].folder_id, second.identifier)
        self.assertEqual([(key.name, key.frame) for key in keys.key_blocks], original_frames)


def main():
    global args
    import argparse

    if '--' in sys.argv:
        argv = [sys.argv[0]] + sys.argv[sys.argv.index('--') + 1:]
    else:
        argv = sys.argv

    parser = argparse.ArgumentParser()
    parser.add_argument('--testdir', required=True, type=pathlib.Path)
    args, remaining = parser.parse_known_args(argv)

    unittest.main(argv=remaining)


if __name__ == "__main__":
    main()
