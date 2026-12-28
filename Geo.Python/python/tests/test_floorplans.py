from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from xml.etree import ElementTree

from camber import DimensionStyle, Part, floor_plan, signed_area


class FloorPlanTests(unittest.TestCase):
    def setUp(self):
        self.part = Part((-100, -100, -100), (200, 200, 200))
        self.block = self.part.cuboid((0, 0, 0), (60, 80, 40))

    def test_ring_area_and_horizontal_faces(self):
        opening = self.part.cuboid((10, 10, -5), (50, 70, 45))
        walls = self.part.subtract(self.block, opening)
        ((a, b),) = floor_plan(walls, elevation=20).regions
        self.assertAlmostEqual(abs(abs(signed_area(a)) - abs(signed_area(b))), 2400, delta=0.05)
        self.assertTrue(floor_plan(self.block, elevation=0).regions)
        self.assertFalse(floor_plan(self.block, elevation=40).regions)

    def test_moved_occurrences_and_input_filtering(self):
        assembly = self.part.assembly()
        assembly.add_part(self.block, position=(40, 30, 20))
        assembly.add_part(self.block, position=(40, 30, 85))
        ((loop,),) = floor_plan(assembly, elevation=35).regions
        self.assertAlmostEqual(min(x for x, _ in loop), 40, delta=0.01)
        self.assertAlmostEqual(min(y for _, y in loop), 30, delta=0.01)
        self.assertAlmostEqual(abs(signed_area(loop)), 4800, delta=0.05)
        self.assertEqual(len(floor_plan(iter([self.block, self.block]), elevation=20).regions), 2)

    def test_print_scale_dimensions_and_escaping(self):
        plan = floor_plan(self.block, elevation=20)
        plan.add_dimension((0, 0), (60, 0), axis="x", at=-30)
        plan.add_dimension((0, 0), (0, 80), axis="y", at=-20)
        plan.add_door((0, 0), (20, 0), swing=-90)
        plan.add_label((30, 40), "Hall & entry")
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "floor.svg"
            self.assertEqual(plan.save_svg(path, scale=10, mm_per_unit=10, title="A < B",
                                           bounds=(-40, -40, 100, 100)), path)
            root = ElementTree.parse(path).getroot()
            self.assertEqual(root.get("width"), "140mm")
            self.assertEqual(root.get("height"), "140mm")
            self.assertEqual(root.get("viewBox"), "-40 -100 140 140")
            strings = [node.text for node in root if node.tag.endswith("}text")]
            self.assertEqual(strings, ["60", "80", "Hall & entry"])

    def test_invalid_inputs(self):
        with self.assertRaises(ValueError):
            floor_plan(self.block, elevation=float("inf"))
        with self.assertRaises(TypeError):
            floor_plan([self.part], elevation=0)
        plan = floor_plan(self.block, elevation=20)
        with self.assertRaises(ValueError):
            plan.add_dimension((0, 0), (0, 20), axis="x", at=-10)
        with self.assertRaises(ValueError):
            plan.save_svg("unused.svg", scale=0)

    def test_dimension_source_follows_value_orientation_and_visibility(self):
        plan = floor_plan(self.block, elevation=20)
        plan.add_dimension((0, 0), (60, 0), axis="x", at=-30, source="width & inset")
        plan.add_dimension((0, 0), (0, 80), axis="y", at=-20,
                           source="depth", source_position="below")
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "floor.svg"
            plan.save_svg(path, scale=1)
            labels = {node.text: node for node in ElementTree.parse(path).getroot()
                      if node.tag.endswith("}text")}
            width, width_ref = labels["60"], labels["width & inset"]
            depth, depth_ref = labels["80"], labels["depth"]
            self.assertEqual(width_ref.get("x"), width.get("x"))
            self.assertLess(float(width_ref.get("y")), float(width.get("y")))
            self.assertEqual(depth_ref.get("y"), depth.get("y"))
            self.assertGreater(float(depth_ref.get("x")), float(depth.get("x")))
            self.assertTrue(depth_ref.get("transform").startswith("rotate(-90"))
            plan.save_svg(path, scale=1, show_dimensions=False)
            self.assertFalse(any(node.tag.endswith("}text") for node in ElementTree.parse(path).getroot()))

    def test_styles_and_layer_visibility_do_not_change_the_cut(self):
        plan = floor_plan(self.block, elevation=20)
        thickness = DimensionStyle(prefix="d ", suffix=" mm", precision=1, decimal_separator=",")
        dimension = DimensionStyle(marker="arrow", text_position="inline", precision=0)
        plan.add_dimension((0, 0), (12.5, 0), axis="x", at=12, style=thickness)
        plan.add_dimension((0, 0), (0, 20), axis="y", at=-9)
        plan.add_door((0, 0), (20, 0), swing=90)
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "floor.svg"
            roots = []
            for doors, dimensions in ((True, True), (False, True), (False, False)):
                plan.save_svg(path, show_doors=doors, show_dimensions=dimensions,
                              dimension_style=dimension, bounds=(-50, -50, 150, 150))
                roots.append(ElementTree.parse(path).getroot())
            visible, no_doors, cut_only = roots
            def elements(root, css_class):
                return [node.get("d") for node in root if node.get("class") == css_class]
            self.assertEqual(elements(visible, "cut"), elements(cut_only, "cut"))
            self.assertTrue(elements(visible, "line"))
            self.assertFalse(elements(no_doors, "line"))
            self.assertEqual(elements(visible, "dim"), elements(no_doors, "dim"))
            self.assertFalse(elements(cut_only, "dim"))
            self.assertEqual([node.text for node in no_doors if node.tag.endswith("}text")], ["d 12,5 mm", "20"])
