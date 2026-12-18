"""Selected-entity facts must work from the native scene and its binary cache."""

from pathlib import Path
import tempfile
import unittest

from camber import Part, cached_scene, set_progress_log
from camber import glview
from camber.inspection import _ViewerInspection, _selection_properties


class SelectionPropertiesTests(unittest.TestCase):
    def setUp(self):
        set_progress_log(False)

    def test_cylinder_and_circle_properties_survive_cache(self):
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "source.py"
            source.write_text("cylinder")
            calls = []

            def build():
                calls.append(1)
                part = Part((-5, -5, -5), (5, 5, 5))
                return part.cylinder((0, 0, 0), 2, 3, name="tube")

            first = cached_scene(build, sources=[source])
            cached = cached_scene(build, sources=[source])
            self.assertEqual(1, len(calls))
            for scene in (first, cached):
                packed = glview.pack_scene(scene)
                side = next(p["name"] for p in scene.patches if p["surface_type"] == 2)
                cap = next(p["name"] for p in scene.patches if "ExtrudeTop" in p["name"])
                circle = next(c["name"] for c in scene.curves if c["edge_type"] == 2)
                side_rows = _selection_properties([packed], side)
                cap_rows = _selection_properties([packed], cap)
                circle_rows = _selection_properties([packed], circle)
                self.assertIn("Cylindrical face", side_rows)
                self.assertIn("Radius: 2 model units", side_rows)
                self.assertIn("Diameter: 4 model units", side_rows)
                self.assertTrue(any(row.startswith("Area (tessellated): ") for row in cap_rows))
                self.assertIn("Circle", circle_rows)
                self.assertIn("Radius: 2 model units", circle_rows)
                self.assertTrue(any(row.startswith("Length (sampled): ") for row in circle_rows))

    def test_named_point_coordinates(self):
        part = Part((-5, -5, -5), (5, 5, 5))
        scene = glview._as_scene(part.cuboid((0, 0, 0), (1, 1, 1), name="box"))
        packed = glview.pack_scene(scene)
        name = scene.points[0]["name"]
        self.assertEqual("Point", _selection_properties([packed], name)[0])
        self.assertIn("X / Y / Z: ", _selection_properties([packed], name)[1])

    def test_assembly_split_keeps_inspection_properties(self):
        part = Part((-10, -10, -10), (10, 10, 10))
        solid = part.cylinder((0, 0, 0), 2, 3, name="wheel")
        assembly = part.assembly(name="pair")
        assembly.add_part(solid)
        assembly.add_part(solid, position=(5, 0, 0))
        packed = glview.pack_scene(glview._as_scene(assembly))
        pieces = glview.split_packed_by_part(packed)
        self.assertEqual(2, len(pieces))
        for _, piece in pieces:
            side = next(name for name, info in piece["entity_info"].items()
                        if info.get("surface_type") == 2)
            self.assertIn("Radius: 2 model units", _selection_properties([piece], side))

    def test_shared_measure_panel_shows_selected_properties(self):
        part = Part((-5, -5, -5), (5, 5, 5))
        scene = glview._as_scene(part.cylinder((0, 0, 0), 2, 3, name="tube"))
        packed = glview.pack_scene(scene)
        side = next(p["name"] for p in scene.patches if p["surface_type"] == 2)

        class Viewer:
            def visible_part_packeds(self):
                return [packed]

        class UI:
            def __init__(self):
                self.rows = []

            def TextUnformatted(self, text):
                self.rows.append(text)

            def TextEllipsis(self, text):
                self.rows.append(text)

            def Button(self, *args, **kwargs):
                return False

            def Checkbox(self, _, value):
                return False, value

        ui = UI()
        _ViewerInspection(Viewer()).draw_measurements(ui, [side])
        self.assertTrue(any("Area (tessellated):" in row for row in ui.rows))
        self.assertTrue(any("Radius: 2 model units" in row for row in ui.rows))


if __name__ == "__main__":
    unittest.main()
