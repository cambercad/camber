"""The display cache must skip builds without losing pickable geometry."""

from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from camber import Part, cached_scene, set_progress_log
from camber import glview, pick
from camber.measure import Geometry, closest_entities, named_geometry
from camber.scene_cache import _key


class SceneCacheTests(unittest.TestCase):
    def setUp(self):
        set_progress_log(False)

    def test_hit_invalidation_and_picking(self):
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "part.py"
            source.write_text("first")
            calls = []

            def build():
                calls.append(True)
                part = Part((-5, -5, -5), (5, 5, 5))
                sketch = part.sketch()
                sketch.add_rectangle((-1, -1), (1, 1))
                return sketch.extrude(2)

            first = cached_scene(build, sources=[source], params={"height": 2})
            scene = cached_scene(build, sources=[source], params={"height": 2})
            self.assertEqual(1, len(calls))
            self.assertEqual([p["name"] for p in first.patches],
                             [p["name"] for p in scene.patches])
            self.assertEqual(first.patches, scene.patches)
            self.assertEqual(first.curves, scene.curves)
            self.assertEqual(first.points, scene.points)

            packed = glview.pack_scene(scene)
            faces = set(packed["face_names"])
            self.assertTrue(faces)
            for kind in ("point", "curve"):
                item = next(item for item in packed["catalog"] if item["kind"] == kind)
                self.assertTrue(item["name"])
                geometry = named_geometry([packed], item["name"])
                self.assertTrue(geometry)
                point = item["world"] if kind == "point" else item["points"][0]
                name, hit_kind, _ = pick.nearest_hit([item],
                    (point[0], point[1], point[2] + 5), (0, 0, -10), .01, .01)
                self.assertEqual((item["name"], kind), (name, hit_kind))
            top = next(name for name in faces if "ExtrudeTop" in name)
            bottom = next(name for name in faces if "ExtrudeBottom" in name)
            self.assertAlmostEqual(2, closest_entities(
                Geometry(named_geometry([packed], top)),
                Geometry(named_geometry([packed], bottom))).length)
            self.assertIn(glview.pick_name(packed, (0, 0, 5), (0, 0, -10), .01, .01), faces)

            cached_scene(build, sources=[source], params={"height": 3})
            self.assertEqual(2, len(calls))
            source.write_text("changed")
            cached_scene(build, sources=[source], params={"height": 2})
            self.assertEqual(3, len(calls))
            cache_file = Path(directory) / ".camber-cache" / (
                _key(build, (source,), {"height": 2}).hex() + ".cmbr")
            cache_file.write_bytes(b"broken")
            cached_scene(build, sources=[source], params={"height": 2})
            self.assertEqual(4, len(calls))
            with patch("camber.scene_cache._write", side_effect=OSError("read-only")):
                self.assertTrue(cached_scene(build, sources=[source], refresh=True).patches)

    def test_repeated_assembly_occurrences_keep_distinct_entity_names(self):
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "assembly.py"
            source.write_text("assembly")
            calls = []

            def build():
                calls.append(True)
                part = Part((-10, -10, -10), (10, 10, 10))
                solid = part.cuboid((0, 0, 0), (1, 1, 1), name="block")
                assembly = part.assembly(name="pair")
                assembly.add_part(solid)
                assembly.add_part(solid, position=(3, 0, 0))
                return assembly

            cached_scene(build, sources=[source])
            scene = cached_scene(build, sources=[source])
            self.assertEqual(1, len(calls))
            for collection in (scene.patches, scene.curves, scene.points):
                names = [item["name"] for item in collection]
                self.assertEqual(len(names), len(set(names)))
                self.assertTrue(any("[1]:" in name for name in names))
                self.assertTrue(any("[2]:" in name for name in names))
            packed = glview.pack_scene(scene)
            for collection in (scene.curves, scene.points):
                for item in collection:
                    self.assertTrue(named_geometry([packed], item["name"]))
            faces = set(packed["face_names"])
            for x, instance in ((.5, "[1]:"), (3.5, "[2]:")):
                picked = glview.pick_name(packed, (x, .5, 5), (0, 0, -10), .01, .01)
                self.assertIn(picked, faces)
                self.assertIn(instance, picked)
            left = next(name for name in faces if "[1]:" in name and "ExtrudeTop" in name)
            right = next(name for name in faces if "[2]:" in name and "ExtrudeTop" in name)
            self.assertAlmostEqual(2, closest_entities(
                Geometry(named_geometry([packed], left)),
                Geometry(named_geometry([packed], right))).length)


    def test_cached_assembly_keeps_parts_panel_and_visibility(self):
        from camber.host import Viewer, _assembly_part_names
        from camber.view import _draw_assembly_panel
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "assembly.py"
            source.write_text("visibility")
            calls = []
            def build():
                calls.append(True)
                part = Part((-10, -10, -10), (10, 10, 10))
                block = part.cuboid((0, 0, 0), (1, 1, 1), name="block")
                assembly = part.assembly(name="pair")
                assembly.add_part(block)
                assembly.add_part(block, position=(3, 0, 0))
                return assembly
            cached_scene(build, sources=[source])
            scene = cached_scene(build, sources=[source])
            self.assertEqual(1, len(calls))
            packed = glview.pack_scene(scene)
            names = _assembly_part_names(scene, packed)
            self.assertEqual(2, len(names))
            hidden = set()
            class PartsUI:
                ImGuiWindowFlags_NoCollapse = 0
                def Begin(self, title, opened, flags):
                    self.title = title
                    return True, opened
                def End(self): pass
                def Text(self, text): pass
                def Button(self, label): return False
                def SameLine(self): pass
                def Separator(self): pass
                def ListClipper(self, count, height): return 0, count
                def SkipRows(self, count, height): pass
                def Checkbox(self, label, visible):
                    return (True, False) if label.startswith(names[0] + "##") else (False, visible)
            ui = PartsUI()
            _, changed = _draw_assembly_panel(ui, [], [-1], [True], names, hidden)
            self.assertEqual("Assembly (M hide)", ui.title)
            self.assertTrue(changed)
            self.assertEqual({names[0]}, hidden)
            viewer = Viewer.__new__(Viewer)
            viewer._solid = {"parts": [{"name": name, "packed": subset}
                for name, subset in glview.split_packed_by_part(packed)]}
            viewer.set_hidden_parts(hidden)
            visible = viewer.visible_part_packeds()
            self.assertEqual(1, len(visible))
            self.assertEqual([names[1]], glview.packed_part_names(visible[0]))
            viewer.set_hidden_parts(set())
            self.assertEqual(2, len(viewer.visible_part_packeds()))



if __name__ == "__main__":
    unittest.main()
