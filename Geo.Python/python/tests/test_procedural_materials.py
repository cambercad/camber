import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from camber.render import MaterialRecipe, RenderMaterial
from camber.render.optix_backend import _material_options
from camber.render.procedural import bake_layered_material, bake_material, describe_material, generate_maps, list_materials
from camber.render.procedural._panels import resolve_panel


class ProceduralCacheTests(unittest.TestCase):
    def test_layering_rejects_mismatched_texture_sizes(self):
        with self.assertRaisesRegex(ValueError, "same texture size"):
            bake_layered_material(MaterialRecipe("Concrete034", (32, 48)),
                                  MaterialRecipe("Marble012", (48, 32)))

    def test_cache_hit_skips_catalog_and_preserves_rgba_and_options(self):
        maps = np.arange(72, dtype=np.uint8).reshape((3, 2, 3, 4))
        recipe = MaterialRecipe("metal/copper", (2, 3), seed=12,
                                parameters={"direction": 90, "finish": "brushed"})
        with tempfile.TemporaryDirectory() as cache:
            with patch("camber.render.procedural._catalog") as catalog:
                catalog.return_value.generate_gltf.return_value = (list(maps), {
                    "base_color_texture": {"index": 0}, "base_color": (1, 0.5, 0.25, 1),
                })
                first, first_options = bake_material(recipe, cache_dir=cache)
                catalog.return_value.generate_gltf.assert_called_once_with(
                    recipe.name, recipe.size, seed=recipe.seed, parameters=recipe.parameters, device="cuda")
            reordered = MaterialRecipe(recipe.name, recipe.size, 12, {"finish": "brushed", "direction": 90})
            with patch("camber.render.procedural._catalog", side_effect=AssertionError("cache missed")):
                second, second_options = bake_material(reordered, cache_dir=cache)
            self.assertEqual(len(list(Path(cache).iterdir())), 1)
            np.testing.assert_array_equal(first, second)
            self.assertEqual(first_options, second_options)

    def test_distinct_seed_and_corrupt_entry_bake_again(self):
        with tempfile.TemporaryDirectory() as cache, patch("camber.render.procedural._catalog") as catalog:
            bake = catalog.return_value.generate_gltf
            bake.return_value = (np.zeros((3, 2, 2, 4), dtype=np.uint8), {})
            first = MaterialRecipe("Marble012", (2, 2), 1)
            second = MaterialRecipe("Marble012", (2, 2), 2)
            bake_material(first, cache_dir=cache)
            next(Path(cache).glob("*.npz")).write_bytes(b"partial cache")
            bake_material(first, cache_dir=cache)
            bake_material(second, cache_dir=cache)
            self.assertEqual(bake.call_count, 3)
            self.assertEqual(len(list(Path(cache).glob("*.npz"))), 2)

    def test_optix_offsets_textures_without_mutating_baked_options(self):
        maps = [object(), object(), object()]
        options = {
            "base_color_texture": {"index": 0}, "normal_texture": {"index": 1, "scale": 0.7},
            "metallic_roughness_texture": {"index": 2}, "occlusion_texture": {"index": 2},
        }
        with patch("camber.render.procedural.bake_material", return_value=(maps, options)):
            textures = []
            material = RenderMaterial("copper", recipe=MaterialRecipe("metal/copper"))
            first = _material_options(material, textures)
            second = _material_options(material, textures)
        self.assertEqual(first["base_color_texture"]["index"], 0)
        self.assertEqual(second["normal_texture"], {"index": 4, "scale": 0.7})
        self.assertEqual(second["occlusion_texture"]["index"], 5)
        self.assertEqual(second["roughness"], 1.0)
        self.assertEqual(second["metallic"], 1.0)
        self.assertEqual(options["normal_texture"]["index"], 1)
        self.assertEqual(textures, maps * 2)

    def test_texture_tint_multiplies_recipe_gain_without_mutating_it(self):
        options = {"base_color": (2.0, 0.8, 0.5, 1.0)}
        material = RenderMaterial("dry grass", recipe=MaterialRecipe("Grass005"),
                                  texture_tint=(1.5, 0.5, 2.0))
        with patch("camber.render.procedural.bake_material", return_value=([], options)):
            self.assertEqual(_material_options(material, [])["base_color"], (3.0, 0.4, 1.0, 1.0))
        self.assertEqual(options["base_color"], (2.0, 0.8, 0.5, 1.0))

    def test_emissive_image_uses_its_own_texture_slot_and_flips_to_v_up(self):
        image = np.array([[[255, 0, 0]], [[0, 128, 255]]], dtype=np.uint8)
        textures = [object()]
        material = RenderMaterial("display", emissive=(1, 1, 1), emissive_image=image)
        options = _material_options(material, textures)
        self.assertEqual(options["emissive_texture"], {"index": 1})
        np.testing.assert_array_equal(textures[1][:, 0], [[0, 55, 255, 255], [255, 0, 0, 255]])
        np.testing.assert_array_equal(image[0, 0], [255, 0, 0])

    def test_panel_recipe_defaults_and_rejects_bad_parameters(self):
        settings = resolve_panel("panel/spruce")
        self.assertEqual(settings["species"], 0)
        self.assertEqual(settings["tone"], 0)
        self.assertEqual(settings["profile"], 0)
        self.assertEqual(settings["boards"], 8)
        self.assertEqual(resolve_panel("panel/white")["tone"], 1)
        self.assertEqual(resolve_panel("panel/brown")["tone"], 2)
        self.assertEqual(resolve_panel("panel/larch", {"boards": 10, "direction": 90})["direction"], 90)
        with self.assertRaisesRegex(ValueError, "Unsupported parameters"):
            resolve_panel("panel/spruce", {"species": "oak"})
        with self.assertRaisesRegex(ValueError, "boards must be an integer"):
            resolve_panel("panel/pine", {"boards": 8.0})
        with self.assertRaisesRegex(ValueError, "direction must be 0 or 90"):
            resolve_panel("panel/spruce", {"direction": 45})


@unittest.skipUnless(os.environ.get("CAMBER_TEST_OPTIX") == "1", "requires optional Warp-OptiX")
class ProceduralGpuTests(unittest.TestCase):
    def test_upstream_catalog_and_cuda_bake(self):
        ids = {material["id"] for material in list_materials()}
        panel_ids = {"panel/spruce", "panel/pine", "panel/larch", "panel/white", "panel/brown"}
        self.assertEqual(len(ids - panel_ids), 118)
        self.assertTrue(panel_ids <= {material["id"] for material in list_materials(family="panel")})
        self.assertIn("panel/spruce", {material["id"] for material in list_materials(query="taefer")})
        self.assertEqual({material["id"] for material in list_materials(query="whitish")}, {"panel/white"})
        self.assertEqual({material["id"] for material in list_materials(query="brownish")}, {"panel/brown"})
        self.assertEqual(describe_material("panel/spruce")["parameters"]["properties"]["profile"]["default"], "v_groove")
        self.assertIn("Concrete034", {material["id"] for material in list_materials(family="masonry")})
        self.assertIn("normal", describe_material("Concrete034")["maps"])
        recipe = MaterialRecipe("Concrete034", (32, 48), seed=11)
        raw = generate_maps(recipe, maps="normal")["normal"].numpy()
        self.assertEqual(raw.shape, (32, 48, 3))
        with tempfile.TemporaryDirectory() as cache:
            maps, options = bake_material(recipe, cache_dir=cache)
            self.assertEqual(np.asarray(maps).shape, (3, 32, 48, 4))
            self.assertGreater(np.ptp(maps[0][..., 0]), 0)
            self.assertEqual(options["normal_texture"]["index"], 1)
            with patch("camber.render.procedural._catalog", side_effect=AssertionError("cache missed")):
                np.testing.assert_array_equal(maps, bake_material(recipe, cache_dir=cache)[0])

    def test_spruce_panel_bake_keeps_v_grooves_and_board_variation(self):
        recipe = MaterialRecipe("panel/spruce", (64, 64), seed=7)
        raw = generate_maps(recipe, maps=("color", "displacement"))
        color = raw["color"].numpy()
        height = raw["displacement"].numpy()[..., 0]
        self.assertEqual(color.shape, (64, 64, 3))
        # Default boards run along U, so joints are horizontal bands in V.
        joint = height[0::8].mean()
        board = height[4::8].mean()
        self.assertLess(joint, board)
        self.assertGreater(float(np.ptp(color[..., 0])), 0.02)
        self.assertGreater(float(color[4::8, :, 0].mean()), float(color[0::8, :, 0].mean()))
        with tempfile.TemporaryDirectory() as cache:
            maps, options = bake_material(recipe, cache_dir=cache)
            self.assertEqual(np.asarray(maps).shape, (3, 64, 64, 4))
            self.assertEqual(options["occlusion_texture"]["index"], 2)
