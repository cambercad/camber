"""CPU unit tests for the render-backend abstraction (no GPU required)."""

import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

import numpy as np

from camber.display import DisplayScene
from camber.glview import pack_scene
from camber.render import (
    RenderCamera,
    RenderMaterial,
    get_backend,
    list_backends,
    scene_from_packed,
)
from camber.render.camera import from_gl_camera, from_shot
from camber.render.scene import camera_to_y_up, srgb_to_linear, z_up_mm_to_y_up_m


def _triangle_packed(name="wood_light__board"):
    scene = DisplayScene()
    scene.patches = [
        {
            "name": name,
            "color_name": name,
            "vertices": [(0.0, 0.0, 0.0), (1000.0, 0.0, 0.0), (0.0, 1000.0, 0.0)],
            "normals": [(0.0, 0.0, 1.0)] * 3,
            "uvs": [(0.0, 0.0), (1.0, 0.0), (0.0, 1.0)],
            "faces": [(0, 1, 2)],
        }
    ]
    return pack_scene(scene, colors={name: (0.8, 0.5, 0.2)})


class RenderSceneTests(unittest.TestCase):
    def test_scene_groups_by_material_prefix(self):
        packed = _triangle_packed("plaster__wall")
        materials = {
            "plaster": RenderMaterial(name="plaster", rgb=(0.9, 0.9, 0.85), roughness=0.8),
            "glass": RenderMaterial(name="glass", rgb=(0.8, 0.9, 1.0), transmission=0.9, ior=1.5),
        }
        scene = scene_from_packed(packed, materials=materials)
        self.assertEqual(["plaster"], [m.material for m in scene.meshes])
        self.assertAlmostEqual(scene.materials["plaster"].roughness, 0.8)
        self.assertEqual(scene.meshes[0].positions.shape, (3, 3))

    def test_skip_transmission_drops_glass(self):
        packed = _triangle_packed("glass__pane")
        materials = {"glass": RenderMaterial(name="glass", rgb=(1, 1, 1), transmission=1.0)}
        with self.assertRaises(ValueError):
            scene_from_packed(packed, materials=materials, skip_transmission=True)

    def test_coordinate_conversion_z_up_to_y_up(self):
        pts = np.array([[1000.0, 2000.0, 3000.0]], dtype=np.float32)
        out = z_up_mm_to_y_up_m(pts, scale=0.001)
        np.testing.assert_allclose(out[0], [1.0, 3.0, -2.0], atol=1e-6)
        eye, target, up = camera_to_y_up((0, 0, 1000), (0, 1000, 1000), (0, 0, 1), scale=0.001)
        np.testing.assert_allclose(eye, (0.0, 1.0, 0.0), atol=1e-6)
        np.testing.assert_allclose(target, (0.0, 1.0, -1.0), atol=1e-6)
        np.testing.assert_allclose(up, (0.0, 1.0, 0.0), atol=1e-6)

    def test_srgb_to_linear_endpoints(self):
        np.testing.assert_allclose(srgb_to_linear([0.0, 1.0]), [0.0, 1.0], atol=1e-5)


class CameraTests(unittest.TestCase):
    def test_from_shot_degrees(self):
        cam = from_shot({"eye": (0, -10, 5), "target": (0, 0, 0), "fov": 60, "up": (0, 0, 1)})
        self.assertEqual(cam.fov_deg, 60)
        self.assertEqual(cam.up, (0.0, 0.0, 1.0))

    def test_gl_ortho_rejected_for_perspective_capture(self):
        from camber.glview import Camera

        camera = Camera()
        camera.ortho = True
        with self.assertRaises(ValueError):
            from_gl_camera(camera, require_perspective=True)
        camera.ortho = False
        camera.fov = 0.8  # radians
        out = from_gl_camera(camera, require_perspective=True)
        self.assertAlmostEqual(out.fov_deg, np.degrees(0.8), places=5)


class BackendFactoryTests(unittest.TestCase):
    def test_list_and_gl_backend(self):
        self.assertEqual(list_backends(), ["gl", "auto"])
        backend = get_backend("gl", size=(128, 128))
        self.assertEqual(backend.name, "gl")
        backend.close()

    def test_unknown_backend(self):
        for name in ("raymarch", "pathtrace", "pt"):
            with self.subTest(name=name), self.assertRaises(ValueError):
                get_backend(name)

    def test_auto_uses_gl(self):
        backend = get_backend("auto", size=(64, 64))
        self.assertEqual(backend.name, "gl")
        backend.close()


if __name__ == "__main__":
    unittest.main()
