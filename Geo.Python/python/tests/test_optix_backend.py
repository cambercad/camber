import os
from pathlib import Path
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, call, patch

import numpy as np

from camber.display import DisplayScene
from camber.render import RenderCamera, RenderMaterial, RenderSphereLight, get_backend, render_cameras, render_image, scene_from_obj
from camber.render.optix_backend import _camber_viewer_type


CAMERA = RenderCamera((0, -2500, 0), (0, 0, 0), fov_deg=50)
MATERIALS = {
    "red": RenderMaterial("red", (0.5, 0.0, 0.0), emissive=(1, 0, 0)),
    "blue": RenderMaterial("blue", (0.0, 0.0, 0.5), transmission=0.25, emissive=(0, 0, 1)),
}


def _panels():
    scene = DisplayScene()
    scene.patches = [
        {
            "name": name, "color_name": name,
            "vertices": [(-600, 0, z), (600, 0, z), (600, 0, z + 600), (-600, 0, z + 600)],
            "normals": [(0, -1, 0)] * 4,
            "faces": [(0, 1, 2), (0, 2, 3)],
        }
        for name, z in (("red", 150), ("blue", -750))
    ]
    return scene


class OptixBackendTests(unittest.TestCase):
    def test_import_and_backend_selection_do_not_import_optix(self):
        subprocess.run(
            [sys.executable, "-c",
             "import sys; from camber.render import get_backend; "
             "get_backend('auto').close(); get_backend('pathtrace').close(); "
             "assert not {'warp', 'warp_optix', 'pyglet', 'PIL'}.intersection(sys.modules)"],
            check=True,
        )

    def test_missing_dependency_explains_the_extra(self):
        with patch.dict(sys.modules, {"warp_optix.pathtracing": None}):
            backend = get_backend("pathtrace")
            backend.set_scene(scene_from_obj(_panels()))
            with self.assertRaisesRegex(RuntimeError, r"cambercad\[pathtracing\]"):
                backend.render(CAMERA)
            backend.close()

    @patch("camber.render.optix_backend._load_path_tracer")
    def test_explicit_dlss_and_quality_reach_warp_optix(self, load):
        factory = load.return_value
        factory.return_value.get_frame_uint8.return_value = np.zeros((2, 2, 4), dtype=np.uint8)
        backend = get_backend("pathtrace", size=(2, 2), denoiser="dlss", dlss_quality="dlaa")
        try:
            backend.set_scene(scene_from_obj(_panels()))
            backend.render(CAMERA)
            self.assertEqual(factory.call_args.kwargs["denoiser"], "dlss")
            self.assertEqual(factory.call_args.kwargs["dlss_quality"], "dlaa")
            self.assertNotIn("restir_gi", factory.call_args.kwargs)
            self.assertNotIn("converge_after", factory.call_args.kwargs)
        finally:
            backend.close()

    def test_convergence_delay_must_be_nonnegative_and_finite(self):
        for delay in (-0.5, float("inf"), float("nan")):
            with self.subTest(delay=delay):
                with self.assertRaisesRegex(ValueError, "converge_after"):
                    get_backend("pathtrace", converge_after=delay)

    @patch("camber.render.optix_backend._load_path_tracer")
    def test_live_viewer_reuses_the_uploaded_scene(self, load):
        create_viewer = Mock()
        class Viewer:
            def __new__(cls, **kwargs):
                return create_viewer(**kwargs)

        viewer = create_viewer.return_value
        tracer = load.return_value.return_value
        tracer.active_denoiser = "dlss"
        tracer.dlss_quality = "balanced"
        backend = get_backend(
            "pathtrace", size=(640, 480), denoiser="dlss",
            restir_gi=True, converge_after=0.0,
            auto_exposure_settings={"target_luminance": 0.31, "brighten_speed": 4.0},
        )
        backend.set_scene(scene_from_obj(_panels()))
        with patch.dict(sys.modules, {"warp_optix.pathtracing": SimpleNamespace(Viewer=Viewer)}):
            backend.run_viewer(CAMERA, max_frames=2, auto_exposure=True)
        backend.close()
        self.assertIs(create_viewer.call_args.kwargs["api"], tracer)
        self.assertIs(load.return_value.call_args.kwargs["restir_gi"], True)
        self.assertEqual(load.return_value.call_args.kwargs["converge_after"], 0.0)
        viewer.configure_auto_exposure.assert_called_once_with(True, target_luminance=0.31, brighten_speed=4.0)
        tracer.build_scene.assert_called_once()
        eye, target = viewer.set_camera_look_at.call_args.args
        np.testing.assert_allclose(eye, (0, 0, 2.5))
        np.testing.assert_allclose(target, (0, 0, 0))
        self.assertEqual(viewer.render.call_count, 2)
        viewer.close.assert_called_once()
        tracer.close.assert_not_called()  # The real viewer owns and closes it.

    def test_live_mouse_reverses_horizontal_drag_only(self):
        class Viewer:
            on_mouse_drag = Mock()

        viewer = _camber_viewer_type(Viewer)()
        viewer.on_mouse_drag(20, 40, 4, -7, 1, 0)
        Viewer.on_mouse_drag.assert_called_once_with(20, 40, -4, -7, 1, 0)

    @patch("camber.render.optix_backend._load_path_tracer")
    def test_scene_upload_once_camera_reset_and_resize(self, load):
        factory = load.return_value
        tracer = factory.return_value
        tracer.get_frame_uint8.return_value = np.arange(16, dtype=np.uint8).reshape((2, 2, 4))
        backend = get_backend("pathtrace", size=(2, 2), samples=7)
        scene = scene_from_obj(_panels(), materials=MATERIALS)
        scene.lights.append(RenderSphereLight((1000, 2000, 3000), 250, intensity=6))
        backend.set_scene(scene)
        frame = backend.render(CAMERA)
        np.testing.assert_array_equal(frame[:, 0, 0], [8, 0])
        backend.render(CAMERA, size=(3, 5))
        self.assertEqual(factory.call_args.kwargs["samples_per_frame"], 7)
        tracer.build_scene.assert_called_once()
        tracer.resize.assert_called_once_with(3, 5)
        self.assertEqual(tracer.reset_temporal_history.call_count, 2)
        tracer.configure_auto_exposure.assert_not_called()
        self.assertEqual(tracer.create_instance.call_count, 2)
        tracer.scene.add_light_sphere.assert_called_once()
        light_position, light_radius, color, intensity = tracer.scene.add_light_sphere.call_args.args
        np.testing.assert_allclose(light_position, (1, 3, -2))
        self.assertEqual((light_radius, color, intensity), (0.25, (1, 1, 1), 6))
        blue = tracer.scene.materials.add_gltf_material.call_args.kwargs
        self.assertEqual(blue["transmission"], 0.25)
        self.assertAlmostEqual(blue["base_color"][2], 0.214041, places=5)
        eye, target = tracer.set_camera_look_at.call_args.args
        np.testing.assert_allclose(eye, (0, 0, 2.5))
        np.testing.assert_allclose(target, (0, 0, 0))
        backend.close()
        backend.close()
        tracer.close.assert_called_once()

    @patch("camber.render.optix_backend._load_path_tracer")
    def test_still_auto_exposure_restarts_the_meter_for_each_camera(self, load):
        tracer = load.return_value.return_value
        tracer.get_frame_uint8.return_value = np.zeros((2, 2, 4), dtype=np.uint8)
        backend = get_backend("pathtrace", size=(2, 2), auto_exposure=True,
                              auto_exposure_settings={"target_luminance": 0.31})
        self.addCleanup(backend.close)
        backend.set_scene(scene_from_obj(_panels()))
        backend.render(CAMERA)
        backend.render(RenderCamera((250, -2500, 0), CAMERA.target, fov_deg=50))
        meter_and_render = [
            event for event in tracer.method_calls
            if event[0] in ("configure_auto_exposure", "render_frame")
        ]
        self.assertEqual(meter_and_render, [
            call.configure_auto_exposure(False),
            call.configure_auto_exposure(True, target_luminance=0.31),
            call.render_frame(),
        ] * 2)

    @patch("camber.render.optix_backend._load_path_tracer")
    def test_initialization_failure_releases_renderer(self, load):
        tracer = Mock()
        tracer.initialize.side_effect = RuntimeError("no CUDA device")
        load.return_value.return_value = tracer
        backend = get_backend("pathtrace")
        backend.set_scene(scene_from_obj(_panels()))
        with self.assertRaisesRegex(RuntimeError, "no CUDA device"):
            backend.render(CAMERA)
        tracer.close.assert_called_once()


@unittest.skipUnless(os.environ.get("CAMBER_TEST_OPTIX") == "1", "requires CUDA and Warp-OptiX")
class OptixGpuTests(unittest.TestCase):
    def test_headless_png_has_correct_colors_and_orientation(self):
        from PIL import Image

        with tempfile.TemporaryDirectory() as output:
            path = Path(output) / "panels.png"
            options = dict(backend="pathtrace", size=(96, 64), samples=8,
                           denoiser="none", materials=MATERIALS)
            self.assertEqual(render_image(_panels(), path, CAMERA, **options), path)
            with Image.open(path) as image:
                pixels = np.asarray(image)
            self.assertEqual(pixels.shape, (64, 96, 4))
            top = pixels[19:24, 45:51, :3].mean(axis=(0, 1))
            bottom = pixels[41:46, 45:51, :3].mean(axis=(0, 1))
            self.assertGreater(top[0], top[2] + 30)
            self.assertGreater(bottom[2], bottom[0] + 30)

            shots = {"first": dict(eye=CAMERA.eye, target=CAMERA.target, fov=50),
                     "second": dict(eye=(250, -2500, 0), target=CAMERA.target, fov=50)}
            self.assertEqual(render_cameras(_panels(), path, shots, **options),
                             path.with_stem("panels_first"))
            self.assertTrue(path.with_stem("panels_second").is_file())
