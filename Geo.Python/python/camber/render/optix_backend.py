"""Optional, headless OptiX still renderer for Camber triangle scenes."""

from __future__ import annotations

from .scene import srgb_to_linear, z_up_mm_to_y_up_m


_INSTALL = (
    'The OptiX renderer requires Python 3.12+, a supported NVIDIA GPU and driver, '
    'and `pip install "cambercad[pathtracing]"`.'
)


def _load_path_tracer():
    try:
        from warp_optix.pathtracing import PathTracer
    except (ImportError, OSError) as exc:
        raise RuntimeError(_INSTALL) from exc
    return PathTracer


def _positive_integer(value, name):
    if isinstance(value, bool) or int(value) != value or value < 1:
        raise ValueError(f"{name} must be a positive integer")
    return int(value)


def _size_pair(size):
    width, height = size
    return _positive_integer(width, "width"), _positive_integer(height, "height")


def _to_optix(values, up_axis, scale=1.0):
    import numpy as np

    points = np.asarray(values, dtype=np.float32)
    if up_axis == "z":
        return z_up_mm_to_y_up_m(points, scale=scale)
    if up_axis == "y":
        return points * scale
    if up_axis == "x":
        return np.stack((-points[..., 1], points[..., 0], points[..., 2]), axis=-1) * scale
    raise ValueError("render scene up_axis must be 'x', 'y', or 'z'")


def _camber_viewer_type(base):
    class CamberViewer(base):
        def on_mouse_drag(self, x, y, dx, dy, buttons, modifiers):
            # In Warp-OptiX 0.4's Y-up camera, positive yaw turns to screen right.
            # Its drag handler subtracts dx. Reverse dx only; preserve pitch and picking.
            return super().on_mouse_drag(x, y, -dx, dy, buttons, modifiers)

    return CamberViewer


def _material_options(material, textures):
    kwargs = dict(
        base_color=(*map(float, srgb_to_linear(material.rgb)), 1.0),
        roughness=material.roughness, metallic=material.metallic,
        ior=material.ior, transmission=material.transmission,
        emissive_factor=material.emissive,
        u_subdiv=material.checker_tiles[0], v_subdiv=material.checker_tiles[1],
        base_color_scale=material.checker_scale,
    )
    if material.recipe is not None:
        from .procedural import bake_material

        maps, options = bake_material(material.recipe)
        offset = len(textures)
        textures.extend(maps)
        # glTF multiplies maps by scalar factors; use unity unless the baker
        # supplies its own factor (e.g. to recover dark base-color precision).
        kwargs.update(base_color=(1.0, 1.0, 1.0, 1.0), roughness=1.0, metallic=1.0)
        kwargs.update({
            name: dict(value, index=value["index"] + offset) if name.endswith("_texture") else value
            for name, value in options.items()
        })
        tint = material.texture_tint
        if tint != (1.0, 1.0, 1.0):
            from math import isfinite

            if len(tint) != 3 or any(not isfinite(c) or c < 0 for c in tint):
                raise ValueError("texture_tint must be three finite nonnegative linear RGB gains")
            r, g, b, a = kwargs["base_color"]
            kwargs["base_color"] = (r * tint[0], g * tint[1], b * tint[2], a)
    if material.emissive_image is not None:
        import numpy as np

        image = np.asarray(material.emissive_image)
        if image.ndim != 3 or image.shape[2] not in (3, 4) or not image.size or image.dtype != np.uint8:
            raise ValueError(f"{material.name}: emissive_image must be a nonempty HxWx3 or HxWx4 sRGB uint8 image")
        # Images are supplied top-down; the OptiX texture convention uses V up.
        linear = np.empty((*image.shape[:2], 4), dtype=np.uint8)
        linear[..., :3] = np.rint(255 * srgb_to_linear(image[::-1, :, :3] / 255.0)).astype(np.uint8)
        linear[..., 3] = 255
        kwargs["emissive_texture"] = {"index": len(textures)}
        textures.append(linear)
    return kwargs


class OptixBackend:
    """OptiX stills and live views with optional exposure metering.

    ``auto_exposure_settings`` forwards keyword options to Warp-OptiX when
    automatic exposure is enabled for a still or live view.
    """

    name = "pathtrace"
    capabilities = frozenset({"perspective", "headless", "pbr", "transmission", "hdr"})

    def __init__(self, *, size=(1280, 720), samples=32, max_bounces=6, denoiser="auto",
                 dlss_quality="balanced", auto_exposure=False, restir_gi=False,
                 converge_after=None, auto_exposure_settings=None):
        self._size = _size_pair(size)
        self._samples = _positive_integer(samples, "samples")
        self._max_bounces = _positive_integer(max_bounces, "max_bounces")
        if denoiser not in ("auto", "none", "optix", "dlss"):
            raise ValueError("denoiser must be 'auto', 'none', 'optix', or 'dlss'")
        self._denoiser = denoiser
        self._dlss_quality = dlss_quality
        self._auto_exposure = auto_exposure
        self._auto_exposure_settings = dict(auto_exposure_settings or {})
        self._tracer_options = {}
        if restir_gi:
            self._tracer_options["restir_gi"] = True
        if converge_after is not None:
            from math import isfinite

            if not isfinite(converge_after) or converge_after < 0:
                raise ValueError("converge_after must be a finite, nonnegative delay in seconds")
            self._tracer_options["converge_after"] = converge_after
        self._scene = None
        self._tracer = None

    def set_scene(self, scene):
        import math

        if not any(len(mesh.indices) for mesh in scene.meshes):
            raise ValueError("path tracing requires nonempty triangle geometry")
        if not math.isfinite(scene.unit_scale) or scene.unit_scale <= 0:
            raise ValueError("render scene unit_scale must be finite and positive")
        if scene.up_axis not in ("x", "y", "z"):
            raise ValueError("render scene up_axis must be 'x', 'y', or 'z'")
        self.close()
        self._scene = scene

    def _build(self, size):
        scene = self._scene
        tracer = _load_path_tracer()(
            width=size[0], height=size[1], samples_per_frame=self._samples,
            max_bounces=self._max_bounces, denoiser=self._denoiser, dlss_quality=self._dlss_quality,
            enable_cuda_graphs=False, backface_culling=False,
            enable_texture_mipmaps=any(material.recipe is not None or material.emissive_image is not None
                                       for material in scene.materials.values()),
            **self._tracer_options,
        )
        try:
            try:
                tracer.initialize()
            except Exception as exc:
                raise RuntimeError(f"Could not initialize OptiX. {_INSTALL} {exc}") from exc
            material_ids = {}
            textures = []
            for mesh in scene.meshes:
                if not len(mesh.indices):
                    continue
                if mesh.material not in material_ids:
                    mat = scene.material(mesh.material)
                    material_ids[mesh.material] = tracer.scene.materials.add_gltf_material(
                        **_material_options(mat, textures))
                mesh_id = tracer.create_mesh(
                    _to_optix(mesh.positions, scene.up_axis, scene.unit_scale),
                    mesh.indices,
                    normals=None if mesh.normals is None else _to_optix(mesh.normals, scene.up_axis),
                    uvs=mesh.uvs, material_id=material_ids[mesh.material],
                )
                tracer.create_instance(mesh_id)
            if textures:
                # The baker emits linear RGBA8; no second sRGB decode.
                tracer.scene.set_gltf_textures(textures)
            for light in scene.lights:
                tracer.scene.add_light_sphere(
                    _to_optix(light.position, scene.up_axis, scene.unit_scale),
                    light.radius * scene.unit_scale, light.color, light.intensity,
                )
            env = scene.environment
            if env.hdr_path is not None:
                tracer.set_environment_hdr(str(env.hdr_path), scaling=env.hdr_scaling)
            else:
                tracer.set_sky_parameters(
                    _to_optix(env.sun_direction, scene.up_axis),
                    multiplier=env.multiplier, haze=env.haze,
                    saturation=env.saturation, grayscale=env.grayscale, ground_color=env.ground_color,
                    sun_disk_intensity=env.sun_disk_intensity, sun_glow_intensity=env.sun_glow_intensity,
                    horizon_blur=env.horizon_blur, red_blue_shift=env.red_blue_shift,
                )
            tracer.tonemap_exposure = env.exposure
            tracer.tonemap_contrast = env.contrast
            tracer.tonemap_saturation = env.saturation_tonemap
            tracer.build_scene()
        except BaseException:
            tracer.close()
            raise
        self._tracer = tracer
        self._size = size

    def render(self, camera, size=None):
        if self._scene is None:
            raise RuntimeError("OptixBackend.set_scene must be called before render")
        size = self._size if size is None else _size_pair(size)
        if self._tracer is None:
            self._build(size)
        elif size != self._size:
            self._tracer.resize(*size)
            self._size = size
        scene = self._scene
        # Warp-OptiX takes a vertical FOV in degrees and owns its clip planes.
        self._tracer.set_camera_look_at(
            _to_optix(camera.eye, scene.up_axis, scene.unit_scale),
            _to_optix(camera.target, scene.up_axis, scene.unit_scale),
            up=_to_optix(camera.up, scene.up_axis), fov=camera.fov_deg,
        )
        self._tracer.reset_temporal_history()
        if self._auto_exposure:
            # Enabling the meter resets its adaptation for the current camera.
            self._tracer.configure_auto_exposure(False)
            self._tracer.configure_auto_exposure(True, **self._auto_exposure_settings)
        self._tracer.render_frame()
        # Warp-OptiX 0.4 returns bottom-up rows (the viewer also flips its screenshots).
        return self._tracer.get_frame_uint8()[::-1].copy()

    def run_viewer(self, camera, *, title="Camber · OptiX", max_frames=None, auto_exposure=False):
        """Display this scene interactively using Warp-OptiX's optional pyglet UI."""
        from warp_optix.pathtracing import Viewer

        if self._scene is None:
            raise RuntimeError("OptixBackend.set_scene must be called before run_viewer")
        if self._tracer is None:
            self._build(self._size)
        scene, tracer = self._scene, self._tracer
        viewer = _camber_viewer_type(Viewer)(
            width=self._size[0], height=self._size[1], title=title, api=tracer,
            enable_imgui=False, enable_picking=False,
        )
        try:
            if auto_exposure:
                viewer.configure_auto_exposure(True, **self._auto_exposure_settings)
                print(f"OptiX auto exposure: {viewer.auto_exposure_enabled}", flush=True)
            viewer.set_camera_look_at(
                _to_optix(camera.eye, scene.up_axis, scene.unit_scale),
                _to_optix(camera.target, scene.up_axis, scene.unit_scale), fov=camera.fov_deg,
            )
            print(f"OptiX live · denoiser: {tracer.active_denoiser}"
                  + (f" ({tracer.dlss_quality})" if tracer.active_denoiser == "dlss" else ""), flush=True)
            if max_frames is None:
                viewer.run()
            else:
                for _ in range(max_frames):
                    if not viewer.is_running():
                        break
                    viewer.render()
        finally:
            try:
                viewer.close()
            finally:
                self._tracer = None

    def close(self):
        tracer, self._tracer = self._tracer, None
        self._scene = None
        if tracer is not None:
            tracer.close()
