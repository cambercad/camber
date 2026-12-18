"""Perspective stills using the optional OpenGL viewer."""

from __future__ import annotations

from pathlib import Path

from .backend import get_backend
from .camera import RenderCamera, from_shot
from .scene import scene_from_obj


def render_image(
    obj,
    path,
    camera,
    *,
    backend="gl",
    size=(1280, 720),
    colors=None,
    materials=None,
    skip_transmission=False,
    environment=None,
):
    """Render a perspective PNG from a camera or shot mapping and return its path.

    Requires ``cambercad[view]``. Pass a ``camber.render.RenderCamera``, a ``glview.Camera``, or a
    mapping with ``eye``, ``target``, and optional ``fov`` (degrees) and ``up``.
    ``size`` is (width, height) in pixels. Use a ``.png`` output path.
    """
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    scene = scene_from_obj(obj, colors=colors, materials=materials, skip_transmission=skip_transmission)
    if environment is not None:
        scene.environment = environment
    cam = _coerce_camera(camera)
    impl = get_backend(backend, size=size)
    try:
        impl.set_scene(scene)
        pixels = impl.render(cam, size=size)
        _save_rgba(path, pixels)
        return path
    finally:
        impl.close()


def render_cameras(
    obj,
    path,
    shots,
    *,
    backend="gl",
    size=(1400, 933),
    colors=None,
    materials=None,
    skip_transmission=False,
    environment=None,
    far=None,
):
    """Render named perspective shots to ``<stem>_<label>.png``.

    ``shots`` maps labels to the camera dictionaries accepted by
    :func:`render_image`. Returns the first written path, or ``None`` if empty.
    """
    path = Path(path)
    scene = scene_from_obj(obj, colors=colors, materials=materials, skip_transmission=skip_transmission)
    if environment is not None:
        scene.environment = environment
    impl = get_backend(backend, size=size)
    written = []
    try:
        impl.set_scene(scene)
        for label, shot in shots.items():
            cam = from_shot(shot)
            if far is not None and cam.far is None:
                cam.far = float(far)
            pixels = impl.render(cam, size=size)
            out = path.with_name(f"{path.stem}_{label}.png")
            out.parent.mkdir(parents=True, exist_ok=True)
            _save_rgba(out, pixels)
            written.append(out)
    finally:
        impl.close()
    return written[0] if written else None


def _coerce_camera(camera) -> RenderCamera:
    if isinstance(camera, RenderCamera):
        return camera
    if isinstance(camera, dict):
        return from_shot(camera)
    from .camera import from_gl_camera

    return from_gl_camera(camera, require_perspective=True)


def _save_rgba(path: Path, pixels) -> None:
    import numpy as np
    from pyglet.image import ImageData

    arr = np.asarray(pixels)
    if arr.dtype != np.uint8:
        arr = np.clip(arr, 0, 255).astype(np.uint8)
    if arr.ndim != 3 or arr.shape[-1] not in (3, 4):
        raise ValueError("render_image expects an HxWx3 or HxWx4 image")
    height, width, channels = arr.shape
    mode = "RGBA" if channels == 4 else "RGB"
    image = ImageData(width, height, mode, arr.tobytes(), pitch=-width * channels)
    with path.open("wb") as target:
        image.save(str(path), file=target)
