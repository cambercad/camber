"""Render backend protocol and factory."""

from __future__ import annotations

from typing import Protocol, runtime_checkable

from .camera import RenderCamera
from .scene import RenderScene


@runtime_checkable
class RenderBackend(Protocol):
    """Minimal surface every still-image backend implements."""

    name: str
    capabilities: frozenset[str]

    def set_scene(self, scene: RenderScene) -> None: ...

    def render(self, camera: RenderCamera, size: tuple[int, int]) -> "object":
        """Return an RGBA uint8 array shaped (H, W, 4)."""
        ...

    def close(self) -> None: ...


def list_backends() -> list[str]:
    """Return accepted names; optional backends may require extra dependencies."""
    return ["gl", "auto", "pathtrace"]


def get_backend(name: str = "gl", **kwargs) -> RenderBackend:
    """Construct a still renderer. ``auto`` remains an alias for ``gl``.

    OpenGL accepts ``checker`` and ``show_overlays``. ``pathtrace`` accepts
    ``samples``, ``max_bounces``, ``denoiser``, and ``dlss_quality``; install
    ``cambercad[pathtracing]``.
    Both accept ``size=(width, height)``. Close the renderer after use.
    """
    key = (name or "gl").lower().strip()
    if key not in list_backends():
        raise ValueError(f"unknown render backend {name!r}; choose from {list_backends()}")

    if key == "pathtrace":
        from .optix_backend import OptixBackend

        return OptixBackend(**kwargs)

    from .gl_backend import GLBackend

    return GLBackend(**kwargs)
