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
    """Return accepted backend names, including the ``auto`` alias."""
    return ["gl", "auto"]


def get_backend(name: str = "gl", **kwargs) -> RenderBackend:
    """Construct the OpenGL still renderer (``auto`` is an alias for ``gl``).

    Options are ``size=(width, height)`` in pixels, ``checker``, and
    ``show_overlays``. Close the returned renderer after use.
    """
    key = (name or "gl").lower().strip()
    if key not in list_backends():
        raise ValueError(f"unknown render backend {name!r}; choose from {list_backends()}")

    from .gl_backend import GLBackend

    return GLBackend(**kwargs)
