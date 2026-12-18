"""Camera helpers shared by render backends."""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass
class RenderCamera:
    """Perspective camera in model coordinates, with vertical FOV in degrees."""

    eye: tuple[float, float, float]
    target: tuple[float, float, float]
    up: tuple[float, float, float] = (0.0, 0.0, 1.0)
    fov_deg: float = 45.0
    near: float | None = None
    far: float | None = None

    @property
    def fov_rad(self) -> float:
        """Vertical field of view converted to radians."""
        return math.radians(self.fov_deg)


def from_gl_camera(camera, *, require_perspective: bool = True) -> RenderCamera:
    """Convert a ``glview.Camera`` into a :class:`RenderCamera`.

    Orthographic cameras raise ``ValueError`` when ``require_perspective`` is true.
    """
    if require_perspective and getattr(camera, "ortho", False):
        raise ValueError("perspective capture requires a perspective camera (ortho=False)")
    fov = float(getattr(camera, "fov", math.radians(45.0)))
    # glview stores fov in radians.
    if fov <= math.pi:
        fov_deg = math.degrees(fov)
    else:
        fov_deg = fov
    return RenderCamera(
        eye=tuple(float(v) for v in camera.eye),
        target=tuple(float(v) for v in camera.center),
        up=tuple(float(v) for v in camera.up),
        fov_deg=fov_deg,
        near=float(camera.near) if getattr(camera, "near", None) is not None else None,
        far=float(camera.far) if getattr(camera, "far", None) is not None else None,
    )


def from_shot(shot: dict) -> RenderCamera:
    """Architecture preview shot: eye/target/fov in degrees, optional up."""
    return RenderCamera(
        eye=tuple(float(v) for v in shot["eye"]),
        target=tuple(float(v) for v in shot["target"]),
        up=tuple(float(v) for v in shot.get("up", (0.0, 0.0, 1.0))),
        fov_deg=float(shot.get("fov", 60.0)),
        near=float(shot["near"]) if "near" in shot else None,
        far=float(shot["far"]) if "far" in shot else None,
    )
