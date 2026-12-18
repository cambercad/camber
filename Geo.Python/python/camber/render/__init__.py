"""OpenGL image capture and render scene helpers.

The public ``render_views`` entry point keeps the same GL contact-sheet
behaviour as before. Use :func:`render_image` for a perspective still.
"""

from .views import VIEWS, render_views
from .backend import get_backend, list_backends
from .image import render_image, render_cameras
from .camera import RenderCamera
from .scene import RenderEnvironment, RenderMaterial, RenderMesh, RenderScene, scene_from_obj, scene_from_packed

__all__ = [
    "VIEWS",
    "render_views",
    "render_image",
    "render_cameras",
    "get_backend",
    "list_backends",
    "RenderCamera",
    "RenderEnvironment",
    "RenderMaterial",
    "RenderMesh",
    "RenderScene",
    "scene_from_obj",
    "scene_from_packed",
]
