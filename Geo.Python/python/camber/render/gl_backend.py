"""OpenGL still-image backend wrapping the existing pyglet Viewer."""

from __future__ import annotations

from .camera import RenderCamera
from .scene import RenderScene


class GLBackend:
    """Rasterizer used by ``render_views`` / interactive ``camber.show``.

    Capabilities include lines and points for interactive work; still captures
    can strip those overlays the same way ``render_views`` already does.
    """

    name = "gl"
    capabilities = frozenset({"lines", "points", "interactive", "ortho", "perspective"})

    def __init__(self, *, size=(1600, 1200), checker: bool = False, show_overlays: bool = False):
        self._size = tuple(int(v) for v in size)
        self._checker = bool(checker)
        self._show_overlays = bool(show_overlays)
        self._viewer = None
        self._scene: RenderScene | None = None
        self._packed = None

    def set_scene(self, scene: RenderScene) -> None:
        # GL still captures prefer the original packed buffers for fidelity with
        # the interactive viewer. Callers that only have a RenderScene rebuild a
        # minimal packed dict from the meshes.
        self._scene = scene
        self._packed = _packed_from_scene(scene)
        self._ensure_viewer()
        self._viewer.set_solid(self._packed)
        self._viewer.checker = self._checker
        if not self._show_overlays:
            for part in self._viewer._solid["parts"]:
                for key in ("line", "line_cap", "point"):
                    self._viewer._delete(part.get(key))
                    part[key] = None

    def set_packed(self, packed, *, colors=None) -> None:
        """Load a ``pack_scene`` dict directly (used by ``render_views``)."""
        from ..host import Viewer

        self._packed = packed
        self._ensure_viewer()
        self._viewer.set_solid(packed)
        self._viewer.checker = self._checker
        if not self._show_overlays:
            for part in self._viewer._solid["parts"]:
                for key in ("line", "line_cap", "point"):
                    self._viewer._delete(part.get(key))
                    part[key] = None

    def _ensure_viewer(self) -> None:
        if self._viewer is not None:
            return
        from ..host import Viewer

        self._viewer = Viewer("Camber image capture", visible=False, size=self._size)

    def render(self, camera: RenderCamera, size: tuple[int, int] | None = None):
        if self._viewer is None or self._packed is None:
            raise RuntimeError("GLBackend.set_scene (or set_packed) must be called before render")
        if size is not None and tuple(size) != self._size:
            # Viewer owns a fixed FBO size; recreate when the request changes.
            self.close()
            self._size = tuple(int(v) for v in size)
            self._ensure_viewer()
            self.set_packed(self._packed)
        cam = self._viewer.camera
        cam.ortho = False
        cam.eye = tuple(camera.eye)
        cam.center = tuple(camera.target)
        cam.up = tuple(camera.up)
        cam.fov = camera.fov_rad
        if camera.near is not None:
            cam.near = float(camera.near)
        if camera.far is not None:
            cam.far = float(camera.far)
        return self._viewer.capture_rgba("gl")

    @property
    def viewer(self):
        return self._viewer

    def close(self) -> None:
        if self._viewer is not None:
            self._viewer.close()
            self._viewer = None


def _packed_from_scene(scene: RenderScene) -> dict:
    """Rebuild a minimal packed dict so the GL viewer can draw the meshes."""
    import numpy as np

    mesh_pos, mesh_n, mesh_uv, mesh_color, mesh_idx = [], [], [], [], []
    face_names, vert_names = [], []
    for mesh in scene.meshes:
        material = scene.material(mesh.material)
        base = len(mesh_pos)
        rgb = tuple(float(c) for c in material.rgb)
        for i, p in enumerate(mesh.positions):
            mesh_pos.append(tuple(float(v) for v in p))
            if mesh.normals is not None:
                mesh_n.append(tuple(float(v) for v in mesh.normals[i]))
            else:
                mesh_n.append((0.0, 0.0, 1.0))
            if mesh.uvs is not None:
                mesh_uv.append(tuple(float(v) for v in mesh.uvs[i]))
            else:
                mesh_uv.append((0.0, 0.0))
            mesh_color.append(rgb)
            vert_names.append(mesh.name or mesh.material)
        for tri in mesh.indices:
            mesh_idx.append((int(tri[0]) + base, int(tri[1]) + base, int(tri[2]) + base))
            face_names.append(mesh.name or mesh.material)
    lo = hi = None
    if scene.bounds is not None:
        lo, hi = scene.bounds
    elif mesh_pos:
        arr = np.asarray(mesh_pos, dtype=np.float32)
        lo, hi = arr.min(axis=0), arr.max(axis=0)
    return {
        "mesh_pos": mesh_pos,
        "mesh_n": mesh_n,
        "mesh_uv": mesh_uv,
        "mesh_color": mesh_color,
        "mesh_idx": mesh_idx,
        "face_names": face_names,
        "vert_names": vert_names,
        "line_start": [],
        "line_end": [],
        "line_next": [],
        "line_idx": [],
        "line_names": [],
        "line_cap_pos": [],
        "line_cap_corner": [],
        "line_cap_names": [],
        "point_pos": [],
        "point_corner": [],
        "point_names": [],
        "catalog": [],
        "bounds": (lo, hi),
        "parts": None,
    }
