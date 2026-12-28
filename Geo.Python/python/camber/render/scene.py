"""Triangle scene for still rendering.

Lines and points are intentionally omitted. Coordinates stay in the model units of the packed scene
(millimetres, Z-up for architecture models) until a backend converts them.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import TYPE_CHECKING, Iterable, Mapping, Sequence

from .procedural import MaterialRecipe

if TYPE_CHECKING:
    import numpy as np


@dataclass(frozen=True)
class RenderMaterial:
    """Named sRGB color and optional physical material metadata.

    RGB channels are in [0, 1]. The built-in OpenGL backend uses ``rgb`` for
    color; it does not simulate material transmission or refraction.
    For OptiX, ``emissive_image`` accepts a top-down sRGB uint8 RGB(A) array
    whose colors are multiplied by ``emissive`` on a mesh with UVs.
    """

    name: str
    rgb: tuple[float, float, float] = (0.7, 0.7, 0.7)
    roughness: float = 0.7
    metallic: float = 0.0
    transmission: float = 0.0
    ior: float = 1.45
    emissive: tuple[float, float, float] = (0.0, 0.0, 0.0)
    note: str = ""
    checker_tiles: tuple[float, float] = (0.0, 0.0)  # OptiX tile count per unit of UV
    checker_scale: float = 0.75  # Linear-light multiplier for alternating tiles
    recipe: MaterialRecipe | None = None  # Optional textured material for OptiX
    texture_tint: tuple[float, float, float] = (1.0, 1.0, 1.0)  # Linear RGB gain on baked albedo
    emissive_image: np.ndarray | None = field(default=None, repr=False, compare=False)


@dataclass
class RenderMesh:
    """One material's mesh: (N, 3) positions and (M, 3) triangle indices."""

    positions: np.ndarray  # float32 (N, 3)
    indices: np.ndarray  # uint32 (M, 3)
    normals: np.ndarray | None = None  # float32 (N, 3)
    uvs: np.ndarray | None = None  # float32 (N, 2)
    material: str = "default"
    name: str = ""


@dataclass
class RenderEnvironment:
    """Lighting metadata for custom backends; built-in OpenGL ignores it."""

    sun_direction: tuple[float, float, float] = (-0.55, 0.30, 0.78)  # Z-up world
    multiplier: float = 1.0
    haze: float = 0.15
    saturation: float = 0.9
    grayscale: float = 0.5
    sun_disk_intensity: float = 2.0
    sun_glow_intensity: float = 1.2
    exposure: float = 1.35
    contrast: float = 1.05
    saturation_tonemap: float = 1.05

    hdr_path: str | None = None
    hdr_scaling: float = 1.0
    ground_color: tuple[float, float, float] = (0.4, 0.4, 0.4)
    horizon_blur: float = 1.0
    red_blue_shift: float = 0.0


@dataclass
class RenderSphereLight:
    """Analytic area light; position and radius use the scene's model units."""

    position: tuple[float, float, float]
    radius: float
    color: tuple[float, float, float] = (1.0, 1.0, 1.0)  # Linear RGB
    intensity: float = 1.0


@dataclass
class RenderScene:
    """Triangle meshes, named materials and optional bounds in model coordinates."""

    meshes: list[RenderMesh] = field(default_factory=list)
    materials: dict[str, RenderMaterial] = field(default_factory=dict)
    bounds: tuple[np.ndarray, np.ndarray] | None = None
    environment: RenderEnvironment = field(default_factory=RenderEnvironment)
    unit_scale: float = 0.001  # millimetres -> metres by default
    up_axis: str = "z"
    lights: list[RenderSphereLight] = field(default_factory=list)

    def material(self, name: str) -> RenderMaterial:
        """Return the named material, or a neutral material if it is absent."""
        return self.materials.get(name) or RenderMaterial(name=name)


def _as_float32(array, shape_tail: int) -> np.ndarray:
    import numpy as np

    out = np.asarray(array, dtype=np.float32)
    if out.size == 0:
        return np.zeros((0, shape_tail), dtype=np.float32)
    return out.reshape(-1, shape_tail)


def _material_name_from_solid(name: str | None) -> str:
    """``wood_light__beam`` -> ``wood_light``; bare names stay as-is."""
    if not name:
        return "default"
    leaf = name.split("/")[-1].split("[")[0]
    if "__" in leaf:
        return leaf.split("__", 1)[0]
    return leaf


def _field(src, key, default):
    if isinstance(src, Mapping):
        return src.get(key, default)
    return getattr(src, key, default)


def _material_from_mapping(name: str, materials: Mapping | None, rgb) -> RenderMaterial:
    src = None
    if materials:
        src = materials.get(name)
    if src is None:
        return RenderMaterial(name=name, rgb=tuple(float(c) for c in rgb[:3]))
    if isinstance(src, RenderMaterial):
        return src
    rgb_src = _field(src, "rgb", rgb) or rgb
    emissive = _field(src, "emissive", (0.0, 0.0, 0.0)) or (0.0, 0.0, 0.0)
    recipe = _field(src, "recipe", None)
    if isinstance(recipe, Mapping):
        recipe = MaterialRecipe(**recipe)
    return RenderMaterial(
        name=name,
        rgb=tuple(float(c) for c in rgb_src[:3]),
        roughness=float(_field(src, "roughness", 0.7)),
        metallic=float(_field(src, "metallic", 0.0)),
        transmission=float(_field(src, "transmission", 0.0)),
        ior=float(_field(src, "ior", 1.45)),
        emissive=tuple(float(c) for c in emissive),
        note=str(_field(src, "note", "") or ""),
        checker_tiles=tuple(float(c) for c in _field(src, "checker_tiles", (0.0, 0.0))),
        checker_scale=float(_field(src, "checker_scale", 0.75)),
        recipe=recipe,
        texture_tint=tuple(float(c) for c in _field(src, "texture_tint", (1.0, 1.0, 1.0))),
        emissive_image=_field(src, "emissive_image", None),
    )


def scene_from_packed(packed: Mapping, *, materials: Mapping | None = None, skip_transmission: bool = False) -> RenderScene:
    """Build a :class:`RenderScene` from ``glview.pack_scene`` output.

    Triangles are regrouped by the material prefix of each face name
    (``material__label``). Optional ``materials`` maps those names to
    :class:`RenderMaterial` instances, dictionaries, or objects with the same fields.
    """
    import numpy as np

    positions = _as_float32(packed.get("mesh_pos") or (), 3)
    normals = _as_float32(packed.get("mesh_n") or (), 3) if packed.get("mesh_n") else None
    uvs = _as_float32(packed.get("mesh_uv") or (), 2) if packed.get("mesh_uv") else None
    colors = _as_float32(packed.get("mesh_color") or (), 3) if packed.get("mesh_color") else None
    indices = np.asarray(packed.get("mesh_idx") or (), dtype=np.uint32)
    if indices.size:
        indices = indices.reshape(-1, 3)
    face_names = list(packed.get("face_names") or [])
    if not indices.size:
        raise ValueError("render scene requires nonempty solid geometry")

    groups: dict[str, list[tuple[int, int, int]]] = {}
    group_rgb: dict[str, tuple[float, float, float]] = {}
    for tri_i, tri in enumerate(indices):
        name = face_names[tri_i] if tri_i < len(face_names) else "default"
        mat = _material_name_from_solid(name)
        groups.setdefault(mat, []).append(tuple(int(v) for v in tri))
        if mat not in group_rgb and colors is not None and colors.size:
            # Colour of the first vertex of the triangle.
            group_rgb[mat] = tuple(float(c) for c in colors[int(tri[0])])

    out_materials: dict[str, RenderMaterial] = {}
    meshes: list[RenderMesh] = []
    for mat, tris in groups.items():
        material = _material_from_mapping(mat, materials, group_rgb.get(mat, (0.7, 0.7, 0.7)))
        if skip_transmission and material.transmission > 0.0:
            continue
        out_materials[mat] = material
        used: dict[int, int] = {}
        local_pos: list[list[float]] = []
        local_n: list[list[float]] = []
        local_uv: list[list[float]] = []
        local_idx: list[list[int]] = []
        for a, b, c in tris:
            remapped = []
            for old in (a, b, c):
                if old not in used:
                    used[old] = len(local_pos)
                    local_pos.append(positions[old].tolist())
                    if normals is not None and normals.shape[0] > old:
                        local_n.append(normals[old].tolist())
                    if uvs is not None and uvs.shape[0] > old:
                        local_uv.append(uvs[old].tolist())
                remapped.append(used[old])
            local_idx.append(remapped)
        meshes.append(
            RenderMesh(
                positions=np.asarray(local_pos, dtype=np.float32),
                indices=np.asarray(local_idx, dtype=np.uint32),
                normals=np.asarray(local_n, dtype=np.float32) if local_n else None,
                uvs=np.asarray(local_uv, dtype=np.float32) if local_uv else None,
                material=mat,
                name=mat,
            )
        )

    lo = hi = None
    if packed.get("bounds") is not None:
        lo, hi = (np.asarray(v, dtype=np.float32) for v in packed["bounds"])
    elif meshes:
        stacked = np.concatenate([m.positions for m in meshes], axis=0)
        lo, hi = stacked.min(axis=0), stacked.max(axis=0)

    if not meshes:
        raise ValueError("render scene has no opaque meshes after filtering")
    if "default" not in out_materials:
        out_materials["default"] = RenderMaterial(name="default")
    return RenderScene(meshes=meshes, materials=out_materials, bounds=(lo, hi) if lo is not None else None)


def scene_from_obj(obj, *, colors=None, materials: Mapping | None = None, skip_transmission: bool = False) -> RenderScene:
    """Pack a camber solid / assembly and convert it to a :class:`RenderScene`."""
    from .. import glview as g

    packed = g.pack_scene(g._as_scene(obj), colors=colors)
    return scene_from_packed(packed, materials=materials, skip_transmission=skip_transmission)


def srgb_to_linear(colors: Iterable[float] | np.ndarray) -> np.ndarray:
    import numpy as np

    arr = np.asarray(list(colors) if not isinstance(colors, np.ndarray) else colors, dtype=np.float32)
    return np.where(arr <= 0.04045, arr / 12.92, ((arr + 0.055) / 1.055) ** 2.4)


def z_up_mm_to_y_up_m(points: np.ndarray, *, scale: float = 0.001) -> np.ndarray:
    """Convert Camber Z-up millimetres to Y-up metres.

    ``(x, y, z) -> (x, z, -y) * scale``. Normals use the same rotation with
    ``scale=1``.
    """
    import numpy as np

    pts = np.asarray(points, dtype=np.float32)
    if pts.size == 0:
        return pts.reshape(-1, 3)
    out = np.empty_like(pts, dtype=np.float32)
    out[..., 0] = pts[..., 0] * scale
    out[..., 1] = pts[..., 2] * scale
    out[..., 2] = -pts[..., 1] * scale
    return out


def camera_to_y_up(eye, target, up=(0.0, 0.0, 1.0), *, scale: float = 0.001):
    """Perspective camera vectors from Z-up mm into Y-up metres."""
    import numpy as np

    eye_m = z_up_mm_to_y_up_m(np.asarray(eye, dtype=np.float32).reshape(1, 3), scale=scale)[0]
    target_m = z_up_mm_to_y_up_m(np.asarray(target, dtype=np.float32).reshape(1, 3), scale=scale)[0]
    # Directions: rotate only (unit scale).
    up_m = z_up_mm_to_y_up_m(np.asarray(up, dtype=np.float32).reshape(1, 3), scale=1.0)[0]
    n = float(np.linalg.norm(up_m))
    if n < 1e-12:
        up_m = np.array((0.0, 1.0, 0.0), dtype=np.float32)
    else:
        up_m = up_m / n
    return tuple(float(v) for v in eye_m), tuple(float(v) for v in target_m), tuple(float(v) for v in up_m)
