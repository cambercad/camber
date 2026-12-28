"""Seeded procedural PBR textures for Camber's optional OptiX renderer.

The recipe catalog is vendored from NVIDIA/warp-optix PR #49. Camber adds
parameterized wood paneling recipes for room and ceiling cladding. Imports are
lazy; the base Camber wheel continues to work without Warp or NumPy.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from hashlib import sha256
import json
import os
from pathlib import Path
import tempfile
from zipfile import BadZipFile


_BAKER_VERSION = "pr49-88fbc8243840555e1e576bfb293c3f3d50207958-v7"
_INSTALL = 'Procedural materials require `pip install "cambercad[pathtracing]"`.'


@dataclass(frozen=True)
class MaterialRecipe:
    """A catalog ID and the settings used to bake its texture maps."""

    name: str
    size: tuple[int, int] = (512, 512)  # Height, width
    seed: int | None = None
    parameters: dict = field(default_factory=dict)


def _catalog():
    try:
        from .._warp_materials import catalog
    except ImportError as exc:
        raise RuntimeError(_INSTALL) from exc
    return catalog


def _panel_matches(entry, family, words):
    if family is not None and entry["family"] != family:
        return False
    searchable = f"{entry['id']} {entry['label']} {entry['family']} taefer täfer ceiling cladding".casefold()
    return all(word in searchable for word in words)


def list_materials(*, family=None, query=None):
    """Search the procedural material catalog by family and/or text."""
    from ._panels import panel_summaries

    family = family.casefold() if family else None
    words = query.casefold().split() if query else ()
    panels = [entry for entry in panel_summaries() if _panel_matches(entry, family, words)]
    if family == "panel":
        return panels
    return [*_catalog().list_materials(family=family, query=query), *panels]


def describe_material(name):
    """Return maps, parameter defaults and JSON Schema for a catalog entry."""
    from ._panels import describe_panel, is_panel

    if is_panel(name):
        return describe_panel(name)
    return _catalog().describe_material(name)


def material_families():
    """Return all available catalog families."""
    return tuple(sorted({*_catalog().material_families(), "panel"}))


def generate_maps(recipe: MaterialRecipe, *, maps=None, device="cuda"):
    """Generate raw Warp arrays (including height where available), without caching."""
    from ._panels import is_panel, resolve_panel

    if is_panel(recipe.name):
        from .wood_panel import bake_panel_map

        settings = resolve_panel(recipe.name, recipe.parameters)
        available = ("color", "normal", "roughness", "displacement", "occlusion")
        requested = (maps,) if isinstance(maps, str) else (available if maps is None else maps)
        return {name: bake_panel_map(settings, recipe.size, name, recipe.seed, device)
                for name in dict.fromkeys(requested)}
    return _catalog().generate(recipe.name, recipe.size, maps=maps, parameters=recipe.parameters,
                               seed=recipe.seed, device=device)


def bake_layered_material(base: MaterialRecipe, overlay: MaterialRecipe, *, mask=None,
                          frequency=5, threshold=0.5, softness=0.20, height_blend=0.0, device="cuda"):
    """Blend two recipes into packed maps using periodic noise or a custom mask.

    Both recipes must use the same size and seed. Layered bakes are not stored
    in the single-recipe disk cache.
    """
    if tuple(base.size) != tuple(overlay.size) or base.seed != overlay.seed:
        raise ValueError("Layered material recipes must have the same texture size and seed")
    catalog = _catalog()
    from .._warp_materials.bake import bake_layered_gltf

    return bake_layered_gltf(
        catalog._resolve(base.name, base.parameters), catalog._resolve(overlay.name, overlay.parameters),
        tuple(base.size), mask=mask, frequency=frequency, threshold=threshold, softness=softness,
        height_blend=height_blend, seed=base.seed, device=device,
    )


def _default_cache_dir():
    if override := os.environ.get("CAMBER_MATERIAL_CACHE_DIR"):
        return Path(override)
    if os.name == "nt":
        root = Path(os.environ.get("LOCALAPPDATA") or Path.home() / "AppData" / "Local")
    else:
        root = Path(os.environ.get("XDG_CACHE_HOME") or Path.home() / ".cache")
    return root / "cambercad" / "procedural-materials"


def _load_packed(path, shape):
    import numpy as np

    with np.load(path, allow_pickle=False) as archive:
        options = json.loads(archive["options"].item())
        textures = archive["textures"]
        if (not isinstance(options, dict) or textures.dtype != np.uint8
                or textures.shape != (3, *shape, 4)
                or any(not isinstance(value, dict) or value.get("index") not in (0, 1, 2)
                       for name, value in options.items() if name.endswith("_texture"))):
            raise ValueError("Invalid cached material maps")
        return list(textures), options


def bake_material(recipe: MaterialRecipe, *, device="cuda", cache_dir=None, use_cache=True):
    """Return packed linear RGBA8 maps and glTF material kwargs, with indices starting at zero.

    A cache hit skips both the Warp bake and Warp import. Cache files are written
    atomically and an unavailable or corrupt cache never prevents baking.
    """
    try:
        import numpy as np
    except ImportError as exc:
        raise RuntimeError(_INSTALL) from exc

    shape = tuple(recipe.size)
    if len(shape) != 2 or any(type(n) is not int or n < 1 for n in shape):
        raise ValueError("Material texture size must be two positive integers (height, width)")
    path = None
    if use_cache:
        request = json.dumps([_BAKER_VERSION, recipe.name, shape, recipe.seed, recipe.parameters, str(device)],
                             sort_keys=True, separators=(",", ":"), allow_nan=False)
        path = (Path(cache_dir) if cache_dir is not None else _default_cache_dir()) / (
            sha256(request.encode("utf-8")).hexdigest() + ".npz"
        )
        try:
            return _load_packed(path, shape)
        except (OSError, EOFError, BadZipFile, KeyError, TypeError, ValueError):
            pass

    from ._panels import is_panel, resolve_panel

    if is_panel(recipe.name):
        from .wood_panel import bake_panel_gltf

        textures, options = bake_panel_gltf(resolve_panel(recipe.name, recipe.parameters), shape,
                                           recipe.seed, device)
    else:
        textures, options = _catalog().generate_gltf(recipe.name, shape, parameters=recipe.parameters,
                                                    seed=recipe.seed, device=device)
    options_json = json.dumps(options)
    if path is not None:
        temp = None
        try:
            path.parent.mkdir(parents=True, exist_ok=True)
            with tempfile.NamedTemporaryFile(dir=path.parent, suffix=".npz", delete=False) as stream:
                temp = Path(stream.name)
                np.savez(stream, textures=np.asarray(textures), options=options_json)
            temp.replace(path)
        except OSError:
            pass
        finally:
            if temp is not None:
                try:
                    temp.unlink(missing_ok=True)
                except OSError:
                    pass
    return textures, json.loads(options_json)
