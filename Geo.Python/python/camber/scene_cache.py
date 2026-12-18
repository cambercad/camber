"""Opt-in, content-addressed display cache; never restores editable CAD bodies."""

import base64
import hashlib
import importlib
import json
import os
from pathlib import Path
import struct
import tempfile
from typing import Callable, Sequence

from .api import Assembly, Part, Solid
from .display import DisplayScene, decode


_HEADER = struct.Struct("<8sI32sQ32s")
_MAGIC = b"CMBVIEW\0"
_VERSION = 1


def _fingerprint(paths):
    digest = hashlib.sha256()
    for path in sorted(paths):
        name = str(path).encode("utf-8")
        data = path.read_bytes()
        digest.update(struct.pack("<Q", len(name)))
        digest.update(name)
        digest.update(struct.pack("<Q", len(data)))
        digest.update(data)
    return digest.hexdigest()


def _engine_fingerprint():
    package = Path(__file__).parent
    native = Path(importlib.import_module("_camber_native.__dotwrap_generated").__file__).parent
    binaries = [path for path in native.glob("*Geo.Python.*")
                if path.suffix in (".dll", ".so", ".dylib")]
    if not binaries:
        raise RuntimeError("Cannot identify the Camber native library for cache validation")
    return _fingerprint((*package.rglob("*.py"), *binaries))


def _key(build, sources, params):
    identity = (getattr(build, "__module__", type(build).__module__),
                getattr(build, "__qualname__", type(build).__qualname__),
                getattr(getattr(build, "__code__", None), "co_firstlineno", None))
    try:
        parameters = json.dumps(params, sort_keys=True, separators=(",", ":"), allow_nan=False)
    except (TypeError, ValueError) as error:
        raise TypeError("params must contain only finite, JSON-serializable values") from error
    payload = json.dumps((_VERSION, identity, parameters, _engine_fingerprint(),
                          _fingerprint(sources)), separators=(",", ":"))
    return hashlib.sha256(payload.encode("utf-8")).digest()


def _read(path, key):
    data = path.read_bytes()
    if len(data) < _HEADER.size:
        raise ValueError("truncated display cache")
    magic, version, stored_key, length, checksum = _HEADER.unpack_from(data)
    blob = data[_HEADER.size:]
    if (magic != _MAGIC or version != _VERSION or stored_key != key
            or length != len(blob) or hashlib.sha256(blob).digest() != checksum):
        raise ValueError("stale or corrupt display cache")
    return decode(blob)


def _write(path, key, blob):
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, temporary = tempfile.mkstemp(prefix=".camber-view-", dir=path.parent)
    try:
        with os.fdopen(fd, "wb") as stream:
            stream.write(_HEADER.pack(_MAGIC, _VERSION, key, len(blob),
                                      hashlib.sha256(blob).digest()))
            stream.write(blob)
        os.replace(temporary, path)
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)


def cached_scene(build: Callable[[], Part | Solid | Assembly], *,
                 sources: Sequence[str | os.PathLike], params=None,
                 cache_dir: str | os.PathLike | None = None,
                 refresh: bool = False) -> DisplayScene:
    """Return a display-only scene, skipping ``build`` on a valid cache hit.

    ``sources`` must include every Python file and asset that can affect the
    builder; ``params`` must include all varying non-file inputs. The cache is
    display-only: it retains named faces, curves, points, normals and UVs, but
    cannot replace a Part/Solid/Assembly for modeling or mate solving.

    Example::

        show(cached_scene(build_assembly,
                          sources=[__file__, *part_files],
                          params={"length": length}))
    """
    if not callable(build):
        raise TypeError("build must be a callable returning a Part, Solid, or Assembly")
    if isinstance(sources, (str, os.PathLike)):
        sources = (sources,)
    sources = tuple(Path(source).resolve(strict=True) for source in sources)
    if not sources or any(not source.is_file() for source in sources):
        raise ValueError("sources must contain at least one existing file")
    key = _key(build, sources, params)
    directory = Path(cache_dir) if cache_dir is not None else sources[0].parent / ".camber-cache"
    path = directory / (key.hex() + ".cmbr")
    if not refresh:
        try:
            return _read(path, key)
        except (OSError, ValueError, struct.error, IndexError, OverflowError):
            pass
    result = build()
    if not isinstance(result, (Part, Solid, Assembly)):
        raise TypeError("build must return a Part, Solid, or Assembly")
    blob = base64.b64decode(result._n.dump_display(), validate=True)
    scene = decode(blob)
    # A source edited or removed during construction must not be cached under the old key.
    try:
        if _key(build, sources, params) == key:
            _write(path, key, blob)
    except OSError:
        # Caching is optional; a read-only cache directory must not hide a valid model.
        pass
    return scene
