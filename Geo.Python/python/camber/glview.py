"""Lightweight OpenGL viewer (pyglet).

Phong meshes, joined screen-space curves, point sprites, and depth-peeled
transparency. Install: pip install "pyglet>=3.0.dev11,<4" numpy
"""

import json
import math
import os
import time

from . import naming as _naming
from . import pick as _pick

# Screen-space styling, expressed as pixel radii.
_LINE_COLOR = (0.02, 0.02, 0.03)
_POINT_COLOR = (0.16, 0.16, 0.17)
_WIRE_COLOR = (0.16, 0.16, 0.18)
_EDGE_PX_PERSPECTIVE = 0.6375
_EDGE_PX_ORTHO = 1.5
_POINT_PX_PERSPECTIVE = 1.6875
_POINT_PX_ORTHO = 3.0
_WIRE_WIDTH_PX = 0.9375
_CURVE_DEPTH_PULL_PX = 1.0
_POINT_DEPTH_PULL_PX = 0.75
_SURFACE_ALPHA = 0.4
# Keep in sync with the 10.0 / 0.75 literals in _MESH_FRAG.
_CHECKER_CELLS = 10
_CHECKER_DARKEN = 0.75
# Polyscope Pretty default (options::transparencyRenderPasses).
_PEEL_PASSES = 8
_BG = (250.0 / 255.0, 250.0 / 255.0, 252.0 / 255.0)
_SELECT_SURFACE = (1.0, 0.48, 0.06)
_SELECT_CURVE = (0.82, 0.20, 0.05)
_SELECT_POINT = (1.0, 0.88, 0.0)
_WINDOW_W = 1920
_WINDOW_H = 1080
_FOV = 0.7853981633974483
# Resolve analytic line and point coverage from a 2x SSAA scene, with MSAA
# when the driver supports it.
_SSAA = 2
_MSAA = 8
DIAMOND_CORNERS = ((-1.0, 0.0), (0.0, 1.0), (1.0, 0.0), (1.0, 0.0), (0.0, -1.0), (-1.0, 0.0))
DISC_CORNERS = ((-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (1.0, 1.0), (-1.0, 1.0), (-1.0, -1.0))

# GeoCore.SurfaceType / EdgeCurveType. Unknown → no pick prefix.
_SURFACE_TYPE_TAGS = {
    1: "pln",
    2: "cyl",
    3: "con",
    4: "sph",
    5: "tor",
}
_EDGE_TYPE_TAGS = {
    1: "lin",
    2: "cir",
    3: "arc",
}


def _norm3(v):
    length = math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
    if length < 1e-18:
        return None
    return (v[0] / length, v[1] / length, v[2] / length)


# Same world-space direction as C# PhongPreviewLighting.LightDirection.
_LIGHT_DIR = _norm3((0.5, -1.0, -1.0))


def _light_in_view(camera):
    """Keep the light stationary in world space while the camera orbits."""
    return tuple(_dot(row[:3], _LIGHT_DIR) for row in camera.view_matrix()[:3])


def _add(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def _sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _mul(a, s):
    return (a[0] * s, a[1] * s, a[2] * s)


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _len(a):
    return math.sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2])


def _rodrigues(v, axis, angle):
    axis = _norm3(axis)
    if axis is None:
        return v
    c = math.cos(angle)
    s = math.sin(angle)
    return _add(_add(_mul(v, c), _mul(_cross(axis, v), s)), _mul(axis, _dot(axis, v) * (1.0 - c)))


def _basis(look, up_hint):
    """Orthonormal (right, up, look), using the same recovery as Camera.frame."""
    look = _norm3(look)
    if look is None:
        return None
    right = _norm3(_cross(look, up_hint))
    if right is None:
        right = _norm3(_cross(look, (0.0, 1.0, 0.0))) or (1.0, 0.0, 0.0)
    up = _norm3(_cross(right, look)) or (0.0, 0.0, 1.0)
    return right, up, look


def _basis_angle(a, b):
    trace = _dot(a[0], b[0]) + _dot(a[1], b[1]) + _dot(a[2], b[2])
    return math.acos(max(-1.0, min(1.0, (trace - 1.0) * 0.5)))


def _canonical_up(direction):
    """One upright hint. Quarter-turns of it are the other legal rolls."""
    if abs(direction[2]) > 1.0 - 1e-10:
        return (0.0, 1.0 if direction[2] > 0.0 else -1.0, 0.0)
    return (0.0, 0.0, 1.0)


def _quarter_frames(look, up_hint):
    """Four frames that share ``look`` and differ by 90° of roll.

    The canonical orientation is first, so an exact tie keeps the upright view.
    Faces, edges and corners all use this set: none of them has a single roll.
    """
    canonical = _basis(look, up_hint)
    if canonical is None:
        return ()
    right, up, look = canonical
    return tuple(frame for frame in (
        canonical,
        _basis(look, right),
        _basis(look, _mul(up, -1.0)),
        _basis(look, _mul(right, -1.0)),
    ) if frame is not None)


def _quat_normalize(q):
    length = math.sqrt(sum(component * component for component in q))
    if length < 1e-18:
        return (0.0, 0.0, 0.0, 1.0)
    return tuple(component / length for component in q)


def _quat_from_frame(right, up, look):
    return _quat_from_axes(right, up, _mul(look, -1.0))


def _frame_from_quat(q):
    right, up, back = _axes_from_quat(q)
    return right, up, _mul(back, -1.0)


def _quat_from_axes(right, up, look):
    """Quaternion (x, y, z, w) of the basis whose columns are the camera axes."""
    m00, m10, m20 = right
    m01, m11, m21 = up
    m02, m12, m22 = look
    trace = m00 + m11 + m22
    if trace > 0.0:
        scale = math.sqrt(trace + 1.0) * 2.0
        return _quat_normalize((
            (m21 - m12) / scale, (m02 - m20) / scale, (m10 - m01) / scale, 0.25 * scale))
    if m00 > m11 and m00 > m22:
        scale = math.sqrt(1.0 + m00 - m11 - m22) * 2.0
        return _quat_normalize((
            0.25 * scale, (m01 + m10) / scale, (m02 + m20) / scale, (m21 - m12) / scale))
    if m11 > m22:
        scale = math.sqrt(1.0 + m11 - m00 - m22) * 2.0
        return _quat_normalize((
            (m01 + m10) / scale, 0.25 * scale, (m12 + m21) / scale, (m02 - m20) / scale))
    scale = math.sqrt(1.0 + m22 - m00 - m11) * 2.0
    return _quat_normalize((
        (m02 + m20) / scale, (m12 + m21) / scale, 0.25 * scale, (m10 - m01) / scale))


def _axes_from_quat(q):
    x, y, z, w = q
    xx, yy, zz = x * x, y * y, z * z
    xy, xz, yz = x * y, x * z, y * z
    wx, wy, wz = w * x, w * y, w * z
    return (
        (1.0 - 2.0 * (yy + zz), 2.0 * (xy + wz), 2.0 * (xz - wy)),
        (2.0 * (xy - wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz + wx)),
        (2.0 * (xz + wy), 2.0 * (yz - wx), 1.0 - 2.0 * (xx + yy)),
    )


def _slerp(a, b, t):
    """Shortest-arc blend. q and -q are the same rotation, so the long way is flipped."""
    dot = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3]
    if dot < 0.0:
        b = (-b[0], -b[1], -b[2], -b[3])
        dot = -dot
    if dot > 0.9995:
        return _quat_normalize(tuple(a[i] + t * (b[i] - a[i]) for i in range(4)))
    theta = math.acos(min(1.0, dot))
    sine = math.sin(theta)
    start = math.sin((1.0 - t) * theta) / sine
    end = math.sin(t * theta) / sine
    return tuple(start * a[i] + end * b[i] for i in range(4))


def _color_from_hsv(h, s, v):
    def channel(n):
        k = (n + h * 6.0) % 6.0
        return v - v * s * max(0.0, min(min(k, 4.0 - k), 1.0))

    return (max(channel(5), 0.3), max(channel(3), 0.3), max(channel(1), 0.3))


def segment_color(index, count):
    """GeoScriptViewer ColorGenerator.SegmentColor (min RGB 0.3)."""
    if count <= 1:
        seed = 0
    else:
        seed = index * 255 // count
    return _color_from_hsv((seed / 255.0) + 0.55, 1.0, 1.0)


def checkerboard_scale(uv, cells=_CHECKER_CELLS, darken=_CHECKER_DARKEN):
    """Darken odd UV cells so each surface is a ``cells`` x ``cells`` checkerboard."""
    cell_u = int(math.floor(float(uv[0]) * cells))
    cell_v = int(math.floor(float(uv[1]) * cells))
    if (cell_u + cell_v) & 1:
        return darken
    return 1.0


def expand_point(position):
    """Six vertices for a screen-space point quad."""
    return [(position, corner) for corner in DIAMOND_CORNERS]


def expand_disc(position):
    """Six vertices covering an analytic screen-space disc."""
    return [(position, corner) for corner in DISC_CORNERS]


def expand_wireframe(verts, faces):
    """Duplicate triangle vertices with barycentrics for explicit wireframe."""
    positions = []
    barycentrics = []
    corners = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    for face in faces:
        if len(face) < 3:
            continue
        for corner, vertex_index in zip(corners, face[:3]):
            positions.append(verts[int(vertex_index)])
            barycentrics.append(corner)
    return positions, barycentrics


def _append_polyline_mesh(points, closed, positions, prev_sides, nexts, indices):
    """Append one continuous strip with shared cross-sections at its joins."""
    pts = [tuple(p) for p in points]
    count = len(pts)
    if count < 2:
        return 0
    base = len(positions)
    for i, point in enumerate(pts):
        previous = pts[(i - 1) % count] if closed or i > 0 else point
        following = pts[(i + 1) % count] if closed or i + 1 < count else point
        for side in (-1.0, 1.0):
            positions.append(point)
            prev_sides.append((previous[0], previous[1], previous[2], side))
            nexts.append(following)
    segment_count = count if closed else count - 1
    for i in range(segment_count):
        a = base + 2 * i
        b = base + 2 * ((i + 1) % count)
        indices.extend((a, a + 1, b, b, a + 1, b + 1))
    return len(positions) - base


def _polyline_clean(pts, closed):
    """Remove only duplicate vertices; preserve the authoritative mesh edge."""
    if pts is None or len(pts) < 2:
        return list(pts or ())
    cleaned = [tuple(pts[0])]
    for p in pts[1:]:
        if _len(_sub(p, cleaned[-1])) > 1e-10:
            cleaned.append(tuple(p))
    if closed and len(cleaned) > 2 and _len(_sub(cleaned[0], cleaned[-1])) <= 1e-10:
        cleaned.pop()
    if len(cleaned) < 2:
        return [tuple(p) for p in pts]
    return cleaned


def build_triangle_cache(verts, faces):
    """Pack CPU geometry once; acceleration and intersection run in C#."""
    from .measure import Geometry
    return Geometry(tuple(tuple(verts[i]) for i in face) for face in faces)

def closest_triangle(origin, direction, verts, faces, cache=None, clip_plane=None):
    query = cache if cache is not None else build_triangle_cache(verts, faces)
    return query.ray(origin, direction, clip_plane=clip_plane)[0]

def _grow_bounds(lo, hi, p):
    if lo is None:
        return list(p), list(p)
    for i in range(3):
        lo[i] = min(lo[i], p[i])
        hi[i] = max(hi[i], p[i])
    return lo, hi


def _face_normals(verts, faces):
    out = [(0.0, 0.0, 0.0)] * len(verts)
    acc = [[0.0, 0.0, 0.0] for _ in verts]
    for a, b, c in faces:
        n = _cross(_sub(verts[b], verts[a]), _sub(verts[c], verts[a]))
        for i in (a, b, c):
            acc[i][0] += n[0]
            acc[i][1] += n[1]
            acc[i][2] += n[2]
    for i, v in enumerate(acc):
        n = _norm3(v)
        if n is not None:
            out[i] = n
    return out


def pack_scene(scene, colors=None):
    """Flatten a DisplayScene into CPU buffers (no GL)."""
    used = set()
    mesh_pos = []
    mesh_n = []
    mesh_uv = []
    mesh_color = []
    mesh_idx = []
    face_names = []
    vert_names = []
    lo = hi = None

    patches = getattr(scene, "patches", None) or ()
    curves = getattr(scene, "curves", None) or ()
    entity_types = {}
    entity_info = {}
    order = []
    seen = set()
    for patch in patches:
        name = patch.get("color_name", patch.get("name"))
        if name and name not in seen:
            seen.add(name)
            order.append(name)
    n_unique = len(order)
    color_of = {name: segment_color(i, n_unique) for i, name in enumerate(order)}

    if colors:
        from fnmatch import fnmatchcase
        for name in color_of:
            for pattern, rgb in colors.items():
                if fnmatchcase(name, pattern):
                    if len(rgb) != 3 or any(not 0 <= c <= 1 for c in rgb):
                        raise ValueError("colors must contain RGB triples in [0, 1]")
                    color_of[name] = tuple(rgb)

    for patch in patches:
        tris = patch.get("faces") or []
        if not tris:
            continue
        name = _pick.unique_name(used, patch.get("name"))
        tag = _SURFACE_TYPE_TAGS.get(int(patch.get("surface_type", 0) or 0))
        if tag:
            entity_types[name] = tag
        entity_info[name] = {"kind": "face", "surface_type": patch.get("surface_type", 0),
                             "area": patch.get("area"), "radius": patch.get("radius"),
                             "minor_radius": patch.get("minor_radius")}
        base = len(mesh_pos)
        pv = patch["vertices"]
        pn = patch.get("normals")
        pu = patch.get("uvs")
        col = color_of.get(patch.get("color_name", patch.get("name")), segment_color(0, 1))
        mesh_pos.extend(pv)
        if pn and len(pn) == len(pv):
            mesh_n.extend(pn)
        else:
            mesh_n.extend(_face_normals(pv, tris))
        if pu and len(pu) == len(pv):
            mesh_uv.extend(pu)
        else:
            mesh_uv.extend([(0.0, 0.0)] * len(pv))
        for v in pv:
            mesh_color.append(col)
            vert_names.append(name)
            lo, hi = _grow_bounds(lo, hi, v)
        for tri in tris:
            mesh_idx.append((tri[0] + base, tri[1] + base, tri[2] + base))
            face_names.append(name)

    for curve in curves:
        cname = curve.get("name")
        tag = _EDGE_TYPE_TAGS.get(int(curve.get("edge_type", 0) or 0))
        if cname and tag:
            entity_types[cname] = tag

    catalog = _pick.catalog_from_scene(scene, reserved_names=set(used))
    for item in catalog:
        name = item.get("name")
        if name:
            entity_info[name] = {"kind": item.get("kind"),
                                 "edge_type": item.get("edge_type", 0),
                                 "length": item.get("length"),
                                 "radius": item.get("radius"),
                                 "world": item.get("world")}

    line_start = []
    line_end = []
    line_next = []
    line_idx = []
    line_names = []
    line_cap_pos = []
    line_cap_corner = []
    line_cap_names = []
    point_pos = []
    point_corner = []
    point_names = []
    for item in catalog:
        kind = item.get("kind")
        name = item.get("name")
        if kind == _pick.KIND_CURVE:
            closed = bool(item.get("closed"))
            pts = _polyline_clean(item.get("points") or (), closed)
            if len(pts) < 2:
                continue
            item["points"] = pts
            first = len(line_start)
            _append_polyline_mesh(
                pts, closed, line_start, line_end, line_next, line_idx)
            for point in pts:
                lo, hi = _grow_bounds(lo, hi, point)
            nverts = len(line_start) - first
            line_names.extend([name] * nverts)
            if not closed:
                for point in (pts[0], pts[-1]):
                    for pos, corner in expand_disc(point):
                        line_cap_pos.append(pos)
                        line_cap_corner.append(corner)
                    line_cap_names.extend([name] * 6)

    point_groups = {}
    for item in catalog:
        if item.get("kind") != _pick.KIND_POINT or item.get("world") is None:
            continue
        # Shared mesh vertices are bit-identical. Exact grouping avoids merging
        # distinct points merely because a model is very small.
        point_groups.setdefault(tuple(item["world"]), []).append(item)
    point_aliases = {}
    point_proxy_by_name = {}
    for key in sorted(point_groups):
        aliases = sorted(point_groups[key], key=lambda item: item["name"])
        proxy_name = aliases[0]["name"]
        alias_names = tuple(item["name"] for item in aliases)
        point_aliases[proxy_name] = alias_names
        for alias_name in alias_names:
            point_proxy_by_name[alias_name] = proxy_name
        p = aliases[0]["world"]
        for pos, corner in expand_point(p):
            point_pos.append(pos)
            point_corner.append(corner)
        point_names.extend([proxy_name] * 6)
        lo, hi = _grow_bounds(lo, hi, p)

    if lo is None:
        lo, hi = [-1.0, -1.0, -1.0], [1.0, 1.0, 1.0]
    catalog_index = _pick.build_spatial_index(catalog)
    triangle_cache = build_triangle_cache(mesh_pos, mesh_idx)
    return {
        "mesh_pos": mesh_pos,
        "mesh_n": mesh_n,
        "mesh_uv": mesh_uv,
        "mesh_color": mesh_color,
        "mesh_idx": mesh_idx,
        "triangle_cache": triangle_cache,
        "face_names": face_names,
        "vert_names": vert_names,
        "line_start": line_start,
        "line_end": line_end,
        "line_next": line_next,
        "line_idx": line_idx,
        "line_names": line_names,
        "line_cap_pos": line_cap_pos,
        "line_cap_corner": line_cap_corner,
        "line_cap_names": line_cap_names,
        "point_pos": point_pos,
        "point_corner": point_corner,
        "point_names": point_names,
        "point_aliases": point_aliases,
        "point_proxy_by_name": point_proxy_by_name,
        "bounds": (tuple(lo), tuple(hi)),
        "catalog": catalog,
        "catalog_index": catalog_index,
        "entity_types": entity_types,
        "entity_info": entity_info,
    }


def part_key(name):
    """Assembly instance token: the `mesh:` prefix of a qualified display name."""
    if not name:
        return ""
    i = name.find(":")
    if i < 0:
        return name
    return name[:i]


def _contiguous_part_runs(names):
    """(part, start, count) for adjacent names that share an assembly part."""
    runs = []
    current = None
    start = 0
    for index, name in enumerate(names):
        part = part_key(name)
        if part != current:
            if current is not None:
                runs.append((current, start, index - start))
            current = part
            start = index
    if current is not None:
        runs.append((current, start, len(names) - start))
    return runs


def part_draw_ranges(packed):
    """Buffer spans for each assembly part, without copying vertex data.

    Mesh and curve spans count indices. Point and cap spans count vertices.
    Drawing a subset of these spans hides a part without rebuilding the scene.
    """
    mesh = [(part, start * 3, count * 3)
            for part, start, count in _contiguous_part_runs(packed.get("face_names") or ())]
    line_names = packed.get("line_names") or ()
    owners = []
    for item in packed.get("line_idx") or ():
        if isinstance(item, (tuple, list)):
            index = item[0] if item else -1
        else:
            index = item
        owners.append(part_key(line_names[index]) if 0 <= index < len(line_names) else "")
    return {
        "mesh": mesh,
        "line": _contiguous_part_runs(owners),
        "line_cap": _contiguous_part_runs(packed.get("line_cap_names") or ()),
        "point": _contiguous_part_runs(packed.get("point_names") or ()),
    }


def first_visible_triangle(scene, origin, direction, hidden=(), clip_plane=None):
    """Nearest triangle whose assembly part is not hidden.

    The scene BVH stays intact. A hidden hit is stepped past instead of
    rebuilding acceleration data.
    """
    query = scene.get("triangle_cache") if scene else None
    if query is None:
        return -1, float("inf")
    names = scene.get("face_names") or ()
    hidden = hidden or ()
    point = origin
    for _ in range(64):
        face, distance, _ = query.ray(point, direction, clip_plane=clip_plane)
        if face < 0 or face >= len(names):
            return -1, float("inf")
        if part_key(names[face]) not in hidden:
            travelled = sum((point[i] - origin[i]) * direction[i] for i in range(3))
            return face, distance + travelled
        step = float(distance) + 1e-6
        if step < 1e-6:
            step = 1e-6
        point = tuple(point[i] + direction[i] * step for i in range(3))
    return -1, float("inf")


def visible_catalog(scene, hidden=()):
    """Catalog entries for parts that are still shown, with a cached query."""
    catalog = scene.get("catalog") or ()
    if not hidden:
        return catalog, scene.get("catalog_index")
    key = hidden if isinstance(hidden, frozenset) else frozenset(hidden)
    cached = scene.get("_visible_catalog_cache")
    if cached and cached[0] == key:
        return cached[1], cached[2]
    items = [item for item in catalog if part_key(item.get("name")) not in key]
    index = _pick.build_spatial_index(items)
    scene["_visible_catalog_cache"] = (key, items, index)
    return items, index


def packed_part_names(packed):
    """Unique assembly part names in first-seen order."""
    names = []
    seen = set()
    for key in ("face_names", "vert_names", "line_names", "point_names", "line_cap_names"):
        for name in packed.get(key) or ():
            part = part_key(name)
            if part and part not in seen:
                seen.add(part)
                names.append(part)
    for item in packed.get("catalog") or ():
        part = part_key(item.get("name"))
        if part and part not in seen:
            seen.add(part)
            names.append(part)
    return names


def split_packed_by_part(packed):
    """One packed scene per assembly part, in first-seen order.

    A single-part (or unnamed) scene is returned as-is. Line indices stay a
    flat integer list, matching pack_scene.
    """
    names = packed_part_names(packed)
    if len(names) <= 1:
        return [(names[0] if names else "", packed)]

    bounds = packed.get("bounds")
    buckets = {}

    def bucket(name):
        part = buckets.get(name)
        if part is None:
            part = {
                "mesh_pos": [],
                "mesh_n": [],
                "mesh_uv": [],
                "mesh_color": [],
                "mesh_idx": [],
                "face_names": [],
                "vert_names": [],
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
                "point_aliases": {},
                "point_proxy_by_name": {},
                "entity_info": {},
                "bounds": bounds,
                "catalog": [],
                "_mesh_map": {},
                "_line_map": {},
            }
            buckets[name] = part
        return part

    def mesh_vert(part, index):
        mapped = part["_mesh_map"].get(index)
        if mapped is None:
            mapped = len(part["mesh_pos"])
            part["_mesh_map"][index] = mapped
            part["mesh_pos"].append(packed["mesh_pos"][index])
            part["mesh_n"].append(packed["mesh_n"][index])
            uvs = packed.get("mesh_uv") or []
            part["mesh_uv"].append(uvs[index] if index < len(uvs) else (0.0, 0.0))
            part["mesh_color"].append(packed["mesh_color"][index])
            names_v = packed.get("vert_names") or []
            part["vert_names"].append(names_v[index] if index < len(names_v) else "")
        return mapped

    def line_vert(part, index):
        mapped = part["_line_map"].get(index)
        if mapped is None:
            mapped = len(part["line_start"])
            part["_line_map"][index] = mapped
            part["line_start"].append(packed["line_start"][index])
            part["line_end"].append(packed["line_end"][index])
            part["line_next"].append(packed["line_next"][index])
            names_l = packed.get("line_names") or []
            part["line_names"].append(names_l[index] if index < len(names_l) else "")
        return mapped

    for tri, name in zip(packed.get("mesh_idx") or (), packed.get("face_names") or ()):
        part = bucket(part_key(name))
        a, b, c = tri[0], tri[1], tri[2]
        part["mesh_idx"].append((mesh_vert(part, a), mesh_vert(part, b), mesh_vert(part, c)))
        part["face_names"].append(name)

    line_names = packed.get("line_names") or []
    line_idx = packed.get("line_idx") or []
    i = 0
    while i < len(line_idx):
        item = line_idx[i]
        if isinstance(item, (tuple, list)):
            verts = list(item)
            i += 1
        else:
            if i + 2 >= len(line_idx):
                break
            verts = [line_idx[i], line_idx[i + 1], line_idx[i + 2]]
            i += 3
        if not verts:
            continue
        i0 = verts[0]
        name = line_names[i0] if 0 <= i0 < len(line_names) else ""
        part = bucket(part_key(name))
        part["line_idx"].extend(line_vert(part, v) for v in verts)

    for i, name in enumerate(packed.get("line_cap_names") or ()):
        part = bucket(part_key(name))
        part["line_cap_pos"].append(packed["line_cap_pos"][i])
        part["line_cap_corner"].append(packed["line_cap_corner"][i])
        part["line_cap_names"].append(name)

    for i, name in enumerate(packed.get("point_names") or ()):
        part = bucket(part_key(name))
        part["point_pos"].append(packed["point_pos"][i])
        part["point_corner"].append(packed["point_corner"][i])
        part["point_names"].append(name)

    for item in packed.get("catalog") or ():
        bucket(part_key(item.get("name")))["catalog"].append(item)

    for key, value in (packed.get("entity_info") or {}).items():
        part = buckets.get(part_key(key))
        if part is not None:
            part["entity_info"][key] = value

    aliases = packed.get("point_aliases") or {}
    proxy_by_name = packed.get("point_proxy_by_name") or {}
    out = []
    order = list(names)
    seen = set(names)
    for name in buckets:
        if name not in seen:
            order.append(name)
            seen.add(name)
    seen = set()
    for name in order:
        if name in seen or name not in buckets:
            continue
        seen.add(name)
        part = buckets[name]
        proxies = set(part["point_names"])
        for proxy in proxies:
            if proxy in aliases:
                part["point_aliases"][proxy] = aliases[proxy]
        for alias, proxy in proxy_by_name.items():
            if proxy in proxies:
                part["point_proxy_by_name"][alias] = proxy
        part.pop("_mesh_map", None)
        part.pop("_line_map", None)
        part["triangle_cache"] = build_triangle_cache(part["mesh_pos"], part["mesh_idx"])
        part["catalog_index"] = _pick.build_spatial_index(part["catalog"])
        parent_types = packed.get("entity_types") or {}
        if parent_types:
            part_types = {}
            for key in ("face_names", "line_names", "line_cap_names", "point_names"):
                for pick_name in part.get(key) or ():
                    if pick_name in parent_types:
                        part_types[pick_name] = parent_types[pick_name]
            for item in part.get("catalog") or ():
                pick_name = item.get("name")
                if pick_name in parent_types:
                    part_types[pick_name] = parent_types[pick_name]
            part["entity_types"] = part_types
        out.append((name, part))
    return out or [("", packed)]


def merge_packed(parts):
    """Concatenate packed scenes (as returned by `split_packed_by_part`) into one.

    Drawing one merged scene costs a handful of draw calls instead of four per
    part, which matters for assemblies with hundreds of parts: every draw call
    carries a fixed Python/driver overhead.
    """
    parts = list(parts)
    if len(parts) == 1:
        return parts[0]
    flat_keys = (
        "mesh_pos", "mesh_n", "mesh_uv", "mesh_color", "face_names", "vert_names",
        "line_start", "line_end", "line_next", "line_names",
        "line_cap_pos", "line_cap_corner", "line_cap_names",
        "point_pos", "point_corner", "point_names", "catalog")
    dict_keys = ("point_aliases", "point_proxy_by_name", "entity_info", "entity_types")
    out = {key: [] for key in flat_keys}
    out.update({key: {} for key in dict_keys})
    out["mesh_idx"] = []
    out["line_idx"] = []
    out["bounds"] = parts[0].get("bounds") if parts else None
    for part in parts:
        mesh_off = len(out["mesh_pos"])
        line_off = len(out["line_start"])
        out["mesh_idx"].extend((a + mesh_off, b + mesh_off, c + mesh_off) for a, b, c in part.get("mesh_idx") or ())
        out["line_idx"].extend(i + line_off for i in part.get("line_idx") or ())
        n_mesh = len(part.get("mesh_pos") or ())
        for key in flat_keys:
            values = part.get(key) or ()
            if key == "mesh_uv" and len(values) != n_mesh:
                values = [(0.0, 0.0)] * n_mesh
            out[key].extend(values)
        for key in dict_keys:
            out[key].update(part.get(key) or {})
    out["triangle_cache"] = build_triangle_cache(out["mesh_pos"], out["mesh_idx"])
    out["catalog_index"] = _pick.build_spatial_index(out["catalog"])
    return out


class Camera:
    """Z-up orbit camera. Ortho zoom is ViewScale (world half-height)."""

    def __init__(self):
        self.eye = (2.0, -2.0, 1.5)
        self.center = (0.0, 0.0, 0.0)
        self.up = (0.0, 0.0, 1.0)
        self.ortho = True
        self.zoom = 1.0
        self.fov = _FOV
        self.near = 0.05
        self.far = 200.0
        self.width = _WINDOW_W
        self.height = _WINDOW_H
        self.viewport = None  # top-left framebuffer rectangle, or the full window
        self._turn = None

    @property
    def aspect(self):
        w, h = (self.viewport[2:] if self.viewport else (self.width, self.height))
        return float(w) / float(max(h, 1))

    @property
    def view_scale(self):
        if self.ortho:
            return self.zoom
        dist = max(_len(_sub(self.eye, self.center)), self.near)
        return dist * math.tan(self.fov * 0.5)

    def frame(self):
        look = _norm3(_sub(self.center, self.eye))
        if look is None:
            look = (0.0, 1.0, 0.0)
        right = _norm3(_cross(look, self.up))
        if right is None:
            right = _norm3(_cross(look, (0.0, 1.0, 0.0))) or (1.0, 0.0, 0.0)
        up = _norm3(_cross(right, look)) or (0.0, 0.0, 1.0)
        return look, up, right

    def fit(self, lo, hi):
        c = ((lo[0] + hi[0]) * 0.5, (lo[1] + hi[1]) * 0.5, (lo[2] + hi[2]) * 0.5)
        radius = 0.5 * _len(_sub(hi, lo))
        if radius < 1e-9:
            radius = 1.0
        direction = _norm3(_sub(self.eye, self.center)) or _norm3((1.6, -1.8, 1.2))
        dist = max(radius * 2.8, radius * 1.15 / math.tan(self.fov * 0.5))
        self.center = c
        self.zoom = radius * 1.15
        self.eye = _add(c, _mul(direction, dist))
        self.up = (0.0, 0.0, 1.0)
        self._clip(radius, dist)

    def look_from(self, direction):
        """Change orientation, preserving the view center, zoom and distance."""
        if not all(math.isfinite(v) for v in direction):
            raise ValueError("View direction must be finite and nonzero")
        normal = _norm3(direction)
        if normal is None:
            raise ValueError("View direction must be finite and nonzero")
        distance = max(_len(_sub(self.eye, self.center)), 1e-9)
        self.eye = _add(self.center, _mul(normal, distance))
        self.up = (0, 1 if normal[2] > 0 else -1, 0) if abs(normal[2]) > 1-1e-10 else (0, 0, 1)

    def start_turn(self, direction, now=None):
        """Blend toward ``direction`` over half a second.

        ``direction`` is the eye offset, as with ``look_from``. Every cube
        target — face, edge or corner — accepts any of the four quarter-turns
        around that view axis. The nearest one wins, and the blend takes the
        short arc.
        """
        if not all(math.isfinite(v) for v in direction):
            raise ValueError("View direction must be finite and nonzero")
        normal = _norm3(direction)
        if normal is None:
            raise ValueError("View direction must be finite and nonzero")
        look, up, right = self.frame()
        current = (right, up, look)
        target_look = _mul(normal, -1.0)
        best = None
        best_angle = None
        for candidate in _quarter_frames(target_look, _canonical_up(normal)):
            angle = _basis_angle(current, candidate)
            if best is None or angle < best_angle - 1e-8:
                best = candidate
                best_angle = angle
        if best is None:
            return
        now = time.monotonic() if now is None else float(now)
        # (right, up, look) has determinant -1. The rotation is (right, up, -look).
        self._turn = [now, 0.5, _quat_from_frame(*current), _quat_from_frame(*best)]

    def finish_turn(self):
        """Schedule the active blend to land on its next step."""
        if self._turn is not None:
            self._turn[0] = time.monotonic() - self._turn[1]

    def cancel_turn(self):
        self._turn = None

    def step_turn(self, now=None):
        """Advance the blend. Returns whether this step changed the orientation."""
        turn = self._turn
        if turn is None:
            return False
        now = time.monotonic() if now is None else float(now)
        elapsed = 0.0 if turn[1] <= 0.0 else min(1.0, max(0.0, (now - turn[0]) / turn[1]))
        if elapsed <= 0.0:
            return False
        blend = elapsed * elapsed * (3.0 - 2.0 * elapsed)
        rotation = turn[3] if elapsed >= 1.0 else _slerp(turn[2], turn[3], blend)
        right, up, look = _frame_from_quat(rotation)
        distance = max(_len(_sub(self.eye, self.center)), 1e-9)
        self.up = up
        self.eye = _add(self.center, _mul(look, -distance))
        if elapsed >= 1.0:
            self._turn = None
        return True

    def _clip(self, radius, dist):
        self.near = max(1e-4, dist * 0.01)
        self.far = max(self.near + 1e-2, dist + radius * 12.0)

    def orbit(self, ndx, ndy):
        look, up, right = self.frame()
        _ = look
        speed = 5.0
        rel = _sub(self.eye, self.center)
        rel = _rodrigues(rel, up, -ndx * speed)
        rel = _rodrigues(rel, right, -ndy * speed)
        self.up = _rodrigues(up, right, -ndy * speed)
        self.eye = _add(self.center, rel)

    def pan(self, ndx, ndy):
        look, up, right = self.frame()
        scale = self.view_scale
        offset = _add(_mul(right, -2.0 * ndx * scale), _mul(up, 2.0 * ndy * scale))
        self.eye = _add(self.eye, offset)
        self.center = _add(self.center, offset)
        _ = look

    def zoom_at(self, wheel, ndc_x, ndc_y):
        if abs(wheel) < 1e-12:
            return
        factor = math.pow(0.85, -wheel)
        origin, direction = self.ray(ndc_x, ndc_y)
        look, up, right = self.frame()
        _ = up, right
        denom = _dot(direction, look)
        if abs(denom) < 1e-8:
            hit = self.center
        else:
            t = _dot(_sub(self.center, origin), look) / denom
            hit = _add(origin, _mul(direction, t))
        if self.ortho:
            planar = _sub(hit, self.center)
            planar = _sub(planar, _mul(look, _dot(planar, look)))
            shift = _mul(planar, 1.0 - factor)
            self.eye = _add(self.eye, shift)
            self.center = _add(self.center, shift)
            self.zoom = max(self.zoom * factor, 1e-9)
            return
        self.eye = _add(hit, _mul(_sub(self.eye, hit), factor))
        self.center = _add(hit, _mul(_sub(self.center, hit), factor))

    def ray(self, ndc_x, ndc_y):
        if self.viewport:
            x, y, w, h = self.viewport
            ndc_x = (ndc_x + 1) * self.width / max(w, 1) - 2*x/max(w, 1) - 1
            ndc_y = (ndc_y + 1) * self.height / max(h, 1) - 2*(self.height-y-h)/max(h, 1) - 1
        look, up, right = self.frame()
        if self.ortho:
            origin = _add(
                self.eye,
                _add(_mul(right, ndc_x * self.aspect * self.zoom), _mul(up, ndc_y * self.zoom)),
            )
            return origin, look
        half = math.tan(self.fov * 0.5)
        direction = _norm3(
            _add(look, _add(_mul(right, half * ndc_x * self.aspect), _mul(up, half * ndc_y)))
        )
        return self.eye, direction or look

    def view_matrix(self):
        look, up, right = self.frame()
        z = _mul(look, -1.0)
        x, y = right, up
        e = self.eye
        return (
            (x[0], x[1], x[2], -_dot(x, e)),
            (y[0], y[1], y[2], -_dot(y, e)),
            (z[0], z[1], z[2], -_dot(z, e)),
            (0.0, 0.0, 0.0, 1.0),
        )

    def project(self, point):
        """Project a world point to full-window NDC, matching the render matrices."""
        world = (*point, 1.0)
        view = tuple(sum(a*b for a,b in zip(row, world)) for row in self.view_matrix())
        clip = tuple(sum(a*b for a,b in zip(row, view)) for row in self.proj_matrix())
        if clip[3] <= 1e-12:
            return None
        return clip[0]/clip[3], clip[1]/clip[3]

    def proj_matrix(self):
        asp = self.aspect
        n, f = self.near, self.far
        if self.ortho:
            z = self.zoom
            l, r, b, t = -asp * z, asp * z, -z, z
            matrix = (
                (2.0 / (r - l), 0.0, 0.0, -(r + l) / (r - l)),
                (0.0, 2.0 / (t - b), 0.0, -(t + b) / (t - b)),
                (0.0, 0.0, -2.0 / (f - n), -(f + n) / (f - n)),
                (0.0, 0.0, 0.0, 1.0),
            )
        else:
            y_max = n * math.tan(0.5 * self.fov)
            x_max = y_max * asp
            matrix = (
                (n / x_max, 0.0, 0.0, 0.0),
                (0.0, n / y_max, 0.0, 0.0),
                (0.0, 0.0, -(f + n) / (f - n), -(2.0 * f * n) / (f - n)),
                (0.0, 0.0, -1.0, 0.0),
            )
        if not self.viewport:
            return matrix
        x, y, w, h = self.viewport
        sx, sy = w/max(self.width, 1), h/max(self.height, 1)
        tx = (2*x+w)/max(self.width, 1)-1
        ty = 1-(2*y+h)/max(self.height, 1)
        return (tuple(sx*a+tx*b for a,b in zip(matrix[0],matrix[3])),
                tuple(sy*a+ty*b for a,b in zip(matrix[1],matrix[3])),
                matrix[2], matrix[3])


_PEEL_GLSL = """
uniform float u_peel;
uniform vec2 u_viewport;
uniform sampler2D t_opaque_depth;
uniform sampler2D t_peel_depth;

void peel_discard(float depth) {
    if (u_peel < 0.5)
        return;
    vec2 uv = gl_FragCoord.xy / max(u_viewport, vec2(1.0));
    float opaque_z = texture(t_opaque_depth, uv).r;
    float min_z = texture(t_peel_depth, uv).r;
    if (depth <= min_z + 1e-6 || depth >= opaque_z - 1e-6)
        discard;
}
"""

_MESH_VERT = """
#version 330
uniform mat4 u_view;
uniform mat4 u_proj;
in vec3 in_pos;
in vec3 in_n;
in vec3 in_color;
in vec2 in_uv;
out vec3 v_n;
out vec3 v_view;
out vec3 v_world;
out vec3 v_color;
out vec2 v_uv;
void main() {
    vec4 view = u_view * vec4(in_pos, 1.0);
    v_view = view.xyz;
    v_world = in_pos;
    v_n = mat3(u_view) * in_n;
    v_color = in_color;
    v_uv = in_uv;
    gl_Position = u_proj * view;
}
"""

_MESH_FRAG = """
#version 330
uniform vec3 u_light_dir;
uniform bool u_checker;
uniform bool u_wireframe;
uniform float u_alpha;
uniform bool u_section_enabled;
uniform vec3 u_section_normal;
uniform float u_section_offset;
""" + _PEEL_GLSL + """
in vec3 v_n;
in vec3 v_view;
in vec3 v_world;
in vec3 v_color;
in vec2 v_uv;
out vec4 frag;
void main() {
    if (u_section_enabled && dot(v_world, u_section_normal) > u_section_offset)
        discard;
    peel_discard(gl_FragCoord.z);
    if (u_wireframe) {
        frag = vec4(0.02, 0.02, 0.03, 1.0);
        return;
    }
    vec3 N = normalize(v_n);
    vec3 L = normalize(-u_light_dir);
    vec3 V = normalize(-v_view);
    float ndotl = abs(dot(N, L));
    vec3 H = normalize(V + L);
    float spec = 0.0;
    if (ndotl > 0.0)
        spec = 0.1 * pow(abs(dot(N, H)), 8.0);
    float a = clamp(u_alpha, 0.0, 1.0);
    vec3 albedo = v_color;
    if (u_checker && a >= 0.999) {
        ivec2 cell = ivec2(floor(v_uv * 10.0));
        float checker = float((cell.x + cell.y) & 1);
        albedo *= mix(1.0, 0.75, checker);
    }
    vec3 lit = (0.3 * ndotl + 0.6 + spec) * albedo;
    frag = vec4(lit * a, a);
}
"""

_WIRE_VERT = """
#version 330
uniform mat4 u_view;
uniform mat4 u_proj;
in vec3 in_pos;
in vec3 in_barycentric;
noperspective out vec3 v_barycentric;
void main() {
    v_barycentric = in_barycentric;
    gl_Position = u_proj * u_view * vec4(in_pos, 1.0);
}
"""

_WIRE_FRAG = """
#version 330
uniform vec3 u_color;
uniform float u_width_px;
noperspective in vec3 v_barycentric;
out vec4 frag;
void main() {
    vec3 pixel_width = max(fwidth(v_barycentric), vec3(1e-6));
    vec3 interior = smoothstep(
        vec3(0.0), pixel_width * u_width_px, v_barycentric);
    float alpha = 1.0 - min(min(interior.x, interior.y), interior.z);
    if (alpha <= 0.0)
        discard;
    frag = vec4(u_color, alpha);
}
"""

_LINE_VERT = """
#version 330
uniform mat4 u_view;
uniform mat4 u_proj;
uniform float u_radius_px;
uniform float u_aa_px;
uniform vec2 u_viewport;
in vec3 in_start;
in vec4 in_end;
in vec3 in_next;
in vec3 in_color;
flat out vec3 v_color;
noperspective out float v_edge_px;
noperspective out float v_axis_depth;
out vec3 v_world;

vec2 clipToPixel(vec4 clip, vec2 viewport) {
    vec2 ndc = clip.xy / max(abs(clip.w), 1e-12);
    return (ndc * 0.5 + 0.5) * viewport;
}

void main() {
    vec2 viewport = max(u_viewport, vec2(1.0));
    vec3 previous = in_end.xyz;
    vec3 current = in_start;
    vec3 following = in_next;
    float side = in_end.w;
    vec4 previous_clip = u_proj * u_view * vec4(previous, 1.0);
    vec4 current_clip = u_proj * u_view * vec4(current, 1.0);
    vec4 next_clip = u_proj * u_view * vec4(following, 1.0);
    vec2 previous_px = clipToPixel(previous_clip, viewport);
    vec2 current_px = clipToPixel(current_clip, viewport);
    vec2 next_px = clipToPixel(next_clip, viewport);

    bool has_previous = length(current_px - previous_px) > 1e-5;
    bool has_next = length(next_px - current_px) > 1e-5;
    vec2 tangent;
    if (has_previous && has_next)
        tangent = normalize(next_px - previous_px);
    else if (has_next)
        tangent = normalize(next_px - current_px);
    else if (has_previous)
        tangent = normalize(current_px - previous_px);
    else
        tangent = vec2(1.0, 0.0);
    vec2 normal = vec2(-tangent.y, tangent.x);
    float extent = max(u_radius_px, 0.55) + 0.5 * max(u_aa_px, 0.75);
    vec4 clip = current_clip;
    vec2 offset_px = side * normal * extent;
    clip.xy += (2.0 * offset_px / viewport) * clip.w;
    v_color = in_color;
    v_edge_px = side * extent;
    v_axis_depth = 0.5 * (current_clip.z / max(abs(current_clip.w), 1e-12)) + 0.5;
    v_world = current;
    gl_Position = clip;
}
"""

_SCREEN_DEPTH_GLSL = """
uniform float u_near;
uniform float u_far;
uniform float u_ortho;
uniform float u_view_scale;
uniform float u_depth_pull_px;
uniform mat4 u_proj;
uniform vec2 u_viewport;

float linearizeDepth(float depth) {
    float n = max(u_near, 1e-6);
    float f = max(u_far, n + 1e-4);
    if (u_ortho > 0.5)
        return mix(n, f, clamp(depth, 0.0, 1.0));
    return (n * f) / max(f - clamp(depth, 0.0, 0.999999) * (f - n), 1e-8);
}

float nonlinearizeDepth(float view_z) {
    float n = max(u_near, 1e-6);
    float f = max(u_far, n + 1e-4);
    float z = max(view_z, n);
    if (u_ortho > 0.5)
        return clamp((z - n) / (f - n), 0.0, 1.0);
    return clamp((f / (f - n)) * (1.0 - n / z), 0.0, 1.0);
}

float pulledDepth(float axis_depth) {
    if (u_depth_pull_px <= 0.0)
        return clamp(axis_depth, 0.0, 1.0);
    float view_z = linearizeDepth(axis_depth);
    float pixel_world = u_ortho > 0.5
        ? 2.0 * u_view_scale / max(u_viewport.y, 1.0)
        : 2.0 * view_z / max(abs(u_proj[1][1]) * u_viewport.y, 1e-6);
    float pull = min(max(u_depth_pull_px, 0.0) * pixel_world,
                     max(view_z - u_near, 0.0) * 0.1);
    return nonlinearizeDepth(max(view_z - pull, u_near));
}
"""

_LINE_FRAG = """
#version 330
uniform float u_radius_px;
uniform float u_aa_px;
uniform bool u_section_enabled;
uniform vec3 u_section_normal;
uniform float u_section_offset;
""" + _SCREEN_DEPTH_GLSL + """
flat in vec3 v_color;
noperspective in float v_edge_px;
noperspective in float v_axis_depth;
in vec3 v_world;
out vec4 frag;

void main() {
    if (u_section_enabled && dot(v_world, u_section_normal) > u_section_offset)
        discard;
    float radius_px = max(u_radius_px, 0.55);
    float aa_px = max(u_aa_px, 0.75);
    float alpha = clamp((radius_px - abs(v_edge_px)) / aa_px + 0.5, 0.0, 1.0);
    if (alpha <= 0.0)
        discard;

    gl_FragDepth = pulledDepth(v_axis_depth);
    frag = vec4(v_color, alpha);
}
"""

_POINT_VERT = """
#version 330
uniform mat4 u_view;
uniform mat4 u_proj;
uniform float u_radius_px;
uniform float u_aa_px;
uniform vec2 u_viewport;
in vec3 in_pos;
in vec2 in_corner;
in vec3 in_color;
flat out vec2 v_center_xy;
flat out float v_axis_depth;
flat out vec3 v_color;
flat out vec3 v_world;
void main() {
    vec2 viewport = max(u_viewport, vec2(1.0));
    vec4 clip = u_proj * u_view * vec4(in_pos, 1.0);
    vec2 ndc = clip.xy / max(abs(clip.w), 1e-12);
    v_center_xy = (ndc * 0.5 + 0.5) * viewport;
    v_axis_depth = 0.5 * (clip.z / max(abs(clip.w), 1e-12)) + 0.5;
    v_color = in_color;
    v_world = in_pos;
    float extent = max(u_radius_px, 0.55) + 0.5 * max(u_aa_px, 0.75);
    clip.xy += (2.0 * in_corner * extent / viewport) * clip.w;
    gl_Position = clip;
}
"""

_POINT_FRAG = """
#version 330
uniform float u_radius_px;
uniform float u_aa_px;
uniform bool u_section_enabled;
uniform vec3 u_section_normal;
uniform float u_section_offset;
""" + _SCREEN_DEPTH_GLSL + """
flat in vec2 v_center_xy;
flat in float v_axis_depth;
flat in vec3 v_color;
flat in vec3 v_world;
out vec4 frag;
void main() {
    if (u_section_enabled && dot(v_world, u_section_normal) > u_section_offset)
        discard;
    float dist = length(gl_FragCoord.xy - v_center_xy);
    float r = max(u_radius_px, 0.55);
    float aa = max(u_aa_px, 0.75);
    float alpha = clamp((r - dist) / aa + 0.5, 0.0, 1.0);
    if (alpha <= 0.0)
        discard;
    gl_FragDepth = pulledDepth(v_axis_depth);
    frag = vec4(v_color, alpha);
}
"""

_FLAT_VERT = """
#version 330
uniform mat4 u_view;
uniform mat4 u_proj;
in vec3 in_pos;
void main() {
    gl_Position = u_proj * u_view * vec4(in_pos, 1.0);
}
"""

_FLAT_FRAG = """
#version 330
uniform vec4 u_color;
""" + _PEEL_GLSL + """
out vec4 frag;
void main() {
    peel_discard(gl_FragCoord.z);
    float a = clamp(u_color.a, 0.0, 1.0);
    frag = vec4(u_color.rgb * a, a);
}
"""

_BLIT_VERT = """
#version 330
in vec3 in_pos;
out vec2 v_uv;
void main() {
    v_uv = in_pos.xy * 0.5 + 0.5;
    gl_Position = vec4(in_pos.xy, 0.0, 1.0);
}
"""

_BLIT_FRAG = """
#version 330
uniform sampler2D u_image;
in vec2 v_uv;
out vec4 frag;
void main() {
    frag = texture(u_image, v_uv);
}
"""

_DEPTH_COPY_FRAG = """
#version 330
uniform sampler2D u_depth;
in vec2 v_uv;
void main() {
    float d = texture(u_depth, v_uv).r;
    if (d >= 0.999)
        discard;
    gl_FragDepth = d;
}
"""

_RESOLVE_FRAG = """
#version 330
uniform sampler2D u_image;
uniform float u_ssaa;
in vec2 v_uv;
out vec4 frag;
void main() {
    ivec2 size = textureSize(u_image, 0);
    int s = max(int(u_ssaa + 0.5), 1);
    ivec2 dest = ivec2(floor(v_uv * vec2(size / s)));
    ivec2 last = max(size / s - 1, ivec2(0));
    dest = clamp(dest, ivec2(0), last);
    vec4 acc = vec4(0.0);
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) {
            if (i < s && j < s)
                acc += texelFetch(u_image, dest * s + ivec2(i, j), 0);
        }
    }
    frag = acc / float(s * s);
}
"""


def _as_scene(obj):
    from .display import DisplayScene, decode

    if isinstance(obj, DisplayScene):
        return obj
    native = getattr(obj, "_n", obj)
    dump = getattr(native, "dump_display", None)
    if dump is None:
        raise TypeError("show() expects a Part, Solid, Assembly, or DisplayScene")
    return decode(dump())


def _import_gl(ui=True):
    try:
        import numpy as np
        import pyglet

        # pyglet checks glGetError after every GL call by default (~5 us each in Python).
        # That dominates frame time with thousands of draws; opt back in with CAMBER_DEBUG_GL=1.
        # Only effective before pyglet's GL bindings are first imported.
        if not os.environ.get("CAMBER_DEBUG_GL"):
            pyglet.options.debug_api = False
        if not ui:
            return pyglet, np, None
        from .gui import UI
    except ImportError:
        raise ImportError(
            "The OpenGL viewer needs pyglet and numpy. Install with:\n"
            '  pip install "pyglet>=3.0.dev11,<4" numpy'
        )
    return pyglet, np, UI


def _selection_python(names):
    return ", ".join(json.dumps(name, ensure_ascii=False) for name in names)


def _quote_pick_name(name):
    return '"{0}"'.format(str(name).replace("\\", "\\\\").replace('"', '\\"'))


def _entity_type_tag(entity_types, name):
    if not entity_types or not name:
        return None
    if name in entity_types:
        return entity_types[name]
    base = str(name).rsplit("@", 1)[0]
    return entity_types.get(base)


def _selection_display(names, entity_types=None):
    """Footnote label with optional 3-letter type tags; clipboard uses _selection_python."""
    parts = []
    for name in names:
        quoted = _quote_pick_name(name)
        tag = _entity_type_tag(entity_types, name)
        if tag:
            parts.append("{0}:{1}".format(tag, quoted))
        else:
            parts.append(quoted)
    return ", ".join(parts)


def merged_entity_types(packeds):
    types = {}
    for packed in packeds or ():
        if packed:
            types.update(packed.get("entity_types") or {})
    return types


def _mat4(m, np):
    return tuple(np.asarray(m, dtype="f4").T.ravel().tolist())


def world_per_pixel(camera, height=None):
    """World size of one pixel at the look-at plane (same as the Polyscope overlays)."""
    h = float(height if height is not None else
              camera.viewport[3] if camera.viewport else camera.height)
    return 2.0 * float(camera.view_scale) / float(max(int(h), 1))


def overlay_radii(camera, height=None):
    """World equivalents of the desired screen-space line and point radii."""
    wpp = world_per_pixel(camera, height)
    if camera.ortho:
        return wpp * _EDGE_PX_ORTHO, wpp * _POINT_PX_ORTHO, wpp
    return wpp * _EDGE_PX_PERSPECTIVE, wpp * _POINT_PX_PERSPECTIVE, wpp


def pick_radii(camera, height=None):
    """World pick radius for points and curves (screen pixels at the look-at plane)."""
    wpp = world_per_pixel(camera, height)
    radius = _pick.PICK_PX * wpp
    return radius, radius


def point_proxy_aliases(packed, name):
    """All named points represented by the same deterministic drawable proxy."""
    proxy = packed.get("point_proxy_by_name", {}).get(name, name)
    return packed.get("point_aliases", {}).get(proxy, ())


def _curve_adjacent_patches(name):
    """Qualified patch names encoded by a ``[patch_a,patch_b]`` edge name."""
    curve_name = (name or "").rsplit("@", 1)[0]
    owner, local = _naming.parse_qualified(curve_name)
    start = local.find("[")
    end = local.find("]", start + 1)
    if start < 0 or end < 0:
        return ()
    patches = [part.strip() for part in local[start + 1:end].split(",", 1)]
    if len(patches) != 2 or not all(patches):
        return ()
    return tuple(_naming.qualify(owner, patch) for patch in patches)


def pick_name(packed, origin, direction, point_r, curve_r, packeds=None, clip_plane=None, hidden=()):
    """Return the nearest visible named point, curve, or surface patch."""
    scenes = list(packeds) if packeds is not None else (packed,)
    hidden = hidden or ()
    cat_name = None
    cat_kind = None
    cat_depth = float("inf")
    cat_scene = None
    surf_name = None
    surf_depth = float("inf")
    for scene in scenes:
        if scene is None:
            continue
        catalog, catalog_index = visible_catalog(scene, hidden)
        name, kind, depth = _pick.nearest_hit(
            catalog, origin, direction, point_r, curve_r, catalog_index, clip_plane)
        if name:
            pri = 0 if kind == _pick.KIND_POINT else 1
            best_pri = 0 if cat_kind == _pick.KIND_POINT else 1
            if cat_name is None or (pri, depth) < (best_pri, cat_depth):
                cat_name, cat_kind, cat_depth, cat_scene = name, kind, depth, scene
        if scene.get("triangle_cache") is None and scene.get("mesh_pos") is not None:
            scene["triangle_cache"] = build_triangle_cache(scene["mesh_pos"], scene["mesh_idx"])
        fi, dist = first_visible_triangle(scene, origin, direction, hidden, clip_plane)
        if fi >= 0 and dist < surf_depth:
            surf_depth = dist
            surf_name = scene["face_names"][fi]
    picked_name = cat_name
    if cat_name and cat_kind == _pick.KIND_POINT and cat_scene is not None:
        cat_name = cat_scene.get("point_proxy_by_name", {}).get(cat_name, cat_name)
    tolerance = point_r if cat_kind == _pick.KIND_POINT else curve_r
    adjacent = surf_name in _curve_adjacent_patches(picked_name)
    if cat_name and (
            adjacent
            or cat_depth <= surf_depth + max(float(tolerance), 1e-9)):
        return cat_name
    return surf_name


def show(obj, title="Camber"):
    from .host import run_solid
    run_solid(obj, title)

