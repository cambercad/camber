"""camber — GeoAPI for Python (sketch, extrude, revolve, loft, boolean, mesh export).

The API is meant to feel like numpy: snake_case, tuples or vec2/vec3, Frame poses,
and + / - / & on solids.

A CadQuery-shaped fluent wrapper lives in ``camber.cqcompat``
(``from camber.cqcompat import Workplane``).
The OpenGL viewer and image rendering require ``cambercad[view]``.
"""

from .vec import vec2, vec3
from .geom import (
    RayHit,
    convex_hull,
    is_ccw,
    point_in_polygon,
    signed_area,
    tessellate_bezier,
    text_outlines,
    triangulate,
    xy_footprint,
)
from .api import (
    BOOLEAN_SUBTRACT,
    BOOLEAN_INTERSECT,
    BOOLEAN_UNION,
    Assembly,
    AssemblyLeaf,
    AssemblySolveResult,
    MateResidual,
    Interference,
    AssemblyAxisDatum,
    AssemblyOccurrence,
    AssemblyPart,
    AssemblyPlaneDatum,
    AssemblyPointDatum,
    Curve3D,
    EntityName,
    Frame,
    LoftOptions,
    Part,
    PartOperation, AssemblyConstraint, AssemblyConstraintDatum,
    ProjectedSketch,
    Sketch,
    SketchCurve,
    Solid,
    Surface,
    frame_from_axis,
    progress_log_enabled,
    set_progress_log,
)

def show(obj, *, title="Camber", colors=None, checker=None, edges=True, points=True, quality="high", fps=False):
    """Open the CAD viewer with optional colors, overlays, quality, and FPS display.

    ``edges`` and ``points`` toggle the named geometry overlays. ``quality`` can
    be ``"high"``, ``"balanced"``, or ``"fast"``. ``checker=True`` shows UV checks
    with any palette; ``None`` enables them only when custom colors are absent.
    """
    from .host import run_solid
    run_solid(obj, title=title, colors=colors, checker=checker, edges=edges, points=points, quality=quality, fps=fps)

from .render import render_views, render_image, get_backend
from .inspection import section, Section, Measurement
from .floorplans import floor_plan, FloorPlan, DimensionStyle
from . import modeling
from .modeling import load_component
from .scene_cache import cached_scene

__all__ = [
    "Part", "PartOperation", "AssemblyConstraint", "AssemblyConstraintDatum", "Sketch", "SketchCurve", "Solid", "Surface", "ProjectedSketch", "Frame", "Curve3D", "LoftOptions",
    "AssemblySolveResult", "MateResidual", "Interference", "Assembly", "AssemblyLeaf", "AssemblyOccurrence", "AssemblyPart", "AssemblyPointDatum", "AssemblyAxisDatum", "AssemblyPlaneDatum",
    "vec2", "vec3", "EntityName", "show", "render_views", "render_image", "get_backend", "frame_from_axis",
    "section", "Section", "Measurement", "floor_plan", "FloorPlan", "DimensionStyle",
    "BOOLEAN_UNION", "BOOLEAN_SUBTRACT", "BOOLEAN_INTERSECT",
    "RayHit", "triangulate", "signed_area", "is_ccw", "point_in_polygon",
    "convex_hull", "tessellate_bezier", "text_outlines",
    "xy_footprint",
    "set_progress_log", "progress_log_enabled",
    "modeling", "load_component", "cached_scene",
]
