"""Headless, dimensioned XY floor plans in model units."""
from dataclasses import dataclass
from math import cos, isfinite, radians, sin
from pathlib import Path

from .api import Assembly, Solid
from ._plan_section import section_loops


def _point(value):
    p = tuple(map(float, value))
    if len(p) != 2 or not all(map(isfinite, p)):
        raise ValueError("expected a finite XY point")
    return p


def _positive(value, name):
    value = float(value)
    if not isfinite(value) or value <= 0:
        raise ValueError(f"{name} must be finite and positive")
    return value


def _svg_path(points, closed=False):
    return "M" + "L".join(f"{x:.12g},{-y:.12g}" for x, y in points) + ("Z" if closed else "")


@dataclass(frozen=True)
class DimensionStyle:
    """Dimension appearance in paper millimetres, independent of model scale.

    Choose ticks or arrows and above-line or inline text. ``precision=None``
    uses significant digits; otherwise it sets the number of decimal places.
    A prefix or suffix changes labels without converting the model units.
    """

    marker: str = "tick"
    text_position: str = "above"
    text_size: float = 1.9
    precision: int | None = None
    decimal_separator: str = "."
    prefix: str = ""
    suffix: str = ""

    def __post_init__(self):
        if self.marker not in ("tick", "arrow") or self.text_position not in ("above", "inline"):
            raise ValueError("use tick or arrow markers and above or inline text")
        if not isfinite(self.text_size) or self.text_size <= 0:
            raise ValueError("text_size must be finite and positive")
        if self.precision is not None and (type(self.precision) is not int or not 0 <= self.precision <= 9):
            raise ValueError("precision must be None or an integer between 0 and 9")
        if self.decimal_separator not in (".", ","):
            raise ValueError("decimal_separator must be '.' or ','")

    def format_value(self, distance: float) -> str:
        """Format a distance in model units without changing its value."""
        value = f"{distance:.8g}" if self.precision is None else f"{distance:.{self.precision}f}"
        return self.prefix + value.replace(".", self.decimal_separator) + self.suffix


class FloorPlan:
    """Snapshot of an XY cut with editable, non-driving drawing annotations.

    Construct with :func:`floor_plan`. ``regions`` contains one tuple of closed
    contours per intersected solid; contours omit the repeated closing vertex.
    Nested contours use even-odd fill. Separate solids are not Boolean-unioned.
    """

    def __init__(self, elevation, regions):
        self._elevation = elevation
        self._regions = regions
        self._annotations = []

    @property
    def elevation(self):
        return self._elevation

    @property
    def regions(self):
        return self._regions

    def add_path(self, points, *, closed=False, style="line"):
        """Add XY linework. Styles: line, context, hidden, glazing."""
        points = tuple(map(_point, points))
        if style not in ("line", "context", "hidden", "glazing") or len(points) < (3 if closed else 2):
            raise ValueError("invalid floor-plan path or style")
        self._annotations.append(("path", (points, closed, style)))
        return self

    def add_label(self, at, text, *, size=2.5, align="middle", bold=False):
        """Add unrotated text. ``size`` is the printed text height in mm."""
        if align not in ("start", "middle", "end"):
            raise ValueError("align must be start, middle or end")
        self._annotations.append(("label", (_point(at), str(text), _positive(size, "size"), align, bold)))
        return self

    def add_dimension(self, start, end, *, axis, at, text=None, style=None,
                      source=None, source_position="above"):
        """Dimension the X or Y separation between two model-space XY points.

        ``at`` is the transverse coordinate of the dimension line. Witness
        lines join the supplied points to it. Text defaults to model units.
        Pass a DimensionStyle to override the sheet's style for this dimension.
        Optional ``source`` text is printed on a separate line relative to the
        value (``source_position="above"`` or ``"below"``), even on rotated labels.
        """
        a, b = _point(start), _point(end)
        if axis not in ("x", "y"):
            raise ValueError("axis must be x or y")
        i = axis == "y"
        at = float(at)
        if not isfinite(at) or a[i] == b[i]:
            raise ValueError("dimension needs finite placement and distinct endpoints along its axis")
        if style is not None and not isinstance(style, DimensionStyle):
            raise TypeError("style must be a DimensionStyle")
        if source_position not in ("above", "below"):
            raise ValueError("source_position must be above or below")
        self._annotations.append(("dimension", (
            a, b, i, at, str(text) if text is not None else None, style,
            str(source) if source is not None else None, source_position,
        )))
        return self

    def add_door(self, hinge, closed_tip, *, swing=90):
        """Draw a leaf and swing symbol, with positive rotation CCW in world XY."""
        x, y = _point(hinge)
        tx, ty = _point(closed_tip)
        swing = float(swing)
        if not isfinite(swing) or abs(swing) > 360 or (x, y) == (tx, ty):
            raise ValueError("door symbol needs a nonzero leaf and a swing between -360 and 360 degrees")
        dx, dy = tx - x, ty - y
        arc = []
        for i in range(25):
            t = radians(swing * i / 24)
            arc.append((x + dx * cos(t) - dy * sin(t), y + dx * sin(t) + dy * cos(t)))
        self._annotations.append(("door", ((x, y), tuple(arc), swing)))
        return self

    def save_svg(self, path, *, scale=100, mm_per_unit=1, title="Floor plan", bounds=None,
                 dimension_style=None, show_doors=True, show_dimensions=True):
        """Write SVG and return its Path. E.g. scale=100 prints at 1:100.

        Set ``mm_per_unit`` for models not authored in millimetres. Optional
        ``bounds=(xmin, ymin, xmax, ymax)`` fixes the page in model coordinates.
        Otherwise the page fits the cut and visible annotations with a print
        margin. Hiding doors or dimensions does not alter the cut geometry.
        """
        unit = _positive(scale, "scale") / _positive(mm_per_unit, "mm_per_unit")
        from ._plan_svg import plan_svg

        style = DimensionStyle() if dimension_style is None else dimension_style
        if not isinstance(style, DimensionStyle):
            raise TypeError("dimension_style must be a DimensionStyle")
        excluded = ({"door"} if not show_doors else set()) | ({"dimension"} if not show_dimensions else set())
        visible = ((kind, data) for kind, data in self._annotations if kind not in excluded)
        path = Path(path)
        path.write_text(plan_svg(self.regions, visible, unit, str(title), bounds, style), encoding="utf-8")
        return path


def floor_plan(obj, *, elevation):
    """Slice a Solid, Assembly in its current pose, or iterable of solids in XY.

    Geometry is tessellated at the source solids' mesh precision. At an exact
    horizontal face, the cut uses the material immediately above it. Objects
    not intersecting the plane are omitted. No model or assembly is modified.
    Glazing, door swings and drawing dimensions are explicit annotations.
    """
    z = float(elevation)
    if not isfinite(z):
        raise ValueError("elevation must be finite")
    if isinstance(obj, Assembly):
        solids = (leaf.solid for leaf in obj.leaves())
    elif isinstance(obj, Solid):
        solids = (obj,)
    else:
        try:
            solids = iter(obj)
        except TypeError:
            raise TypeError("floor_plan requires a Solid, an Assembly, or an iterable of solids") from None
    regions = []
    for solid in solids:
        if not isinstance(solid, Solid):
            raise TypeError("floor_plan only accepts Solid geometry")
        lo, hi = solid.bounds()
        if lo[2] <= z < hi[2]:
            loops = section_loops(solid, z)
            if loops:
                regions.append(loops)
    return FloorPlan(z, tuple(regions))
