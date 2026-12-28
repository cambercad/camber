"""Print-scale SVG serialization for floor plan drawings."""
from html import escape
from math import isfinite

from .floorplans import _svg_path


def plan_svg(regions, annotations, unit, title, bounds, dimension_style):
    svg = []
    extent = []

    def path(points, style, closed=False):
        extent.extend(points)
        svg.append(f'<path class="{style}" d="{_svg_path(points, closed)}"/>')

    def label(point, text, size, align, bold=False, vertical=False):
        x, y = point
        h = size * unit
        width = len(text) * h * 0.65
        left = x - {"start": 0, "middle": width / 2, "end": width}[align]
        extent.extend(((x - h, y - width / 2), (x + h, y + width / 2)) if vertical
                      else ((left, y - h / 3), (left + width, y + h)))
        rotate = f' transform="rotate(-90 {x:.12g} {-y:.12g})"' if vertical else ""
        weight = "bold" if bold else "normal"
        svg.append(f'<text x="{x:.12g}" y="{-y:.12g}" text-anchor="{align}" font-size="{h:.12g}" '
                   f'font-weight="{weight}"{rotate}>{escape(text)}</text>')

    def door(hinge, arc, swing):
        if swing:
            path(arc, "context")
        path((hinge, arc[-1]), "line")

    def dimension(a, b, vertical, at, text, override, source, source_position):
        def xy(u, v):
            return (v, u) if vertical else (u, v)

        style = dimension_style if override is None else override
        lo, hi = sorted((a[vertical], b[vertical]))
        text = style.format_value(hi - lo) if text is None else text
        half_text = (len(text) * style.text_size * 0.325 + 0.45) * unit
        outside = hi - lo < 2 * half_text + 2 * unit
        for p in (a, b):
            u, v = p[vertical], p[not vertical]
            if v != at:
                sign = 1 if at > v else -1
                gap = min(0.65 * unit, abs(at - v) / 2)
                path((xy(u, v + sign * gap), xy(u, at + sign * 0.85 * unit)), "dim")
            if style.marker == "arrow":
                sign = (1 if u == lo else -1) * (-1 if outside else 1)
                tail = u + sign * 1.7 * unit
                path((xy(tail, at - 0.43 * unit), xy(u, at), xy(tail, at + 0.43 * unit)), "dim")
            else:
                x, y = xy(u, at)
                tick = 0.47 * unit
                path(((x - tick, y - tick), (x + tick, y + tick)), "tick")
        center = hi + half_text + 1.5 * unit if outside else (lo + hi) / 2
        extension = (1.7 if outside and style.marker == "arrow" else 0.55) * unit
        left = lo - extension
        right = center + half_text if outside else hi + extension
        if style.text_position == "inline":
            path((xy(left, at), xy(center - half_text, at)), "dim")
            if not outside:
                path((xy(center + half_text, at), xy(right, at)), "dim")
            offset = (0.32 if vertical else -0.32) * style.text_size * unit
        else:
            path((xy(left, at), xy(right, at)), "dim")
            offset = (-0.75 if vertical else 0.75) * unit
        label(xy(center, at + offset), text, style.text_size, "middle", vertical=vertical)
        if source:
            gap = (style.text_size + 0.35) * unit
            sign = 1 if source_position == "above" else -1
            label(xy(center, at + offset + sign * (-gap if vertical else gap)),
                  source, style.text_size * 0.72, "middle", vertical=vertical)

    for loops in regions:
        extent.extend(p for loop in loops for p in loop)
        d = "".join(_svg_path(loop, closed=True) for loop in loops)
        svg.append(f'<path class="cut" d="{d}"/>')
    methods = {"path": path, "label": label, "dimension": dimension, "door": door}
    for kind, args in annotations:
        methods[kind](*args)

    if bounds is None:
        if not extent:
            raise ValueError("empty floor plan: add annotations or explicit bounds to export")
        x, y = zip(*extent)
        margin = 6 * unit
        bounds = min(x) - margin, min(y) - margin, max(x) + margin, max(y) + margin
    x0, y0, x1, y1 = map(float, bounds)
    if not all(map(isfinite, (x0, y0, x1, y1))) or x1 <= x0 or y1 <= y0:
        raise ValueError("bounds must specify a finite, nonempty XY rectangle")
    w, h = x1 - x0, y1 - y0
    return (
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{w / unit:.12g}mm" height="{h / unit:.12g}mm" '
        f'viewBox="{x0:.12g} {-y1:.12g} {w:.12g} {h:.12g}" role="img">\n<title>{escape(title)}</title>\n'
        '<style>\npath{fill:none;stroke:#252a30;stroke-linejoin:round}\n'
        f'.cut{{fill:#62696f;fill-rule:evenodd;stroke-width:{0.25 * unit:g}}}\n'
        f'.line{{stroke-width:{0.19 * unit:g}}}.context{{stroke:#666e76;stroke-width:{0.13 * unit:g}}}\n'
        f'.hidden{{stroke:#6f7780;stroke-width:{0.16 * unit:g};stroke-dasharray:{unit:g} {0.65 * unit:g}}}\n'
        f'.glazing{{stroke:#476470;stroke-width:{0.2 * unit:g}}}\n'
        f'.dim{{stroke-width:{0.11 * unit:g}}}.tick{{stroke-width:{0.22 * unit:g}}}\n'
        f'text{{fill:#20262c;font-family:Arial,sans-serif;paint-order:stroke;stroke:white;stroke-width:{0.3 * unit:g}}}\n'
        f'</style>\n<rect x="{x0:.12g}" y="{-y1:.12g}" width="{w:.12g}" height="{h:.12g}" fill="white"/>\n'
        + "\n".join(svg) + "\n</svg>\n"
    )
