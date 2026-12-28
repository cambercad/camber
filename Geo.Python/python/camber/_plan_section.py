"""Horizontal contour extraction from closed tessellated solids."""
from collections import defaultdict


def section_loops(solid, z):
    vertices, triangles = solid.mesh()
    segments = set()
    for triangle in triangles:
        points = [vertices[i] for i in triangle]
        hits = []
        for a, b in zip(points, points[1:] + points[:1]):
            if (a[2] > z) == (b[2] > z):
                continue
            # Canonical interpolation order on a shared edge.
            if a[2] > b[2]:
                a, b = b, a
            t = (z - a[2]) / (b[2] - a[2])
            hits.append(tuple(round(a[i] + t * (b[i] - a[i]), 6) for i in range(2)))
        if hits and hits[0] != hits[1]:
            # A tangent edge hit from both sides has no area at the cut.
            segments.symmetric_difference_update([tuple(sorted(hits))])

    edges = defaultdict(set)
    for a, b in segments:
        edges[a].add(b)
        edges[b].add(a)
    if any(len(neighbors) % 2 for neighbors in edges.values()):
        raise ValueError(f"open contour in floor plan at elevation {z:g}; use a closed solid")

    loops = []
    while edges:
        start = min(edges)
        loop = [start]
        while True:
            a = loop[-1]
            b = min(edges[a])
            edges[a].remove(b)
            edges[b].remove(a)
            if not edges[a]:
                del edges[a]
            if not edges[b]:
                del edges[b]
            if b == start:
                break
            loop.append(b)
        if len(loop) >= 3:
            loops.append(tuple(loop))
    return tuple(loops)
