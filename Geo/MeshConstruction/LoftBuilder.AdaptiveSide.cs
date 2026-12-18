using System;
using System.Collections.Generic;
using Curves;
using GeoCore;
using GeoMeta;
using NURBS;

namespace Geo;

public static partial class LoftBuilder
{
    /// <summary>
    /// Mesh one closed side from the adaptive surface leaves. A global U×V grid
    /// repeats every local split across the whole surface, so it emits more
    /// triangles than the deviation bound requires.
    /// </summary>
    /// <returns>The number of face groups emitted, or 0 when the grid path must be used.</returns>
    private static int TryEmitAdaptiveSurfaceLoft(
        CoordinateConverter converter,
        List<LoftPreparedProfile> prepared,
        double deviation,
        List<Vec3D> vertices,
        List<Vec3D> normals,
        List<Vec2D> uv,
        List<Rat3Hybrid> precisePositions,
        List<Tri> triangles,
        List<int> triangleGroups,
        Dictionary<int, string> triangleGroupToName,
        MeshOutput output,
        string loftName,
        int baseGroupIndex,
        IReadOnlyList<CoordinateSystem> systems,
        IReadOnlyList<List<Vec2D>> polys)
    {
        if (output.LoftSideSupportFactory?.Invoke() is not BSplineSurface surface)
            return 0;
        // The section is closed in U, so the splitter keeps one seam edge.
        var adaptive = AdaptiveSurfaceSplitter.TriangulateAdaptive(surface, maxDeviation: deviation, noNormals: true, closedU: true);
        if (adaptive.UV == null || adaptive.UV.Count != adaptive.Points.Count || adaptive.Triangles.Count == 0)
            return 0;

        // End sections are construction planes. Their rim is the section curve in
        // the section's own frame, exactly as the grid path builds it, so each cap
        // is exactly planar and shares these rational points with the side.
        var startFrame = new PreciseFrameTransform(converter, systems[0]);
        var endFrame = new PreciseFrameTransform(converter, systems[^1]);
        Rat3Hybrid SectionPoint(LoftPreparedProfile profile, CoordinateSystem system, PreciseFrameTransform frame, double u)
        {
            var local = profile.MatchedCurve.EvaluateUniform(u == 1 ? 0 : u) - system.Origin;
            return frame.Transform(new Vec3D(Vec3DOps.Dot(local, system.X), Vec3DOps.Dot(local, system.Y), 0));
        }

        var indexOf = new Dictionary<(long U, long V), int>();
        var localVertices = new List<Vec3D>();
        var localPrecise = new List<Rat3Hybrid>();
        var localUv = new List<Vec2D>();

        int Vertex(double u, double v)
        {
            var key = (BitConverter.DoubleToInt64Bits(u), BitConverter.DoubleToInt64Bits(v));
            if (indexOf.TryGetValue(key, out int existing))
                return existing;
            // U=0 and U=1 are the same curve, so both evaluate at U=0 and
            // produce the same rational point.
            double evalU = u == 1 ? 0 : u;
            var precise = v == 0 ? SectionPoint(prepared[0], systems[0], startFrame, u)
                : v == 1 ? SectionPoint(prepared[^1], systems[^1], endFrame, u)
                : MeshConstructionHelpers.ToPrecise(converter, surface.Evaluate(evalU, v));
            int index = localVertices.Count;
            localVertices.Add(converter.Convert(precise));
            localUv.Add(new Vec2D(u, v));
            localPrecise.Add(precise);
            indexOf.Add(key, index);
            return index;
        }

        var map = new int[adaptive.Points.Count];
        for (int i = 0; i < map.Length; i++)
            map[i] = Vertex(adaptive.UV[i].X, adaptive.UV[i].Y);

        var localTriangles = new List<Tri>(adaptive.Triangles.Count);
        foreach (var tri in adaptive.Triangles)
            localTriangles.Add(new Tri(map[tri.A], map[tri.B], map[tri.C]));
        if (localTriangles.Count == 0)
            return 0;

        // The cap rims are the boundary edges of the side mesh at V=0 and V=1.
        // The seam is one edge, so each rim is one chain from the U=0 corner
        // to the U=1 corner of that row.
        var boundary = new HashSet<(int From, int To)>();
        foreach (var tri in localTriangles)
        {
            void Edge(int from, int to)
            {
                if (!boundary.Remove((to, from)))
                    boundary.Add((from, to));
            }
            Edge(tri.A, tri.B);
            Edge(tri.B, tri.C);
            Edge(tri.C, tri.A);
        }
        int[] Rim(double v)
        {
            var next = new Dictionary<int, int>();
            var hasPrevious = new HashSet<int>();
            foreach (var edge in boundary)
            {
                if (localUv[edge.From].Y != v || localUv[edge.To].Y != v) continue;
                next[edge.From] = edge.To;
                hasPrevious.Add(edge.To);
            }
            int first = -1;
            foreach (int vertex in next.Keys)
                if (!hasPrevious.Contains(vertex)) { first = vertex; break; }
            if (first < 0)
                return null;
            var chain = new List<int>(next.Count + 1) { first };
            int cursor = first;
            while (next.TryGetValue(cursor, out cursor))
                chain.Add(cursor);
            return chain.Count >= 3 && chain.Count == next.Count + 1 ? chain.ToArray() : null;
        }
        int[] start = Rim(0);
        int[] end = Rim(1);
        if (start == null || end == null)
            return 0;

        // A knot of full multiplicity is a crease between two matched sides. Its
        // vertices keep one position but get one normal per side, so shading
        // never blends across the crease.
        var creaseU = new HashSet<double>();
        double[] knots = surface.KnotsU;
        for (int i = 0; i < knots.Length;)
        {
            int j = i;
            while (j < knots.Length && knots[j] == knots[i]) j++;
            if (j - i >= surface.DegreeU && knots[i] > 0 && knots[i] < 1)
                creaseU.Add(knots[i]);
            i = j;
        }

        var emitted = new Dictionary<(int Vertex, bool FromLeft), int>();
        int Emit(int local, bool fromLeft)
        {
            double u = localUv[local].X;
            fromLeft &= creaseU.Contains(u);
            if (emitted.TryGetValue((local, fromLeft), out int existing))
                return existing;
            int index = vertices.Count;
            vertices.Add(localVertices[local]);
            uv.Add(localUv[local]);
            precisePositions.Add(localPrecise[local]);
            normals.Add(surface.EvaluateNormal(u, localUv[local].Y, fromLeft).Normalized());
            emitted.Add((local, fromLeft), index);
            return index;
        }

        // Each matched boundary curve owns an equal U span of the surface.
        var names = MatchedSideNames(prepared[0], loftName);
        int sideCount = names.Length;
        foreach (var tri in localTriangles)
        {
            double centerU = (localUv[tri.A].X + localUv[tri.B].X + localUv[tri.C].X) / 3;
            triangles.Add(new Tri(
                Emit(tri.A, localUv[tri.A].X > centerU),
                Emit(tri.B, localUv[tri.B].X > centerU),
                Emit(tri.C, localUv[tri.C].X > centerU)));
            triangleGroups.Add(baseGroupIndex + Math.Min(sideCount - 1, (int)(centerU * sideCount)));
        }

        output.LoftSideDomains = new Dictionary<string, ParametricRange>();
        for (int face = 0; face < sideCount; face++)
        {
            triangleGroupToName[baseGroupIndex + face] = names[face];
            output.LoftSideDomains.Add(names[face],
                new ParametricRange((double)face / sideCount, (double)(face + 1) / sideCount, 0, 1));
        }

        Vec2D[] Sketch(int[] loop, CoordinateSystem frame)
        {
            var sketch = new Vec2D[loop.Length];
            for (int i = 0; i < loop.Length; i++)
            {
                var delta = localVertices[loop[i]] - frame.Origin;
                sketch[i] = new Vec2D(Vec3DOps.Dot(delta, frame.X), Vec3DOps.Dot(delta, frame.Y));
            }
            return sketch;
        }
        Rat3Hybrid[] Exact(int[] loop)
        {
            var rim = new Rat3Hybrid[loop.Length];
            for (int i = 0; i < loop.Length; i++)
                rim[i] = localPrecise[loop[i]];
            return rim;
        }

        // The end rim walk follows the side boundary. The cap emitter treats
        // flipWinding as "loop order is already opposite that boundary", which
        // is how the regular grid stores its end profile.
        Array.Reverse(end);
        EmitLoftEndCaps(output, loftName, systems, polys,
            Sketch(start, systems[0]), Exact(start), Sketch(end, systems[^1]), Exact(end),
            null, LoftCapTriangulationMode.Robust, baseGroupIndex + sideCount,
            converter, vertices, normals, uv, precisePositions, triangles, triangleGroups, triangleGroupToName);
        return sideCount + 2;
    }
}
