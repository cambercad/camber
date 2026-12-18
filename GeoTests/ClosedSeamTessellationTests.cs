using GeoCore;
using NURBS;

namespace GeoTests;

public class ClosedSeamTessellationTests
{
    // One end is a smooth circle, the other a wavy one. The patches next to
    // the two copies of the closed edge need very different subdivisions.
    private static readonly double[] LoopKnots = { 0, 0, 0, 0, 1 / 6.0, 2 / 6.0, 3 / 6.0, 4 / 6.0, 5 / 6.0, 1, 1, 1, 1 };
    private static readonly double[] RampKnots = { 0, 0, 1, 1 };

    private static Vec3D[][] Rows()
    {
        Vec3D Ring(int index, double wave, double height)
        {
            double angle = 2 * Math.PI * (index % 8) / 8;
            double radius = 20 + (index % 2 == 0 ? 0 : wave);
            return new Vec3D(radius * Math.Cos(angle), radius * Math.Sin(angle), height);
        }
        return new[]
        {
            Enumerable.Range(0, 9).Select(j => Ring(j, 0, 0)).ToArray(),
            Enumerable.Range(0, 9).Select(j => Ring(j, 15, 40)).ToArray(),
        };
    }

    private static BSplineSurface Surface(bool closedU)
    {
        var rows = Rows();
        if (!closedU)
            return new BSplineSurface(1, 3, rows, RampKnots, LoopKnots);
        var transposed = Enumerable.Range(0, 9).Select(j => new[] { rows[0][j], rows[1][j] }).ToArray();
        return new BSplineSurface(3, 1, transposed, LoopKnots, RampKnots);
    }

    private static (Dictionary<(long, long), int> Key, Dictionary<(int, int), int> Edges, int Zero, int Collapsed)
        Analyze(TriangulatedGeometryWithBorder mesh, bool closedU)
    {
        var key = new Dictionary<(long, long), int>();
        int Canonical(int vertex)
        {
            var uv = mesh.UV[vertex];
            double u = closedU && uv.X == 1 ? 0 : uv.X;
            double v = !closedU && uv.Y == 1 ? 0 : uv.Y;
            var id = (BitConverter.DoubleToInt64Bits(u), BitConverter.DoubleToInt64Bits(v));
            if (!key.TryGetValue(id, out int index))
                key.Add(id, index = key.Count);
            return index;
        }
        var edges = new Dictionary<(int, int), int>();
        int zero = 0, collapsed = 0;
        foreach (var tri in mesh.Triangles)
        {
            var a = mesh.Points[tri.A]; var b = mesh.Points[tri.B]; var c = mesh.Points[tri.C];
            if (Vec3DOps.Cross(b - a, c - a).LengthSquared() == 0) zero++;
            int[] ids = { Canonical(tri.A), Canonical(tri.B), Canonical(tri.C) };
            if (ids[0] == ids[1] || ids[1] == ids[2] || ids[0] == ids[2]) { collapsed++; continue; }
            for (int i = 0; i < 3; i++)
            {
                var edge = (ids[i], ids[(i + 1) % 3]);
                edges[edge] = edges.GetValueOrDefault(edge) + 1;
            }
        }
        return (key, edges, zero, collapsed);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void ClosedDirectionIsOneEdgeWithoutDegenerateTriangles(bool closedU)
    {
        var mesh = AdaptiveSurfaceSplitter.TriangulateAdaptive(Surface(closedU), maxDeviation: 0.05, noNormals: true,
            closedU: closedU, closedV: !closedU);
        var (key, edges, zero, collapsed) = Analyze(mesh, closedU);
        Assert.Equal(0, zero);
        Assert.Equal(0, collapsed);

        var parameter = key.ToDictionary(pair => pair.Value, pair => pair.Key);
        foreach (var (edge, count) in edges)
        {
            Assert.Equal(1, count);
            if (edges.ContainsKey((edge.Item2, edge.Item1)))
                continue;
            // Only the open ramp ends may have a free edge.
            var from = parameter[edge.Item1];
            var to = parameter[edge.Item2];
            double a = BitConverter.Int64BitsToDouble(closedU ? from.Item2 : from.Item1);
            double b = BitConverter.Int64BitsToDouble(closedU ? to.Item2 : to.Item1);
            Assert.True(a == b && (a == 0 || a == 1), "free edge away from the open ramp ends");
        }
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void WithoutTheClosedFlagTheSeamCopiesDisagree(bool closedU)
    {
        // Control: proves the surface really needs the closed handling.
        var mesh = AdaptiveSurfaceSplitter.TriangulateAdaptive(Surface(closedU), maxDeviation: 0.05, noNormals: true);
        var (_, edges, zero, collapsed) = Analyze(mesh, closedU);
        bool unmatched = edges.Any(pair => pair.Value != 1 || !edges.ContainsKey((pair.Key.Item2, pair.Key.Item1)));
        Assert.True(zero > 0 || collapsed > 0 || unmatched);
    }
}
