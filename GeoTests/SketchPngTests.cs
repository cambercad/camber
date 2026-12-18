using System.IO.Compression;
using System.Text;
using Curves;
using Geo;
using GeoCore;
using GeoSolver;
using GeoSolver.Sketcher;

namespace GeoTests;

public class SketchPngTests : IDisposable
{
    public void Dispose() => GeoAPI.Clear(resetNameCounters: false);

    [Fact]
    public void SquareSketch_IsSquare_WithWhiteInteriorAndBlueStroke()
    {
        var api = new GeoAPI(new Box3D(new Vec3D(-10), new Vec3D(10)), 0.01);
        var sketch = api.GetPlotterSketcher(DefaultPlanes.OriginXY, "square");
        sketch.AddRectangle(new Vec2D(0.5, 0.5), 1, 1);

        string path = TempPng();
        try
        {
            string written = api.SavePngFile(sketch, path, 200);
            Assert.Equal(Path.GetFullPath(path), written);
            var (w, h, rgb) = ReadPng(path);
            Assert.Equal(200, w);
            Assert.Equal(200, h);
            AssertNearWhite(rgb, w / 2, h / 2, w);
            Assert.True(CountBlue(rgb) > 50);
        }
        finally
        {
            File.Delete(path);
        }
    }

    [Fact]
    public void WideSketch_UsesSketchAspect()
    {
        var api = new GeoAPI(new Box3D(new Vec3D(-10), new Vec3D(10)), 0.01);
        var sketch = api.GetPlotterSketcher(DefaultPlanes.OriginXY, "wide");
        sketch.AddRectangle(new Vec2D(0, 0), 4, 1);

        string path = TempPng();
        try
        {
            api.SavePngFile(sketch, path, 300);
            var (w, h, _) = ReadPng(path);
            Assert.Equal(300, w);
            Assert.InRange(h, 40, 200);
        }
        finally
        {
            File.Delete(path);
        }
    }

    [Fact]
    public void ConstructionLine_IsGrayNotBlue()
    {
        var api = new GeoAPI(new Box3D(new Vec3D(-10), new Vec3D(10)), 0.01);
        var sketch = api.GetPlotterSketcher(DefaultPlanes.OriginXY, "cons");
        sketch.AddLine(new Vec2D(0, 0), new Vec2D(2, 0), CurveFlags.HelperGeometry);

        string path = TempPng();
        try
        {
            api.SavePngFile(sketch, path, 180);
            var (_, _, rgb) = ReadPng(path);
            Assert.True(CountGray(rgb) > 20);
            Assert.True(CountBlue(rgb) < 15);
        }
        finally
        {
            File.Delete(path);
        }
    }

    [Fact]
    public void SvgPng_DrawsGeometryAndEveryConstraintKind()
    {
        var api = new GeoAPI(new Box3D(new Vec3D(-5), new Vec3D(8)), 1e-3);
        var sketch = api.GetConstraintSketcher(DefaultPlanes.OriginXY, "marks");
        sketch.SolveAfterEveryConstraint = false;
        CLine2D bottom = sketch.AddCLine(new Vec2D(0, 0), new Vec2D(4, 0));
        CLine2D right = sketch.AddCLine(new Vec2D(4, 0), new Vec2D(4, 2));
        CLine2D extra = sketch.AddCLine(new Vec2D(5, 0), new Vec2D(7, 0));
        CCircle2D hole = sketch.AddCCircle(new Vec2D(1, 1), 0.4);
        sketch.SetHorizontal(bottom);
        sketch.SetVertical(right);
        sketch.SetPerpendicular(bottom, right);
        sketch.SetDistance(bottom.CStart, bottom.CEnd, 4);
        sketch.SetRadius(hole, 0.4);
        sketch.SetColinear(bottom, extra);
        sketch.SetSymmetric(bottom.CStart, new CVec2D(0, 2), right);

        string svg = Path.Combine(Path.GetTempPath(), "camber_svgpng_" + Guid.NewGuid().ToString("N") + ".svg");
        try
        {
            string png = api.SaveSvgPngFile(sketch, svg, includeAnnotations: true, longEdge: 480);
            Assert.Equal(Path.ChangeExtension(Path.GetFullPath(svg), ".png"), png);
            string text = File.ReadAllText(svg);
            Assert.Contains("data-kind=\"distance\"", text);
            Assert.Contains("data-kind=\"perpendicular\"", text);
            Assert.Contains("data-kind=\"radius\"", text);
            Assert.Contains("data-kind=\"colinear\"", text);
            Assert.Contains("data-kind=\"symmetric\"", text);
            var (w, h, rgb) = ReadPng(png);
            Assert.Equal(480, Math.Max(w, h));
            Assert.True(CountDark(rgb) > 40);
            Assert.True(CountSaturated(rgb) > 15);
            File.Delete(png);
        }
        finally
        {
            File.Delete(svg);
        }
    }

    [Fact]
    public void LongEdge_RejectsOutOfRange()
    {
        var api = new GeoAPI(new Box3D(new Vec3D(-10), new Vec3D(10)), 0.01);
        var sketch = api.GetPlotterSketcher(DefaultPlanes.OriginXY, "empty");
        Assert.Throws<ArgumentOutOfRangeException>(() => api.SavePngFile(sketch, TempPng(), 8));
    }

    static string TempPng() => Path.Combine(Path.GetTempPath(), "camber_sketch_" + Guid.NewGuid().ToString("N") + ".png");

    static void AssertNearWhite(byte[] rgb, int x, int y, int width)
    {
        int o = (y * width + x) * 3;
        Assert.True(rgb[o] > 240 && rgb[o + 1] > 240 && rgb[o + 2] > 240);
    }

    static int CountBlue(byte[] rgb)
    {
        int n = 0;
        for (int i = 0; i < rgb.Length; i += 3)
        {
            if (rgb[i + 2] > rgb[i] + 40 && rgb[i + 2] > rgb[i + 1] + 40)
                n++;
        }
        return n;
    }

    static int CountDark(byte[] rgb)
    {
        int n = 0;
        for (int i = 0; i < rgb.Length; i += 3)
        {
            if (rgb[i] < 80 && rgb[i + 1] < 80 && rgb[i + 2] < 80)
                n++;
        }
        return n;
    }

    static int CountSaturated(byte[] rgb)
    {
        int n = 0;
        for (int i = 0; i < rgb.Length; i += 3)
        {
            int max = Math.Max(rgb[i], Math.Max(rgb[i + 1], rgb[i + 2]));
            int min = Math.Min(rgb[i], Math.Min(rgb[i + 1], rgb[i + 2]));
            if (max - min > 80 && max > 80)
                n++;
        }
        return n;
    }

    static int CountGray(byte[] rgb)
    {
        int n = 0;
        for (int i = 0; i < rgb.Length; i += 3)
        {
            int r = rgb[i], g = rgb[i + 1], b = rgb[i + 2];
            if (r < 200 && Math.Abs(r - g) < 12 && Math.Abs(g - b) < 18)
                n++;
        }
        return n;
    }

    static (int w, int h, byte[] rgb) ReadPng(string path)
    {
        byte[] file = File.ReadAllBytes(path);
        int o = 8;
        int w = 0, h = 0;
        using var idat = new MemoryStream();
        while (o + 8 <= file.Length)
        {
            int len = (file[o] << 24) | (file[o + 1] << 16) | (file[o + 2] << 8) | file[o + 3];
            string type = Encoding.ASCII.GetString(file, o + 4, 4);
            int data = o + 8;
            if (type == "IHDR")
            {
                w = (file[data] << 24) | (file[data + 1] << 16) | (file[data + 2] << 8) | file[data + 3];
                h = (file[data + 4] << 24) | (file[data + 5] << 16) | (file[data + 6] << 8) | file[data + 7];
            }
            else if (type == "IDAT")
                idat.Write(file, data, len);
            else if (type == "IEND")
                break;
            o = data + len + 4;
        }

        using var src = new MemoryStream(idat.ToArray());
        using var zlib = new ZLibStream(src, CompressionMode.Decompress);
        using var raw = new MemoryStream();
        zlib.CopyTo(raw);
        byte[] scan = raw.ToArray();
        var rgb = new byte[w * h * 3];
        int stride = 1 + w * 3;
        for (int y = 0; y < h; y++)
            Buffer.BlockCopy(scan, y * stride + 1, rgb, y * w * 3, w * 3);
        return (w, h, rgb);
    }
}
