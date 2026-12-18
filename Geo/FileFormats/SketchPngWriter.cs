using System.IO.Compression;
using System.Text;
using Curves;
using Curves.Base;
using GeoCore;

namespace Geo
{
    /// <summary>
    /// Headless sketch picture: the same screen-space strokes as the sketch view
    /// (blue profile, dashed gray construction, short origin axes), written as PNG.
    /// Curves come from <see cref="Curve2D.Tessellate"/>; there is no OpenGL path.
    /// </summary>
    public static class SketchPngWriter
    {
        public const int DefaultLongEdge = 1024;
        const double StrokeRadius = 1.5;
        const double PointRadius = 3.0;
        const double AxisLength = 32.0;
        const double DashOn = 8.0;
        const double DashPeriod = 13.0;

        static readonly byte[] Background = { 250, 250, 252 };
        static readonly byte[] Profile = { 5, 71, 255 };
        static readonly byte[] Construction = { 133, 133, 138 };
        static readonly byte[] AxisX = { 230, 31, 26 };
        static readonly byte[] AxisY = { 26, 184, 56 };

        public static void Write(string fileName, PlotterSketcher sketch, int longEdge, double maxDeviation)
        {
            if (sketch == null)
                throw new ArgumentNullException(nameof(sketch));
            if (string.IsNullOrWhiteSpace(fileName))
                throw new ArgumentException("PNG path is required.", nameof(fileName));
            if (longEdge < 16 || longEdge > 4096)
                throw new ArgumentOutOfRangeException(nameof(longEdge), "longEdge must be from 16 to 4096.");
            if (maxDeviation <= 0)
                maxDeviation = 0.01;

            List<Stroke> strokes = Collect(sketch, maxDeviation);
            Bounds(strokes, out Vec2D min, out Vec2D max);
            double span = Math.Max(max.X - min.X, max.Y - min.Y);
            if (min.X > max.X || span < 1e-12)
            {
                min = new Vec2D(-1, -1);
                max = new Vec2D(1, 1);
                span = 2;
            }
            else
            {
                double pixel = span / longEdge;
                if (maxDeviation > pixel * 2)
                {
                    strokes = Collect(sketch, Math.Max(pixel * 0.35, span * 1e-6));
                    Bounds(strokes, out min, out max);
                    span = Math.Max(max.X - min.X, max.Y - min.Y);
                }
            }

            double pad = Math.Max(span * 0.08, 1e-6);
            min -= new Vec2D(pad, pad);
            max += new Vec2D(pad, pad);
            double spanX = Math.Max(max.X - min.X, 1e-9);
            double spanY = Math.Max(max.Y - min.Y, 1e-9);
            int width, height;
            if (spanX >= spanY)
            {
                width = longEdge;
                height = Math.Max(1, (int)Math.Round(longEdge * spanY / spanX));
            }
            else
            {
                height = longEdge;
                width = Math.Max(1, (int)Math.Round(longEdge * spanX / spanY));
            }

            var rgb = new byte[width * height * 3];
            for (int i = 0; i < width * height; i++)
            {
                rgb[i * 3] = Background[0];
                rgb[i * 3 + 1] = Background[1];
                rgb[i * 3 + 2] = Background[2];
            }

            var coverage = new byte[width * height];
            double MapX(double x) => (x - min.X) / spanX * (width - 1);
            double MapY(double y) => (max.Y - y) / spanY * (height - 1);

            CoverSegment(coverage, width, height, MapX(0), MapY(0), MapX(0) + AxisLength, MapY(0), StrokeRadius, 0, 0, 0);
            Apply(rgb, coverage, AxisX);
            Array.Clear(coverage);
            CoverSegment(coverage, width, height, MapX(0), MapY(0), MapX(0), MapY(0) - AxisLength, StrokeRadius, 0, 0, 0);
            Apply(rgb, coverage, AxisY);
            Array.Clear(coverage);

            PaintLayer(coverage, width, height, strokes, construction: true, MapX, MapY);
            Apply(rgb, coverage, Construction);
            Array.Clear(coverage);
            PaintLayer(coverage, width, height, strokes, construction: false, MapX, MapY);
            Apply(rgb, coverage, Profile);

            string dir = Path.GetDirectoryName(fileName);
            if (!string.IsNullOrEmpty(dir))
                Directory.CreateDirectory(dir);
            WritePng(fileName, width, height, rgb);
        }

        readonly struct Stroke
        {
            public readonly Vec2D[] Points;
            public readonly bool Construction;
            public Stroke(Vec2D[] points, bool construction)
            {
                Points = points;
                Construction = construction;
            }
        }

        static List<Stroke> Collect(PlotterSketcher sketch, double deviation)
        {
            var strokes = new List<Stroke>();
            IReadOnlyList<Curve2D> curves = sketch.GetAllCurves();
            if (curves == null)
                return strokes;
            foreach (Curve2D curve in curves)
            {
                if (curve == null)
                    continue;
                List<CurveVertex2D> verts = curve.Tessellate(deviation);
                if (verts == null || verts.Count < 2)
                    continue;
                var points = new Vec2D[verts.Count];
                for (int i = 0; i < verts.Count; i++)
                    points[i] = verts[i].Position;
                strokes.Add(new Stroke(points, curve.IsHelperGeometry));
            }
            return strokes;
        }

        static void Bounds(List<Stroke> strokes, out Vec2D min, out Vec2D max)
        {
            min = new Vec2D(double.MaxValue, double.MaxValue);
            max = new Vec2D(double.MinValue, double.MinValue);
            foreach (Stroke stroke in strokes)
            {
                foreach (Vec2D p in stroke.Points)
                {
                    if (p.X < min.X) min.X = p.X;
                    if (p.Y < min.Y) min.Y = p.Y;
                    if (p.X > max.X) max.X = p.X;
                    if (p.Y > max.Y) max.Y = p.Y;
                }
            }
        }

        static void PaintLayer(
            byte[] coverage, int width, int height, List<Stroke> strokes, bool construction,
            Func<double, double> mapX, Func<double, double> mapY)
        {
            foreach (Stroke stroke in strokes)
            {
                if (stroke.Construction != construction)
                    continue;
                Vec2D[] pts = stroke.Points;
                double travel = 0;
                for (int i = 1; i < pts.Length; i++)
                {
                    double len = Math.Sqrt(Vec2DOps.DistanceSquared(pts[i - 1], pts[i]));
                    if (len < 1e-12)
                        continue;
                    CoverSegment(
                        coverage, width, height,
                        mapX(pts[i - 1].X), mapY(pts[i - 1].Y),
                        mapX(pts[i].X), mapY(pts[i].Y),
                        StrokeRadius, construction ? DashOn : 0, construction ? DashPeriod - DashOn : 0, travel);
                    double dx = mapX(pts[i].X) - mapX(pts[i - 1].X);
                    double dy = mapY(pts[i].Y) - mapY(pts[i - 1].Y);
                    travel += Math.Sqrt(dx * dx + dy * dy);
                }
                bool closed = pts.Length > 2 && Vec2DOps.DistanceSquared(pts[0], pts[pts.Length - 1]) <= 1e-16;
                if (!closed)
                {
                    Stamp(coverage, width, height, mapX(pts[0].X), mapY(pts[0].Y), PointRadius);
                    Stamp(coverage, width, height, mapX(pts[^1].X), mapY(pts[^1].Y), PointRadius);
                }
            }
        }

        internal static void CoverSegment(
            byte[] coverage, int width, int height,
            double x0, double y0, double x1, double y1,
            double radius, double dashOn, double dashOff, double travel)
        {
            double dx = x1 - x0, dy = y1 - y0;
            double len = Math.Sqrt(dx * dx + dy * dy);
            bool dashed = dashOn > 0 && dashOff > 0;
            double period = dashOn + dashOff;
            if (len < 1e-6)
            {
                if (!dashed)
                    Stamp(coverage, width, height, x0, y0, radius);
                return;
            }
            int steps = Math.Max(1, (int)Math.Ceiling(len / 0.75));
            for (int s = 0; s <= steps; s++)
            {
                double t = s / (double)steps;
                if (dashed && ((travel + t * len) % period) >= dashOn)
                    continue;
                Stamp(coverage, width, height, x0 + dx * t, y0 + dy * t, radius);
            }
        }

        static void Stamp(byte[] coverage, int width, int height, double x, double y, double radius)
        {
            int x0 = Math.Max(0, (int)Math.Floor(x - radius - 1));
            int y0 = Math.Max(0, (int)Math.Floor(y - radius - 1));
            int x1 = Math.Min(width - 1, (int)Math.Ceiling(x + radius + 1));
            int y1 = Math.Min(height - 1, (int)Math.Ceiling(y + radius + 1));
            const double aa = 0.65;
            for (int py = y0; py <= y1; py++)
            {
                for (int px = x0; px <= x1; px++)
                {
                    double d = Math.Sqrt((px + 0.5 - x) * (px + 0.5 - x) + (py + 0.5 - y) * (py + 0.5 - y));
                    double a = (radius + aa - d) / (2 * aa);
                    if (a <= 0)
                        continue;
                    if (a > 1)
                        a = 1;
                    byte v = (byte)(a * 255);
                    int i = py * width + px;
                    if (v > coverage[i])
                        coverage[i] = v;
                }
            }
        }

        internal static void Apply(byte[] rgb, byte[] coverage, byte[] color)
        {
            for (int i = 0; i < coverage.Length; i++)
            {
                int a = coverage[i];
                if (a == 0)
                    continue;
                int o = i * 3;
                int inv = 255 - a;
                rgb[o] = (byte)((color[0] * a + rgb[o] * inv + 127) / 255);
                rgb[o + 1] = (byte)((color[1] * a + rgb[o + 1] * inv + 127) / 255);
                rgb[o + 2] = (byte)((color[2] * a + rgb[o + 2] * inv + 127) / 255);
            }
        }

        internal static void WritePng(string fileName, int width, int height, byte[] rgb)
        {
            int stride = 1 + width * 3;
            var raw = new byte[stride * height];
            for (int y = 0; y < height; y++)
            {
                Buffer.BlockCopy(rgb, y * width * 3, raw, y * stride + 1, width * 3);
            }

            using var compressed = new MemoryStream();
            using (var zlib = new ZLibStream(compressed, CompressionLevel.Fastest, leaveOpen: true))
                zlib.Write(raw, 0, raw.Length);

            using var file = File.Create(fileName);
            file.Write(new byte[] { 137, 80, 78, 71, 13, 10, 26, 10 });
            var ihdr = new byte[13];
            Be(ihdr, 0, width);
            Be(ihdr, 4, height);
            ihdr[8] = 8;
            ihdr[9] = 2;
            WriteChunk(file, "IHDR", ihdr);
            WriteChunk(file, "IDAT", compressed.ToArray());
            WriteChunk(file, "IEND", Array.Empty<byte>());
        }

        static void WriteChunk(Stream file, string type, byte[] data)
        {
            var tag = Encoding.ASCII.GetBytes(type);
            Be(file, data.Length);
            file.Write(tag);
            file.Write(data);
            uint crc = 0xFFFFFFFFu;
            crc = Crc(crc, tag);
            crc = Crc(crc, data);
            Be(file, (int)(crc ^ 0xFFFFFFFFu));
        }

        static uint Crc(uint crc, byte[] data)
        {
            for (int i = 0; i < data.Length; i++)
            {
                crc ^= data[i];
                for (int k = 0; k < 8; k++)
                    crc = (crc & 1) != 0 ? 0xEDB88320u ^ (crc >> 1) : crc >> 1;
            }
            return crc;
        }

        static void Be(byte[] dest, int offset, int value)
        {
            dest[offset] = (byte)(value >> 24);
            dest[offset + 1] = (byte)(value >> 16);
            dest[offset + 2] = (byte)(value >> 8);
            dest[offset + 3] = (byte)value;
        }

        static void Be(Stream file, int value)
        {
            Span<byte> buf = stackalloc byte[4];
            buf[0] = (byte)(value >> 24);
            buf[1] = (byte)(value >> 16);
            buf[2] = (byte)(value >> 8);
            buf[3] = (byte)value;
            file.Write(buf);
        }
    }
}
