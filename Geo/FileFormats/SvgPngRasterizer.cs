using System.Globalization;
using System.Xml.Linq;
using Curves;
using GeoCore;

namespace Geo
{
    /// <summary>
    /// Rasterizes a sketch SVG written by <see cref="SvgSketchWriter"/> with the same
    /// stroke stamper as <see cref="SketchPngWriter"/>. No extra packages.
    /// </summary>
    static class SvgPngRasterizer
    {
        public static void Write(string svgPath, string pngPath, int longEdge)
        {
            if (longEdge < 16 || longEdge > 4096)
                throw new ArgumentOutOfRangeException(nameof(longEdge), "longEdge must be from 16 to 4096.");
            XDocument doc = XDocument.Load(svgPath);
            if (doc.Root == null)
                throw new InvalidDataException("SVG file is empty.");
            if (!TryViewBox(doc.Root, out double minX, out double minY, out double boxW, out double boxH))
                throw new InvalidDataException("SVG viewBox is missing.");

            int width, height;
            if (boxW >= boxH)
            {
                width = longEdge;
                height = Math.Max(1, (int)Math.Round(longEdge * boxH / boxW));
            }
            else
            {
                height = longEdge;
                width = Math.Max(1, (int)Math.Round(longEdge * boxW / boxH));
            }

            double scaleX = (width - 1) / boxW;
            double scaleY = (height - 1) / boxH;
            double tol = Math.Max(boxW, boxH) / longEdge * 0.45;
            var rgb = new byte[width * height * 3];
            for (int i = 0; i < rgb.Length; i++)
                rgb[i] = 255;
            var coverage = new byte[width * height];
            byte[] ink = null;

            void Flush()
            {
                if (ink == null)
                    return;
                SketchPngWriter.Apply(rgb, coverage, ink);
                Array.Clear(coverage);
                ink = null;
            }

            void Use(byte r, byte g, byte b)
            {
                if (ink != null && ink[0] == r && ink[1] == g && ink[2] == b)
                    return;
                Flush();
                ink = new[] { r, g, b };
            }

            double Px(double x) => (x - minX) * scaleX;
            double Py(double y) => (y - minY) * scaleY;

            Walk(doc.Root, Style.Default, (style, pts, closed) =>
            {
                if (!style.HasStroke || pts.Count < 2)
                    return;
                Use(style.StrokeR, style.StrokeG, style.StrokeB);
                double radius = Math.Max(0.7, style.StrokeWidth * 0.5 * (scaleX + scaleY) * 0.5);
                double dashOn = style.DashOn * scaleX;
                double dashOff = style.DashOff * scaleX;
                double travel = 0;
                for (int i = 1; i < pts.Count; i++)
                {
                    double x0 = Px(pts[i - 1].X), y0 = Py(pts[i - 1].Y);
                    double x1 = Px(pts[i].X), y1 = Py(pts[i].Y);
                    SketchPngWriter.CoverSegment(coverage, width, height, x0, y0, x1, y1, radius, dashOn, dashOff, travel);
                    travel += Math.Sqrt((x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0));
                }
                if (closed && pts.Count > 2)
                {
                    double x0 = Px(pts[^1].X), y0 = Py(pts[^1].Y);
                    double x1 = Px(pts[0].X), y1 = Py(pts[0].Y);
                    SketchPngWriter.CoverSegment(coverage, width, height, x0, y0, x1, y1, radius, dashOn, dashOff, travel);
                }
            }, (style, pts) =>
            {
                if (!style.HasFill || pts.Count < 3)
                    return;
                Use(style.FillR, style.FillG, style.FillB);
                var pix = new Vec2D[pts.Count];
                for (int i = 0; i < pts.Count; i++)
                    pix[i] = new Vec2D(Px(pts[i].X), Py(pts[i].Y));
                OutlineText.FillPolygon(coverage, width, height, pix);
                if (style.FillOpacity < 0.999)
                {
                    int a = (int)Math.Round(Math.Clamp(style.FillOpacity, 0, 1) * 255);
                    for (int i = 0; i < coverage.Length; i++)
                    {
                        if (coverage[i] != 0)
                            coverage[i] = (byte)(coverage[i] * a / 255);
                    }
                }
            }, (style, x, y, text) =>
            {
                if (!style.HasFill || string.IsNullOrEmpty(text))
                    return;
                Use(style.FillR, style.FillG, style.FillB);
                OutlineText.Draw(coverage, width, height, x, y, style.FontSize, text, minX, minY, scaleX, scaleY, tol);
            }, tol);

            Flush();
            string dir = Path.GetDirectoryName(pngPath);
            if (!string.IsNullOrEmpty(dir))
                Directory.CreateDirectory(dir);
            SketchPngWriter.WritePng(pngPath, width, height, rgb);
        }

        public readonly struct TextInk
        {
            public readonly double HalfWidth, HalfHeight;
            /// <summary>Page offset from the ink center to the baseline point the rasterizer draws at. Y grows downward.</summary>
            public readonly double OriginX, OriginY;

            public TextInk(double halfWidth, double halfHeight, double originX, double originY)
            {
                HalfWidth = halfWidth;
                HalfHeight = halfHeight;
                OriginX = originX;
                OriginY = originY;
            }
        }

        public static double TextWidth(double em, string text) => OutlineText.Width(em, text);

        public static TextInk MeasureInk(double em, string text) => OutlineText.Measure(em, text);

        static void Walk(XElement element, Style style, Action<Style, List<Vec2D>, bool> stroke, Action<Style, List<Vec2D>> fill, Action<Style, double, double, string> text, double tol)
        {
            style = style.With(element);
            string name = element.Name.LocalName;
            if (name is "g" or "svg" or "a")
            {
                foreach (XElement child in element.Elements())
                    Walk(child, style, stroke, fill, text, tol);
                return;
            }
            switch (name)
            {
                case "line":
                    stroke(style, new List<Vec2D>
                    {
                        new(Num(element, "x1"), Num(element, "y1")),
                        new(Num(element, "x2"), Num(element, "y2"))
                    }, false);
                    break;
                case "circle":
                    stroke(style, Circle(Num(element, "cx"), Num(element, "cy"), Num(element, "r"), tol), true);
                    break;
                case "ellipse":
                    stroke(style, Ellipse(element, tol), true);
                    break;
                case "rect":
                {
                    List<Vec2D> box = RoundedRect(element);
                    fill(style, box);
                    stroke(style, box, true);
                    break;
                }
                case "polygon":
                {
                    List<Vec2D> poly = PolygonOf(Attr(element, "points"));
                    fill(style, poly);
                    stroke(style, poly, true);
                    break;
                }
                case "path":
                    foreach (List<Vec2D> sub in PathOf(Attr(element, "d"), tol))
                        stroke(style, sub, false);
                    break;
                case "text":
                    text(style, Num(element, "x"), Num(element, "y"), element.Value);
                    break;
            }
        }

        static List<Vec2D> RoundedRect(XElement element)
        {
            double x = Num(element, "x"), y = Num(element, "y");
            double w = Num(element, "width"), h = Num(element, "height");
            double rx = Num(element, "rx"), ry = Num(element, "ry");
            if (ry <= 0)
                ry = rx;
            if (rx <= 0)
                rx = ry;
            rx = Math.Min(Math.Max(rx, 0), w * 0.5);
            ry = Math.Min(Math.Max(ry, 0), h * 0.5);
            if (w <= 0 || h <= 0)
                return new List<Vec2D>();
            if (rx < 1e-6 || ry < 1e-6)
            {
                return new List<Vec2D>
                {
                    new(x, y), new(x + w, y), new(x + w, y + h), new(x, y + h)
                };
            }
            const int n = 4;
            var pts = new List<Vec2D>((n + 1) * 4);
            void Corner(double cx, double cy, double a0)
            {
                for (int i = 0; i <= n; i++)
                {
                    double a = a0 + i * (Math.PI * 0.5) / n;
                    pts.Add(new Vec2D(cx + Math.Cos(a) * rx, cy + Math.Sin(a) * ry));
                }
            }
            Corner(x + rx, y + ry, Math.PI);
            Corner(x + w - rx, y + ry, -Math.PI * 0.5);
            Corner(x + w - rx, y + h - ry, 0);
            Corner(x + rx, y + h - ry, Math.PI * 0.5);
            return pts;
        }

        static List<Vec2D> PolygonOf(string points)
        {
            var scan = new Scanner((points ?? "").Replace(',', ' '));
            var pts = new List<Vec2D>();
            while (scan.HasNumber())
            {
                double x = scan.Number();
                if (!scan.HasNumber())
                    break;
                pts.Add(new Vec2D(x, scan.Number()));
            }
            return pts;
        }

        static List<Vec2D> Circle(double cx, double cy, double r, double tol)
        {
            int n = Math.Clamp((int)Math.Ceiling(2 * Math.PI * Math.Max(r, tol) / tol), 12, 720);
            var pts = new List<Vec2D>(n);
            for (int i = 0; i < n; i++)
            {
                double a = 2 * Math.PI * i / n;
                pts.Add(new Vec2D(cx + r * Math.Cos(a), cy + r * Math.Sin(a)));
            }
            return pts;
        }

        static List<Vec2D> Ellipse(XElement element, double tol)
        {
            double cx = Num(element, "cx"), cy = Num(element, "cy");
            double rx = Num(element, "rx"), ry = Num(element, "ry");
            double deg = 0;
            TryRotate(Attr(element, "transform"), out deg);
            double phi = deg * Math.PI / 180.0;
            double cos = Math.Cos(phi), sin = Math.Sin(phi);
            int n = Math.Clamp((int)Math.Ceiling(2 * Math.PI * Math.Max(rx, ry) / Math.Max(tol, 1e-9)), 12, 720);
            var pts = new List<Vec2D>(n);
            for (int i = 0; i < n; i++)
            {
                double a = 2 * Math.PI * i / n;
                double lx = rx * Math.Cos(a), ly = ry * Math.Sin(a);
                pts.Add(new Vec2D(cx + cos * lx - sin * ly, cy + sin * lx + cos * ly));
            }
            return pts;
        }

        static List<List<Vec2D>> PathOf(string d, double tol)
        {
            var result = new List<List<Vec2D>>();
            if (string.IsNullOrWhiteSpace(d))
                return result;
            var scan = new Scanner(d);
            var current = new List<Vec2D>();
            Vec2D pen = default, start = default;
            char cmd = 'M';
            bool hasPen = false;
            while (scan.ReadCommand(ref cmd) || scan.HasNumber())
            {
                switch (cmd)
                {
                    case 'M':
                        if (current.Count > 1)
                            result.Add(current);
                        current = new List<Vec2D>();
                        pen = start = scan.Point();
                        current.Add(pen);
                        hasPen = true;
                        cmd = 'L';
                        break;
                    case 'L':
                        pen = scan.Point();
                        current.Add(pen);
                        break;
                    case 'C':
                    {
                        Vec2D c1 = scan.Point(), c2 = scan.Point(), end = scan.Point();
                        FlattenCubic(current, pen, c1, c2, end, tol, 0);
                        pen = end;
                        break;
                    }
                    case 'Q':
                    {
                        Vec2D c = scan.Point(), end = scan.Point();
                        FlattenQuad(current, pen, c, end, tol, 0);
                        pen = end;
                        break;
                    }
                    case 'A':
                    {
                        double rx = scan.Number(), ry = scan.Number(), rot = scan.Number();
                        bool large = scan.Number() >= 0.5, sweep = scan.Number() >= 0.5;
                        Vec2D end = scan.Point();
                        if (hasPen)
                            AddArc(current, pen, rx, ry, rot, large, sweep, end, tol);
                        pen = end;
                        break;
                    }
                    case 'Z':
                    case 'z':
                        if (hasPen && (pen - start).LengthSquared() > 1e-16)
                            current.Add(start);
                        pen = start;
                        if (current.Count > 1)
                            result.Add(current);
                        current = new List<Vec2D>();
                        cmd = '\0';
                        break;
                    default:
                        throw new InvalidDataException("Unsupported SVG path command '" + cmd + "'.");
                }
            }
            if (current.Count > 1)
                result.Add(current);
            return result;
        }

        static void FlattenCubic(List<Vec2D> pts, Vec2D p0, Vec2D p1, Vec2D p2, Vec2D p3, double tol, int depth)
        {
            if (depth < 8 && (Flat(p0, p3, p1, tol) == false || Flat(p0, p3, p2, tol) == false))
            {
                Vec2D a = Mid(p0, p1), b = Mid(p1, p2), c = Mid(p2, p3);
                Vec2D d = Mid(a, b), e = Mid(b, c), f = Mid(d, e);
                FlattenCubic(pts, p0, a, d, f, tol, depth + 1);
                FlattenCubic(pts, f, e, c, p3, tol, depth + 1);
                return;
            }
            pts.Add(p3);
        }

        static void FlattenQuad(List<Vec2D> pts, Vec2D p0, Vec2D p1, Vec2D p2, double tol, int depth)
        {
            if (depth < 8 && !Flat(p0, p2, p1, tol))
            {
                Vec2D a = Mid(p0, p1), b = Mid(p1, p2), m = Mid(a, b);
                FlattenQuad(pts, p0, a, m, tol, depth + 1);
                FlattenQuad(pts, m, b, p2, tol, depth + 1);
                return;
            }
            pts.Add(p2);
        }

        static bool Flat(Vec2D a, Vec2D b, Vec2D p, double tol)
        {
            double dx = b.X - a.X, dy = b.Y - a.Y;
            double len = Math.Sqrt(dx * dx + dy * dy);
            if (len < 1e-12)
                return (p - a).LengthSquared() <= tol * tol;
            double dist = Math.Abs((p.X - a.X) * dy - (p.Y - a.Y) * dx) / len;
            return dist <= tol;
        }

        static Vec2D Mid(Vec2D a, Vec2D b) => new((a.X + b.X) * 0.5, (a.Y + b.Y) * 0.5);

        static void AddArc(List<Vec2D> pts, Vec2D p0, double rx, double ry, double phiDeg, bool large, bool sweep, Vec2D p1, double tol)
        {
            if (rx == 0 || ry == 0 || (p1 - p0).LengthSquared() < 1e-18)
            {
                pts.Add(p1);
                return;
            }
            rx = Math.Abs(rx);
            ry = Math.Abs(ry);
            double phi = phiDeg * Math.PI / 180.0;
            double cos = Math.Cos(phi), sin = Math.Sin(phi);
            double dx = (p0.X - p1.X) / 2, dy = (p0.Y - p1.Y) / 2;
            double x1 = cos * dx + sin * dy;
            double y1 = -sin * dx + cos * dy;
            double rx2 = rx * rx, ry2 = ry * ry;
            double lam = x1 * x1 / rx2 + y1 * y1 / ry2;
            if (lam > 1)
            {
                double s = Math.Sqrt(lam);
                rx *= s;
                ry *= s;
                rx2 = rx * rx;
                ry2 = ry * ry;
            }
            double sign = large == sweep ? -1 : 1;
            double num = rx2 * ry2 - rx2 * y1 * y1 - ry2 * x1 * x1;
            double den = rx2 * y1 * y1 + ry2 * x1 * x1;
            double coef = den <= 0 ? 0 : sign * Math.Sqrt(Math.Max(0, num / den));
            double cxp = coef * rx * y1 / ry;
            double cyp = coef * -ry * x1 / rx;
            double cx = cos * cxp - sin * cyp + (p0.X + p1.X) / 2;
            double cy = sin * cxp + cos * cyp + (p0.Y + p1.Y) / 2;
            double theta = Angle((x1 - cxp) / rx, (y1 - cyp) / ry);
            double delta = Angle((-x1 - cxp) / rx, (-y1 - cyp) / ry) - theta;
            if (!sweep && delta > 0)
                delta -= 2 * Math.PI;
            else if (sweep && delta < 0)
                delta += 2 * Math.PI;
            int n = Math.Clamp((int)Math.Ceiling(Math.Abs(delta) * Math.Max(rx, ry) / Math.Max(tol, 1e-9)), 2, 720);
            for (int i = 1; i <= n; i++)
            {
                double t = theta + delta * i / n;
                double ex = rx * Math.Cos(t), ey = ry * Math.Sin(t);
                pts.Add(new Vec2D(cx + cos * ex - sin * ey, cy + sin * ex + cos * ey));
            }
        }

        static double Angle(double x, double y) => Math.Atan2(y, x);

        static bool TryViewBox(XElement root, out double minX, out double minY, out double w, out double h)
        {
            minX = minY = w = h = 0;
            string box = Attr(root, "viewBox");
            if (string.IsNullOrWhiteSpace(box))
                return false;
            var scan = new Scanner(box);
            minX = scan.Number();
            minY = scan.Number();
            w = scan.Number();
            h = scan.Number();
            return w > 0 && h > 0;
        }

        static bool TryRotate(string transform, out double degrees)
        {
            degrees = 0;
            if (string.IsNullOrWhiteSpace(transform))
                return false;
            int i = transform.IndexOf("rotate", StringComparison.OrdinalIgnoreCase);
            if (i < 0)
                return false;
            int open = transform.IndexOf('(', i);
            int close = transform.IndexOf(')', open + 1);
            if (open < 0 || close < 0)
                return false;
            var scan = new Scanner(transform.Substring(open + 1, close - open - 1));
            degrees = scan.Number();
            return true;
        }

        static double Num(XElement element, string name)
        {
            string value = Attr(element, name);
            return string.IsNullOrWhiteSpace(value) ? 0 : double.Parse(value, CultureInfo.InvariantCulture);
        }

        static string Attr(XElement element, string name) => (string)element.Attribute(name) ?? "";

        readonly struct Style
        {
            public readonly bool HasStroke;
            public readonly byte StrokeR, StrokeG, StrokeB;
            public readonly double StrokeWidth;
            public readonly double DashOn, DashOff;
            public readonly bool HasFill;
            public readonly byte FillR, FillG, FillB;
            public readonly double FillOpacity;
            public readonly double FontSize;

            Style(bool hasStroke, byte sr, byte sg, byte sb, double width, double dashOn, double dashOff,
                bool hasFill, byte fr, byte fg, byte fb, double fillOpacity, double font)
            {
                HasStroke = hasStroke;
                StrokeR = sr; StrokeG = sg; StrokeB = sb;
                StrokeWidth = width;
                DashOn = dashOn; DashOff = dashOff;
                HasFill = hasFill;
                FillR = fr; FillG = fg; FillB = fb;
                FillOpacity = fillOpacity;
                FontSize = font;
            }

            public static Style Default { get; } = new(true, 0, 0, 0, 1, 0, 0, false, 0, 0, 0, 1, 12);

            public Style With(XElement element)
            {
                bool hasStroke = HasStroke;
                byte sr = StrokeR, sg = StrokeG, sb = StrokeB;
                double width = StrokeWidth, dashOn = DashOn, dashOff = DashOff;
                bool hasFill = HasFill;
                byte fr = FillR, fg = FillG, fb = FillB;
                double opacity = FillOpacity;
                double font = FontSize;
                string stroke = Attr(element, "stroke");
                if (stroke.Length > 0)
                {
                    if (stroke == "none")
                        hasStroke = false;
                    else if (TryColor(stroke, out byte r, out byte g, out byte b))
                    {
                        hasStroke = true;
                        sr = r; sg = g; sb = b;
                    }
                }
                string sw = Attr(element, "stroke-width");
                if (sw.Length > 0 && double.TryParse(sw, NumberStyles.Float, CultureInfo.InvariantCulture, out double parsed) && parsed > 0)
                    width = parsed;
                string dash = Attr(element, "stroke-dasharray");
                if (dash.Length > 0)
                {
                    if (dash == "none")
                        dashOn = dashOff = 0;
                    else
                    {
                        var scan = new Scanner(dash);
                        dashOn = scan.Number();
                        dashOff = scan.HasNumber() ? scan.Number() : dashOn;
                    }
                }
                string fill = Attr(element, "fill");
                if (fill.Length > 0)
                {
                    if (fill == "none")
                        hasFill = false;
                    else if (TryColor(fill, out byte r, out byte g, out byte b))
                    {
                        hasFill = true;
                        fr = r; fg = g; fb = b;
                    }
                }
                string fo = Attr(element, "fill-opacity");
                if (fo.Length > 0 && double.TryParse(fo, NumberStyles.Float, CultureInfo.InvariantCulture, out double parsedOpacity))
                    opacity = Math.Clamp(parsedOpacity, 0, 1);
                string fs = Attr(element, "font-size");
                if (fs.Length > 0 && double.TryParse(fs, NumberStyles.Float, CultureInfo.InvariantCulture, out double size) && size > 0)
                    font = size;
                return new Style(hasStroke, sr, sg, sb, width, dashOn, dashOff, hasFill, fr, fg, fb, opacity, font);
            }

            static bool TryColor(string text, out byte r, out byte g, out byte b)
            {
                r = g = b = 0;
                if (text.Length == 0 || text[0] != '#')
                    return false;
                string hex = text.Substring(1);
                if (hex.Length == 3)
                {
                    r = (byte)(ParseHex(hex[0]) * 17);
                    g = (byte)(ParseHex(hex[1]) * 17);
                    b = (byte)(ParseHex(hex[2]) * 17);
                    return true;
                }
                if (hex.Length != 6)
                    return false;
                r = (byte)(ParseHex(hex[0]) * 16 + ParseHex(hex[1]));
                g = (byte)(ParseHex(hex[2]) * 16 + ParseHex(hex[3]));
                b = (byte)(ParseHex(hex[4]) * 16 + ParseHex(hex[5]));
                return true;
            }

            static int ParseHex(char c)
            {
                if (c >= '0' && c <= '9') return c - '0';
                if (c >= 'a' && c <= 'f') return c - 'a' + 10;
                if (c >= 'A' && c <= 'F') return c - 'A' + 10;
                return 0;
            }
        }

        sealed class Scanner
        {
            readonly string _s;
            int _i;
            public Scanner(string text) { _s = text ?? ""; }
            public bool HasNumber()
            {
                int i = _i;
                Skip();
                if (_i >= _s.Length)
                    return false;
                char c = _s[_i];
                _i = i;
                return c == '-' || c == '+' || c == '.' || (c >= '0' && c <= '9');
            }
            public bool ReadCommand(ref char cmd)
            {
                int save = _i;
                Skip();
                if (_i < _s.Length && IsCommand(_s[_i]))
                {
                    cmd = _s[_i++];
                    return true;
                }
                _i = save;
                return false;
            }
            public double Number()
            {
                Skip();
                int start = _i;
                if (_i < _s.Length && (_s[_i] == '-' || _s[_i] == '+'))
                    _i++;
                while (_i < _s.Length && _s[_i] >= '0' && _s[_i] <= '9')
                    _i++;
                if (_i < _s.Length && _s[_i] == '.')
                {
                    _i++;
                    while (_i < _s.Length && _s[_i] >= '0' && _s[_i] <= '9')
                        _i++;
                }
                if (_i == start || (_i == start + 1 && (_s[start] == '-' || _s[start] == '+')))
                    throw new InvalidDataException("SVG number is missing.");
                return double.Parse(_s.Substring(start, _i - start), CultureInfo.InvariantCulture);
            }
            public Vec2D Point() => new(Number(), Number());
            void Skip()
            {
                while (_i < _s.Length)
                {
                    char c = _s[_i];
                    if (c == ' ' || c == '\t' || c == '\n' || c == '\r' || c == ',')
                        _i++;
                    else
                        break;
                }
            }
            static bool IsCommand(char c) => c is 'M' or 'L' or 'C' or 'Q' or 'A' or 'Z' or 'z';
        }

        static class OutlineText
        {
            static readonly string[] Families = { "Arial", "Segoe UI", "Calibri", "Liberation Sans" };
            static readonly TrueTypeSketchTextProvider Fonts = TrueTypeSketchTextProvider.Instance;
            static SketchFontSpec _face;
            static double _em = -1;

            public static double Width(double em, string text)
            {
                if (string.IsNullOrEmpty(text))
                    return em * 0.5;
                try
                {
                    SketchFontSpec face = Face(em);
                    double width = 0;
                    foreach (char c in text)
                        width += Advance(face, c, em);
                    return width;
                }
                catch (Exception)
                {
                    return text.Length * em * 0.55;
                }
            }

            public static TextInk Measure(double em, string text)
            {
                try
                {
                    List<Vec2D[]> polys = Glyphs(em, text, Math.Max(em * 0.02, 1e-4), out double advance);
                    if (polys.Count == 0)
                    {
                        double half = Math.Max(advance, em * 0.5) * 0.5;
                        return new TextInk(half, em * 0.36, 0, em * 0.36);
                    }
                    double minX = double.MaxValue, minY = double.MaxValue, maxX = double.MinValue, maxY = double.MinValue;
                    foreach (Vec2D[] poly in polys)
                    {
                        foreach (Vec2D p in poly)
                        {
                            if (p.X < minX) minX = p.X;
                            if (p.Y < minY) minY = p.Y;
                            if (p.X > maxX) maxX = p.X;
                            if (p.Y > maxY) maxY = p.Y;
                        }
                    }
                    double cx = (minX + maxX) * 0.5;
                    double cy = (minY + maxY) * 0.5;
                    // Glyphs() is advance-centered at x = 0, y up from the baseline.
                    // Draw's anchor is that advance center and its y is the baseline.
                    return new TextInk((maxX - minX) * 0.5, (maxY - minY) * 0.5, -cx, cy);
                }
                catch (Exception)
                {
                    double half = Math.Max(1, string.IsNullOrEmpty(text) ? 1 : text.Length) * em * 0.28;
                    return new TextInk(half, em * 0.36, 0, em * 0.36);
                }
            }

            public static void Draw(
                byte[] coverage, int width, int height,
                double anchorX, double baselineY, double em, string text,
                double minX, double minY, double scaleX, double scaleY, double tol)
            {
                List<Vec2D[]> polys = Glyphs(em, text, tol, out _);
                for (int p = 0; p < polys.Count; p++)
                {
                    Vec2D[] poly = polys[p];
                    for (int i = 0; i < poly.Length; i++)
                    {
                        double pageX = anchorX + poly[i].X;
                        double pageY = baselineY - poly[i].Y;
                        poly[i] = new Vec2D((pageX - minX) * scaleX, (pageY - minY) * scaleY);
                    }
                }
                Fill(coverage, width, height, polys);
            }

            /// <summary>Glyph outlines in y-up space, advance-centered on x = 0 and sitting on the baseline y = 0.</summary>
            static List<Vec2D[]> Glyphs(double em, string text, double tol, out double advance)
            {
                advance = 0;
                var polys = new List<Vec2D[]>();
                if (string.IsNullOrEmpty(text))
                    return polys;
                SketchFontSpec face = Face(em);
                foreach (char c in text)
                    advance += Advance(face, c, em);
                double x = -advance * 0.5;
                foreach (char c in text)
                {
                    var contours = Fonts.GetGlyphContours(face, c, new Vec2D(x, 0));
                    if (contours.Count == 0)
                        AddFallback(polys, c, x, em);
                    foreach (IReadOnlyList<Curve2D> contour in contours)
                    {
                        Vec2D[] poly = Flatten(contour, tol);
                        if (poly.Length >= 3)
                            polys.Add(poly);
                    }
                    x += Advance(face, c, em);
                }
                return polys;
            }

            static double Advance(SketchFontSpec face, char c, double em)
            {
                double width = Fonts.GetAdvanceWidth(face, c);
                if (width > 1e-9 || c is not ('⊥' or '∥' or '='))
                    return width;
                return em * 0.8;
            }

            static void AddFallback(List<Vec2D[]> polys, char c, double x, double em)
            {
                double h = em * 0.72;
                double t = em * 0.08;
                void Bar(double x0, double y0, double x1, double y1) =>
                    polys.Add(new[] { new Vec2D(x0, y0), new Vec2D(x1, y0), new Vec2D(x1, y1), new Vec2D(x0, y1) });
                switch (c)
                {
                    case '⊥':
                        Bar(x + em * 0.12, h - t, x + em * 0.72, h);
                        Bar(x + em * 0.42 - t * 0.5, 0, x + em * 0.42 + t * 0.5, h);
                        break;
                    case '∥':
                        Bar(x + em * 0.18, 0, x + em * 0.18 + t, h);
                        Bar(x + em * 0.46, 0, x + em * 0.46 + t, h);
                        break;
                    case '=':
                        Bar(x + em * 0.08, h * 0.62, x + em * 0.62, h * 0.62 + t);
                        Bar(x + em * 0.08, h * 0.28, x + em * 0.62, h * 0.28 + t);
                        break;
                }
            }

            static SketchFontSpec Face(double em)
            {
                if (_face != null && _em == em)
                    return _face;
                Exception last = null;
                foreach (string family in Families)
                {
                    var spec = new SketchFontSpec(family, em);
                    try
                    {
                        Fonts.GetMetrics(spec);
                        _face = spec;
                        _em = em;
                        return spec;
                    }
                    catch (Exception ex)
                    {
                        last = ex;
                    }
                }
                throw last ?? new InvalidOperationException("No sans-serif TrueType font is installed.");
            }

            static Vec2D[] Flatten(IReadOnlyList<Curve2D> contour, double tol)
            {
                var pts = new List<Vec2D>();
                foreach (Curve2D curve in contour)
                {
                    List<CurveVertex2D> verts = curve.Tessellate(Math.Max(tol, 1e-4));
                    if (verts == null)
                        continue;
                    foreach (CurveVertex2D v in verts)
                    {
                        if (pts.Count > 0 && (pts[^1] - v.Position).LengthSquared() < 1e-12)
                            continue;
                        pts.Add(v.Position);
                    }
                }
                if (pts.Count > 1 && (pts[0] - pts[^1]).LengthSquared() < 1e-12)
                    pts.RemoveAt(pts.Count - 1);
                return pts.ToArray();
            }

            public static void FillPolygon(byte[] coverage, int width, int height, Vec2D[] poly)
            {
                if (poly == null || poly.Length < 3)
                    return;
                Fill(coverage, width, height, new List<Vec2D[]> { poly });
            }

            static void Fill(byte[] coverage, int width, int height, List<Vec2D[]> polys)
            {
                if (polys.Count == 0)
                    return;
                double minX = double.MaxValue, minY = double.MaxValue, maxX = double.MinValue, maxY = double.MinValue;
                foreach (Vec2D[] poly in polys)
                {
                    foreach (Vec2D p in poly)
                    {
                        if (p.X < minX) minX = p.X;
                        if (p.Y < minY) minY = p.Y;
                        if (p.X > maxX) maxX = p.X;
                        if (p.Y > maxY) maxY = p.Y;
                    }
                }
                int x0 = Math.Max(0, (int)Math.Floor(minX));
                int y0 = Math.Max(0, (int)Math.Floor(minY));
                int x1 = Math.Min(width - 1, (int)Math.Ceiling(maxX));
                int y1 = Math.Min(height - 1, (int)Math.Ceiling(maxY));
                for (int y = y0; y <= y1; y++)
                {
                    for (int x = x0; x <= x1; x++)
                    {
                        int hit = 0;
                        for (int sy = 0; sy < 2; sy++)
                        {
                            for (int sx = 0; sx < 2; sx++)
                            {
                                if (Winding(polys, x + (sx + 0.5) * 0.5, y + (sy + 0.5) * 0.5) != 0)
                                    hit++;
                            }
                        }
                        if (hit == 0)
                            continue;
                        int i = y * width + x;
                        byte v = (byte)(hit * 255 / 4);
                        if (v > coverage[i])
                            coverage[i] = v;
                    }
                }
            }

            static int Winding(List<Vec2D[]> polys, double x, double y)
            {
                int winding = 0;
                foreach (Vec2D[] poly in polys)
                {
                    int n = poly.Length;
                    for (int i = 0, j = n - 1; i < n; j = i++)
                    {
                        double y0 = poly[j].Y, y1 = poly[i].Y;
                        if (!((y0 <= y && y1 > y) || (y1 <= y && y0 > y)))
                            continue;
                        double xHit = poly[j].X + (y - y0) / (y1 - y0) * (poly[i].X - poly[j].X);
                        if (xHit > x)
                            winding += y1 > y0 ? 1 : -1;
                    }
                }
                return winding;
            }
        }
    }
}
