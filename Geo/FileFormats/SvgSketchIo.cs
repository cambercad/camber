using System.Globalization;
using System.Text;
using System.Xml.Linq;
using Curves;
using Curves.Base;
using GeoCore;
using GeoSolver;
using GeoSolver.Sketcher;

namespace Geo
{
    /// <summary>
    /// Sketch ↔ SVG. Geometry is analytic for lines, circles, circular arcs, ellipses and Béziers.
    /// Coordinates are written Y-down (page upright). Load them with <c>flipY: true</c>
    /// so page-up is sketch +Y. Constraint markup lives in a group that import ignores.
    /// </summary>
    public static class SvgSketchWriter
    {
        const string Ns = "http://www.w3.org/2000/svg";

        public static void Write(string fileName, PlotterSketcher sketch, bool includeAnnotations, double maxDeviation)
        {
            if (sketch == null)
                throw new ArgumentNullException(nameof(sketch));
            if (string.IsNullOrWhiteSpace(fileName))
                throw new ArgumentException("SVG path is required.", nameof(fileName));
            if (maxDeviation <= 0)
                maxDeviation = 0.01;

            IReadOnlyList<Curve2D> curves = sketch.GetAllCurves();
            var geometry = new StringBuilder();
            Vec2D min = new Vec2D(double.MaxValue, double.MaxValue);
            Vec2D max = new Vec2D(double.MinValue, double.MinValue);
            var used = new HashSet<string>(StringComparer.Ordinal);
            if (curves != null)
            {
                foreach (Curve2D curve in curves)
                {
                    if (curve == null)
                        continue;
                    Expand(curve, maxDeviation, ref min, ref max);
                    geometry.AppendLine(CurveMarkup(curve, maxDeviation, used));
                }
            }

            double geoSpan = min.X > max.X ? 2 : Math.Max(max.X - min.X, max.Y - min.Y);
            if (geoSpan < 1e-6)
                geoSpan = 1;
            double font = geoSpan * 0.046;
            var picture = includeAnnotations ? BuildPicture(sketch, curves, font) : new SketchAnnotationPicture();
            picture.Expand(ref min, ref max, font);

            if (min.X > max.X)
            {
                min = new Vec2D(-1, -1);
                max = new Vec2D(1, 1);
            }
            double span = Math.Max(max.X - min.X, max.Y - min.Y);
            double pad = Math.Max(span * 0.08, maxDeviation);
            // Keep the text clear of the viewBox edge even when a label was pushed outside.
            pad = Math.Max(pad, font * 1.4);
            min -= new Vec2D(pad, pad);
            max += new Vec2D(pad, pad);
            double width = Math.Max(max.X - min.X, 1e-9);
            double height = Math.Max(max.Y - min.Y, 1e-9);
            // Page coordinates negate sketch Y, so the viewBox origin is the top of the drawing.
            double pageTop = -max.Y;

            var svg = new StringBuilder();
            svg.AppendLine("<?xml version=\"1.0\" encoding=\"UTF-8\"?>");
            svg.Append("<svg xmlns=\"").Append(Ns).Append("\" viewBox=\"");
            svg.Append(F(min.X)).Append(' ').Append(F(pageTop)).Append(' ').Append(F(width)).Append(' ').Append(F(height));
            svg.AppendLine("\">");
            svg.AppendLine("  <g id=\"geometry\">");
            svg.Append(geometry);
            svg.AppendLine("  </g>");
            if (picture.Segs.Count > 0 || picture.Labels.Count > 0)
            {
                svg.AppendLine("  <g id=\"camber-annotations\" data-camber=\"annotations\"");
                svg.Append(" fill=\"none\" stroke=\"#c45c00\" stroke-width=\"").Append(F(font * 0.08)).AppendLine("\">");
                foreach (SketchAnnotationPicture.Seg seg in picture.Segs)
                    AppendSvgLine(svg, seg, font);
                svg.Append("    <g font-family=\"sans-serif\" font-size=\"").Append(F(font)).AppendLine("\" text-anchor=\"middle\">");
                foreach (SketchAnnotationPicture.Lbl label in picture.Labels)
                    AppendSvgLabel(svg, label, font);
                svg.AppendLine("    </g>");
                svg.AppendLine("  </g>");
            }
            svg.AppendLine("</svg>");
            string dir = Path.GetDirectoryName(fileName);
            if (!string.IsNullOrEmpty(dir))
                Directory.CreateDirectory(dir);
            File.WriteAllText(fileName, svg.ToString(), new UTF8Encoding(false));
        }

        /// <summary>
        /// Constraint leaders and labels for a sketch. SVG export and the sketch view both draw this.
        /// <paramref name="em"/> is the label size in sketch units; zero uses a fraction of the geometry span.
        /// </summary>
        public static SketchAnnotationPicture BuildPicture(PlotterSketcher sketch, double em)
        {
            IReadOnlyList<Curve2D> curves = sketch == null ? null : sketch.GetAllCurves();
            if (em <= 0)
            {
                Vec2D lo = new Vec2D(double.MaxValue, double.MaxValue);
                Vec2D hi = new Vec2D(double.MinValue, double.MinValue);
                if (curves != null)
                {
                    foreach (Curve2D curve in curves)
                    {
                        if (curve != null)
                            Expand(curve, 1e-3, ref lo, ref hi);
                    }
                }
                double span = lo.X > hi.X ? 2 : Math.Max(hi.X - lo.X, hi.Y - lo.Y);
                if (span < 1e-6)
                    span = 1;
                em = span * 0.032;
            }
            return BuildPicture(sketch, curves, em);
        }

        static SketchAnnotationPicture BuildPicture(PlotterSketcher sketch, IReadOnlyList<Curve2D> curves, double em)
        {
            Vec2D lo = new Vec2D(double.MaxValue, double.MaxValue);
            Vec2D hi = new Vec2D(double.MinValue, double.MinValue);
            if (curves != null)
            {
                foreach (Curve2D curve in curves)
                {
                    if (curve != null)
                        Expand(curve, Math.Max(em * 0.02, 1e-4), ref lo, ref hi);
                }
            }
            Vec2D center = lo.X > hi.X ? new Vec2D(0, 0) : (lo + hi) * 0.5;
            var layout = new AnnotationLayout(center, em);
            Vec2D unusedMin = lo, unusedMax = hi;
            if (sketch is ConstrainedSketcher constrained)
                WriteAnnotations(null, null, constrained.GetConstraints(), layout, ref unusedMin, ref unusedMax);
            return layout.Picture;
        }

        static void AppendSvgLine(StringBuilder svg, SketchAnnotationPicture.Seg seg, double font)
        {
            Vec2D a = Page(seg.A), b = Page(seg.B);
            svg.Append("    <path data-camber=\"annotation\" data-kind=\"").Append(seg.Kind)
                .Append("\" stroke=\"").Append(seg.Color)
                .Append("\" d=\"M ").Append(F(a.X)).Append(' ').Append(F(a.Y))
                .Append(" L ").Append(F(b.X)).Append(' ').Append(F(b.Y)).AppendLine("\"/>");
            if (seg.Span || seg.Tip)
                AppendArrow(svg, seg.B, seg.A, seg.Kind, seg.Color, font);
            if (seg.Span)
                AppendArrow(svg, seg.A, seg.B, seg.Kind, seg.Color, font);
        }

        static void AppendArrow(StringBuilder svg, Vec2D tip, Vec2D other, string kind, string color, double font)
        {
            Vec2D delta = other - tip;
            double span = Math.Sqrt(delta.LengthSquared());
            double len = Math.Min(font * 0.62, span * 0.28);
            if (len < font * 0.18)
                return;
            Vec2D u = delta / span;
            Vec2D n = new Vec2D(-u.Y, u.X);
            double w = len * 0.42;
            Vec2D back = tip + u * len;
            Vec2D p1 = Page(tip), p2 = Page(back + n * w), p3 = Page(back - n * w);
            svg.Append("    <polygon data-camber=\"annotation\" data-kind=\"").Append(kind)
                .Append("\" fill=\"").Append(color).Append("\" stroke=\"none\" points=\"")
                .Append(F(p1.X)).Append(',').Append(F(p1.Y)).Append(' ')
                .Append(F(p2.X)).Append(',').Append(F(p2.Y)).Append(' ')
                .Append(F(p3.X)).Append(',').Append(F(p3.Y)).AppendLine("\"/>");
        }

        static void AppendSvgLabel(StringBuilder svg, SketchAnnotationPicture.Lbl label, double font)
        {
            SvgPngRasterizer.TextInk ink = SvgPngRasterizer.MeasureInk(font, label.Text);
            double pad = font * 0.16;
            double hw = label.Hw > 0 ? label.Hw : ink.HalfWidth + pad;
            double hh = label.Hh > 0 ? label.Hh : ink.HalfHeight + pad;
            Vec2D pageAt = Page(label.At);
            double rx = Math.Min(hw, hh) * 0.45;
            svg.Append("      <rect data-camber=\"annotation\" data-kind=\"").Append(label.Kind)
                .Append("\" x=\"").Append(F(pageAt.X - hw)).Append("\" y=\"").Append(F(pageAt.Y - hh))
                .Append("\" width=\"").Append(F(hw * 2)).Append("\" height=\"").Append(F(hh * 2))
                .Append("\" rx=\"").Append(F(rx)).Append("\" ry=\"").Append(F(rx))
                .Append("\" fill=\"").Append(label.Fill).Append("\" fill-opacity=\"0.5\" stroke=\"").Append(label.Border)
                .Append("\" stroke-width=\"").Append(F(font * 0.055)).AppendLine("\"/>");
            svg.Append("      <text data-camber=\"annotation\" data-kind=\"").Append(label.Kind)
                .Append("\" fill=\"").Append(label.Ink).Append("\" stroke=\"none\" x=\"").Append(F(pageAt.X + ink.OriginX))
                .Append("\" y=\"").Append(F(pageAt.Y + ink.OriginY)).Append("\">")
                .Append(Xml(label.Text)).AppendLine("</text>");
        }

        static void Expand(Curve2D curve, double deviation, ref Vec2D min, ref Vec2D max)
        {
            if (curve is Circle2D circle)
            {
                Include(ref min, ref max, circle.Center + new Vec2D(circle.Radius, circle.Radius));
                Include(ref min, ref max, circle.Center - new Vec2D(circle.Radius, circle.Radius));
                return;
            }
            List<CurveVertex2D> verts = curve.Tessellate(deviation);
            if (verts == null)
                return;
            foreach (CurveVertex2D v in verts)
                Include(ref min, ref max, v.Position);
        }

        static void Include(ref Vec2D min, ref Vec2D max, Vec2D p)
        {
            if (p.X < min.X) min.X = p.X;
            if (p.Y < min.Y) min.Y = p.Y;
            if (p.X > max.X) max.X = p.X;
            if (p.Y > max.Y) max.Y = p.Y;
        }

        static string CurveMarkup(Curve2D curve, double deviation, HashSet<string> used)
        {
            string id = UniqueId(string.IsNullOrEmpty(curve.Name) ? "curve" : curve.Name, used);
            bool construction = curve.IsHelperGeometry;
            string extra = construction ? " data-construction=\"1\" stroke-dasharray=\"0.12 0.08\"" : "";
            string stroke = construction ? "#2f6fed" : "#1a1a1a";
            string common = " id=\"" + Xml(id) + "\" fill=\"none\" stroke=\"" + stroke + "\" stroke-width=\"0.02\"" + extra;

            if (curve is Line2D line)
            {
                Vec2D a = Page(line.StartPosition), b = Page(line.EndPosition);
                return "    <line" + common + " x1=\"" + F(a.X) + "\" y1=\"" + F(a.Y) + "\" x2=\"" + F(b.X) + "\" y2=\"" + F(b.Y) + "\"/>";
            }
            if (curve is Circle2D circle)
            {
                Vec2D c = Page(circle.Center);
                return "    <circle" + common + " cx=\"" + F(c.X) + "\" cy=\"" + F(c.Y) + "\" r=\"" + F(circle.Radius) + "\"/>";
            }
            if (curve is Arc2D arc)
            {
                Vec2D a = Page(arc.StartPosition), b = Page(arc.EndPosition);
                double sweep = arc.AngleEnd - arc.AngleStart;
                int large = Math.Abs(sweep) > Math.PI ? 1 : 0;
                // Negating Y reverses orientation, so the SVG sweep flag is inverted.
                int positive = sweep >= 0 ? 0 : 1;
                return "    <path" + common + " d=\"M " + F(a.X) + " " + F(a.Y) + " A " + F(arc.Radius) + " " + F(arc.Radius)
                    + " 0 " + large + " " + positive + " " + F(b.X) + " " + F(b.Y) + "\"/>";
            }
            if (curve is Ellipse2D ellipse)
            {
                double rotation = -Math.Atan2(ellipse.MajorAxis.Y, ellipse.MajorAxis.X) * 180.0 / Math.PI;
                Vec2D c = Page(ellipse.Center);
                if (ellipse.IsFullEllipse)
                {
                    return "    <ellipse" + common + " cx=\"" + F(c.X) + "\" cy=\"" + F(c.Y)
                        + "\" rx=\"" + F(ellipse.MajorAxisLength) + "\" ry=\"" + F(ellipse.MinorAxisLength)
                        + "\" transform=\"rotate(" + F(rotation) + " " + F(c.X) + " " + F(c.Y) + ")\"/>";
                }
                Vec2D a = Page(ellipse.StartPosition), b = Page(ellipse.EndPosition);
                double sweep = ellipse.EndAngle - ellipse.StartAngle;
                int large = Math.Abs(sweep) > Math.PI ? 1 : 0;
                int positive = sweep >= 0 ? 0 : 1;
                return "    <path" + common + " d=\"M " + F(a.X) + " " + F(a.Y) + " A " + F(ellipse.MajorAxisLength) + " "
                    + F(ellipse.MinorAxisLength) + " " + F(rotation) + " " + large + " " + positive + " " + F(b.X) + " " + F(b.Y) + "\"/>";
            }
            if (curve is Bezier2D bezier && bezier.ControlPoints.Length >= 2 && bezier.ControlPoints.Length <= 4)
            {
                Vec2D[] c = bezier.ControlPoints;
                var d = new StringBuilder();
                Vec2D p0 = Page(c[0]);
                d.Append("M ").Append(F(p0.X)).Append(' ').Append(F(p0.Y));
                if (c.Length == 2)
                {
                    Vec2D p1 = Page(c[1]);
                    d.Append(" L ").Append(F(p1.X)).Append(' ').Append(F(p1.Y));
                }
                else if (c.Length == 3)
                {
                    Vec2D p1 = Page(c[1]);
                    Vec2D p2 = Page(c[2]);
                    d.Append(" Q ").Append(F(p1.X)).Append(' ').Append(F(p1.Y)).Append(' ').Append(F(p2.X)).Append(' ').Append(F(p2.Y));
                }
                else
                {
                    Vec2D p1 = Page(c[1]);
                    Vec2D p2 = Page(c[2]);
                    Vec2D p3 = Page(c[3]);
                    d.Append(" C ").Append(F(p1.X)).Append(' ').Append(F(p1.Y)).Append(' ')
                        .Append(F(p2.X)).Append(' ').Append(F(p2.Y)).Append(' ')
                        .Append(F(p3.X)).Append(' ').Append(F(p3.Y));
                }
                return "    <path" + common + " data-kind=\"bezier\" d=\"" + d + "\"/>";
            }

            List<CurveVertex2D> verts = curve.Tessellate(deviation);
            var path = new StringBuilder();
            if (verts != null)
            {
                for (int i = 0; i < verts.Count; i++)
                {
                    Vec2D p = Page(verts[i].Position);
                    path.Append(i == 0 ? "M " : " L ").Append(F(p.X)).Append(' ').Append(F(p.Y));
                }
            }
            return "    <path" + common + " data-kind=\"sampled\" d=\"" + path + "\"/>";
        }

        static void WriteAnnotations(StringBuilder svg, StringBuilder labels, IList<IBaseEquation> constraints, AnnotationLayout layout, ref Vec2D min, ref Vec2D max)
        {
            if (constraints == null)
                return;
            foreach (IBaseEquation constraint in constraints)
            {
                if (constraint == null || constraint is UnitVector2d)
                    continue;
                try
                {
                    AppendAnnotation(svg, labels, constraint, layout, ref min, ref max);
                }
                catch
                {
                    // A constraint the solver uses internally may not have drawable points.
                }
            }
        }

        static bool AppendAnnotation(StringBuilder svg, StringBuilder labels, IBaseEquation constraint, AnnotationLayout layout, ref Vec2D min, ref Vec2D max)
        {
            layout.BeginConstraint();
            switch (constraint)
            {
                case DistanceBetweenPoints2d distance:
                    Dimension(svg, labels, distance.Point1.Evaluate(), distance.Point2.Evaluate(), Num(distance.Distance.Evaluate()), "distance", layout, ref min, ref max);
                    return true;
                case HorizontalDistanceBetweenPoints2d horizontal:
                    {
                        Vec2D a = horizontal.Point1.Evaluate();
                        Vec2D b = horizontal.Point2.Evaluate();
                        Dimension(svg, labels, a, new Vec2D(b.X, a.Y), Num(horizontal.Distance), "horizontal-distance", layout, ref min, ref max);
                        return true;
                    }
                case VerticalDistanceBetweenPoints2d vertical:
                    {
                        Vec2D a = vertical.Point1.Evaluate();
                        Vec2D b = vertical.Point2.Evaluate();
                        Dimension(svg, labels, a, new Vec2D(a.X, b.Y), Num(vertical.Distance), "vertical-distance", layout, ref min, ref max);
                        return true;
                    }
                case DistancePointLine2d offset:
                    {
                        Vec2D point = offset.Point.Evaluate();
                        Vec2D a = offset.Line.CStart.Evaluate();
                        Vec2D b = offset.Line.CEnd.Evaluate();
                        Vec2D dir = b - a;
                        double len2 = dir.LengthSquared();
                        double t = len2 > 0 ? ((point - a).Dot(dir)) / len2 : 0;
                        Dimension(svg, labels, point, a + dir * t, Num(offset.Distance), "distance-to-line", layout, ref min, ref max);
                        return true;
                    }
                case RadiusConstraint2d radius:
                    RadiusCallout(svg, labels, radius.Circular, "R" + Num(radius.Radius), "radius", layout, ref min, ref max);
                    return true;
                case AngleBetweenLines2d angle:
                    CornerOrPair(svg, labels, angle.Line1, angle.Line2, Num(angle.AngleRadians * 180.0 / Math.PI) + "°", "angle", layout, corner: false, ref min, ref max);
                    return true;
                case AngleBetweenLineAndArc2d angleArc:
                    {
                        Vec2D at = angleArc.AtArcStart ? angleArc.Arc.CStart.Evaluate() : angleArc.Arc.CEnd.Evaluate();
                        TagOne(svg, labels, at, at - layout.Center, Num(angleArc.AngleRadians * 180.0 / Math.PI) + "°", "angle", layout, ref min, ref max);
                        return true;
                    }
                case PointOnPoint2d coincident:
                    Mark(svg, (coincident.Point1.Evaluate() + coincident.Point2.Evaluate()) * 0.5, "coincident", layout, ref min, ref max);
                    return true;
                case Horizontal2d horizontalLine:
                    TagLine(svg, labels, horizontalLine.Line, "H", "horizontal", layout, ref min, ref max);
                    return true;
                case Vertical2d verticalLine:
                    TagLine(svg, labels, verticalLine.Line, "V", "vertical", layout, ref min, ref max);
                    return true;
                case Parallel2d parallel:
                    TagPair(svg, labels, Along(parallel.Line1, "parallel"), Along(parallel.Line2, "parallel"), "∥", "parallel", layout, ref min, ref max);
                    return true;
                case Perpendicular2d perpendicular:
                    CornerOrPair(svg, labels, perpendicular.Line1, perpendicular.Line2, "⊥", "perpendicular", layout, corner: true, ref min, ref max);
                    return true;
                case EqualLength2d equal:
                    TagPair(svg, labels, Along(equal.Line1, "equal-length"), Along(equal.Line2, "equal-length"), "=L", "equal-length", layout, ref min, ref max);
                    return true;
                case EqualRadius2d equalRadius:
                    {
                        Vec2D at1 = OnCircular(equalRadius.Circular1, AnchorT("equal-radius", equalRadius.Circular1.CCenter.Evaluate(), equalRadius.Circular2.CCenter.Evaluate()));
                        Vec2D at2 = OnCircular(equalRadius.Circular2, AnchorT("equal-radius", equalRadius.Circular2.CCenter.Evaluate(), equalRadius.Circular1.CCenter.Evaluate()));
                        TagOne(svg, labels, at1, at1 - equalRadius.Circular1.CCenter.Evaluate(), "=R", "equal-radius", layout, ref min, ref max);
                        TagOne(svg, labels, at2, at2 - equalRadius.Circular2.CCenter.Evaluate(), "=R", "equal-radius", layout, ref min, ref max);
                        return true;
                    }
                case Concentric2d concentric:
                    TagPair(svg, labels, concentric.Circular1.CCenter.Evaluate(), concentric.Circular2.CCenter.Evaluate(), "C", "concentric", layout, ref min, ref max);
                    return true;
                case PointOnLineConstraint2d onLine:
                    Mark(svg, onLine.Point.Evaluate(), "point-on-line", layout, ref min, ref max);
                    return true;
                case PointOnCircle2d onCircle:
                    Mark(svg, onCircle.Point.Evaluate(), "point-on-circle", layout, ref min, ref max);
                    return true;
                case PointOnArc2d onArc:
                    Mark(svg, onArc.Point.Evaluate(), "point-on-arc", layout, ref min, ref max);
                    return true;
                case Midpoint2d midpoint:
                    Mark(svg, midpoint.Point.Evaluate(), "midpoint", layout, ref min, ref max);
                    return true;
                case TangentLineCircular2d tangent:
                    {
                        Vec2D onLine = Project(tangent.Line.CStart.Evaluate(), tangent.Line.CEnd.Evaluate(), tangent.Circular.CCenter.Evaluate());
                        double radius = tangent.Circular.CRadius.Evaluate();
                        Vec2D radial = onLine - tangent.Circular.CCenter.Evaluate();
                        Vec2D rim = radial.LengthSquared() > 1e-12
                            ? tangent.Circular.CCenter.Evaluate() + Unit(radial, new Vec2D(1, 0)) * radius
                            : tangent.Circular.CCenter.Evaluate() + new Vec2D(radius, 0);
                        TagPair(svg, labels, onLine, rim, "T", "tangent", layout, ref min, ref max);
                        return true;
                    }
                case TangentCircularCircular2d tangentCircles:
                    TagPair(svg, labels, RimToward(tangentCircles.Circular1, tangentCircles.Circular2.CCenter.Evaluate()), RimToward(tangentCircles.Circular2, tangentCircles.Circular1.CCenter.Evaluate()), "T", "tangent", layout, ref min, ref max);
                    return true;
                case Colinear2d colinear:
                    TagPair(svg, labels, Along(colinear.Line1, "colinear"), Along(colinear.Line2, "colinear"), "COL", "colinear", layout, ref min, ref max);
                    return true;
                case SymmetricAboutLine2d symmetric:
                    Tick(svg, Mid(symmetric.SymmetryLine), Normal(symmetric.SymmetryLine), "symmetric", layout, ref min, ref max);
                    TagPair(svg, labels, symmetric.Point1.Evaluate(), symmetric.Point2.Evaluate(), "SYM", "symmetric", layout, ref min, ref max);
                    return true;
                default:
                    layout.RewindColor();
                    return false;
            }
        }

        static Vec2D Mid(CLine2D line)
        {
            return (line.CStart.Evaluate() + line.CEnd.Evaluate()) * 0.5;
        }

        /// <summary>
        /// Stable fraction in [0.1, 0.9] of uniform arc length. Same geometry always picks the same spot.
        /// </summary>
        static double AnchorT(string kind, params Vec2D[] points)
        {
            uint h = 2166136261;
            foreach (char c in kind)
                h = (h ^ c) * 16777619;
            foreach (Vec2D p in points)
            {
                h = (h ^ (uint)Math.Round(p.X * 10000.0)) * 16777619;
                h = (h ^ (uint)Math.Round(p.Y * 10000.0)) * 16777619;
            }
            return 0.1 + 0.8 * ((h & 0xFFFFFF) / (double)0x1000000);
        }

        static Vec2D Along(CLine2D line, string kind)
        {
            Vec2D a = line.CStart.Evaluate();
            Vec2D b = line.CEnd.Evaluate();
            return a + (b - a) * AnchorT(kind, a, b);
        }

        static Vec2D OnCircular(ICircular2D circular, double t)
        {
            if (circular is Curve2D curve)
                return curve.EvaluateVertex(t).Position;
            Vec2D center = circular.CCenter.Evaluate();
            double radius = Math.Abs(circular.CRadius.Evaluate());
            double angle = t * 2.0 * Math.PI;
            return center + new Vec2D(Math.Cos(angle), Math.Sin(angle)) * radius;
        }

        static Vec2D IntersectOrMid(CLine2D a, CLine2D b)
        {
            Vec2D p = a.CStart.Evaluate();
            Vec2D r = a.CEnd.Evaluate() - p;
            Vec2D q = b.CStart.Evaluate();
            Vec2D s = b.CEnd.Evaluate() - q;
            double den = r.X * s.Y - r.Y * s.X;
            if (Math.Abs(den) < 1e-12)
                return (Mid(a) + Mid(b)) * 0.5;
            double t = ((q.X - p.X) * s.Y - (q.Y - p.Y) * s.X) / den;
            return p + r * t;
        }

        static void Dimension(StringBuilder svg, StringBuilder labels, Vec2D a, Vec2D b, string text, string kind, AnnotationLayout layout, ref Vec2D min, ref Vec2D max)
        {
            Vec2D delta = b - a;
            double len = Math.Sqrt(delta.LengthSquared());
            Vec2D dir = len > 1e-12 ? delta / len : new Vec2D(1, 0);
            Vec2D normal = new Vec2D(-dir.Y, dir.X);
            Vec2D mid = (a + b) * 0.5;
            if (normal.Dot(mid - layout.Center) < 0)
                normal = -normal;

            layout.Measure(text, out double hw, out double hh);
            // The value sits on the dimension line when the line is long enough for the chip and both arrows.
            bool fits = len >= hw * 2 + layout.Font * 1.7;
            double outside = hh + layout.Font * 0.28;
            double gap = layout.Font * 1.45;
            Vec2D textAt = mid + normal * (gap + (fits ? 0 : outside));
            for (int i = 0; i < 8 && (layout.Hits(textAt, hw, hh) || layout.Hits(mid + normal * gap, Math.Max(len * 0.5, hw), layout.Font * 0.4)); i++)
            {
                gap += layout.Font * 0.75;
                textAt = mid + normal * (gap + (fits ? 0 : outside));
            }
            if (layout.Hits(textAt, hw, hh))
                textAt = layout.Place(textAt, normal, text);
            else
                layout.Claim(textAt, text);

            Vec2D a2 = a + normal * gap;
            Vec2D b2 = b + normal * gap;
            Vec2D dimMid = (a2 + b2) * 0.5;
            Path3(layout, a, a2, b, b2, a2, b2, kind);
            if ((textAt - dimMid).LengthSquared() > layout.Font * layout.Font * 0.04)
                Leader(svg, dimMid, textAt, text, kind, layout, ref min, ref max);
            LabelExact(labels, textAt, text, kind, layout, ref min, ref max);
        }

        static void RadiusCallout(StringBuilder svg, StringBuilder labels, ICircular2D circular, string text, string kind, AnnotationLayout layout, ref Vec2D min, ref Vec2D max)
        {
            Vec2D center = circular.CCenter.Evaluate();
            Vec2D rim = OnCircular(circular, AnchorT(kind, center, new Vec2D(circular.CRadius.Evaluate(), 0)));
            Vec2D outward = Unit(rim - center, new Vec2D(1, 0.4));
            Vec2D label = layout.Place(rim, outward, text);
            Leader(svg, rim, label, text, kind, layout, ref min, ref max, arrow: true);
            LabelExact(labels, label, text, kind, layout, ref min, ref max);
        }

        static void TagLine(StringBuilder svg, StringBuilder labels, CLine2D line, string text, string kind, AnnotationLayout layout, ref Vec2D min, ref Vec2D max)
        {
            Vec2D at = Along(line, kind);
            Vec2D normal = Normal(line);
            if (normal.Dot(at - layout.Center) < 0)
                normal = -normal;
            TagOne(svg, labels, at, normal, text, kind, layout, ref min, ref max);
        }

        static void TagOne(StringBuilder svg, StringBuilder labels, Vec2D at, Vec2D prefer, string text, string kind, AnnotationLayout layout, ref Vec2D min, ref Vec2D max)
        {
            Vec2D label = layout.Place(at, prefer, text);
            Leader(svg, at, label, text, kind, layout, ref min, ref max);
            LabelExact(labels, label, text, kind, layout, ref min, ref max);
        }

        static void TagPair(StringBuilder svg, StringBuilder labels, Vec2D p, Vec2D q, string text, string kind, AnnotationLayout layout, ref Vec2D min, ref Vec2D max)
        {
            // One shared label only while the leaders stay short. Beyond that, a mark
            // beside each entity keeps the pairing readable without a line across the sketch.
            if ((p - q).LengthSquared() > layout.Font * layout.Font * 10)
            {
                TagOne(svg, labels, p, p - q, text, kind, layout, ref min, ref max);
                TagOne(svg, labels, q, q - p, text, kind, layout, ref min, ref max);
                return;
            }
            TagBetween(svg, labels, p, q, text, kind, layout, ref min, ref max);
        }

        static void TagBetween(StringBuilder svg, StringBuilder labels, Vec2D p, Vec2D q, string text, string kind, AnnotationLayout layout, ref Vec2D min, ref Vec2D max)
        {
            Vec2D mid = (p + q) * 0.5;
            layout.Measure(text, out double hw, out double hh);
            Vec2D label;
            if (!layout.Hits(mid, hw, hh))
            {
                layout.Claim(mid, text);
                label = mid;
            }
            else
            {
                Vec2D prefer = new Vec2D(-(q - p).Y, (q - p).X);
                if (prefer.LengthSquared() < 1e-18)
                    prefer = mid - layout.Center;
                label = layout.Place(mid, prefer, text);
            }
            Leader(svg, p, label, text, kind, layout, ref min, ref max);
            Leader(svg, q, label, text, kind, layout, ref min, ref max);
            LabelExact(labels, label, text, kind, layout, ref min, ref max);
        }

        static void CornerOrPair(StringBuilder svg, StringBuilder labels, CLine2D line1, CLine2D line2, string text, string kind, AnnotationLayout layout, bool corner, ref Vec2D min, ref Vec2D max)
        {
            Vec2D hit = IntersectOrMid(line1, line2);
            double tol = layout.Font * 0.75;
            if (!OnSegment(line1, hit, tol) || !OnSegment(line2, hit, tol))
            {
                // The lines meet past a fillet. Mark the ends nearest that corner, not the midpoints.
                TagPair(svg, labels, ClosestEnd(line1, hit), ClosestEnd(line2, hit), text, kind, layout, ref min, ref max);
                return;
            }
            if (corner)
                RightAngle(svg, hit, line1.CEnd.Evaluate() - line1.CStart.Evaluate(), line2.CEnd.Evaluate() - line2.CStart.Evaluate(), kind, layout, ref min, ref max);
            TagOne(svg, labels, hit, hit - layout.Center, text, kind, layout, ref min, ref max);
        }

        static void RightAngle(StringBuilder svg, Vec2D hit, Vec2D dir1, Vec2D dir2, string kind, AnnotationLayout layout, ref Vec2D min, ref Vec2D max)
        {
            Vec2D u0 = Unit(dir1, new Vec2D(1, 0));
            Vec2D v0 = Unit(dir2, new Vec2D(0, 1));
            Vec2D outward = hit - layout.Center;
            Vec2D bu = u0, bv = v0;
            double best = double.NegativeInfinity;
            for (int su = -1; su <= 1; su += 2)
            {
                for (int sv = -1; sv <= 1; sv += 2)
                {
                    Vec2D u = u0 * su;
                    Vec2D v = v0 * sv;
                    double score = (u + v).Dot(outward);
                    if (score > best)
                    {
                        best = score;
                        bu = u;
                        bv = v;
                    }
                }
            }
            double s = layout.Font * 0.55;
            Vec2D a = hit + bu * s;
            Vec2D b = a + bv * s;
            Vec2D c = hit + bv * s;
            layout.Picture.Line(a, b, kind);
            layout.Picture.Line(b, c, kind);
        }

        static void Tick(StringBuilder svg, Vec2D at, Vec2D along, string kind, AnnotationLayout layout, ref Vec2D min, ref Vec2D max)
        {
            Vec2D u = Unit(along, new Vec2D(1, 0));
            double s = layout.Font * 0.28;
            Path2(layout, at - u * s, at + u * s, kind);
        }

        static void Leader(StringBuilder svg, Vec2D from, Vec2D label, string text, string kind, AnnotationLayout layout, ref Vec2D min, ref Vec2D max, bool arrow = false)
        {
            layout.Measure(text, out double hw, out double hh);
            Vec2D delta = label - from;
            double len2 = delta.LengthSquared();
            Vec2D stop = label;
            if (len2 > 1e-12)
            {
                double len = Math.Sqrt(len2);
                Vec2D u = delta / len;
                double tx = Math.Abs(u.X) < 1e-8 ? double.MaxValue : hw / Math.Abs(u.X);
                double ty = Math.Abs(u.Y) < 1e-8 ? double.MaxValue : hh / Math.Abs(u.Y);
                double inset = Math.Min(tx, ty);
                stop = len > inset ? label - u * inset : from;
            }
            if ((stop - from).LengthSquared() < layout.Font * layout.Font * 0.02)
                return;
            if (arrow)
                layout.Picture.Line(stop, from, kind, tip: true);
            else
                Path2(layout, from, stop, kind);
        }

        static void Path2(AnnotationLayout layout, Vec2D a, Vec2D b, string kind)
        {
            layout.Picture.Line(a, b, kind);
        }

        static void Path3(AnnotationLayout layout, Vec2D a, Vec2D a2, Vec2D b, Vec2D b2, Vec2D c, Vec2D d, string kind)
        {
            layout.Picture.Line(a, a2, kind);
            layout.Picture.Line(b, b2, kind);
            layout.Picture.Line(c, d, kind, span: true);
        }

        static void Mark(StringBuilder svg, Vec2D p, string kind, AnnotationLayout layout, ref Vec2D min, ref Vec2D max)
        {
            double s = layout.Font * 0.32;
            layout.Picture.Line(p + new Vec2D(-s, -s), p + new Vec2D(s, s), kind);
            layout.Picture.Line(p + new Vec2D(-s, s), p + new Vec2D(s, -s), kind);
        }

        static void LabelExact(StringBuilder labels, Vec2D at, string text, string kind, AnnotationLayout layout, ref Vec2D min, ref Vec2D max)
        {
            layout.Measure(text, out double hw, out double hh);
            layout.Picture.Text(at, text, kind, hw, hh);
        }

        static Vec2D Unit(Vec2D v, Vec2D fallback)
        {
            double len2 = v.LengthSquared();
            return len2 < 1e-18 ? fallback : v / Math.Sqrt(len2);
        }

        static Vec2D ClosestEnd(CLine2D line, Vec2D point)
        {
            Vec2D a = line.CStart.Evaluate();
            Vec2D b = line.CEnd.Evaluate();
            return (point - a).LengthSquared() <= (point - b).LengthSquared() ? a : b;
        }

        static Vec2D Normal(CLine2D line)
        {
            Vec2D d = line.CEnd.Evaluate() - line.CStart.Evaluate();
            return Unit(new Vec2D(-d.Y, d.X), new Vec2D(0, 1));
        }

        static Vec2D RimToward(ICircular2D circular, Vec2D toward)
        {
            Vec2D center = circular.CCenter.Evaluate();
            return center + Unit(toward - center, new Vec2D(1, 0)) * Math.Abs(circular.CRadius.Evaluate());
        }

        static Vec2D Project(Vec2D a, Vec2D b, Vec2D point)
        {
            Vec2D dir = b - a;
            double len2 = dir.LengthSquared();
            if (len2 < 1e-18)
                return a;
            double t = Math.Clamp((point - a).Dot(dir) / len2, 0, 1);
            return a + dir * t;
        }

        static bool OnSegment(CLine2D line, Vec2D point, double tol)
        {
            Vec2D a = line.CStart.Evaluate();
            Vec2D b = line.CEnd.Evaluate();
            Vec2D closest = Project(a, b, point);
            if ((point - closest).LengthSquared() > tol * tol)
                return false;
            Vec2D dir = b - a;
            double len2 = dir.LengthSquared();
            if (len2 < 1e-18)
                return true;
            double t = (point - a).Dot(dir) / len2;
            return t >= -0.08 && t <= 1.08;
        }

        /// <summary>
        /// Fixed rainbow for constraint chips. Hue stays on 0..250°, which is red through
        /// blue-violet. The rest of the wheel is purple, magenta and pink, and is unused.
        /// Successive constraints jump by a coprime step and alternate full brightness with 60%.
        /// </summary>
        static class ConstraintColors
        {
            public readonly struct Chip
            {
                public readonly string Fill, Text, Border;
                public Chip(string fill, string text, string border)
                {
                    Fill = fill;
                    Text = text;
                    Border = border;
                }
            }

            public const int Count = 16;
            const double Arc = 250.0;
            public static readonly Chip[] Palette = Build();

            static Chip[] Build()
            {
                var colors = new Chip[Count];
                for (int i = 0; i < Count; i++)
                {
                    int slot = (i * 7) % Count;
                    double hue = Arc * slot / Count;
                    Pleasant(hue, i % 2 != 0, out double saturation, out double value);
                    colors[i] = new Chip(Hex(hue, saturation, value), Ink(hue, saturation, value), Hex(hue, saturation, value * 0.75));
                }
                return colors;
            }

            /// <summary>
            /// Saturated hues read clearly. Yellow does not: full yellow glares and a darkened yellow turns olive.
            /// Keep that band light and softer, as gold.
            /// </summary>
            static void Pleasant(double hue, bool dim, out double saturation, out double value)
            {
                double yellow = Math.Exp(-Math.Pow((hue - 55) / 26.0, 2));
                saturation = 0.8 - 0.38 * yellow;
                value = (dim ? 0.62 : 0.96) + (0.94 - (dim ? 0.62 : 0.96)) * yellow;
            }

            static string Ink(double hue, double saturation, double value)
            {
                byte r, g, b;
                Rgb(hue, saturation, value, out r, out g, out b);
                double y = (0.2126 * r + 0.7152 * g + 0.0722 * b) / 255.0;
                return y > 0.55 ? "#1a1a1a" : "#ffffff";
            }

            static string Hex(double hue, double saturation, double value)
            {
                byte r, g, b;
                Rgb(hue, saturation, value, out r, out g, out b);
                return "#" + r.ToString("x2") + g.ToString("x2") + b.ToString("x2");
            }

            static void Rgb(double hue, double saturation, double value, out byte r, out byte g, out byte b)
            {
                double c = value * saturation;
                double h = (hue % 360.0) / 60.0;
                double x = c * (1.0 - Math.Abs(h % 2.0 - 1.0));
                double m = value - c;
                double rp, gp, bp;
                int sector = (int)Math.Floor(h);
                switch (sector)
                {
                    case 0: rp = c; gp = x; bp = 0; break;
                    case 1: rp = x; gp = c; bp = 0; break;
                    case 2: rp = 0; gp = c; bp = x; break;
                    case 3: rp = 0; gp = x; bp = c; break;
                    case 4: rp = x; gp = 0; bp = c; break;
                    default: rp = c; gp = 0; bp = x; break;
                }
                r = (byte)Math.Clamp((int)Math.Round((rp + m) * 255), 0, 255);
                g = (byte)Math.Clamp((int)Math.Round((gp + m) * 255), 0, 255);
                b = (byte)Math.Clamp((int)Math.Round((bp + m) * 255), 0, 255);
            }
        }

        /// <summary>
        /// Puts each label beside its anchor. Chips never overlap each other.
        /// A leader is avoided only when a nearby spot is free.
        /// </summary>
        sealed class AnnotationLayout
        {
            public Vec2D Center { get; }
            public double Font { get; }
            public SketchAnnotationPicture Picture { get; } = new SketchAnnotationPicture();
            readonly List<(Vec2D Center, double Hw, double Hh)> _boxes = new();

            public AnnotationLayout(Vec2D center, double font)
            {
                Center = center;
                Font = font;
            }

            int _color = -1;

            public void BeginConstraint()
            {
                ConstraintColors.Chip chip = ConstraintColors.Palette[++_color % ConstraintColors.Palette.Length];
                Picture.Stroke = chip.Fill;
                Picture.Fill = chip.Fill;
                Picture.Ink = chip.Text;
                Picture.Border = chip.Border;
            }

            public void RewindColor()
            {
                if (_color >= 0)
                    _color--;
            }

            public void Measure(string text, out double hw, out double hh)
            {
                SvgPngRasterizer.TextInk ink = SvgPngRasterizer.MeasureInk(Font, text);
                double pad = Font * 0.16;
                hw = ink.HalfWidth + pad;
                hh = ink.HalfHeight + pad;
            }

            public bool Hits(Vec2D center, double hw, double hh)
            {
                double gap = Font * 0.12;
                foreach ((Vec2D box, double boxHw, double boxHh) in _boxes)
                {
                    if (Math.Abs(center.X - box.X) < hw + boxHw + gap && Math.Abs(center.Y - box.Y) < hh + boxHh + gap)
                        return true;
                }
                return false;
            }

            public void Claim(Vec2D center, string text)
            {
                Measure(text, out double hw, out double hh);
                _boxes.Add((center, hw, hh));
            }

            public Vec2D Place(Vec2D anchor, Vec2D preferred, string text)
            {
                Measure(text, out double hw, out double hh);
                Vec2D dir = Unit(preferred, new Vec2D(0, 1));
                Vec2D tangent = new Vec2D(-dir.Y, dir.X);
                double reach = Math.Abs(dir.X) * hw + Math.Abs(dir.Y) * hh + Font * 0.25;
                double step = Math.Max(hw, hh) * 1.15;
                Vec2D ideal = anchor + dir * reach;
                Vec2D best = ideal;
                double bestScore = double.MaxValue;
                for (int ring = 0; ring < 4; ring++)
                {
                    for (int side = 0; side < 2; side++)
                    {
                        double s = side == 0 ? 1 : -1;
                        for (int k = -3; k <= 3; k++)
                        {
                            Vec2D candidate = anchor + dir * (s * (reach + ring * step)) + tangent * (k * step);
                            double score = Score(anchor, candidate, ideal, hw, hh);
                            if (score < bestScore)
                            {
                                bestScore = score;
                                best = candidate;
                            }
                        }
                    }
                }
                _boxes.Add((best, hw, hh));
                return best;
            }

            double Score(Vec2D anchor, Vec2D candidate, Vec2D ideal, double hw, double hh)
            {
                double score = (candidate - ideal).Length();
                if (Hits(candidate, hw, hh))
                    score += 1e6;
                else if (Crosses(anchor, candidate, hw, hh))
                    score += Font * 8;
                return score;
            }

            bool Crosses(Vec2D anchor, Vec2D candidate, double hw, double hh)
            {
                foreach ((Vec2D box, double boxHw, double boxHh) in _boxes)
                {
                    if (SegmentHitsRect(anchor, candidate, box, boxHw, boxHh))
                        return true;
                }
                foreach (SketchAnnotationPicture.Seg seg in Picture.Segs)
                {
                    if (SegmentHitsRect(seg.A, seg.B, candidate, hw, hh))
                        return true;
                }
                return false;
            }

            static bool SegmentHitsRect(Vec2D a, Vec2D b, Vec2D center, double hw, double hh)
            {
                double t0 = 0, t1 = 1;
                return Clip(a.X, b.X - a.X, center.X - hw, center.X + hw, ref t0, ref t1)
                    && Clip(a.Y, b.Y - a.Y, center.Y - hh, center.Y + hh, ref t0, ref t1);
            }

            static bool Clip(double origin, double delta, double min, double max, ref double t0, ref double t1)
            {
                if (Math.Abs(delta) < 1e-12)
                    return origin >= min && origin <= max;
                double u0 = (min - origin) / delta;
                double u1 = (max - origin) / delta;
                if (u0 > u1)
                {
                    double swap = u0;
                    u0 = u1;
                    u1 = swap;
                }
                t0 = Math.Max(t0, u0);
                t1 = Math.Min(t1, u1);
                return t0 <= t1;
            }
        }

        public sealed class SketchAnnotationPicture
        {
            public struct Seg
            {
                public Vec2D A, B;
                public string Kind;
                public bool Dimension, Span, Tip;
                public string Color;
            }

            public struct Lbl
            {
                public Vec2D At;
                public string Text, Kind;
                public bool Dimension;
                public double Hw, Hh;
                public string Fill, Ink, Border;
            }

            public readonly List<Seg> Segs = new List<Seg>();
            public readonly List<Lbl> Labels = new List<Lbl>();
            public string Stroke = "#c45c00";
            public string Fill = "#c45c00";
            public string Ink = "#1a1a1a";
            public string Border = "#8a3200";

            public static bool IsDimension(string kind)
            {
                return kind == "distance" || kind == "horizontal-distance" || kind == "vertical-distance"
                    || kind == "distance-to-line" || kind == "radius" || kind == "angle";
            }

            public void Line(Vec2D a, Vec2D b, string kind, bool span = false, bool tip = false)
            {
                Segs.Add(new Seg { A = a, B = b, Kind = kind ?? "", Dimension = IsDimension(kind), Span = span, Tip = tip, Color = Stroke });
            }

            public void Text(Vec2D at, string text, string kind, double hw, double hh)
            {
                Labels.Add(new Lbl
                {
                    At = at, Text = text ?? "", Kind = kind ?? "", Dimension = IsDimension(kind),
                    Hw = hw, Hh = hh, Fill = Fill, Ink = Ink, Border = Border
                });
            }

            public void Expand(ref Vec2D min, ref Vec2D max, double em)
            {
                foreach (Seg seg in Segs)
                {
                    Include(ref min, ref max, seg.A);
                    Include(ref min, ref max, seg.B);
                }
                foreach (Lbl label in Labels)
                {
                    double hw = Math.Max(1, (label.Text ?? "").Length) * em * 0.6;
                    double hh = em * 0.9;
                    Include(ref min, ref max, label.At + new Vec2D(hw, hh));
                    Include(ref min, ref max, label.At - new Vec2D(hw, hh));
                }
            }

            public string ToJson()
            {
                var sb = new StringBuilder();
                sb.Append("{\"segs\":[");
                for (int i = 0; i < Segs.Count; i++)
                {
                    if (i > 0)
                        sb.Append(',');
                    Seg seg = Segs[i];
                    sb.Append("{\"a\":[").Append(F(seg.A.X)).Append(',').Append(F(seg.A.Y))
                        .Append("],\"b\":[").Append(F(seg.B.X)).Append(',').Append(F(seg.B.Y))
                        .Append("],\"kind\":\"").Append(Json(seg.Kind))
                        .Append("\",\"dim\":").Append(seg.Dimension ? "1" : "0")
                        .Append(",\"span\":").Append(seg.Span ? "1" : "0")
                        .Append(",\"tip\":").Append(seg.Tip ? "1" : "0").Append('}');
                }
                sb.Append("],\"labels\":[");
                for (int i = 0; i < Labels.Count; i++)
                {
                    if (i > 0)
                        sb.Append(',');
                    Lbl label = Labels[i];
                    sb.Append("{\"at\":[").Append(F(label.At.X)).Append(',').Append(F(label.At.Y))
                        .Append("],\"text\":\"").Append(Json(label.Text))
                        .Append("\",\"kind\":\"").Append(Json(label.Kind))
                        .Append("\",\"dim\":").Append(label.Dimension ? "1" : "0")
                        .Append(",\"hw\":").Append(F(label.Hw)).Append(",\"hh\":").Append(F(label.Hh)).Append('}');
                }
                sb.Append("]}");
                return sb.ToString();
            }

            static string Json(string text)
            {
                return (text ?? "").Replace("\\", "\\\\").Replace("\"", "\\\"");
            }
        }

        static string Num(double value) => value.ToString("0.###", CultureInfo.InvariantCulture);

        static string UniqueId(string name, HashSet<string> used)
        {
            var sb = new StringBuilder(name.Length);
            foreach (char c in name)
            {
                if (char.IsLetterOrDigit(c) || c == '_' || c == '-' || c == '.')
                    sb.Append(c);
                else if (sb.Length > 0 && sb[sb.Length - 1] != '_')
                    sb.Append('_');
            }
            if (sb.Length == 0 || char.IsDigit(sb[0]))
                sb.Insert(0, "c_");
            string id = sb.ToString();
            string unique = id;
            int n = 2;
            while (!used.Add(unique))
                unique = id + "_" + n++;
            return unique;
        }

        static Vec2D Page(Vec2D p) => new Vec2D(p.X, -p.Y);

        internal static string F(double value)
        {
            if (!double.IsFinite(value))
                return "0";
            return value.ToString("0.############", CultureInfo.InvariantCulture);
        }

        static string Xml(string text)
        {
            return (text ?? "").Replace("&", "&amp;").Replace("<", "&lt;").Replace(">", "&gt;").Replace("\"", "&quot;");
        }
    }

    public static class SvgSketchReader
    {
        public static int Load(PlotterSketcher sketch, string fileName, double scale = 1, bool flipY = false)
        {
            if (sketch == null)
                throw new ArgumentNullException(nameof(sketch));
            if (scale <= 0)
                throw new ArgumentOutOfRangeException(nameof(scale), "Scale must be positive.");
            XDocument doc = XDocument.Load(fileName);
            if (doc.Root == null)
                throw new InvalidDataException("SVG file is empty.");
            int before = sketch.GetAllCurves().Count;
            var xform = SvgTransform.Identity;
            if (flipY)
                xform = SvgTransform.Scale(1, -1);
            if (scale != 1)
                xform = SvgTransform.Scale(scale, scale).Multiply(xform);
            Walk(doc.Root, xform, sketch);
            int added = sketch.GetAllCurves().Count - before;
            if (added <= 0)
                throw new InvalidDataException("SVG file contains no supported geometry.");
            return added;
        }

        static void Walk(XElement element, SvgTransform xform, PlotterSketcher sketch)
        {
            if (element == null || IsHidden(element) || IsAnnotation(element) || IsDefinition(element))
                return;
            SvgTransform local = xform.Multiply(SvgTransform.Parse(Attr(element, "transform")));
            string name = element.Name.LocalName;
            if (name == "g" || name == "svg" || name == "a")
            {
                foreach (XElement child in element.Elements())
                    Walk(child, local, sketch);
                return;
            }
            bool construction = IsConstruction(element);
            string id = Attr(element, "id");
            var flags = construction ? CurveFlags.HelperGeometry : CurveFlags.None;
            switch (name)
            {
                case "line":
                    AddLine(sketch, local, id, flags,
                        Num(element, "x1"), Num(element, "y1"), Num(element, "x2"), Num(element, "y2"));
                    break;
                case "circle":
                    AddCircle(sketch, local, id, flags, new Vec2D(Num(element, "cx"), Num(element, "cy")), Num(element, "r"));
                    break;
                case "ellipse":
                    AddEllipseElement(sketch, local, id, flags, element);
                    break;
                case "rect":
                    AddRect(sketch, local, id, flags, element);
                    break;
                case "polyline":
                case "polygon":
                    AddPoly(sketch, local, id, flags, Attr(element, "points"), name == "polygon");
                    break;
                case "path":
                    AddPath(sketch, local, id, flags, Attr(element, "d"), Attr(element, "data-kind") == "sampled");
                    break;
            }
        }

        static void AddLine(PlotterSketcher sketch, SvgTransform xform, string id, CurveFlags flags, double x1, double y1, double x2, double y2)
        {
            Vec2D a = xform.Apply(new Vec2D(x1, y1));
            Vec2D b = xform.Apply(new Vec2D(x2, y2));
            if ((b - a).LengthSquared() < 1e-20)
                return;
            Name(sketch.AddLine(a, b, flags), id, sketch);
        }

        static void AddCircle(PlotterSketcher sketch, SvgTransform xform, string id, CurveFlags flags, Vec2D center, double radius)
        {
            if (radius <= 0)
                return;
            Vec2D c = xform.Apply(center);
            Vec2D axisX = xform.ApplyVector(new Vec2D(radius, 0));
            Vec2D axisY = xform.ApplyVector(new Vec2D(0, radius));
            AddEllipseAxes(sketch, id, flags, c, axisX, axisY, 0, 2 * Math.PI, fullCircle: true);
        }

        static void AddEllipseElement(PlotterSketcher sketch, SvgTransform xform, string id, CurveFlags flags, XElement element)
        {
            double rx = Num(element, "rx");
            double ry = Num(element, "ry");
            if (rx <= 0 || ry <= 0)
                return;
            Vec2D c = xform.Apply(new Vec2D(Num(element, "cx"), Num(element, "cy")));
            Vec2D axisX = xform.ApplyVector(new Vec2D(rx, 0));
            Vec2D axisY = xform.ApplyVector(new Vec2D(0, ry));
            AddEllipseAxes(sketch, id, flags, c, axisX, axisY, 0, 2 * Math.PI, fullCircle: Math.Abs(rx - ry) < 1e-9);
        }

        static void AddRect(PlotterSketcher sketch, SvgTransform xform, string id, CurveFlags flags, XElement element)
        {
            double x = Num(element, "x"), y = Num(element, "y");
            double w = Num(element, "width"), h = Num(element, "height");
            if (w == 0 || h == 0)
                return;
            double rx = Num(element, "rx");
            double ry = Num(element, "ry");
            if (rx <= 0) rx = ry;
            if (ry <= 0) ry = rx;
            rx = Math.Min(Math.Abs(rx), Math.Abs(w) * 0.5);
            ry = Math.Min(Math.Abs(ry), Math.Abs(h) * 0.5);
            if (rx < 1e-12 || ry < 1e-12)
            {
                Vec2D a = new Vec2D(x, y), b = new Vec2D(x + w, y), c = new Vec2D(x + w, y + h), d = new Vec2D(x, y + h);
                AddLine(sketch, xform, id, flags, a.X, a.Y, b.X, b.Y);
                AddLine(sketch, xform, null, flags, b.X, b.Y, c.X, c.Y);
                AddLine(sketch, xform, null, flags, c.X, c.Y, d.X, d.Y);
                AddLine(sketch, xform, null, flags, d.X, d.Y, a.X, a.Y);
                return;
            }
            // Straight spans plus circular-or-elliptical corner arcs in SVG user space, then transformed.
            var spans = new (Vec2D A, Vec2D B)[]
            {
                (new Vec2D(x + rx, y), new Vec2D(x + w - rx, y)),
                (new Vec2D(x + w, y + ry), new Vec2D(x + w, y + h - ry)),
                (new Vec2D(x + w - rx, y + h), new Vec2D(x + rx, y + h)),
                (new Vec2D(x, y + h - ry), new Vec2D(x, y + ry))
            };
            var corners = new (Vec2D Center, Vec2D Start, Vec2D End)[]
            {
                (new Vec2D(x + w - rx, y + ry), new Vec2D(x + w - rx, y), new Vec2D(x + w, y + ry)),
                (new Vec2D(x + w - rx, y + h - ry), new Vec2D(x + w, y + h - ry), new Vec2D(x + w - rx, y + h)),
                (new Vec2D(x + rx, y + h - ry), new Vec2D(x + rx, y + h), new Vec2D(x, y + h - ry)),
                (new Vec2D(x + rx, y + ry), new Vec2D(x, y + ry), new Vec2D(x + rx, y))
            };
            Vec2D localX = new Vec2D(rx, 0);
            Vec2D localY = new Vec2D(0, ry);
            for (int i = 0; i < 4; i++)
            {
                AddLine(sketch, xform, i == 0 ? id : null, flags, spans[i].A.X, spans[i].A.Y, spans[i].B.X, spans[i].B.Y);
                double a0 = EllipseAngle(corners[i].Start - corners[i].Center, localX, localY, rx, ry);
                double a1 = EllipseAngle(corners[i].End - corners[i].Center, localX, localY, rx, ry);
                if (a1 < a0)
                    a1 += 2 * Math.PI;
                Vec2D localMid = corners[i].Center + localX * Math.Cos((a0 + a1) * 0.5) + localY * Math.Sin((a0 + a1) * 0.5);
                AddArcOrEllipse(sketch, null, flags,
                    xform.Apply(corners[i].Center), xform.ApplyVector(localX), xform.ApplyVector(localY),
                    xform.Apply(corners[i].Start), xform.Apply(localMid), xform.Apply(corners[i].End), a0, a1);
            }
        }

        static double EllipseAngle(Vec2D offset, Vec2D axisX, Vec2D axisY, double rx, double ry)
        {
            double cos = Dot(offset, axisX) / (rx * rx);
            double sin = Dot(offset, axisY) / (ry * ry);
            return Math.Atan2(sin, cos);
        }

        static void AddPoly(PlotterSketcher sketch, SvgTransform xform, string id, CurveFlags flags, string points, bool close)
        {
            var poly = new List<Vec2D>();
            var cursor = new PathCursor(points ?? "");
            while (cursor.ReadNum(out double x) && cursor.ReadNum(out double y))
                poly.Add(xform.Apply(new Vec2D(x, y)));
            if (poly.Count < 2)
                return;
            for (int i = 0; i < poly.Count - 1; i++)
                Name(sketch.AddLine(poly[i], poly[i + 1], flags), i == 0 ? id : null, sketch);
            if (close && (poly[0] - poly[poly.Count - 1]).LengthSquared() > 1e-20)
                sketch.AddLine(poly[poly.Count - 1], poly[0], flags);
        }

        static void AddPath(PlotterSketcher sketch, SvgTransform xform, string id, CurveFlags flags, string d, bool sampled)
        {
            if (string.IsNullOrWhiteSpace(d))
                return;
            if (sampled)
            {
                var samples = new List<Vec2D>();
                var cursor = new PathCursor(d);
                Vec2D current = new Vec2D(0, 0);
                while (cursor.SkipSeparators())
                {
                    char cmd = cursor.Peek();
                    if (char.IsLetter(cmd))
                    {
                        cursor.Next();
                        if (cmd == 'Z' || cmd == 'z')
                        {
                            if (samples.Count > 0)
                                samples.Add(samples[0]);
                            break;
                        }
                        continue;
                    }
                    if (!cursor.ReadNum(out double x) || !cursor.ReadNum(out double y))
                        break;
                    current = xform.Apply(new Vec2D(x, y));
                    samples.Add(current);
                }
                if (samples.Count >= 2)
                    Name(sketch.AddSampledCurve(samples, flags), id, sketch);
                return;
            }

            var path = new PathCursor(d);
            Vec2D pen = new Vec2D(0, 0);
            Vec2D start = pen;
            Vec2D lastCubic = pen;
            Vec2D lastQuad = pen;
            char previous = 'M';
            bool named = false;
            char command = 'M';
            while (path.SkipSeparators())
            {
                char peek = path.Peek();
                if (char.IsLetter(peek))
                {
                    command = path.Next();
                    if (command == 'Z' || command == 'z')
                    {
                        if ((pen - start).LengthSquared() > 1e-20)
                            Name(sketch.AddLine(xform.Apply(pen), xform.Apply(start), flags), TakeName(ref named, id), sketch);
                        pen = start;
                        previous = 'Z';
                        continue;
                    }
                }
                bool relative = char.IsLower(command);
                char op = char.ToUpperInvariant(command);
                if (op == 'M' || op == 'L' || op == 'T')
                {
                    if (!path.ReadPair(out double x, out double y))
                        break;
                    Vec2D next = relative ? pen + new Vec2D(x, y) : new Vec2D(x, y);
                    if (op == 'M')
                    {
                        start = next;
                        pen = next;
                        command = relative ? 'l' : 'L';
                    }
                    else if (op == 'T')
                    {
                        Vec2D control = previous == 'Q' || previous == 'T' ? pen * 2 - lastQuad : pen;
                        Vec2D a = xform.Apply(pen);
                        Vec2D c = xform.Apply(control);
                        Vec2D b = xform.Apply(next);
                        Name(sketch.AddBezier(new[] { a, c, b }, flags), TakeName(ref named, id), sketch);
                        lastQuad = control;
                        pen = next;
                    }
                    else
                    {
                        Name(sketch.AddLine(xform.Apply(pen), xform.Apply(next), flags), TakeName(ref named, id), sketch);
                        pen = next;
                    }
                    previous = op;
                    continue;
                }
                if (op == 'H' || op == 'V')
                {
                    if (!path.ReadNum(out double value))
                        break;
                    Vec2D next = op == 'H'
                        ? new Vec2D(relative ? pen.X + value : value, pen.Y)
                        : new Vec2D(pen.X, relative ? pen.Y + value : value);
                    Name(sketch.AddLine(xform.Apply(pen), xform.Apply(next), flags), TakeName(ref named, id), sketch);
                    pen = next;
                    previous = op;
                    continue;
                }
                if (op == 'C' || op == 'S' || op == 'Q')
                {
                    Vec2D c1;
                    if (op == 'S')
                        c1 = previous == 'C' || previous == 'S' ? pen * 2 - lastCubic : pen;
                    else if (!ReadTransformed(path, relative, pen, out c1))
                        break;
                    if (op != 'Q')
                    {
                        if (!ReadTransformed(path, relative, pen, out Vec2D c2) || !ReadTransformed(path, relative, pen, out Vec2D end))
                            break;
                        Name(sketch.AddBezier(new[] { xform.Apply(pen), xform.Apply(c1), xform.Apply(c2), xform.Apply(end) }, flags), TakeName(ref named, id), sketch);
                        lastCubic = c2;
                        pen = end;
                    }
                    else
                    {
                        if (!ReadTransformed(path, relative, pen, out Vec2D end))
                            break;
                        Name(sketch.AddBezier(new[] { xform.Apply(pen), xform.Apply(c1), xform.Apply(end) }, flags), TakeName(ref named, id), sketch);
                        lastQuad = c1;
                        pen = end;
                    }
                    previous = op;
                    continue;
                }
                if (op == 'A')
                {
                    if (!path.ReadNum(out double rx) || !path.ReadNum(out double ry) || !path.ReadNum(out double rotation)
                        || !path.ReadNum(out double large) || !path.ReadNum(out double sweep) || !path.ReadPair(out double x, out double y))
                        break;
                    Vec2D end = relative ? pen + new Vec2D(x, y) : new Vec2D(x, y);
                    AddSvgArc(sketch, xform, TakeName(ref named, id), flags, pen, end, rx, ry, rotation, large >= 0.5, sweep >= 0.5);
                    pen = end;
                    previous = 'A';
                    continue;
                }
                break;
            }
        }

        static bool ReadTransformed(PathCursor path, bool relative, Vec2D pen, out Vec2D point)
        {
            point = default;
            if (!path.ReadPair(out double x, out double y))
                return false;
            point = relative ? pen + new Vec2D(x, y) : new Vec2D(x, y);
            return true;
        }

        static string TakeName(ref bool named, string id)
        {
            if (named || string.IsNullOrEmpty(id))
                return null;
            named = true;
            return id;
        }

        static void AddSvgArc(PlotterSketcher sketch, SvgTransform xform, string id, CurveFlags flags, Vec2D p1, Vec2D p2, double rx, double ry, double rotationDeg, bool large, bool sweep)
        {
            if (!SvgArc.EndpointToCenter(p1, p2, ref rx, ref ry, rotationDeg * Math.PI / 180.0, large, sweep, out Vec2D center, out double theta1, out double dTheta))
            {
                if ((p2 - p1).LengthSquared() > 1e-20)
                    Name(sketch.AddLine(xform.Apply(p1), xform.Apply(p2), flags), id, sketch);
                return;
            }
            double phi = rotationDeg * Math.PI / 180.0;
            Vec2D axisX = new Vec2D(Math.Cos(phi), Math.Sin(phi)) * rx;
            Vec2D axisY = new Vec2D(-Math.Sin(phi), Math.Cos(phi)) * ry;
            Vec2D midLocal = center + axisX * Math.Cos(theta1 + dTheta * 0.5) + axisY * Math.Sin(theta1 + dTheta * 0.5);
            AddArcOrEllipse(sketch, id, flags, xform.Apply(center), xform.ApplyVector(axisX), xform.ApplyVector(axisY),
                xform.Apply(p1), xform.Apply(midLocal), xform.Apply(p2), theta1, theta1 + dTheta);
        }

        static void AddEllipseAxes(PlotterSketcher sketch, string id, CurveFlags flags, Vec2D center, Vec2D axisX, Vec2D axisY, double start, double end, bool fullCircle)
        {
            AddArcOrEllipse(sketch, id, flags, center, axisX, axisY,
                center + axisX * Math.Cos(start) + axisY * Math.Sin(start),
                center + axisX * Math.Cos((start + end) * 0.5) + axisY * Math.Sin((start + end) * 0.5),
                center + axisX * Math.Cos(end) + axisY * Math.Sin(end),
                start, end, fullCircle);
        }

        static void AddArcOrEllipse(PlotterSketcher sketch, string id, CurveFlags flags, Vec2D center, Vec2D axisX, Vec2D axisY,
            Vec2D start, Vec2D mid, Vec2D end, double startAngle, double endAngle, bool fullCircle = false)
        {
            double rx = axisX.Length();
            double ry = axisY.Length();
            if (rx < 1e-12 || ry < 1e-12)
                return;
            bool perpendicular = Math.Abs(Dot(axisX, axisY)) <= 1e-6 * rx * ry;
            bool circular = perpendicular && Math.Abs(rx - ry) <= 1e-6 * Math.Max(rx, ry);
            double sweep = endAngle - startAngle;
            bool full = fullCircle || Math.Abs(Math.Abs(sweep) - 2 * Math.PI) < 1e-6;
            if (circular && full)
            {
                Name(sketch.AddCircle(center, (rx + ry) * 0.5, flags), id, sketch);
                return;
            }
            if (circular && !full)
            {
                Name(sketch.AddArc(start, mid, end, flags), id, sketch);
                return;
            }
            if (!perpendicular)
            {
                int steps = Math.Max(8, (int)Math.Ceiling(Math.Abs(sweep) / (Math.PI / 16)));
                var points = new List<Vec2D>(steps + 1);
                for (int i = 0; i <= steps; i++)
                {
                    double t = startAngle + sweep * i / steps;
                    points.Add(center + axisX * Math.Cos(t) + axisY * Math.Sin(t));
                }
                Name(sketch.AddSampledCurve(points, flags), id, sketch);
                return;
            }
            Vec2D majorDir = axisX / rx;
            Vec2D minorDir = new Vec2D(-majorDir.Y, majorDir.X);
            double align = Dot(axisY, minorDir);
            double a0 = startAngle;
            double a1 = endAngle;
            if (align < 0)
            {
                a0 = -startAngle;
                a1 = -endAngle;
            }
            if (full)
            {
                Name(sketch.AddEllipse(center, majorDir * rx, ry, flags), id, sketch);
                return;
            }
            if (Math.Abs(a1 - a0) < 1e-9)
                return;
            if (Math.Abs(a1 - a0) > 2 * Math.PI + 1e-8)
            {
                double sign = Math.Sign(a1 - a0);
                a1 = a0 + sign * 2 * Math.PI;
            }
            Name(sketch.AddCurve(new Ellipse2D(center, majorDir * rx, ry, a0, a1, flags)), id, sketch);
        }

        static void Name(Curve2D curve, string id, PlotterSketcher sketch)
        {
            if (curve == null || string.IsNullOrWhiteSpace(id))
                return;
            string name = id.Trim();
            var used = new HashSet<string>(StringComparer.Ordinal);
            foreach (Curve2D existing in sketch.GetAllCurves())
            {
                if (existing != null && existing != curve && !string.IsNullOrEmpty(existing.Name))
                    used.Add(existing.Name);
            }
            string unique = name;
            int n = 2;
            while (!used.Add(unique))
                unique = name + "_" + n++;
            curve.Name = unique;
        }

        static bool IsAnnotation(XElement element)
        {
            string marker = Attr(element, "data-camber");
            return marker == "annotations" || marker == "annotation" || Attr(element, "id") == "camber-annotations";
        }

        static bool IsDefinition(XElement element)
        {
            string name = element.Name.LocalName;
            return name == "defs" || name == "symbol" || name == "clipPath" || name == "mask" || name == "marker"
                || name == "style" || name == "metadata" || name == "title" || name == "desc" || name == "text";
        }

        static bool IsHidden(XElement element) => Attr(element, "display") == "none";

        static bool IsConstruction(XElement element)
        {
            if (Attr(element, "data-construction") == "1")
                return true;
            string cls = Attr(element, "class");
            return cls.Split(' ', StringSplitOptions.RemoveEmptyEntries).Contains("construction");
        }

        static string Attr(XElement element, string name) => element.Attribute(name)?.Value ?? "";

        static double Num(XElement element, string name)
        {
            double.TryParse(Attr(element, name), NumberStyles.Float, CultureInfo.InvariantCulture, out double value);
            return value;
        }

        static double Dot(Vec2D a, Vec2D b) => a.X * b.X + a.Y * b.Y;
        static double Cross(Vec2D a, Vec2D b) => a.X * b.Y - a.Y * b.X;
    }

    struct SvgTransform
    {
        public double A, B, C, D, E, F;

        public static SvgTransform Identity => new SvgTransform { A = 1, D = 1 };

        public static SvgTransform Scale(double x, double y) => new SvgTransform { A = x, D = y };

        public SvgTransform Multiply(SvgTransform other)
        {
            return new SvgTransform
            {
                A = A * other.A + C * other.B,
                B = B * other.A + D * other.B,
                C = A * other.C + C * other.D,
                D = B * other.C + D * other.D,
                E = A * other.E + C * other.F + E,
                F = B * other.E + D * other.F + F
            };
        }

        public Vec2D Apply(Vec2D p) => new Vec2D(A * p.X + C * p.Y + E, B * p.X + D * p.Y + F);

        public Vec2D ApplyVector(Vec2D p) => new Vec2D(A * p.X + C * p.Y, B * p.X + D * p.Y);

        public static SvgTransform Parse(string text)
        {
            SvgTransform result = Identity;
            if (string.IsNullOrWhiteSpace(text))
                return result;
            int i = 0;
            while (i < text.Length)
            {
                while (i < text.Length && (char.IsWhiteSpace(text[i]) || text[i] == ','))
                    i++;
                if (i >= text.Length)
                    break;
                int start = i;
                while (i < text.Length && char.IsLetter(text[i]))
                    i++;
                string name = text.Substring(start, i - start);
                while (i < text.Length && char.IsWhiteSpace(text[i]))
                    i++;
                if (i >= text.Length || text[i] != '(')
                    break;
                i++;
                var numbers = new List<double>();
                var cursor = new PathCursor(text.Substring(i));
                while (cursor.SkipSeparators() && cursor.Peek() != ')')
                {
                    if (!cursor.ReadNum(out double value))
                        break;
                    numbers.Add(value);
                }
                i += cursor.Index;
                if (i < text.Length && text[i] == ')')
                    i++;
                result = result.Multiply(FromFunction(name, numbers));
            }
            return result;
        }

        static SvgTransform FromFunction(string name, List<double> n)
        {
            double At(int index, double fallback = 0) => index < n.Count ? n[index] : fallback;
            if (name == "matrix" && n.Count >= 6)
                return new SvgTransform { A = n[0], B = n[1], C = n[2], D = n[3], E = n[4], F = n[5] };
            if (name == "translate")
                return new SvgTransform { A = 1, D = 1, E = At(0), F = At(1) };
            if (name == "scale")
            {
                double x = At(0, 1);
                return new SvgTransform { A = x, D = n.Count > 1 ? n[1] : x };
            }
            if (name == "rotate")
            {
                double rad = At(0) * Math.PI / 180.0;
                double cos = Math.Cos(rad), sin = Math.Sin(rad);
                var rotation = new SvgTransform { A = cos, B = sin, C = -sin, D = cos };
                if (n.Count >= 3)
                {
                    var to = new SvgTransform { A = 1, D = 1, E = n[1], F = n[2] };
                    var back = new SvgTransform { A = 1, D = 1, E = -n[1], F = -n[2] };
                    return to.Multiply(rotation).Multiply(back);
                }
                return rotation;
            }
            if (name == "skewX")
            {
                double t = Math.Tan(At(0) * Math.PI / 180.0);
                return new SvgTransform { A = 1, C = t, D = 1 };
            }
            if (name == "skewY")
            {
                double t = Math.Tan(At(0) * Math.PI / 180.0);
                return new SvgTransform { A = 1, B = t, D = 1 };
            }
            return Identity;
        }
    }

    static class SvgArc
    {
        public static bool EndpointToCenter(Vec2D p1, Vec2D p2, ref double rx, ref double ry, double phi, bool large, bool sweep,
            out Vec2D center, out double theta1, out double dTheta)
        {
            center = default;
            theta1 = 0;
            dTheta = 0;
            if (rx < 0) rx = -rx;
            if (ry < 0) ry = -ry;
            if (rx < 1e-14 || ry < 1e-14)
                return false;
            double dx = (p1.X - p2.X) * 0.5;
            double dy = (p1.Y - p2.Y) * 0.5;
            double cos = Math.Cos(phi), sin = Math.Sin(phi);
            double x1 = cos * dx + sin * dy;
            double y1 = -sin * dx + cos * dy;
            if (x1 * x1 + y1 * y1 < 1e-20)
                return false;
            double lam = (x1 * x1) / (rx * rx) + (y1 * y1) / (ry * ry);
            if (lam > 1)
            {
                double s = Math.Sqrt(lam);
                rx *= s;
                ry *= s;
            }
            double sign = large == sweep ? -1 : 1;
            double num = rx * rx * ry * ry - rx * rx * y1 * y1 - ry * ry * x1 * x1;
            double den = rx * rx * y1 * y1 + ry * ry * x1 * x1;
            if (den <= 0)
                return false;
            double root = Math.Sqrt(Math.Max(0, num / den));
            double cx = sign * root * rx * y1 / ry;
            double cy = sign * -root * ry * x1 / rx;
            double cxWorld = cos * cx - sin * cy + (p1.X + p2.X) * 0.5;
            double cyWorld = sin * cx + cos * cy + (p1.Y + p2.Y) * 0.5;
            center = new Vec2D(cxWorld, cyWorld);
            theta1 = Angle(1, 0, (x1 - cx) / rx, (y1 - cy) / ry);
            dTheta = Angle((x1 - cx) / rx, (y1 - cy) / ry, (-x1 - cx) / rx, (-y1 - cy) / ry);
            if (!sweep && dTheta > 0)
                dTheta -= 2 * Math.PI;
            else if (sweep && dTheta < 0)
                dTheta += 2 * Math.PI;
            return true;
        }

        static double Angle(double ux, double uy, double vx, double vy)
        {
            double dot = ux * vx + uy * vy;
            double len = Math.Sqrt(ux * ux + uy * uy) * Math.Sqrt(vx * vx + vy * vy);
            double cos = len > 0 ? Math.Clamp(dot / len, -1, 1) : 1;
            double sign = ux * vy - uy * vx < 0 ? -1 : 1;
            return sign * Math.Acos(cos);
        }
    }

    sealed class PathCursor
    {
        readonly string _text;
        int _i;
        public int Index => _i;
        public PathCursor(string text) { _text = text ?? ""; }

        public bool SkipSeparators()
        {
            while (_i < _text.Length && (char.IsWhiteSpace(_text[_i]) || _text[_i] == ','))
                _i++;
            return _i < _text.Length;
        }

        public char Peek() => _i < _text.Length ? _text[_i] : '\0';
        public char Next() => _text[_i++];

        public bool ReadPair(out double x, out double y)
        {
            y = 0;
            return ReadNum(out x) && ReadNum(out y);
        }

        public bool ReadNum(out double value)
        {
            value = 0;
            SkipSeparators();
            if (_i >= _text.Length)
                return false;
            char c = _text[_i];
            if (!(c == '+' || c == '-' || c == '.' || char.IsDigit(c)))
                return false;
            int start = _i;
            if (c == '+' || c == '-')
                _i++;
            bool digit = false;
            while (_i < _text.Length && char.IsDigit(_text[_i]))
            {
                digit = true;
                _i++;
            }
            if (_i < _text.Length && _text[_i] == '.')
            {
                _i++;
                while (_i < _text.Length && char.IsDigit(_text[_i]))
                {
                    digit = true;
                    _i++;
                }
            }
            if (digit && _i < _text.Length && (_text[_i] == 'e' || _text[_i] == 'E'))
            {
                int e = _i++;
                if (_i < _text.Length && (_text[_i] == '+' || _text[_i] == '-'))
                    _i++;
                int exp = _i;
                while (_i < _text.Length && char.IsDigit(_text[_i]))
                    _i++;
                if (_i == exp)
                    _i = e;
            }
            if (!digit)
            {
                _i = start;
                return false;
            }
            return double.TryParse(_text.Substring(start, _i - start), NumberStyles.Float, CultureInfo.InvariantCulture, out value);
        }
    }
}
