using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Text;

// Fabrication files for a weld pattern: DXF (R12, read by nearly every cutter / CAD program) and SVG (laser software, Illustrator, Inkscape).
// One layer per job so the welder and the cutter can each switch on what they need.
namespace Pneuhaus.Inflatables
{
    public class ExportSettings
    {
        /// <summary>Millimetres per model unit (SVG is always written in mm). DXF stays in model units, tagged with InsUnits.</summary>
        public double MmPerUnit = 25.4;
        /// <summary>DXF $INSUNITS code: 1 in, 2 ft, 4 mm, 5 cm, 6 m.</summary>
        public int InsUnits = 1;
        public string Label = "";
        /// <summary>Crosses outside the cut line, for lining up the two layers and the welder.</summary>
        public bool Registration = true;
        /// <summary>Size of the registration crosses and the label text, model units. 0 = automatic.</summary>
        public double MarkSize = 0;
        /// <summary>Extra points to mark (e.g. a test strip's measuring marks).</summary>
        public List<V2> Marks = new List<V2>();
    }

    public static class PatternExport
    {
        public class Layer { public string Name; public int Color; public string Svg; public List<PolyCurve2> Curves = new List<PolyCurve2>(); public List<V2[]> Circles = new List<V2[]>(); public List<Tuple<V2, string, double>> Texts = new List<Tuple<V2, string, double>>(); }

        public static List<Layer> Layers(WeldPattern p, ExportSettings set)
        {
            var all = p.CutLine.Concat(p.PerimeterOuter).Concat(p.Outline).SelectMany(c => c.P).ToList(); if (all.Count == 0) throw new UserError("The pattern has no outline to export.");
            double x0 = all.Min(q => q.X), x1 = all.Max(q => q.X), y0 = all.Min(q => q.Y), y1 = all.Max(q => q.Y);
            double m = set.MarkSize > 0 ? set.MarkSize : Math.Max(p.WeldWidth * 2, 0.015 * Math.Max(x1 - x0, y1 - y0));
            var L = new List<Layer>
            {
                new Layer { Name = "WELD_LINES", Color = 5, Svg = "#1f5fbf", Curves = p.Centerlines.Where(c => c.P.Count > 1).ToList() },
                new Layer { Name = "WELD_AREAS", Color = 4, Svg = "#4fa3d9", Curves = p.Welds.ToList() },
                new Layer { Name = "PERIMETER_INNER", Color = 3, Svg = "#2e9d4a", Curves = p.Outline.ToList() },
                new Layer { Name = "PERIMETER_OUTER", Color = 3, Svg = "#2e9d4a", Curves = p.PerimeterOuter.ToList() },
                new Layer { Name = "CUT", Color = 1, Svg = "#d62728", Curves = p.CutLine.ToList() },
                new Layer { Name = "PASSAGES", Color = 6, Svg = "#b04fbf" },
                new Layer { Name = "INLET", Color = 2, Svg = "#e0a000" },
                new Layer { Name = "MARKS", Color = 7, Svg = "#000000" },
            };
            foreach (var q in p.Passages) L[5].Circles.Add(new[] { q, new V2(p.WeldWidth, 0) });
            L[6].Circles.Add(new[] { p.Inlet, new V2(m / 2, 0) }); L[6].Texts.Add(Tuple.Create(p.Inlet + new V2(m * 0.7, m * 0.2), "INLET", m * 0.6));
            if (set.Registration)
            {
                double o = 1.5 * m; foreach (var c in new[] { new V2(x0 - o, y0 - o), new V2(x1 + o, y0 - o), new V2(x1 + o, y1 + o), new V2(x0 - o, y1 + o) }) Cross(L[7], c, m);
            }
            foreach (var q in set.Marks) Cross(L[7], q, m * 0.6);
            var lab = (set.Label ?? "").Trim(); if (lab != "") L[7].Texts.Add(Tuple.Create(new V2(x0, y0 - 3.5 * m), lab, m));
            return L;
        }
        static void Cross(Layer l, V2 c, double m)
        {
            l.Curves.Add(new PolyCurve2 { P = { c - new V2(m / 2, 0), c + new V2(m / 2, 0) } }); l.Curves.Add(new PolyCurve2 { P = { c - new V2(0, m / 2), c + new V2(0, m / 2) } });
            l.Circles.Add(new[] { c, new V2(m / 4, 0) });
        }

        static string F(double v) { return v.ToString("0.######", CultureInfo.InvariantCulture); }

        public static string Dxf(WeldPattern p, ExportSettings set)
        {
            var L = Layers(p, set); var b = new StringBuilder(); Action<int, object> g = (c, v) => b.Append(c).Append('\n').Append(v is double ? F((double)v) : v.ToString()).Append('\n');
            g(0, "SECTION"); g(2, "HEADER"); g(9, "$ACADVER"); g(1, "AC1009"); g(9, "$INSUNITS"); g(70, set.InsUnits); g(0, "ENDSEC");
            g(0, "SECTION"); g(2, "TABLES"); g(0, "TABLE"); g(2, "LAYER"); g(70, L.Count);
            foreach (var l in L) { g(0, "LAYER"); g(2, l.Name); g(70, 0); g(62, l.Color); g(6, "CONTINUOUS"); }
            g(0, "ENDTAB"); g(0, "ENDSEC");
            g(0, "SECTION"); g(2, "ENTITIES");
            foreach (var l in L)
            {
                foreach (var c in l.Curves)
                {
                    if (c.P.Count == 2 && !c.Closed) { g(0, "LINE"); g(8, l.Name); g(10, c.P[0].X); g(20, c.P[0].Y); g(30, 0.0); g(11, c.P[1].X); g(21, c.P[1].Y); g(31, 0.0); continue; }
                    g(0, "POLYLINE"); g(8, l.Name); g(66, 1); g(10, 0.0); g(20, 0.0); g(30, 0.0); g(70, c.Closed ? 1 : 0);
                    foreach (var q in c.P) { g(0, "VERTEX"); g(8, l.Name); g(10, q.X); g(20, q.Y); g(30, 0.0); }
                    g(0, "SEQEND"); g(8, l.Name);
                }
                foreach (var c in l.Circles) { g(0, "CIRCLE"); g(8, l.Name); g(10, c[0].X); g(20, c[0].Y); g(30, 0.0); g(40, c[1].X); }
                foreach (var t in l.Texts) { g(0, "TEXT"); g(8, l.Name); g(10, t.Item1.X); g(20, t.Item1.Y); g(30, 0.0); g(40, t.Item3); g(1, t.Item2); }
            }
            g(0, "ENDSEC"); g(0, "EOF"); return b.ToString();
        }

        public static string Svg(WeldPattern p, ExportSettings set)
        {
            var L = Layers(p, set); var pts = L.SelectMany(l => l.Curves.SelectMany(c => c.P).Concat(l.Circles.Select(c => c[0])).Concat(l.Texts.Select(t => t.Item1))).ToList();
            double k = set.MmPerUnit, pad = 5, x0 = pts.Min(q => q.X) * k - pad, x1 = pts.Max(q => q.X) * k + pad, y0 = pts.Min(q => q.Y) * k - pad, y1 = pts.Max(q => q.Y) * k + pad, w = x1 - x0, h = y1 - y0;
            Func<V2, string> P = q => F(q.X * k - x0) + "," + F(y1 - q.Y * k); // SVG y runs down
            var b = new StringBuilder();
            b.Append("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n");
            b.AppendFormat("<svg xmlns=\"http://www.w3.org/2000/svg\" xmlns:inkscape=\"http://www.inkscape.org/namespaces/inkscape\" width=\"{0}mm\" height=\"{1}mm\" viewBox=\"0 0 {0} {1}\">\n", F(w), F(h));
            b.Append("<!-- Pneuhaus Inflatables weld pattern. 1 unit = 1 mm. Layers: WELD_LINES = weld centre lines, CUT = cut both sheets. -->\n");
            foreach (var l in L)
            {
                b.AppendFormat("<g id=\"{0}\" inkscape:groupmode=\"layer\" inkscape:label=\"{0}\" fill=\"none\" stroke=\"{1}\" stroke-width=\"0.25\">\n", l.Name, l.Svg);
                foreach (var c in l.Curves) b.AppendFormat("<{0} points=\"{1}\"/>\n", c.Closed ? "polygon" : "polyline", string.Join(" ", c.P.Select(P)));
                foreach (var c in l.Circles) { var q = P(c[0]).Split(','); b.AppendFormat("<circle cx=\"{0}\" cy=\"{1}\" r=\"{2}\"/>\n", q[0], q[1], F(c[1].X * k)); }
                foreach (var t in l.Texts) { var q = P(t.Item1).Split(','); b.AppendFormat("<text x=\"{0}\" y=\"{1}\" font-family=\"sans-serif\" font-size=\"{2}\" fill=\"{3}\" stroke=\"none\">{4}</text>\n", q[0], q[1], F(t.Item3 * k), l.Svg, System.Security.SecurityElement.Escape(t.Item2)); }
                b.Append("</g>\n");
            }
            b.Append("</svg>\n"); return b.ToString();
        }
    }
}
