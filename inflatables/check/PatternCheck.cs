using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.IO;
using System.Linq;

namespace Pneuhaus.Inflatables
{
    static partial class Program
    {
        static partial void Extra(string mode, string[] a)
        {
            if (mode == "sweep") foreach (var n in a[2].Split(',')) Sweep(n, a.Length > 3 ? int.Parse(a[3]) : 5);
            if (mode == "refine") foreach (var n in a[2].Split(',')) foreach (bool h in new[] { true, false }) Refine(n, h, a.Length > 3 ? double.Parse(a[3]) : 4, 4, a.Length > 4 ? double.Parse(a[4]) : 1, a.Length > 5 ? a[5] : null);
            if (mode == "all" || mode == "export") CalibExportChecks(a[1]);
            if (mode == "tiles") TileChecks(a[1], a.Length > 2 ? a[2] : "dome,saddle,bumps", a.Length > 3 ? int.Parse(a[3]) : 5);
            if (mode == "tilelib") TileLibrary(a[2]);
            if (mode == "tile") TileProbe(a[2], a[3], int.Parse(a[4]), int.Parse(a[5]), double.Parse(a[6]));
            if (mode == "diagnose") Diagnose(a[2], a.Length > 3 ? int.Parse(a[3]) : 6);
            if (mode == "all" || mode == "pattern") Patterns();
            if (mode == "all" || mode == "inflate") Inflates(a.Length > 2 ? a[2] : null, a.Length > 3 ? int.Parse(a[3]) : 6);
        }
        static void DrawPattern(WeldPattern p, string file)
        {
            double w = p.CutLine.Max(c => c.P.Max(q => q.X)), h = p.CutLine.Max(c => c.P.Max(q => q.Y));
            Draw.Canvas(w, h, file, (g, M) =>
            {
                using (var path = new GraphicsPath(FillMode.Alternate)) { foreach (var c in p.Welds) path.AddPolygon(c.P.Select(q => M(q)).ToArray()); using (var b = new SolidBrush(Color.FromArgb(120, 160, 210))) g.FillPath(b, path); }
                foreach (var c in p.Welds) g.DrawPolygon(Pens.SteelBlue, c.P.Select(q => M(q)).ToArray());
                foreach (var c in p.Centerlines) if (c.P.Count > 1) g.DrawLines(Pens.Navy, c.P.Select(q => M(q)).ToArray());
                foreach (var c in p.Outline) g.DrawPolygon(Pens.Black, c.P.Select(q => M(q)).ToArray()); foreach (var c in p.PerimeterOuter) g.DrawPolygon(Pens.Gray, c.P.Select(q => M(q)).ToArray()); foreach (var c in p.CutLine) g.DrawPolygon(Pens.Red, c.P.Select(q => M(q)).ToArray());
                foreach (var q in p.Passages) { var m = M(q); g.DrawEllipse(Pens.OrangeRed, m.X - 5, m.Y - 5, 10, 10); }
                var i = M(p.Inlet); g.FillEllipse(Brushes.LimeGreen, i.X - 6, i.Y - 6, 12, 12);
            }, 1400);
        }
        static WeldPattern PatternOf(string s, TubeSpec sp = null, PatternSettings ps = null, string tag = "")
        {
            var f = FlatOf(s, sp); var sw = Stopwatch.StartNew(); var p = WeldPattern.FromFlat(f, ps ?? new PatternSettings());
            Console.WriteLine("    pattern: tubes {0}, air spaces {1}, passages {2}, welds {3} ({4:F0} in of centreline), tube flat width {5:F2}-{6:F2}, {7} ms {8}", p.Tubes, p.AirSpaces, p.Passages.Count, p.Welds.Count, p.Centerlines.Sum(c => c.Length), p.MinTube, p.MaxTube, sw.ElapsedMilliseconds, string.Join(" ", p.Notes));
            DrawPattern(p, Path.Combine(outDir, "pattern_" + s + tag + ".png")); return p;
        }
        static void Patterns()
        {
            Console.WriteLine("weld patterns");
            foreach (var s in new[] { "flat", "dome", "saddle", "steep", "bumps", "annulus" })
            {
                var p = PatternOf(s); double want = p.Flat.Loops.Count > 0 ? Area(p) / 4 : 0, got = p.Centerlines.Sum(c => c.Length);
                Check(s, p.AirSpaces == 1 && Math.Abs(got / want - 1) < 0.15, "one air space, weld length / expected " + (got / want).ToString("F2"));
            }
            var q = PatternOf("dome", new TubeSpec { ConstantWeld = true, MaxWeldRatio = .35 }, null, "_constweld"); Check("constant weld width", q.AirSpaces == 1, q.Tubes + " tubes");
            q = PatternOf("dome", null, new PatternSettings { Passages = 1 }, "_allopen"); Check("all ends open", q.AirSpaces == 1 && q.Passages.Count > q.Tubes, q.Passages.Count + " passages");
            q = PatternOf("dome", null, new PatternSettings { Passages = 2 }, "_closed"); Check("passages off", q.AirSpaces == q.Tubes, q.AirSpaces + " air spaces");
            var ol = new List<V2> { new V2(0, 0), new V2(24, 0), new V2(24, 24), new V2(0, 24) }; var wl = new List<PolyCurve2>(); for (int i = 1; i < 6; i++) wl.Add(new PolyCurve2 { P = new List<V2> { new V2(4 * i, 0), new V2(4 * i, 12), new V2(4 * i, 24) } });
            q = WeldPattern.FromCurves(new[] { ol }, wl, .5, 2 / Math.PI, new PatternSettings()); DrawPattern(q, Path.Combine(outDir, "pattern_drawn.png")); Check("drawn curves", q.Tubes == 6 && q.AirSpaces == 1, q.Tubes + " tubes, " + q.Passages.Count + " passages");
        }
        static double Area(WeldPattern p) { return p.Outline.Sum(o => Enumerable.Range(0, o.P.Count).Sum(i => V2.Cross(o.P[i], o.P[(i + 1) % o.P.Count]) / 2)); }
    }
}
