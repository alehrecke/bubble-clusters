using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.IO;
using System.Linq;

namespace Pneuhaus.Inflatables
{
    static partial class Program
    {
        // shaded view of a mesh, painter's algorithm; col: per face 0..1 or null
        static void Shade(TriMesh m, double[] col, string file, double az = 35, double el = 28)
        {
            double a = az * Math.PI / 180, e = el * Math.PI / 180; var f = new Vec3(Math.Cos(a) * Math.Cos(e), Math.Sin(a) * Math.Cos(e), Math.Sin(e)); var r = new Vec3(-Math.Sin(a), Math.Cos(a), 0); var u = Vec3.Cross(f, r); var lt = (f + u * .8 - r * .5).Normalized();
            var P = m.V.Select(v => new V2(Vec3.Dot(v, r), Vec3.Dot(v, u))).ToList(); var lo = new V2(P.Min(p => p.X), P.Min(p => p.Y)); for (int i = 0; i < P.Count; i++) P[i] = P[i] - lo;
            Draw.Canvas(P.Max(p => p.X), P.Max(p => p.Y), file, (g, M) =>
            {
                g.SmoothingMode = System.Drawing.Drawing2D.SmoothingMode.None;
                foreach (var t in Enumerable.Range(0, m.F.Count).OrderBy(t => Vec3.Dot(m.V[m.F[t][0]] + m.V[m.F[t][1]] + m.V[m.F[t][2]], f)))
                {
                    var n = Vec3.Cross(m.V[m.F[t][1]] - m.V[m.F[t][0]], m.V[m.F[t][2]] - m.V[m.F[t][0]]).Normalized(); if (Vec3.Dot(n, f) < 0) n = -n; double s = .35 + .65 * Math.Max(0, Vec3.Dot(n, lt)); var c = col == null ? Color.FromArgb(235, 235, 240) : Draw.Heat(col[t]);
                    using (var b = new SolidBrush(Color.FromArgb((int)(c.R * s), (int)(c.G * s), (int)(c.B * s)))) g.FillPolygon(b, m.F[t].Select(i => M(P[i])).ToArray());
                }
            }, 1000);
        }

        static void Inflates(string only, int detail)
        {
            Console.WriteLine("inflation");
            if (only == null)
            {
                // six straight tubes, 60 long: known answer
                double L = 60; var ol = new List<V2> { new V2(0, 0), new V2(24, 0), new V2(24, L), new V2(0, L) }; var wl = new List<PolyCurve2>(); for (int i = 1; i < 6; i++) wl.Add(new PolyCurve2 { P = new List<V2> { new V2(4 * i, 0), new V2(4 * i, L / 2), new V2(4 * i, L) } });
                var p = WeldPattern.FromCurves(new[] { ol }, wl, .5, 2 / Math.PI, new PatternSettings { Passages = 2 });
                foreach (int d in new[] { 6, 10 })
                {
                    var sw = Stopwatch.StartNew(); var s = new InflateSim(p, new InflateSettings { Detail = d, Pressure = 1, Stiffness = 1e4 }); if (d == 6) { double ge = s.GradientError(); Check("inflation gradient", ge < 1e-5, ge.ToString("E1")); }
                    s.Step(3000); var pos = s.Positions(); double x1 = 0, x5 = 0; int n1 = 0, n5 = 0;
                    for (int i = 0; i < s.Rest.Count; i++) if (s.Top[i] == s.Bot[i] && Math.Abs(s.Rest[i].Y - L / 2) < 5) { var q = s.Rest[i]; var v = pos[s.Top[i]]; if (Math.Abs(q.X - 4) < .3) { x1 += v.X; n1++; } if (Math.Abs(q.X - 20) < .3) { x5 += v.X; n5++; } }
                    double ratio = (x5 / n5 - x1 / n1) / 16, want = (2 / Math.PI * 3.5 + .5) / 4; Check("straight tubes, detail " + d, Math.Abs(ratio / want - 1) < .03, string.Format("width ratio {0:F3}, theory {1:F3}; {2} nodes, {3} iterations, {4} ms, max strain {5:P2}", ratio, want, s.Nodes, s.Iterations, sw.ElapsedMilliseconds, s.Strain(pos).Max()));
                    Shade(s.Skin(pos), null, Path.Combine(outDir, "inflate_tubes.png"));
                }
            }
            foreach (var name in only != null ? only.Split(',') : new[] { "dome", "saddle", "bumps" })
            {
                var f = Flattener.Run(Shapes.Get(name), null, new TubeSpec(), new FlattenSettings()); double b = InflateSim.FlatBaseline(f.Goal); var sw = Stopwatch.StartNew();
                var ins = new InflateSettings { Detail = Math.Min(detail, 5), Pressure = 1, Stiffness = 1e4, HoldEdge = true };
                var rounds = Refiner.Run(f, new PatternSettings(), ins, new FlattenSettings(), 2, .8, System.Threading.CancellationToken.None, null); var best = rounds.OrderBy(r => r.Mean).First();
                Check(name + ", edge held, refined", best.Mean / b < .4, string.Join(" -> ", rounds.Select(r => (r.Mean / b).ToString("P0"))) + " of a flat sheet's miss, " + (sw.ElapsedMilliseconds / 1000) + " s");
                var pat = WeldPattern.FromFlat(best.Flat, new PatternSettings()); DrawPattern(pat, Path.Combine(outDir, "refined_pattern_" + name + ".png")); Shade(f.Goal, null, Path.Combine(outDir, "target_" + name + ".png"));
                foreach (bool hold in new[] { true, false })
                {
                    ins = new InflateSettings { Detail = detail, Pressure = 1, Stiffness = 1e4, StartFlat = true, HoldEdge = hold }; var s = new InflateSim(pat, ins); s.Step(4000); var pos = s.Positions(); var d = s.Compare(pos);
                    if (hold) Check(name + " gets there from flat", d.Average() / b < .45, (d.Average() / b).ToString("P0")); else Console.WriteLine("       with a free edge: " + (d.Average() / b).ToString("P0") + " of a flat sheet's miss");
                    var col = new List<double>(); for (int t = 0; t < s.Tri.Count; t++) { double v = s.Tri[t].Average(q => d[q]) / b; col.Add(v); if (!s.WeldTri[t]) col.Add(v); }
                    Shade(s.Skin(pos), col.ToArray(), Path.Combine(outDir, "inflate_" + name + (hold ? "" : "_free") + ".png"));
                }
            }
            if (only != null) return;
            // same job drawn in millimetres must give the same answer
            var mm = Shapes.Get("saddle"); for (int i = 0; i < mm.V.Count; i++) mm.V[i] *= 25.4; var fm = Flattener.Run(mm, null, new TubeSpec { Spacing = 101.6, WeldWidth = 12.7 }, new FlattenSettings()); var pm = WeldPattern.FromFlat(fm, new PatternSettings { SeamAllowance = 12.7 });
            var sm = new InflateSim(pm, new InflateSettings { Detail = 4, Pressure = 1 / 25.4 / 25.4, Stiffness = 1e4 / 25.4, HoldEdge = true }); sm.Step(4000); var dm = sm.Compare(sm.Positions()); double bm = InflateSim.FlatBaseline(fm.Goal); Check("units don't matter (mm)", dm.Average() / bm < .1 && pm.AirSpaces == 1, (dm.Average() / bm).ToString("P0"));
            // weight pulls down, anchors hold
            var pf = WeldPattern.FromFlat(Flattener.Run(Shapes.Get("flat"), null, new TubeSpec(), new FlattenSettings()), new PatternSettings()); var dz = new double[2];
            for (int k = 0; k < 2; k++) { var s = new InflateSim(pf, new InflateSettings { Detail = 4, Pressure = 1, Stiffness = 1e3, Weight = k * .002, Anchors = new List<Vec3> { new Vec3(0, 0, 0), new Vec3(60, 0, 0), new Vec3(0, 40, 0), new Vec3(60, 40, 0) } }); s.Step(2000); dz[k] = s.Positions().Min(q => q.Z); }
            Check("weight sags between anchors", dz[1] < dz[0] - .05, dz[0].ToString("F2") + " -> " + dz[1].ToString("F2") + " lowest point");
        }
    }
}
