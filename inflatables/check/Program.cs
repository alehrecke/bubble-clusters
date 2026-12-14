using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;

namespace Pneuhaus.Inflatables
{
    static partial class Program
    {
        static int fails = 0; static string outDir = ".";
        static void Check(string what, bool ok, string detail) { if (!ok) fails++; Console.WriteLine((ok ? "  ok   " : "  FAIL ") + what + ": " + detail); }

        // check.exe [mode] [outDir] [shape]
        static int Main(string[] a)
        {
            string mode = a.Length > 0 ? a[0] : "all"; outDir = a.Length > 1 ? a[1] : "out"; Directory.CreateDirectory(outDir);
            if (mode == "all" || mode == "maths") Maths();
            if (mode == "all" || mode == "flat") Flat();
            Extra(mode, a);
            Console.WriteLine(fails == 0 ? "ALL CHECKS PASSED" : fails + " CHECK(S) FAILED"); return fails == 0 ? 0 : 1;
        }

        static void Maths()
        {
            Console.WriteLine("maths");
            var r = new Random(3); var pts = new List<V2>(); for (int i = 0; i < 3000; i++) pts.Add(new V2(r.NextDouble() * 5, r.NextDouble() * 2));
            var t = Delaunay.Triangulate(pts); double ar = t.Sum(f => V2.Cross(pts[f[1]] - pts[f[0]], pts[f[2]] - pts[f[0]]) / 2);
            Check("Delaunay area", Math.Abs(ar - 10) < 0.15 && t.All(f => V2.Cross(pts[f[1]] - pts[f[0]], pts[f[2]] - pts[f[0]]) > 0), ar.ToString("F4") + ", " + t.Count + " triangles");
            int bad = 0;
            foreach (var f in t.Take(300))
            {
                var A = pts[f[0]]; var B = pts[f[1]] - A; var C = pts[f[2]] - A; double D = 2 * V2.Cross(B, C);
                var o = new V2((C.Y * V2.Dot(B, B) - B.Y * V2.Dot(C, C)) / D, (B.X * V2.Dot(C, C) - C.X * V2.Dot(B, B)) / D); double R = o.Length; o = o + A;
                if (pts.Any(p => (p - o).Length < R * (1 - 1e-7))) bad++;
            }
            Check("Delaunay empty circles", bad == 0, bad + " bad of 300");
            var m = new SymMatrix(3000); foreach (var f in t) for (int k = 0; k < 3; k++) m.AddSpring(f[k], f[(k + 1) % 3], 1 + r.NextDouble());
            for (int i = 0; i < 3000; i++) m.Diag[i] += 0.01;
            var ch = new SparseChol(m, (i, d) => d == 0 ? pts[i].X : pts[i].Y, 2); var b = pts.Select(p => Math.Sin(p.X)).ToArray(); var x = new double[3000]; ch.Solve(b, x);
            var res = new double[3000]; for (int i = 0; i < 3000; i++) { res[i] += m.Diag[i] * x[i] - b[i]; foreach (var kv in m.Off[i]) { res[i] += kv.Value * x[kv.Key]; res[kv.Key] += kv.Value * x[i]; } }
            Check("Cholesky residual", res.Max(v => Math.Abs(v)) < 1e-9, res.Max(v => Math.Abs(v)).ToString("E1") + ", nnz " + ch.NonZeros);
            double ge = Flattener.GradientError(Shapes.Cap(20, 40, 14), new TubeSpec()); Check("flattening gradient", ge < 1e-5, ge.ToString("E1"));
        }

        static FlatResult FlatOf(string s, TubeSpec sp = null, IList<IList<Vec3>> cuts = null)
        {
            var sw = Stopwatch.StartNew(); var r = Flattener.Run(Shapes.Get(s), cuts, sp ?? new TubeSpec(), new FlattenSettings());
            Console.WriteLine("  {0,-9} faces {1}, reach {2:P1}, p95 misfit {3:P1}, flips {4}, overlap {5}, start {6}, E {7:E2}, {8} ms", s, r.Target.F.Count, r.ReachableArea, r.P95Misfit, r.Flipped, r.Overlaps, r.StartUsed, r.Energy, sw.ElapsedMilliseconds);
            return r;
        }

        static IList<IList<Vec3>> CylinderCut()
        {
            var line = new List<Vec3>(); for (int i = 0; i <= 10; i++) line.Add(new Vec3(20 * Math.Cos(.3), 20 * Math.Sin(.3), 6 * i));
            return new[] { (IList<Vec3>)line };
        }

        static void Flat()
        {
            Console.WriteLine("flatten (4 in spacing, 0.5 in weld)");
            foreach (var s in new[] { "flat", "vault", "dome", "saddle", "steep", "bumps", "annulus" })
            { var r = FlatOf(s); Check(s, r.ReachableArea > 0.9 && r.Flipped == 0, "reachable"); Draw.Flat(r, Path.Combine(outDir, "flat_" + s + ".png")); }
            var h = FlatOf("hemi"); Check("hemisphere is reported as out of reach", h.ReachableArea < 0.9, h.ReachableArea.ToString("P0")); Draw.Flat(h, Path.Combine(outDir, "flat_hemi.png"));
            string msg = null; try { FlatOf("sphere"); } catch (UserError e) { msg = e.Message; }
            Check("sphere asks for a cut", msg != null && msg.Contains("cut"), msg ?? "no error");
            var c = FlatOf("cylinder", null, CylinderCut()); Check("cut cylinder", c.ReachableArea > 0.95 && Math.Abs(c.Target.Area() - 2 * Math.PI * 20 * 60) < 80, c.ReachableArea.ToString("P0")); Draw.Flat(c, Path.Combine(outDir, "flat_cylinder.png"));
        }

        static partial void Extra(string mode, string[] a);
    }
}
