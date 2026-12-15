using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;

// Repeating weld patterns (Ren et al. 2024, written from the paper, not their code).
// A tile is a square cell, mirror-symmetric across both axes: the family draws one quadrant and the other three are mirror images.
// Cell side = 2 x Spacing, so the straight-tube member of a family has tubes Spacing apart, like the 2021 tubes.
namespace Pneuhaus.Inflatables
{
    public abstract class TileFamily
    {
        public abstract string Name { get; }
        public abstract string[] ParamNames { get; }
        public abstract double[] Lo { get; }
        public abstract double[] Hi { get; }
        /// <summary>Weld centre lines of the cell at (ci, cj), cell side 1. May reach outside the cell.</summary>
        public abstract List<List<V2>> Cell(double[] p, int ci, int cj);
        /// <summary>Parameters to sample when measuring, per parameter.</summary>
        public abstract double[][] Samples(double weldRatio);

        public static TileFamily Get(string name)
        {
            switch ((name ?? "").Trim().ToLowerInvariant())
            {
                case "cosine": case "1": return new CosineTiles();
                case "dashed": case "dashes": case "2": return new DashedTiles();
                case "wavy": case "3": return new WavyTiles();
                default: return null;
            }
        }
        public static readonly string[] Names = { "cosine", "dashed", "wavy" };
    }

    /// <summary>Two cosine curves per cell, mirror images, so the tubes pinch into chains of beads. Amplitude 0 = straight tubes.</summary>
    public class CosineTiles : TileFamily
    {
        public override string Name { get { return "cosine"; } }
        public override string[] ParamNames { get { return new[] { "amplitude" }; } }
        public override double[] Lo { get { return new[] { 0.0 }; } }
        public override double[] Hi { get { return new[] { 0.2 }; } }
        public static double MaxAmplitude(double weldRatio) { return Math.Max(0.02, (0.5 - weldRatio / 2 - 0.08) / 2); } // the pinch keeps an opening of 0.08 cell
        public override List<List<V2>> Cell(double[] p, int ci, int cj)
        {
            double a = p[0]; var r = new List<List<V2>>(); int n = 24;
            foreach (var s in new[] { 1, -1 })
            {
                var l = new List<V2>(); double y0 = s > 0 ? 0.25 : 0.75;
                for (int k = 0; k <= n; k++) { double x = (double)k / n; l.Add(new V2(ci + x, cj + y0 + s * a * Math.Cos(2 * Math.PI * x))); }
                r.Add(l);
            }
            return r;
        }
        public override double[][] Samples(double weldRatio) { double m = MaxAmplitude(weldRatio); return new[] { Enumerable.Range(0, 9).Select(k => m * k / 8).ToArray() }; }
    }

    /// <summary>One dash per quadrant through its centre, at an angle; mirrored into chevrons. Long flat dashes join into straight tubes.</summary>
    public class DashedTiles : TileFamily
    {
        public override string Name { get { return "dashed"; } }
        public override string[] ParamNames { get { return new[] { "angle", "length" }; } }
        public override double[] Lo { get { return new[] { 0.0, 0.2 }; } }
        public override double[] Hi { get { return new[] { Math.PI / 4, 0.95 }; } }
        public override List<List<V2>> Cell(double[] p, int ci, int cj)
        {
            double c = Math.Cos(p[0]) * p[1] / 2, s = Math.Sin(p[0]) * p[1] / 2; var r = new List<List<V2>>();
            foreach (var m in new[] { new V2(1, 1), new V2(-1, 1), new V2(1, -1), new V2(-1, -1) })
            {
                var o = new V2(ci + (m.X > 0 ? 0.25 : 0.75), cj + (m.Y > 0 ? 0.25 : 0.75)); var d = new V2(m.X * c, m.Y * s);
                r.Add(new List<V2> { o - d, o + d });
            }
            return r;
        }
        public override double[][] Samples(double weldRatio) { return new[] { Enumerable.Range(0, 6).Select(k => Math.PI / 4 * k / 5).ToArray(), Enumerable.Range(0, 7).Select(k => 0.2 + 0.75 * k / 6).ToArray() }; }
    }

    /// <summary>Parallel wavy lines, all in phase, one wave per line spacing (the paper's "cosine" family). The tubes keep their width and meander.</summary>
    public class WavyTiles : TileFamily
    {
        public override string Name { get { return "wavy"; } }
        public override string[] ParamNames { get { return new[] { "amplitude" }; } }
        public override double[] Lo { get { return new[] { 0.0 }; } }
        public override double[] Hi { get { return new[] { 0.25 }; } }
        /// <summary>Largest amplitude (cell units; lines are 0.5 apart) that still leaves an opening of 0.08 cell where the lines are steepest.</summary>
        public static double MaxAmplitude(double weldRatio)
        {
            double w = weldRatio / 2, a = 0; while (a < 0.3 && 0.5 / Math.Sqrt(1 + Math.Pow(4 * Math.PI * (a + 0.005), 2)) - w > 0.08) a += 0.005; return a;
        }
        public override List<List<V2>> Cell(double[] p, int ci, int cj)
        {
            double a = p[0]; var r = new List<List<V2>>(); int n = 32;
            foreach (var y0 in new[] { 0.25, 0.75 }) { var l = new List<V2>(); for (int k = 0; k <= n; k++) { double x = (double)k / n; l.Add(new V2(ci + x, cj + y0 + a * Math.Cos(4 * Math.PI * x))); } r.Add(l); }
            return r;
        }
        public override double[][] Samples(double weldRatio) { double m = MaxAmplitude(weldRatio); return new[] { Enumerable.Range(0, 9).Select(k => m * k / 8).ToArray() }; }
    }

    /// <summary>What one tile does when inflated: shrink along the cell's x (along the lines) and y (across them).</summary>
    public class TileSample { public double[] P; public double Sx, Sy, Bx, By, Shear, Curl; public int AirSpaces; public bool Ok; }

    public static class Homogenize
    {
        /// <summary>Inflates an n x n patch of cells (side 1, welds weldRatio x 0.5 wide) and measures the middle (n-2) x (n-2) cells.</summary>
        public static TileSample Measure(TileFamily fam, double[] p, double weldRatio, int n = 4, int detail = 5, CancellationToken cancel = default(CancellationToken))
        {
            double w = weldRatio * 0.5; var box = new List<V2> { new V2(0, 0), new V2(n, 0), new V2(n, n), new V2(0, n) }; var welds = new List<PolyCurve2>();
            for (int j = -1; j <= n; j++) for (int i = -1; i <= n; i++) foreach (var l in fam.Cell(p, i, j)) welds.AddRange(Clip(l, new V2(0, 0), new V2(n, n)));
            var pat = WeldPattern.FromCurves(new List<List<V2>> { box }, welds, w, 2 / Math.PI, new PatternSettings { Passages = 2, SeamAllowance = 0.1 });
            var sim = new InflateSim(pat, new InflateSettings { Detail = detail, Pressure = 1, Stiffness = 1e4 });
            while (!sim.Converged && sim.Iterations < 3000) { cancel.ThrowIfCancellationRequested(); sim.Step(25); }
            var pos = sim.Positions(); var mid = sim.Middle(pos); var wt = new double[sim.Rest.Count];
            foreach (var t in sim.Tri) { double a = Math.Abs(V2.Cross(sim.Rest[t[1]] - sim.Rest[t[0]], sim.Rest[t[2]] - sim.Rest[t[0]])) / 6; foreach (var v in t) wt[v] += a; }
            var idx = Enumerable.Range(0, sim.Rest.Count).Where(i => sim.Rest[i].X > 1 && sim.Rest[i].X < n - 1 && sim.Rest[i].Y > 1 && sim.Rest[i].Y < n - 1).ToList();
            double sw = idx.Sum(i => wt[i]); var xb = new V2(0, 0); var mb = Vec3.Zero; foreach (var i in idx) { xb = xb + sim.Rest[i] * (wt[i] / sw); mb += mid[i] * (wt[i] / sw); }
            double cxx = 0, cxy = 0, cyy = 0; Vec3 bx = Vec3.Zero, by = Vec3.Zero;
            foreach (var i in idx) { var d = sim.Rest[i] - xb; var m = mid[i] - mb; cxx += wt[i] * d.X * d.X; cxy += wt[i] * d.X * d.Y; cyy += wt[i] * d.Y * d.Y; bx += m * (wt[i] * d.X); by += m * (wt[i] * d.Y); }
            double det = cxx * cyy - cxy * cxy; var ax = (bx * cyy - by * cxy) / det; var ay = (by * cxx - bx * cxy) / det; var nrm = Vec3.Cross(ax, ay).Normalized();
            double curl = 0; foreach (var i in idx) { double h = Vec3.Dot(mid[i] - mb, nrm); curl += wt[i] * h * h; }
            // bending: the inflated thickness squared (tension at a lever arm), welds are hinges. Fibres along x are in series along x and side by side across y.
            const int G = 16; var h2 = new double[G, G]; var hw = new double[G, G];
            foreach (var i in idx) { int bi = Math.Min(G - 1, (int)((sim.Rest[i].X - 1) / (n - 2) * G)), bj = Math.Min(G - 1, (int)((sim.Rest[i].Y - 1) / (n - 2) * G)); double th = (pos[sim.Top[i]] - pos[sim.Bot[i]]).Length / 2; h2[bi, bj] += wt[i] * th * th; hw[bi, bj] += wt[i]; }
            double hmax = 0; for (int a = 0; a < G; a++) for (int b = 0; b < G; b++) if (hw[a, b] > 0) { h2[a, b] /= hw[a, b]; hmax = Math.Max(hmax, h2[a, b]); }
            for (int a = 0; a < G; a++) for (int b = 0; b < G; b++) if (hw[a, b] == 0) { double sm = 0; int c = 0; for (int da = -1; da <= 1; da++) for (int db = -1; db <= 1; db++) { int x = a + da, y = b + db; if (x >= 0 && y >= 0 && x < G && y < G && hw[x, y] > 0) { sm += h2[x, y]; c++; } } h2[a, b] = c > 0 ? sm / c : 0; }
            double eps = 1e-3 * hmax + 1e-12;
            Func<bool, double> bend = alongX =>
            {
                Func<int, int, double> v = (i, j) => (alongX ? h2[i, j] : h2[j, i]) + eps; // i runs along the fibre
                double serThenPar = 0, parThenSer = 0;
                for (int j = 0; j < G; j++) { double inv = 0; for (int i = 0; i < G; i++) inv += 1 / v(i, j); serThenPar += G / inv; }
                double inv2 = 0; for (int i = 0; i < G; i++) { double m = 0; for (int j = 0; j < G; j++) m += v(i, j); inv2 += G / m; } parThenSer = G / inv2;
                return 0.5 * (serThenPar / G + parThenSer);
            };
            return new TileSample { P = (double[])p.Clone(), Bx = bend(true), By = bend(false), Sx = ax.Length, Sy = ay.Length, Shear = Vec3.Dot(ax, ay) / (ax.Length * ay.Length), Curl = Math.Sqrt(curl / sw), AirSpaces = pat.AirSpaces, Ok = sim.Converged };
        }

        /// <summary>Parts of a polyline inside an axis-aligned box.</summary>
        public static List<PolyCurve2> Clip(List<V2> l, V2 lo, V2 hi)
        {
            var r = new List<PolyCurve2>(); PolyCurve2 cur = null;
            for (int i = 0; i + 1 < l.Count; i++)
            {
                V2 a = l[i], b = l[i + 1]; double t0 = 0, t1 = 1; var d = b - a; bool keep = true;
                foreach (var e in new[] { new[] { -d.X, a.X - lo.X }, new[] { d.X, hi.X - a.X }, new[] { -d.Y, a.Y - lo.Y }, new[] { d.Y, hi.Y - a.Y } })
                {
                    if (Math.Abs(e[0]) < 1e-15) { if (e[1] < 0) keep = false; continue; }
                    double t = e[1] / e[0]; if (e[0] < 0) t0 = Math.Max(t0, t); else t1 = Math.Min(t1, t);
                }
                if (!keep || t1 <= t0) { cur = null; continue; }
                var pa = a + d * t0; var pb = a + d * t1;
                if (cur == null || t0 > 0) { cur = new PolyCurve2(); cur.P.Add(pa); r.Add(cur); }
                cur.P.Add(pb); if (t1 < 1) cur = null;
            }
            return r;
        }
    }
}
