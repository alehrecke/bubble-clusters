using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Text;
using System.Threading;
using System.Threading.Tasks;

namespace Pneuhaus.Inflatables
{
    /// <summary>Measured tiles of one family at one weld ratio (weld width / Spacing), on a grid of parameters (first parameter fastest).</summary>
    public class TileTable
    {
        public string Family; public double Ratio; public double[][] Axes; public double[] Sx, Sy; public bool[] Valid;
        public TileTable(string family, double ratio, double[][] axes, double[] sx, double[] sy, bool[] valid) { Family = family; Ratio = ratio; Axes = axes; Sx = sx; Sy = sy; Valid = valid; }
        public int Count { get { return Sx.Length; } }
        public double[] ParamsAt(int k) { var p = new double[Axes.Length]; for (int a = 0; a < Axes.Length; a++) { p[a] = Axes[a][k % Axes[a].Length]; k /= Axes[a].Length; } return p; }

        /// <summary>Measures every sample (minutes). progress gets (done, total).</summary>
        public static TileTable Build(TileFamily fam, double ratio, Action<int, int> progress = null, CancellationToken cancel = default(CancellationToken))
        {
            var axes = fam.Samples(ratio); int n = axes.Aggregate(1, (a, x) => a * x.Length); var sx = new double[n]; var sy = new double[n]; var ok = new bool[n]; int done = 0;
            var tmp = new TileTable(fam.Name, ratio, axes, sx, sy, ok);
            Parallel.For(0, n, new ParallelOptions { MaxDegreeOfParallelism = Math.Max(1, Environment.ProcessorCount / 3), CancellationToken = cancel }, k =>
            {
                var p = tmp.ParamsAt(k);
                if (fam is CosineTiles && p[0] > CosineTiles.MaxAmplitude(ratio) + 1e-9 || fam is WavyTiles && p[0] > WavyTiles.MaxAmplitude(ratio) + 1e-9) { sx[k] = sy[k] = double.NaN; }
                else
                {
                    var s = Homogenize.Measure(fam, p, ratio, 4, 5, cancel); sx[k] = s.Sx; sy[k] = s.Sy;
                    ok[k] = s.Ok && s.AirSpaces <= 9 && Math.Abs(s.Shear) < 0.05 && s.Curl < 0.02; // no sealed pockets, no twist, stays flat
                }
                if (progress != null) progress(Interlocked.Increment(ref done), n);
            });
            return tmp;
        }

        public string ToCode()
        {
            Func<IEnumerable<double>, string> arr = v => "new[] { " + string.Join(", ", v.Select(x => double.IsNaN(x) ? "double.NaN" : x.ToString("0.#####", CultureInfo.InvariantCulture))) + " }";
            return string.Format("            new TileTable(\"{0}\", {1}, new[] {{ {2} }},\n                {3},\n                {4},\n                new[] {{ {5} }}),",
                Family, Ratio.ToString("R", CultureInfo.InvariantCulture), string.Join(", ", Axes.Select(a => arr(a))), arr(Sx), arr(Sy), string.Join(", ", Valid.Select(b => b ? "true" : "false")));
        }
    }

    /// <summary>
    /// What a family can do, as stretch pairs (flat / inflated) across and along its lines: s0 along the cell's y, s1 along its x.
    /// The flattener asks for the nearest pair to the stretch it has; inside a 2-parameter family's region the answer is the pair itself.
    /// </summary>
    public class TileSet
    {
        public TileFamily Family; public double Ratio; public string Note = "";
        public double Lo0, Hi0; // range of the across stretch
        // dense samples: stretch pairs and their parameters
        List<V2> pts = new List<V2>(); List<double[]> par = new List<double[]>();
        List<int[]> tris = new List<int[]>(); List<int[]> edges = new List<int[]>(); // triangles (2-parameter) and outline / polyline edges
        Dictionary<long, List<int>> bins = new Dictionary<long, List<int>>(); double bh;

        public static TileSet For(string family, double ratio)
        {
            var fam = TileFamily.Get(family); if (fam == null) return null;
            var tabs = TileTables.All.Where(t => t.Family == fam.Name).OrderBy(t => t.Ratio).ToList(); if (tabs.Count == 0) throw new UserError("No measured tiles for the " + fam.Name + " family.");
            var set = new TileSet { Family = fam, Ratio = ratio }; TileTable a, b; double f;
            if (ratio <= tabs[0].Ratio) { a = b = tabs[0]; f = 0; if (ratio < tabs[0].Ratio * 0.9) set.Note = "WeldWidth / Spacing is below the measured range; using " + tabs[0].Ratio.ToString("0.###") + "."; }
            else if (ratio >= tabs[tabs.Count - 1].Ratio) { a = b = tabs[tabs.Count - 1]; f = 0; if (ratio > b.Ratio * 1.1) set.Note = "WeldWidth / Spacing is above the measured range; using " + b.Ratio.ToString("0.###") + "."; }
            else { int i = tabs.FindIndex(t => t.Ratio >= ratio) - 1; a = tabs[i]; b = tabs[i + 1]; f = (ratio - a.Ratio) / (b.Ratio - a.Ratio); }
            int n = a.Count; var s0 = new double[n]; var s1 = new double[n]; var ok = new bool[n];
            for (int k = 0; k < n; k++) { ok[k] = a.Valid[k] && b.Valid[k]; if (ok[k]) { s0[k] = 1 / ((1 - f) * a.Sy[k] + f * b.Sy[k]); s1[k] = 1 / ((1 - f) * a.Sx[k] + f * b.Sx[k]); } }
            var axes = a.Axes.Select((x, i) => x.Select((v, k) => (1 - f) * v + f * b.Axes[i][k]).ToArray()).ToArray(); // the cosine grid depends on the weld width
            set.Make(new TileTable(a.Family, ratio, axes, a.Sx, a.Sy, ok), s0, s1, ok); return set;
        }

        void Make(TileTable t, double[] s0, double[] s1, bool[] ok)
        {
            const int R = 6; // dense points between samples
            if (t.Axes.Length == 1)
            {
                var k = Enumerable.Range(0, t.Count).Where(i => ok[i]).ToList(); if (k.Count < 2) throw new UserError("Too few usable tiles for this weld width.");
                for (int j = 0; j + 1 < k.Count; j++)
                    for (int r = 0; r < (j + 2 < k.Count ? R : R + 1); r++)
                    {
                        double u = (double)r / R; Func<int, int> c = q => k[Math.Max(0, Math.Min(k.Count - 1, q))];
                        pts.Add(new V2(CatRom(s0[c(j - 1)], s0[c(j)], s0[c(j + 1)], s0[c(j + 2)], u), CatRom(s1[c(j - 1)], s1[c(j)], s1[c(j + 1)], s1[c(j + 2)], u)));
                        par.Add(new[] { t.Axes[0][k[j]] + u * (t.Axes[0][k[j + 1]] - t.Axes[0][k[j]]) });
                    }
                for (int i = 0; i + 1 < pts.Count; i++) edges.Add(new[] { i, i + 1 });
            }
            else
            {
                int n0 = t.Axes[0].Length, n1 = t.Axes[1].Length, m0 = (n0 - 1) * R + 1, m1 = (n1 - 1) * R + 1; var id = new int[m0 * m1];
                Func<int, int, int> at = (i, j) => i + n0 * j;
                for (int j = 0; j < m1; j++) for (int i = 0; i < m0; i++)
                    {
                        id[i + m0 * j] = -1; int ci = Math.Min(i / R, n0 - 2), cj = Math.Min(j / R, n1 - 2); double u = (double)(i - ci * R) / R, v = (double)(j - cj * R) / R;
                        if (!(ok[at(ci, cj)] && ok[at(ci + 1, cj)] && ok[at(ci, cj + 1)] && ok[at(ci + 1, cj + 1)])) continue;
                        double a = Bi(s0, ok, n0, n1, ci, cj, u, v), b = Bi(s1, ok, n0, n1, ci, cj, u, v);
                        id[i + m0 * j] = pts.Count; pts.Add(new V2(a, b));
                        par.Add(new[] { t.Axes[0][ci] + u * (t.Axes[0][ci + 1] - t.Axes[0][ci]), t.Axes[1][cj] + v * (t.Axes[1][cj + 1] - t.Axes[1][cj]) });
                    }
                var cnt = new Dictionary<long, int[]>();
                for (int j = 0; j + 1 < m1; j++) for (int i = 0; i + 1 < m0; i++)
                    {
                        int a = id[i + m0 * j], b = id[i + 1 + m0 * j], c = id[i + m0 * (j + 1)], d = id[i + 1 + m0 * (j + 1)]; if (a < 0 || b < 0 || c < 0 || d < 0) continue;
                        foreach (var tr in new[] { new[] { a, b, d }, new[] { a, d, c } }) { tris.Add(tr); for (int e = 0; e < 3; e++) { int p = tr[e], q = tr[(e + 1) % 3]; long key = ((long)Math.Min(p, q) << 32) | (uint)Math.Max(p, q); int[] x; if (cnt.TryGetValue(key, out x)) x[2]++; else cnt[key] = new[] { p, q, 1 }; } }
                    }
                edges = cnt.Values.Where(x => x[2] == 1).Select(x => new[] { x[0], x[1] }).ToList();
                if (tris.Count == 0) throw new UserError("Too few usable tiles for this weld width.");
            }
            Lo0 = pts.Min(p => p.X); Hi0 = pts.Max(p => p.X);
            bh = Math.Max(1e-3, Math.Sqrt((pts.Max(p => p.X) - Lo0) * (pts.Max(p => p.Y) - pts.Min(p => p.Y)) / Math.Max(1, tris.Count + pts.Count)) * 2);
            for (int i = 0; i < tris.Count; i++) { var tr = tris[i]; double x0 = tr.Min(q => pts[q].X), x1 = tr.Max(q => pts[q].X), y0 = tr.Min(q => pts[q].Y), y1 = tr.Max(q => pts[q].Y); for (int a = (int)Math.Floor(x0 / bh); a <= (int)Math.Floor(x1 / bh); a++) for (int b = (int)Math.Floor(y0 / bh); b <= (int)Math.Floor(y1 / bh); b++) { long key = ((long)a << 32) ^ (uint)b; List<int> l; if (!bins.TryGetValue(key, out l)) bins[key] = l = new List<int>(); l.Add(i); } }
        }

        static double CatRom(double p0, double p1, double p2, double p3, double u) { return 0.5 * (2 * p1 + (-p0 + p2) * u + (2 * p0 - 5 * p1 + 4 * p2 - p3) * u * u + (-p0 + 3 * p1 - 3 * p2 + p3) * u * u * u); }
        static double Bi(double[] f, bool[] ok, int n0, int n1, int ci, int cj, double u, double v)
        {
            // Catmull-Rom across the grid where the neighbours are usable, else linear
            var row = new double[4];
            for (int r = -1; r <= 2; r++)
            {
                int j = Math.Max(0, Math.Min(n1 - 1, cj + r)); Func<int, double> g = i => { i = Math.Max(0, Math.Min(n0 - 1, i)); return ok[i + n0 * j] ? f[i + n0 * j] : double.NaN; };
                double a = g(ci - 1), b = g(ci), c = g(ci + 1), d = g(ci + 2); if (double.IsNaN(b) || double.IsNaN(c)) { row[r + 1] = double.NaN; continue; }
                if (double.IsNaN(a)) a = 2 * b - c; if (double.IsNaN(d)) d = 2 * c - b; row[r + 1] = CatRom(a, b, c, d, u);
            }
            if (double.IsNaN(row[1]) || double.IsNaN(row[2])) return f[ci + n0 * cj] * (1 - u) * (1 - v) + f[ci + 1 + n0 * cj] * u * (1 - v) + f[ci + n0 * (cj + 1)] * (1 - u) * v + f[ci + 1 + n0 * (cj + 1)] * u * v;
            if (double.IsNaN(row[0])) row[0] = 2 * row[1] - row[2]; if (double.IsNaN(row[3])) row[3] = 2 * row[2] - row[1]; return CatRom(row[0], row[1], row[2], row[3], v);
        }

        /// <summary>The reachable pair nearest to (s0, s1), and the tile parameters that give it.</summary>
        public V2 Project(double s0, double s1, out double[] param)
        {
            var x = new V2(s0, s1); var w = new double[3];
            if (tris.Count > 0)
            {
                List<int> l; if (bins.TryGetValue(((long)Math.Floor(s0 / bh) << 32) ^ (uint)Math.Floor(s1 / bh), out l))
                    foreach (var ti in l)
                    {
                        var t = tris[ti]; if (!Bary(pts[t[0]], pts[t[1]], pts[t[2]], x, w)) continue;
                        param = new double[par[t[0]].Length]; for (int k = 0; k < param.Length; k++) param[k] = w[0] * par[t[0]][k] + w[1] * par[t[1]][k] + w[2] * par[t[2]][k]; return x;
                    }
            }
            double best = double.MaxValue; V2 q = x; param = null;
            foreach (var e in edges)
            {
                V2 a = pts[e[0]], b = pts[e[1]], d = b - a; double l2 = V2.Dot(d, d), u = l2 > 0 ? Math.Max(0, Math.Min(1, V2.Dot(x - a, d) / l2)) : 0; var p = a + d * u; double dd = (p - x).Length;
                if (dd < best) { best = dd; q = p; var pa = par[e[0]]; var pb = par[e[1]]; param = new double[pa.Length]; for (int k = 0; k < pa.Length; k++) param[k] = pa[k] + u * (pb[k] - pa[k]); }
            }
            return q;
        }
        static bool Bary(V2 a, V2 b, V2 c, V2 p, double[] w)
        {
            double d = V2.Cross(b - a, c - a); if (Math.Abs(d) < 1e-18) return false; w[1] = V2.Cross(p - a, c - a) / d; w[2] = V2.Cross(b - a, p - a) / d; w[0] = 1 - w[1] - w[2];
            return w[0] >= -1e-9 && w[1] >= -1e-9 && w[2] >= -1e-9;
        }
        public int Points { get { return pts.Count; } }
        public IEnumerable<V2> Outline() { foreach (var e in edges) { yield return pts[e[0]]; yield return pts[e[1]]; } }
    }
}
