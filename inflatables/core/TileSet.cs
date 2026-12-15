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
        public string Family; public double Ratio; public double[][] Axes; public double[] Sx, Sy, Bx, By; public bool[] Valid;
        /// <summary>bx, by: bending stiffness for curving along the lines (x) and across them (y), relative (inflated thickness squared, cell units).</summary>
        public TileTable(string family, double ratio, double[][] axes, double[] sx, double[] sy, bool[] valid, double[] bx = null, double[] by = null)
        { Family = family; Ratio = ratio; Axes = axes; Sx = sx; Sy = sy; Valid = valid; Bx = bx ?? sx.Select(v => 0.0).ToArray(); By = by ?? sx.Select(v => 0.0).ToArray(); }
        public int Count { get { return Sx.Length; } }
        public double[] ParamsAt(int k) { var p = new double[Axes.Length]; for (int a = 0; a < Axes.Length; a++) { p[a] = Axes[a][k % Axes[a].Length]; k /= Axes[a].Length; } return p; }

        /// <summary>Measures every sample (minutes). progress gets (done, total).</summary>
        public static TileTable Build(TileFamily fam, double ratio, Action<int, int> progress = null, CancellationToken cancel = default(CancellationToken))
        {
            var axes = fam.Samples(ratio); int n = axes.Aggregate(1, (a, x) => a * x.Length); var sx = new double[n]; var sy = new double[n]; var bx = new double[n]; var by = new double[n]; var ok = new bool[n]; int done = 0;
            var tmp = new TileTable(fam.Name, ratio, axes, sx, sy, ok, bx, by);
            Parallel.For(0, n, new ParallelOptions { MaxDegreeOfParallelism = Math.Max(1, Environment.ProcessorCount / 3), CancellationToken = cancel }, k =>
            {
                var p = tmp.ParamsAt(k);
                if (fam is CosineTiles && p[0] > CosineTiles.MaxAmplitude(ratio) + 1e-9 || fam is WavyTiles && p[0] > WavyTiles.MaxAmplitude(ratio) + 1e-9) { sx[k] = sy[k] = bx[k] = by[k] = double.NaN; }
                else
                {
                    var s = Homogenize.Measure(fam, p, ratio, 4, 5, cancel); sx[k] = s.Sx; sy[k] = s.Sy; bx[k] = s.Bx; by[k] = s.By;
                    ok[k] = s.Ok && s.AirSpaces <= 9 && Math.Abs(s.Shear) < 0.05 && s.Curl < 0.02; // no sealed pockets, no twist, stays flat
                }
                if (progress != null) progress(Interlocked.Increment(ref done), n);
            });
            return tmp;
        }

        public string ToCode()
        {
            Func<IEnumerable<double>, string> arr = v => "new[] { " + string.Join(", ", v.Select(x => double.IsNaN(x) ? "double.NaN" : x.ToString("0.#####", CultureInfo.InvariantCulture))) + " }";
            return string.Format("            new TileTable(\"{0}\", {1}, new[] {{ {2} }},\n                {3},\n                {4},\n                new[] {{ {5} }},\n                {6},\n                {7}),",
                Family, Ratio.ToString("R", CultureInfo.InvariantCulture), string.Join(", ", Axes.Select(a => arr(a))), arr(Sx), arr(Sy), string.Join(", ", Valid.Select(b => b ? "true" : "false")), arr(Bx), arr(By));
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
        public bool HasStiffness; double[] kx, ky;
        /// <summary>For the checks: search every outline edge.</summary>
        public bool Brute;
        // dense samples: stretch pairs and their parameters
        List<V2> pts = new List<V2>(); List<double[]> par = new List<double[]>();
        List<int[]> tris = new List<int[]>(); List<int[]> edges = new List<int[]>(); // triangles (2-parameter) and outline / polyline edges
        Dictionary<long, List<int>> bins = new Dictionary<long, List<int>>(), ebins = new Dictionary<long, List<int>>(); double bh; int ex0, ex1, ey0, ey1;

        public static TileSet For(string family, double ratio, Calibration cal = null)
        {
            var fam = TileFamily.Get(family); if (fam == null) return null;
            var tabs = TileTables.All.Where(t => t.Family == fam.Name).OrderBy(t => t.Ratio).ToList(); if (tabs.Count == 0) throw new UserError("No measured tiles for the " + fam.Name + " family.");
            var set = new TileSet { Family = fam, Ratio = ratio }; TileTable a, b; double f;
            if (ratio <= tabs[0].Ratio) { a = b = tabs[0]; f = 0; if (ratio < tabs[0].Ratio * 0.9) set.Note = "WeldWidth / Spacing is below the measured range; using " + tabs[0].Ratio.ToString("0.###") + "."; }
            else if (ratio >= tabs[tabs.Count - 1].Ratio) { a = b = tabs[tabs.Count - 1]; f = 0; if (ratio > b.Ratio * 1.1) set.Note = "WeldWidth / Spacing is above the measured range; using " + b.Ratio.ToString("0.###") + "."; }
            else { int i = tabs.FindIndex(t => t.Ratio >= ratio) - 1; a = tabs[i]; b = tabs[i + 1]; f = (ratio - a.Ratio) / (b.Ratio - a.Ratio); }
            int n = a.Count; var s0 = new double[n]; var s1 = new double[n]; var kx = new double[n]; var ky = new double[n]; var ok = new bool[n];
            for (int k = 0; k < n; k++) { ok[k] = a.Valid[k] && b.Valid[k]; if (ok[k]) { s0[k] = 1 / ((1 - f) * a.Sy[k] + f * b.Sy[k]); s1[k] = 1 / ((1 - f) * a.Sx[k] + f * b.Sx[k]); kx[k] = (1 - f) * a.Bx[k] + f * b.Bx[k]; ky[k] = (1 - f) * a.By[k] + f * b.By[k]; } }
            double km = Enumerable.Range(0, n).Where(k => ok[k]).Select(k => Math.Max(kx[k], ky[k])).DefaultIfEmpty(0).Max(); if (km > 0) for (int k = 0; k < n; k++) { kx[k] /= km; ky[k] /= km; }
            set.HasStiffness = km > 0; set.kx = kx; set.ky = ky;
            var axes = a.Axes.Select((x, i) => x.Select((v, k) => (1 - f) * v + f * b.Axes[i][k]).ToArray()).ToArray(); // the cosine grid depends on the weld width
            if (cal != null && cal.Measured.Count > 0)
            {
                // scale the library to the measured strips: shrink factors blended between them across the parameters
                var raw = For(family, ratio); cal.Family = fam.Name; cal.Predicted = cal.Measured.Select(m => raw.Predict(m.P)).ToList(); var tmp = new TileTable(a.Family, ratio, axes, a.Sx, a.Sy, ok);
                for (int k = 0; k < n; k++) if (ok[k]) { var fct = cal.Factor(tmp.ParamsAt(k), axes); s1[k] /= fct.X; s0[k] /= fct.Y; }
                set.Note = (set.Note + " Calibrated to " + cal.Measured.Count + " measured strip" + (cal.Measured.Count == 1 ? "" : "s") + ".").Trim();
            }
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
                        par.Add(new[] { t.Axes[0][k[j]] + u * (t.Axes[0][k[j + 1]] - t.Axes[0][k[j]]), CatRom(kx[c(j - 1)], kx[c(j)], kx[c(j + 1)], kx[c(j + 2)], u), CatRom(ky[c(j - 1)], ky[c(j)], ky[c(j + 1)], ky[c(j + 2)], u) });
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
                        par.Add(new[] { t.Axes[0][ci] + u * (t.Axes[0][ci + 1] - t.Axes[0][ci]), t.Axes[1][cj] + v * (t.Axes[1][cj + 1] - t.Axes[1][cj]), Bi(kx, ok, n0, n1, ci, cj, u, v), Bi(ky, ok, n0, n1, ci, cj, u, v) });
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
            BinEdges();
        }

        void BinEdges()
        {
            ex0 = ey0 = int.MaxValue; ex1 = ey1 = int.MinValue;
            for (int i = 0; i < edges.Count; i++)
            {
                V2 a = pts[edges[i][0]], b = pts[edges[i][1]]; int x0 = (int)Math.Floor(Math.Min(a.X, b.X) / bh), x1 = (int)Math.Floor(Math.Max(a.X, b.X) / bh), y0 = (int)Math.Floor(Math.Min(a.Y, b.Y) / bh), y1 = (int)Math.Floor(Math.Max(a.Y, b.Y) / bh);
                ex0 = Math.Min(ex0, x0); ex1 = Math.Max(ex1, x1); ey0 = Math.Min(ey0, y0); ey1 = Math.Max(ey1, y1);
                for (int x = x0; x <= x1; x++) for (int y = y0; y <= y1; y++) { long key = ((long)x << 32) ^ (uint)y; List<int> l; if (!ebins.TryGetValue(key, out l)) ebins[key] = l = new List<int>(); l.Add(i); }
            }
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
        public V2 Project(double s0, double s1, out double[] param) { double a, b; return Project(s0, s1, out param, out a, out b); }
        /// <summary>Also the bending stiffness there, for curving along the lines (bx) and across them (by); the family's stiffest = 1.</summary>
        public V2 Project(double s0, double s1, out double[] param, out double bx, out double by)
        {
            double[] full, d0, d1; var q = Raw(s0, s1, out full, out d0, out d1); int np = full.Length - 2; param = full.Take(np).ToArray(); bx = Math.Max(0, full[np]); by = Math.Max(0, full[np + 1]); return q;
        }
        /// <summary>Also how the stiffnesses change with s0 and s1 (exact: they are linear on each piece).</summary>
        public V2 Project(double s0, double s1, out double bx, out double by, out double bx0, out double bx1, out double by0, out double by1)
        {
            double[] full, d0, d1; var q = Raw(s0, s1, out full, out d0, out d1); int np = full.Length - 2; bx = full[np]; by = full[np + 1];
            bx0 = d0[np]; bx1 = d1[np]; by0 = d0[np + 1]; by1 = d1[np + 1]; return q;
        }
        V2 Raw(double s0, double s1, out double[] param, out double[] dp0, out double[] dp1)
        {
            var x = new V2(s0, s1); var w = new double[3];
            if (tris.Count > 0)
            {
                List<int> l; if (bins.TryGetValue(((long)Math.Floor(s0 / bh) << 32) ^ (uint)Math.Floor(s1 / bh), out l))
                    foreach (var ti in l)
                    {
                        var t = tris[ti]; if (!Bary(pts[t[0]], pts[t[1]], pts[t[2]], x, w)) continue;
                        V2 A = pts[t[0]], B = pts[t[1]] - A, C = pts[t[2]] - A; double dd = V2.Cross(B, C); double w1x = C.Y / dd, w1y = -C.X / dd, w2x = -B.Y / dd, w2y = B.X / dd;
                        int m = par[t[0]].Length; param = new double[m]; dp0 = new double[m]; dp1 = new double[m];
                        for (int k = 0; k < m; k++) { double a0 = par[t[0]][k], a1 = par[t[1]][k] - a0, a2 = par[t[2]][k] - a0; param[k] = w[0] * par[t[0]][k] + w[1] * par[t[1]][k] + w[2] * par[t[2]][k]; dp0[k] = a1 * w1x + a2 * w2x; dp1[k] = a1 * w1y + a2 * w2y; }
                        return x;
                    }
            }
            double best = double.MaxValue; V2 q = x; param = null; dp0 = dp1 = null;
            // rings of bins around the point, until no nearer edge can be left
            int cx = (int)Math.Floor(s0 / bh), cy = (int)Math.Floor(s1 / bh); var cand = new List<int>(); var seenE = new HashSet<int>();
            int rmin = Math.Max(0, Math.Max(Math.Max(ex0 - cx, cx - ex1), Math.Max(ey0 - cy, cy - ey1))), rmax = rmin + Math.Max(ex1 - ex0, ey1 - ey0) + 2;
            for (int r = rmin; r <= rmax && !Brute && rmin <= 3; r++)
            {
                for (int gx = cx - r; gx <= cx + r; gx++) for (int gy = cy - r; gy <= cy + r; gy++)
                    {
                        if (Math.Max(Math.Abs(gx - cx), Math.Abs(gy - cy)) != r) continue; List<int> l; if (!ebins.TryGetValue(((long)gx << 32) ^ (uint)gy, out l)) continue;
                        foreach (var i in l) if (seenE.Add(i)) cand.Add(i);
                    }
                foreach (var i in cand) { var e = edges[i]; V2 a = pts[e[0]], b = pts[e[1]], d = b - a; double l2 = V2.Dot(d, d), u = l2 > 0 ? Math.Max(0, Math.Min(1, V2.Dot(x - a, d) / l2)) : 0; var p = a + d * u; double dd = (p - x).Length;
                    if (dd < best) { best = dd; q = p; var pa = par[e[0]]; var pb = par[e[1]]; param = new double[pa.Length]; dp0 = new double[pa.Length]; dp1 = new double[pa.Length]; bool free = l2 > 0 && u > 0 && u < 1; for (int k = 0; k < pa.Length; k++) { param[k] = pa[k] + u * (pb[k] - pa[k]); if (free) { dp0[k] = (pb[k] - pa[k]) * d.X / l2; dp1[k] = (pb[k] - pa[k]) * d.Y / l2; } } } }
                cand.Clear(); if (best < (r - rmin == 0 && rmin > 0 ? 0 : r) * bh) break;
            }
            if (param != null) return q;
            foreach (var e in edges)
            {
                V2 a = pts[e[0]], b = pts[e[1]], d = b - a; double l2 = V2.Dot(d, d), u = l2 > 0 ? Math.Max(0, Math.Min(1, V2.Dot(x - a, d) / l2)) : 0; var p = a + d * u; double dd = (p - x).Length;
                if (dd < best) { best = dd; q = p; var pa = par[e[0]]; var pb = par[e[1]]; param = new double[pa.Length]; dp0 = new double[pa.Length]; dp1 = new double[pa.Length]; bool free = l2 > 0 && u > 0 && u < 1; for (int k = 0; k < pa.Length; k++) { param[k] = pa[k] + u * (pb[k] - pa[k]); if (free) { dp0[k] = (pb[k] - pa[k]) * d.X / l2; dp1[k] = (pb[k] - pa[k]) * d.Y / l2; } } }
            }
            return q;
        }
        static bool Bary(V2 a, V2 b, V2 c, V2 p, double[] w)
        {
            double d = V2.Cross(b - a, c - a); if (Math.Abs(d) < 1e-18) return false; w[1] = V2.Cross(p - a, c - a) / d; w[2] = V2.Cross(b - a, p - a) / d; w[0] = 1 - w[1] - w[2];
            return w[0] >= -1e-9 && w[1] >= -1e-9 && w[2] >= -1e-9;
        }
        public int Points { get { return pts.Count; } }

        /// <summary>Inflated / flat along and across the lines, for tile parameters p (the nearest dense sample).</summary>
        public V2 Predict(double[] p)
        {
            int np = Family.ParamNames.Length; if (p == null || p.Length != np) throw new UserError("The " + Family.Name + " pattern needs " + np + " parameter(s): " + string.Join(", ", Family.ParamNames) + ".");
            var lo = Family.Lo; var hi = Family.Hi; int best = -1; double bd = double.MaxValue;
            for (int i = 0; i < pts.Count; i++) { double d = 0; for (int a = 0; a < np; a++) { double q = (par[i][a] - p[a]) / Math.Max(1e-9, hi[a] - lo[a]); d += q * q; } if (d < bd) { bd = d; best = i; } }
            if (bd > 0.01) throw new UserError("Those " + Family.Name + " settings aren't in the measured range (too close to sealing pockets or closing the tubes).");
            return new V2(1 / pts[best].Y, 1 / pts[best].X);
        }
        public IEnumerable<V2> Outline() { foreach (var e in edges) { yield return pts[e[0]]; yield return pts[e[1]]; } }
    }
}
