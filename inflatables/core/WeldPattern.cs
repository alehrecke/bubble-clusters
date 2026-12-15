using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;

// Weld lines for a flattened surface.
// Evenly spaced lines follow the tube directions and fork where the spacing needs it: stripe patterns, after
// Knoppel, Crane, Pinkall, Schroder, "Stripe Patterns on Surfaces", ACM TOG 34(4), 2015. Here they are solved on a square grid over the
// sheet, and every weld is the region where a smooth signed field W is positive, so passages and rounded ends are simple edits to W.
namespace Pneuhaus.Inflatables
{
    public class PatternSettings
    {
        /// <summary>0 = fewest openings that still connect every tube, 1 = open both ends of every weld, 2 = none.</summary>
        public int Passages = 0;
        public double PassageWidth = 0;       // 0 = 0.4 x spacing
        public double SeamAllowance = 0.5;    // beyond the perimeter weld
        public V2? Inlet;
        public CancellationToken Cancel = CancellationToken.None;
    }

    public class ScalarGrid
    {
        public int Nx, Ny; public double H; public V2 O; public double[] V;
        public ScalarGrid(V2 origin, double h, int nx, int ny) { O = origin; H = h; Nx = nx; Ny = ny; V = new double[nx * ny]; }
        public V2 At(int i, int j) { return new V2(O.X + i * H, O.Y + j * H); }
        public double Sample(V2 p)
        {
            double x = Math.Max(0, Math.Min(Nx - 1.001, (p.X - O.X) / H)), y = Math.Max(0, Math.Min(Ny - 1.001, (p.Y - O.Y) / H)); int i = (int)x, j = (int)y; x -= i; y -= j; int k = j * Nx + i;
            return (V[k] * (1 - x) + V[k + 1] * x) * (1 - y) + (V[k + Nx] * (1 - x) + V[k + Nx + 1] * x) * y;
        }
        public V2 Gradient(V2 p) { double e = 0.5 * H; return new V2(Sample(new V2(p.X + e, p.Y)) - Sample(new V2(p.X - e, p.Y)), Sample(new V2(p.X, p.Y + e)) - Sample(new V2(p.X, p.Y - e))) * (1 / (2 * e)); }
        public void Box(V2 c, double r, out int i0, out int i1, out int j0, out int j1)
        {
            i0 = Math.Max(0, (int)Math.Floor((c.X - r - O.X) / H)); i1 = Math.Min(Nx - 1, (int)Math.Ceiling((c.X + r - O.X) / H));
            j0 = Math.Max(0, (int)Math.Floor((c.Y - r - O.Y) / H)); j1 = Math.Min(Ny - 1, (int)Math.Ceiling((c.Y + r - O.Y) / H));
        }
    }

    public class PolyCurve2 { public List<V2> P = new List<V2>(); public bool Closed; public double Length { get { double s = 0; for (int i = 0; i + 1 < P.Count; i++) s += (P[i + 1] - P[i]).Length; if (Closed && P.Count > 1) s += (P[0] - P[P.Count - 1]).Length; return s; } } }

    public partial class WeldPattern
    {
        public double Spacing, WeldWidth, TubeRatio = 2 / Math.PI;
        public List<PolyCurve2> Outline = new List<PolyCurve2>();        // edge of the air space (inner edge of the perimeter weld)
        public List<PolyCurve2> PerimeterOuter = new List<PolyCurve2>(); // outer edge of the perimeter weld
        public List<PolyCurve2> CutLine = new List<PolyCurve2>();
        public List<PolyCurve2> Welds = new List<PolyCurve2>();          // closed outlines of the welded areas
        public List<PolyCurve2> Centerlines = new List<PolyCurve2>();    // one line down the middle of each weld
        public List<V2> Passages = new List<V2>(); public V2 Inlet;
        public int Tubes, AirSpaces; public double MinTube, MaxTube;     // flat widths of the open parts
        /// <summary>W > 0: welded. D > 0: inside the outline (distance to it).</summary>
        public ScalarGrid W, D;
        /// <summary>The flattened target this came from, if any.</summary>
        public FlatResult Flat;
        public List<string> Notes = new List<string>();

        // ------------------------------------------------------------------ from a flattened target
        public static WeldPattern FromFlat(FlatResult r, PatternSettings set)
        {
            if (r.Spec.Tiles != null) return FromTiles(r, set);
            var sp = r.Spec; var p = new WeldPattern { Flat = r, Spacing = sp.Spacing, WeldWidth = sp.WeldWidth, TubeRatio = sp.TubeRatio };
            foreach (var l in r.Loops) p.Outline.Add(new PolyCurve2 { P = l.Select(i => r.UV[i]).ToList(), Closed = true });
            // direction and stretch at the vertices
            int nv = r.UV.Count; var c2 = new double[nv]; var s2 = new double[nv]; var st = new double[nv]; var wt = new double[nv];
            for (int t = 0; t < r.Target.F.Count; t++)
            {
                var d = r.Across[t]; double a = 2 * Math.Atan2(d.Y, d.X); double s = Math.Max(sp.StretchMin, Math.Min(sp.StretchMax, r.Stretch[t]));
                foreach (var v in r.Target.F[t]) { c2[v] += Math.Cos(a); s2[v] += Math.Sin(a); st[v] += s; wt[v]++; }
            }
            Func<double, double> frac = s => sp.WeldFraction(s);
            Func<double, double> pitch = s => sp.ConstantWeld ? sp.WeldWidth / frac(s) : sp.Spacing;
            double minP = Enumerable.Range(0, nv).Min(v => pitch(st[v] / wt[v]));
            double w = r.UV.Max(q => q.X), h = r.UV.Max(q => q.Y);
            double hc = Math.Max(minP / 5, Math.Sqrt(w * h / 60000)); if (hc > minP / 2.8) throw new UserError("Too many welds for one sheet (about " + (int)(w * h / minP / minP) + " tube widths squared). Use a wider Spacing.");
            int m = 3, nx = (int)Math.Ceiling(w / hc) + 2 * m + 1, ny = (int)Math.Ceiling(h / hc) + 2 * m + 1; var G = new ScalarGrid(new V2(-m * hc, -m * hc), hc, nx, ny);
            int N = nx * ny; var C = new double[N]; var S = new double[N]; var F = new double[N]; var on = new int[N]; var loc = new FlatLocator(r.UV, r.Target.F); var bw = new double[3];
            for (int j = 0; j < ny; j++) for (int i = 0; i < nx; i++)
                {
                    int t = loc.Find(G.At(i, j), bw, 0.02); if (t < 0) continue; int k = j * nx + i; on[k] = 1;
                    for (int q = 0; q < 3; q++) { int v = r.Target.F[t][q]; C[k] += bw[q] * c2[v] / wt[v]; S[k] += bw[q] * s2[v] / wt[v]; F[k] += bw[q] * st[v] / wt[v]; }
                }
            for (int pass = 2; pass < 2 + m; pass++) // carry the fields a little past the edge
                for (int j = 0; j < ny; j++) for (int i = 0; i < nx; i++)
                    {
                        int k = j * nx + i; if (on[k] != 0) continue; int cnt = 0; double a = 0, b = 0, c = 0;
                        for (int dj = -1; dj <= 1; dj++) for (int di = -1; di <= 1; di++) { int x = i + di, y = j + dj; if (x < 0 || y < 0 || x >= nx || y >= ny) continue; int q = y * nx + x; if (on[q] == 0 || on[q] >= pass) continue; cnt++; a += C[q]; b += S[q]; c += F[q]; }
                        if (cnt > 0) { C[k] = a / cnt; S[k] = b / cnt; F[k] = c / cnt; on[k] = pass; }
                    }
            set.Cancel.ThrowIfCancellationRequested();
            var dir = new V2[N]; var freq = new double[N]; for (int k = 0; k < N; k++) if (on[k] != 0) { double a = Math.Atan2(S[k], C[k]) / 2; dir[k] = new V2(Math.Cos(a), Math.Sin(a)); freq[k] = 2 * Math.PI / pitch(F[k]); }
            double[] re, im; Stripes(G, on, dir, freq, out re, out im, set.Cancel);

            // fine grid: phase carried from the four corners along their own directions, then blended
            double off = sp.WeldWidth + set.SeamAllowance; p.MakeGrids(Math.Min(sp.WeldWidth / 3, hc / 2), w, h, off); var g = p.W;
            var fre = new double[g.V.Length]; var fim = new double[g.V.Length]; var fdir = new V2[g.V.Length]; var ffrac = new double[g.V.Length]; var fp = new double[g.V.Length];
            for (int j = 0; j < g.Ny; j++) for (int i = 0; i < g.Nx; i++)
                {
                    int q = j * g.Nx + i; g.V[q] = -sp.Spacing; var x = g.At(i, j); double gx = (x.X - G.O.X) / hc, gy = (x.Y - G.O.Y) / hc; int ci = (int)Math.Floor(gx), cj = (int)Math.Floor(gy);
                    if (ci < 0 || cj < 0 || ci >= nx - 1 || cj >= ny - 1) continue; double tx = gx - ci, ty = gy - cj, sw = 0, a = 0, b = 0, f = 0, pt = 0; V2 d0 = new V2(0, 0);
                    for (int k = 0; k < 4; k++)
                    {
                        int cx = ci + (k & 1), cy = cj + (k >> 1), n = cy * nx + cx; if (on[n] == 0) continue; double bwk = ((k & 1) == 1 ? tx : 1 - tx) * ((k >> 1) == 1 ? ty : 1 - ty) + 1e-9;
                        if (sw == 0) d0 = dir[n]; double sg = V2.Dot(dir[n], d0) < 0 ? -1 : 1;
                        double ph = sg * Math.Atan2(im[n], re[n]) + sg * freq[n] * V2.Dot(dir[n], x - G.At(cx, cy)); double amp = bwk * (0.02 + Math.Sqrt(re[n] * re[n] + im[n] * im[n]));
                        sw += bwk; a += amp * Math.Cos(ph); b += amp * Math.Sin(ph); f += bwk * F[n]; pt += bwk * pitch(F[n]);
                    }
                    if (sw == 0) continue; double fr = frac(f / sw), P = pt / sw; fre[q] = a; fim[q] = b; fdir[q] = d0; ffrac[q] = fr; fp[q] = P;
                    // distance past the weld's edge; the weld's centre is at phase pi
                    g.V[q] = (Math.Abs(Math.Atan2(b, a)) - Math.PI) * P / (2 * Math.PI) + fr * P / 2;
                }
            p.Centerlines = Contour(g, (int[] c, double[] v) =>
            {
                double r0 = 0; for (int k = 0; k < 4; k++) { if (fp[c[k]] == 0) return false; v[k] = fim[c[k]] * (V2.Dot(fdir[c[k]], fdir[c[0]]) < 0 ? -1 : 1); r0 += fre[c[k]]; }
                return r0 < 0 && p.D.V[c[0]] + p.D.V[c[1]] + p.D.V[c[2]] + p.D.V[c[3]] > 0;
            });
            p.Finish(set, x => { int i = (int)Math.Round((x.X - g.O.X) / g.H), j = (int)Math.Round((x.Y - g.O.Y) / g.H); int q = Math.Max(0, Math.Min(g.Ny - 1, j)) * g.Nx + Math.Max(0, Math.Min(g.Nx - 1, i)); return new[] { fp[q] > 0 ? fp[q] : sp.Spacing, ffrac[q] > 0 ? ffrac[q] : sp.WeldWidth / sp.Spacing }; });
            return p;
        }

        // ------------------------------------------------------------------ from drawn curves
        public static WeldPattern FromCurves(IList<List<V2>> outlines, IList<PolyCurve2> welds, double weldWidth, double tubeRatio, PatternSettings set, FlatResult flat = null)
        {
            if (outlines.Count == 0) throw new UserError("Give at least one closed outline."); if (!(weldWidth > 0)) throw new UserError("WeldWidth must be above 0.");
            var p = new WeldPattern { WeldWidth = weldWidth, TubeRatio = tubeRatio, Flat = flat }; foreach (var o in outlines) p.Outline.Add(new PolyCurve2 { P = o, Closed = true });
            double x0 = outlines.Min(o => o.Min(q => q.X)), y0 = outlines.Min(o => o.Min(q => q.Y)), w = outlines.Max(o => o.Max(q => q.X)) - x0, h = outlines.Max(o => o.Max(q => q.Y)) - y0;
            // spacing is only used for sizes of passages and triangles: area / total length of weld
            double area = Math.Abs(outlines.Sum(o => Enumerable.Range(0, o.Count).Sum(i => V2.Cross(o[i], o[(i + 1) % o.Count]) / 2))); double len = welds.Sum(c => c.Length);
            p.Spacing = flat != null ? flat.Spec.Spacing : Math.Max(1.7 * weldWidth, Math.Min(Math.Min(w, h), len > 0 ? area / len : Math.Min(w, h)));
            p.MakeGrids(weldWidth / 3, w, h, weldWidth + set.SeamAllowance, new V2(x0, y0)); var g = p.W; double band = 2 * p.Spacing; for (int i = 0; i < g.V.Length; i++) g.V[i] = -band;
            foreach (var c in welds) for (int i = 0; i + (c.Closed ? 0 : 1) < c.P.Count; i++) Stamp(g, c.P[i], c.P[(i + 1) % c.P.Count], Math.Min(band, 4 * weldWidth + 4 * g.H), weldWidth / 2);
            p.Centerlines = welds.ToList(); double fr = weldWidth / p.Spacing; p.Finish(set, x => new[] { p.Spacing, fr }); return p;
        }

        static void Stamp(ScalarGrid g, V2 a, V2 b, double band, double radius) // V = max(V, radius - distance to segment)
        {
            int i0, i1, j0, j1; g.Box((a + b) * 0.5, (b - a).Length / 2 + band, out i0, out i1, out j0, out j1); var d = b - a; double l = V2.Dot(d, d);
            for (int j = j0; j <= j1; j++) for (int i = i0; i <= i1; i++)
                { var p = g.At(i, j); double t = l > 0 ? Math.Max(0, Math.Min(1, V2.Dot(p - a, d) / l)) : 0, v = radius - (p - (a + d * t)).Length; int k = j * g.Nx + i; if (v > g.V[k]) g.V[k] = v; }
        }

        void MakeGrids(double hf, double w, double h, double off) { MakeGrids(hf, w, h, off, new V2(0, 0)); }
        void MakeGrids(double hf, double w, double h, double off, V2 lo)
        {
            hf = Math.Max(hf, Math.Sqrt(w * h / 5e6)); if (hf > WeldWidth / 1.2) throw new UserError("The sheet is too large for this WeldWidth. Split it or use wider welds.");
            double mg = off + 3 * hf; int nx = (int)Math.Ceiling((w + 2 * mg) / hf) + 1, ny = (int)Math.Ceiling((h + 2 * mg) / hf) + 1; var o = lo - new V2(mg, mg);
            W = new ScalarGrid(o, hf, nx, ny); D = new ScalarGrid(o, hf, nx, ny); double band = Math.Max(off, Spacing) + 3 * hf; for (int i = 0; i < D.V.Length; i++) D.V[i] = -band;
            foreach (var c in Outline) for (int i = 0; i < c.P.Count; i++) Stamp(D, c.P[i], c.P[(i + 1) % c.P.Count], band, 0); // now -distance
            var xs = new List<double>();
            for (int j = 0; j < ny; j++) // scanline sign
            {
                double y = o.Y + j * hf + 1e-9 * hf; xs.Clear();
                foreach (var c in Outline) for (int i = 0; i < c.P.Count; i++) { var a = c.P[i]; var b = c.P[(i + 1) % c.P.Count]; if ((a.Y > y) != (b.Y > y)) xs.Add(a.X + (b.X - a.X) * (y - a.Y) / (b.Y - a.Y)); }
                xs.Sort(); int n = 0; for (int i = 0; i < nx; i++) { double x = o.X + i * hf; while (n < xs.Count && xs[n] < x) n++; if ((n & 1) == 1) D.V[j * nx + i] = -D.V[j * nx + i]; }
            }
        }

        // ------------------------------------------------------------------ stripes
        static void Stripes(ScalarGrid g, int[] on, V2[] dir, double[] freq, out double[] re, out double[] im, CancellationToken cancel)
        {
            int nx = g.Nx, N = on.Length; var id = new int[N]; var nodes = new List<int>(); for (int k = 0; k < N; k++) { id[k] = -1; if (on[k] != 0) { id[k] = nodes.Count; nodes.Add(k); } }
            int n = nodes.Count; var A = new SymMatrix(2 * n); var ea = new List<int>(); var eb = new List<int>(); var ew = new List<double>(); var es = new List<int>();
            foreach (var k in nodes)
                for (int q = 0; q < 2; q++)
                {
                    int l = q == 0 ? k + 1 : k + nx; if (q == 0 && k % nx == nx - 1 || l >= N || on[l] == 0) continue; var d = q == 0 ? new V2(g.H, 0) : new V2(0, g.H);
                    int s = V2.Dot(dir[k], dir[l]) < 0 ? -1 : 1; double om = 0.5 * V2.Dot(dir[k] * freq[k] + dir[l] * (s * freq[l]), d), c = Math.Cos(om), z = Math.Sin(om);
                    int i = id[k], j = id[l]; ea.Add(i); eb.Add(j); ew.Add(om); es.Add(s);
                    // |psi_j - T psi_i|^2, T = rotation by om, conjugated where the two directions point opposite ways
                    for (int e = 0; e < 2; e++) { A.Diag[2 * i + e]++; A.Diag[2 * j + e]++; }
                    A.Add(2 * j, 2 * i, -c); A.Add(2 * j, 2 * i + 1, z); A.Add(2 * j + 1, 2 * i, -s * z); A.Add(2 * j + 1, 2 * i + 1, -s * c);
                }
            for (int i = 0; i < 2 * n; i++) A.Diag[i] += 1e-5;
            cancel.ThrowIfCancellationRequested();
            var ch = new SparseChol(A, (i, a) => a == 0 ? nodes[i / 2] % nx : nodes[i / 2] / nx, 2); var x = new double[2 * n]; var r = new Random(5); for (int i = 0; i < 2 * n; i++) x[i] = r.NextDouble() - .5;
            for (int it = 0; it < 25; it++) { ch.Solve(x, x); double s = 0; for (int i = 0; i < 2 * n; i++) s += x[i] * x[i]; s = Math.Sqrt(n / s); for (int i = 0; i < 2 * n; i++) x[i] *= s; if ((it & 7) == 0) cancel.ThrowIfCancellationRequested(); }
            // even out the strength so quiet areas count as much as loud ones
            var y = new double[2 * n];
            for (int it = 0; it < 60; it++)
            {
                for (int i = 0; i < n; i++) { double l = Math.Sqrt(x[2 * i] * x[2 * i] + x[2 * i + 1] * x[2 * i + 1]) + 1e-12; y[2 * i] = x[2 * i] / l; y[2 * i + 1] = x[2 * i + 1] / l; }
                for (int i = 0; i < 2 * n; i++) x[i] = y[i];
                for (int e = 0; e < ea.Count; e++)
                {
                    int i = ea[e], j = eb[e], s = es[e]; double c = Math.Cos(ew[e]), z = Math.Sin(ew[e]); double a = y[2 * i], b = y[2 * i + 1]; x[2 * j] += c * a - z * b; x[2 * j + 1] += s * (z * a + c * b);
                    a = y[2 * j]; b = s * y[2 * j + 1]; x[2 * i] += c * a + z * b; x[2 * i + 1] += -z * a + c * b;
                }
            }
            re = new double[N]; im = new double[N]; for (int i = 0; i < n; i++) { double l = 5; re[nodes[i]] = x[2 * i] / l; im[nodes[i]] = x[2 * i + 1] / l; }
        }

        // ------------------------------------------------------------------ contours
        /// <summary>Zero contours. cell fills the four corner values (lower left, lower right, upper left, upper right) and says whether to use the cell.</summary>
        static List<PolyCurve2> Contour(ScalarGrid g, Func<int[], double[], bool> cell)
        {
            var pt = new Dictionary<int, V2>(); var link = new Dictionary<int, List<int>>(); var v = new double[4]; var c = new int[4];
            Action<int, int> seg = (a, b) => { List<int> l; if (!link.TryGetValue(a, out l)) link[a] = l = new List<int>(2); l.Add(b); if (!link.TryGetValue(b, out l)) link[b] = l = new List<int>(2); l.Add(a); };
            for (int j = 0; j < g.Ny - 1; j++) for (int i = 0; i < g.Nx - 1; i++)
                {
                    int k = j * g.Nx + i; c[0] = k; c[1] = k + 1; c[2] = k + g.Nx; c[3] = k + g.Nx + 1; if (!cell(c, v)) continue;
                    for (int q = 0; q < 4; q++) if (v[q] == 0) v[q] = 1e-12;
                    int s = (v[0] > 0 ? 1 : 0) | (v[1] > 0 ? 2 : 0) | (v[2] > 0 ? 4 : 0) | (v[3] > 0 ? 8 : 0); if (s == 0 || s == 15) continue;
                    int bot = 2 * k, left = 2 * k + 1, top = 2 * (k + g.Nx), right = 2 * (k + 1) + 1; var o = g.At(i, j);
                    if (v[0] > 0 != v[1] > 0) pt[bot] = new V2(o.X + g.H * v[0] / (v[0] - v[1]), o.Y); if (v[2] > 0 != v[3] > 0) pt[top] = new V2(o.X + g.H * v[2] / (v[2] - v[3]), o.Y + g.H);
                    if (v[0] > 0 != v[2] > 0) pt[left] = new V2(o.X, o.Y + g.H * v[0] / (v[0] - v[2])); if (v[1] > 0 != v[3] > 0) pt[right] = new V2(o.X + g.H, o.Y + g.H * v[1] / (v[1] - v[3]));
                    switch (s)
                    {
                        case 1: case 14: seg(bot, left); break; case 2: case 13: seg(bot, right); break; case 4: case 11: seg(left, top); break; case 7: case 8: seg(top, right); break;
                        case 3: case 12: seg(left, right); break; case 5: case 10: seg(bot, top); break;
                        default:
                            bool mid = v[0] + v[1] + v[2] + v[3] > 0; // saddle
                            if (s == 9 == mid) { seg(bot, right); seg(left, top); } else { seg(bot, left); seg(top, right); }
                            break;
                    }
                }
            var res = new List<PolyCurve2>(); var used = new HashSet<int>();
            foreach (var pass in new[] { 1, 2 })
                foreach (var s in link.Keys)
                {
                    if (used.Contains(s) || pass == 1 && link[s].Count != 1) continue; var p = new PolyCurve2(); int a = s, prev = -1;
                    for (; ; )
                    {
                        used.Add(a); p.P.Add(pt[a]); int nx = -1; foreach (var b in link[a]) if (b != prev && !used.Contains(b)) { nx = b; break; }
                        if (nx < 0) { p.Closed = link[a].Contains(s) && p.P.Count > 2; break; }
                        prev = a; a = nx;
                    }
                    if (p.P.Count > 1) res.Add(p);
                }
            return res;
        }
        /// <summary>Zero contours of any combination of the two fields.</summary>
        public List<PolyCurve2> Level(Func<double, double, double> f) { return Contour(W, (c, v) => { for (int k = 0; k < 4; k++) v[k] = f(W.V[c[k]], D.V[c[k]]); return true; }); }

        // ------------------------------------------------------------------ passages, outlines, numbers
        /// <summary>From the largest air space, the shortest way through welds into another one; a passage is opened there.</summary>
        bool Bridge(PatternSettings set, int[] lab, List<int> size)
        {
            int main = 1; for (int k = 2; k < size.Count; k++) if (size[k] > size[main]) main = k; int nx = W.Nx, N = lab.Length; var from = new int[N]; for (int k = 0; k < N; k++) from[k] = -2;
            var q = new Queue<int>(); for (int k = 0; k < N; k++) if (lab[k] == main) { from[k] = -1; q.Enqueue(k); }
            int hit = -1;
            while (q.Count > 0 && hit < 0)
            {
                int k = q.Dequeue();
                foreach (var d in new[] { -1, 1, -nx, nx })
                {
                    int l = k + d; if (l < 0 || l >= N || from[l] != -2 || D.V[l] <= 0) continue; if ((d == 1 || d == -1) && l / nx != k / nx) continue;
                    if (lab[l] > 0 && lab[l] != main) { from[l] = k; hit = l; break; }
                    if (lab[l] == 0 && W.V[l] >= 0) { from[l] = k; q.Enqueue(l); }
                }
            }
            if (hit < 0) return false;
            var path = new List<V2>(); for (int k = hit; k >= 0; k = from[k]) path.Add(W.At(k % nx, k / nx));
            var a = path[0]; var b = path[path.Count - 1]; var dir = (a - b).Length > 1e-12 ? (a - b).Unit() : new V2(1, 0); var mid = path[path.Count / 2];
            Open(new Gate { At = mid, Dir = dir.Perp(), Edge = false, P = Spacing, F = WeldWidth / Spacing, A = main, B = lab[hit] }, set);
            return true;
        }

        int Label(int[] lab, List<int> size)
        {
            Array.Clear(lab, 0, lab.Length); size.Clear(); size.Add(0); int n = 0; var q = new Stack<int>(); int nx = W.Nx;
            for (int s = 0; s < lab.Length; s++)
            {
                if (lab[s] != 0 || W.V[s] >= 0 || D.V[s] <= 0) continue; n++; int c = 0; q.Push(s); lab[s] = n;
                while (q.Count > 0) { int k = q.Pop(); c++; foreach (var d in new[] { -1, 1, -nx, nx }) { int l = k + d; if (l < 0 || l >= lab.Length || lab[l] != 0 || W.V[l] >= 0 || D.V[l] <= 0) continue; lab[l] = n; q.Push(l); } }
                size.Add(c);
            }
            return n;
        }

        class Gate { public int A, B; public V2 SA, SB; public V2 At, Dir; public bool Edge; public double P, F; }

        void Finish(PatternSettings set, Func<V2, double[]> local)
        {
            var lab = new int[W.V.Length]; var size = new List<int>(); int n = Label(lab, size); double cell = W.H * W.H;
            if (Flat != null) // leftover crumbs of tube at the rim are simply welded shut
            { for (int k = 0; k < lab.Length; k++) if (lab[k] > 0 && size[lab[k]] * cell < 0.25 * Spacing * Spacing) W.V[k] = Math.Max(0.02 * WeldWidth, -W.V[k]); n = Label(lab, size); }
            Tubes = n;
            // places where a weld could be opened: each end that meets the outline, and the middle of each closed loop
            var gates = new List<Gate>();
            foreach (var c in Centerlines)
            {
                if (c.P.Count < 3) continue; double L = c.Length;
                foreach (int e in new[] { 0, 1 })
                {
                    var p = e == 0 ? c.P : Enumerable.Reverse(c.P).ToList(); if (c.Closed && e == 1) continue; var loc = local(p[0]); double P = loc[0];
                    if (!c.Closed && (Math.Abs(D.Sample(p[0])) > 3 * W.H + (Flat == null ? WeldWidth : 0) || L < 0.5 * P)) continue;
                    double go = Math.Min(0.7 * P, 0.45 * L), s = 0; int i = 0; while (i + 1 < p.Count && s < go) { s += (p[i + 1] - p[i]).Length; i++; }
                    var tan = (p[Math.Min(i + 1, p.Count - 1)] - p[Math.Max(0, i - 2)]).Unit(); int[] side = new int[2]; var sp = new V2[2];
                    for (int q = 0; q < 2; q++) for (double t = W.H; t < P && side[q] == 0; t += W.H) { var x = p[i] + tan.Perp() * (q == 0 ? t : -t); int gi = (int)Math.Round((x.X - W.O.X) / W.H), gj = (int)Math.Round((x.Y - W.O.Y) / W.H); if (gi >= 0 && gj >= 0 && gi < W.Nx && gj < W.Ny) { side[q] = lab[gj * W.Nx + gi]; sp[q] = x; } }
                    if (side[0] == 0 || side[1] == 0) continue;
                    gates.Add(new Gate { A = side[0], B = side[1], SA = sp[0], SB = sp[1], At = c.Closed ? p[i] : p[0], Dir = c.Closed ? tan : (p[i] - p[0]).Unit(), Edge = !c.Closed, P = P, F = loc[1] });
                }
            }
            if (set.Passages == 1) foreach (var g in gates) { if (g.Edge || g.A != g.B) Open(g, set); }
            if (set.Passages != 2 && n > 1)
            {
                // spread from the inlet's tube; leave each tube by the end furthest from where the air came in
                var uf = Enumerable.Range(0, n + 1).ToArray(); Func<int, int> find = null; find = a => uf[a] == a ? a : uf[a] = find(uf[a]);
                if (set.Passages == 1) foreach (var g in gates) uf[find(g.A)] = find(g.B);
                var inlet = set.Inlet ?? new V2(-1e9, 0); int root = 1; double bd = double.MaxValue; var from = new V2[n + 1];
                for (int k = 0; k < lab.Length; k++) if (lab[k] > 0) { var x = W.At(k % W.Nx, k / W.Nx); double q = (x - inlet).Length; if (q < bd) { bd = q; root = lab[k]; from[root] = x; } }
                var qu = new Queue<int>(); qu.Enqueue(root); var seen = new bool[n + 1]; seen[root] = true;
                while (qu.Count > 0)
                {
                    int t = qu.Dequeue();
                    foreach (var grp in gates.Where(g => g.A != g.B && (g.A == t || g.B == t)).GroupBy(g => g.A == t ? g.B : g.A).ToList())
                    {
                        if (seen[grp.Key]) continue; seen[grp.Key] = true; qu.Enqueue(grp.Key); var g = grp.OrderByDescending(x => (x.At - from[t]).Length).First(); from[grp.Key] = g.At;
                        if (find(g.A) != find(g.B)) { uf[find(g.A)] = find(g.B); Open(g, set); }
                    }
                }
            }
            AirSpaces = Label(lab, size); Func<V2, int> at = x => lab[(int)Math.Round((x.Y - W.O.Y) / W.H) * W.Nx + (int)Math.Round((x.X - W.O.X) / W.H)];
            for (int round = 0; round < 6 && AirSpaces > 1 && set.Passages != 2; round++) // an opening can be pinched off where a weld runs almost along the rim: open the next best place, wider each time
            {
                var g = gates.Where(x => at(x.SA) != at(x.SB) && at(x.SA) > 0 && at(x.SB) > 0).OrderBy(x => Passages.Any(q => (q - x.At).Length < 1e-9) ? 1 : 0).FirstOrDefault();
                if (g == null) break; Open(g, set, 1 + 0.35 * round); AirSpaces = Label(lab, size);
            }
            for (int round = 0; round < 60 && AirSpaces > 1 && set.Passages != 2; round++) { if (!Bridge(set, lab, size)) break; AirSpaces = Label(lab, size); } // pockets the line ends don't reach: open the thinnest weld next to them
            if (Flat != null && AirSpaces > 1) { for (int k = 0; k < lab.Length; k++) if (lab[k] > 0 && size[lab[k]] * cell < 1.5 * Spacing * Spacing) W.V[k] = Math.Max(0.02 * WeldWidth, -W.V[k]); int was = AirSpaces; AirSpaces = Label(lab, size); Tubes -= was - AirSpaces; }
            DropSpecks();
            if (AirSpaces > 1) Notes.Add(AirSpaces + " separate air spaces: " + (set.Passages == 2 ? "Passages is off." : "some tubes are not connected; each needs its own inlet or a gap in a weld."));
            // the widest open place on the rim for the inlet, or the one nearest the wish
            double score = double.MaxValue; foreach (var c in Outline) for (int i = 0; i < c.P.Count; i++) { var a = c.P[i]; double open = -W.Sample(a); if (open < 0.25 * Spacing * (1 - WeldWidth / Spacing)) continue; double s = set.Inlet.HasValue ? (a - set.Inlet.Value).Length : a.X + a.Y - open; if (s < score) { score = s; Inlet = a; } }
            Welds = Level((w, d) => Math.Min(w, d + 0.5 * WeldWidth)).Where(c => c.Closed && c.P.Count > 5).ToList();
            PerimeterOuter = Level((w, d) => d + WeldWidth).Where(c => c.Closed).ToList(); CutLine = Level((w, d) => d + WeldWidth + set.SeamAllowance).Where(c => c.Closed).ToList();
            if (Passages.Count > 0) Centerlines = Trimmed(Centerlines);
            MinTube = double.MaxValue; for (int i = 0; i < Centerlines.Count; i++) { var c = Centerlines[i]; var l = local(c.P[c.P.Count / 2]); double w = l[0] * (1 - l[1]); MinTube = Math.Min(MinTube, w); MaxTube = Math.Max(MaxTube, w); }
            if (Centerlines.Count == 0) MinTube = MaxTube = Spacing;
        }

        /// <summary>Welded spots too small to matter (cut-off ends) are left out.</summary>
        void DropSpecks()
        {
            var seen = new bool[W.V.Length]; var q = new List<int>(); int nx = W.Nx;
            for (int s = 0; s < seen.Length; s++)
            {
                if (seen[s] || W.V[s] <= 0 || D.V[s] <= 0) continue; q.Clear(); q.Add(s); seen[s] = true;
                for (int i = 0; i < q.Count; i++) foreach (var d in new[] { -1, 1, -nx, nx }) { int l = q[i] + d; if (l < 0 || l >= seen.Length || seen[l] || W.V[l] <= 0 || D.V[l] <= 0) continue; seen[l] = true; q.Add(l); }
                if (q.Count * W.H * W.H < 2.5 * WeldWidth * WeldWidth) foreach (var k in q) W.V[k] = -0.1 * WeldWidth;
            }
        }

        /// <summary>Centrelines without the parts that were opened for air.</summary>
        List<PolyCurve2> Trimmed(List<PolyCurve2> cs)
        {
            var r = new List<PolyCurve2>();
            foreach (var c in cs)
            {
                var pts = c.Closed ? c.P.Concat(new[] { c.P[0] }).ToList() : c.P; var cur = new PolyCurve2(); bool any = false;
                foreach (var p in pts) { if (W.Sample(p) > 0) cur.P.Add(p); else { any = true; if (cur.P.Count > 1) r.Add(cur); cur = new PolyCurve2(); } }
                if (!any) r.Add(c); else if (cur.P.Count > 1) r.Add(cur);
            }
            return r;
        }

        void Open(Gate g, PatternSettings set, double widen = 1)
        {
            double half = g.P * g.F / 2, gap = set.PassageWidth > 0 ? set.PassageWidth : 0.4 * g.P; gap *= widen; double r = Math.Max(1.25 * half, 0.6 * WeldWidth); Passages.Add(g.At); int i0, i1, j0, j1;
            W.Box(g.At, gap + 2 * r + half, out i0, out i1, out j0, out j1);
            // a straight-sided gap across the weld, then a rounded, slightly fat end (less peeling) on each side of it
            double far = g.Edge ? gap : gap / 2; var caps = g.Edge ? new[] { g.At + g.Dir * (far + r) } : new[] { g.At + g.Dir * (far + r), g.At - g.Dir * (far + r) };
            for (int j = j0; j <= j1; j++) for (int i = i0; i <= i1; i++)
                {
                    int k = j * W.Nx + i; var x = W.At(i, j) - g.At; double t = V2.Dot(x, g.Dir), n = Math.Abs(V2.Dot(x, g.Dir.Perp())); if (n > half + 0.45 * (g.P - 2 * half) + W.H) continue;
                    double along = g.Edge ? t - (far + r) : Math.Abs(t) - (far + r); if (g.Edge && t < -(gap + r)) continue; double v = Math.Min(W.V[k], along);
                    foreach (var c in caps) v = Math.Max(v, r - (W.At(i, j) - c).Length); W.V[k] = v;
                }
        }
    }
}
