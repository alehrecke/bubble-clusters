using System;
using System.Collections.Generic;
using System.Linq;

// Weld lines for a tile pattern (Ren et al. 2024, section 8.2, written from the paper): two stripe patterns at right angles
// give texture coordinates on the flat sheet; each small triangle maps its corners into the tile, keeps the tile's weld lines
// inside it, and maps them back. The pieces are joined into polylines and welded at constant width.
namespace Pneuhaus.Inflatables
{
    public partial class WeldPattern
    {
        public string Family = "";

        static WeldPattern FromTiles(FlatResult r, PatternSettings set)
        {
            var sp = r.Spec; var fam = sp.Tiles.Family; double P = 2 * sp.Spacing; int np = fam.ParamNames.Length;
            var outl = r.Loops.Select(l => l.Select(i => r.UV[i]).ToList()).ToList();
            // orientation and parameters at the vertices
            int nv = r.UV.Count; var c2 = new double[nv]; var s2 = new double[nv]; var pv = new double[nv * np]; var wt = new double[nv];
            for (int t = 0; t < r.Target.F.Count; t++)
            {
                var d = r.Across[t]; double a = 2 * Math.Atan2(d.Y, d.X);
                foreach (var v in r.Target.F[t]) { c2[v] += Math.Cos(a); s2[v] += Math.Sin(a); for (int k = 0; k < np; k++) pv[v * np + k] += r.Params[t][k]; wt[v]++; }
            }
            double w = r.UV.Max(q => q.X), h = r.UV.Max(q => q.Y);
            double hc = Math.Max(P / 6, Math.Sqrt(w * h / 60000)); if (hc > P / 3.5) throw new UserError("Too many tiles for one sheet (about " + (int)(w * h / P / P) + "). Use a wider Spacing.");
            int m = 3, nx = (int)Math.Ceiling(w / hc) + 2 * m + 1, ny = (int)Math.Ceiling(h / hc) + 2 * m + 1; var G = new ScalarGrid(new V2(-m * hc, -m * hc), hc, nx, ny);
            int N = nx * ny; var C = new double[N]; var S = new double[N]; var F = new double[N * np]; var on = new int[N]; var loc = new FlatLocator(r.UV, r.Target.F); var bw = new double[3];
            for (int j = 0; j < ny; j++) for (int i = 0; i < nx; i++)
                {
                    int t = loc.Find(G.At(i, j), bw, 0.02); if (t < 0) continue; int k = j * nx + i; on[k] = 1;
                    for (int q = 0; q < 3; q++) { int v = r.Target.F[t][q]; C[k] += bw[q] * c2[v] / wt[v]; S[k] += bw[q] * s2[v] / wt[v]; for (int e = 0; e < np; e++) F[k * np + e] += bw[q] * pv[v * np + e] / wt[v]; }
                }
            for (int pass = 2; pass < 2 + m; pass++)
                for (int j = 0; j < ny; j++) for (int i = 0; i < nx; i++)
                    {
                        int k = j * nx + i; if (on[k] != 0) continue; int cnt = 0; double a = 0, b = 0; var f = new double[np];
                        for (int dj = -1; dj <= 1; dj++) for (int di = -1; di <= 1; di++) { int x = i + di, y = j + dj; if (x < 0 || y < 0 || x >= nx || y >= ny) continue; int q = y * nx + x; if (on[q] == 0 || on[q] >= pass) continue; cnt++; a += C[q]; b += S[q]; for (int e = 0; e < np; e++) f[e] += F[q * np + e]; }
                        if (cnt > 0) { C[k] = a / cnt; S[k] = b / cnt; for (int e = 0; e < np; e++) F[k * np + e] = f[e] / cnt; on[k] = pass; }
                    }
            set.Cancel.ThrowIfCancellationRequested();
            var dA = new V2[N]; var dB = new V2[N]; var fr = new double[N]; double om = 2 * Math.PI / P;
            for (int k = 0; k < N; k++) if (on[k] != 0) { double a = Math.Atan2(S[k], C[k]) / 2; dA[k] = new V2(Math.Cos(a), Math.Sin(a)); dB[k] = new V2(-Math.Sin(a), Math.Cos(a)); fr[k] = om; }
            double[] reA, imA, reB, imB; Stripes(G, on, dA, fr, out reA, out imA, set.Cancel); Stripes(G, on, dB, fr, out reB, out imB, set.Cancel);

            // mapping grid: phase of both fields and the parameters at each node
            double hm = P / 12; int mx = (int)Math.Ceiling((w + 2 * hm) / hm) + 1, my = (int)Math.Ceiling((h + 2 * hm) / hm) + 1; var M = new ScalarGrid(new V2(-hm, -hm), hm, mx, my); int MN = mx * my;
            var ph = new double[MN * 2]; var dir = new V2[MN * 2]; var amp = new double[MN * 2]; var mp = new double[MN * np]; var ok = new bool[MN];
            for (int j = 0; j < my; j++) for (int i = 0; i < mx; i++)
                {
                    var x = M.At(i, j); double gx = (x.X - G.O.X) / hc, gy = (x.Y - G.O.Y) / hc; int ci = (int)Math.Floor(gx), cj = (int)Math.Floor(gy); int q = j * mx + i;
                    if (ci < 0 || cj < 0 || ci >= nx - 1 || cj >= ny - 1) continue; double tx = gx - ci, ty = gy - cj;
                    for (int fld = 0; fld < 2; fld++)
                    {
                        var dd = fld == 0 ? dA : dB; var re = fld == 0 ? reA : reB; var im = fld == 0 ? imA : imB; double sw = 0, a = 0, b = 0; V2 d0 = new V2(0, 0);
                        for (int k = 0; k < 4; k++)
                        {
                            int cx = ci + (k & 1), cy = cj + (k >> 1), n = cy * nx + cx; if (on[n] == 0) continue; double bwk = ((k & 1) == 1 ? tx : 1 - tx) * ((k >> 1) == 1 ? ty : 1 - ty) + 1e-9;
                            if (sw == 0) d0 = dd[n]; double sg = V2.Dot(dd[n], d0) < 0 ? -1 : 1;
                            double p = sg * Math.Atan2(im[n], re[n]) + sg * om * V2.Dot(dd[n], x - G.At(cx, cy)); double am = bwk * (0.02 + Math.Sqrt(re[n] * re[n] + im[n] * im[n]));
                            sw += bwk; a += am * Math.Cos(p); b += am * Math.Sin(p);
                            if (fld == 0) for (int e = 0; e < np; e++) mp[q * np + e] += bwk * F[n * np + e];
                        }
                        if (sw == 0) continue; ph[2 * q + fld] = Math.Atan2(b, a); dir[2 * q + fld] = d0; amp[2 * q + fld] = Math.Sqrt(a * a + b * b) / sw;
                        if (fld == 0) { for (int e = 0; e < np; e++) mp[q * np + e] /= sw; ok[q] = true; } else ok[q] &= true;
                    }
                }
            set.Cancel.ThrowIfCancellationRequested();

            // per triangle: map into the tile, keep the weld lines inside, map back
            var segs = new List<V2[]>(); int skipped = 0; var tc = new V2[3]; var xs = new V2[3]; var pr = new double[np];
            for (int j = 0; j + 1 < my; j++) for (int i = 0; i + 1 < mx; i++)
                {
                    int q00 = j * mx + i, q10 = q00 + 1, q01 = q00 + mx, q11 = q01 + 1;
                    foreach (var tri in new[] { new[] { q00, q10, q11 }, new[] { q00, q11, q01 } })
                    {
                        if (!ok[tri[0]] || !ok[tri[1]] || !ok[tri[2]]) continue; bool bad = false;
                        for (int k = 0; k < 3; k++) xs[k] = M.At(tri[k] % mx, tri[k] / mx);
                        if (!NearSheet(outl, (xs[0] + xs[1] + xs[2]) * (1.0 / 3), sp.WeldWidth + set.SeamAllowance + P)) continue;
                        var uv = new double[2, 3];
                        for (int fld = 0; fld < 2 && !bad; fld++)
                        {
                            var d0 = dir[2 * tri[0] + fld];
                            for (int k = 0; k < 3; k++)
                            {
                                int q = tri[k]; double s = V2.Dot(dir[2 * q + fld], d0) < 0 ? -1 : 1, p = s * ph[2 * q + fld];
                                if (k > 0) { double want = uv[fld, 0] + om * V2.Dot(d0, xs[k] - xs[0]); p += 2 * Math.PI * Math.Round((want - p) / (2 * Math.PI)); if (Math.Abs(p - want) > 0.6 * Math.PI) bad = true; } // a stripe defect runs through here
                                uv[fld, k] = p;
                            }
                        }
                        if (bad) { skipped++; continue; }
                        for (int k = 0; k < 3; k++) tc[k] = new V2(uv[1, k] / (2 * Math.PI), uv[0, k] / (2 * Math.PI)); // tile x = along the lines (field B), tile y = across (field A)
                        double det = V2.Cross(tc[1] - tc[0], tc[2] - tc[0]); if (Math.Abs(det) < 1e-9) { skipped++; continue; }
                        for (int e = 0; e < np; e++) pr[e] = (mp[tri[0] * np + e] + mp[tri[1] * np + e] + mp[tri[2] * np + e]) / 3;
                        int i0 = (int)Math.Floor(tc.Min(v => v.X)) - 1, i1 = (int)Math.Floor(tc.Max(v => v.X)) + 1, j0 = (int)Math.Floor(tc.Min(v => v.Y)) - 1, j1 = (int)Math.Floor(tc.Max(v => v.Y)) + 1;
                        double bx0 = tc.Min(v => v.X), bx1 = tc.Max(v => v.X), by0 = tc.Min(v => v.Y), by1 = tc.Max(v => v.Y);
                        for (int cj = j0; cj <= j1; cj++) for (int ci = i0; ci <= i1; ci++)
                                foreach (var l in fam.Cell(pr, ci, cj))
                                    for (int k = 0; k + 1 < l.Count; k++)
                                    {
                                        V2 a = l[k], b = l[k + 1]; if (Math.Max(a.X, b.X) < bx0 || Math.Min(a.X, b.X) > bx1 || Math.Max(a.Y, b.Y) < by0 || Math.Min(a.Y, b.Y) > by1) continue;
                                        double t0, t1; if (!ClipTri(tc, a, b, det, out t0, out t1)) continue;
                                        segs.Add(new[] { Back(tc, xs, a + (b - a) * t0, det), Back(tc, xs, a + (b - a) * t1, det) });
                                    }
                    }
                }
            set.Cancel.ThrowIfCancellationRequested();

            var lines = ClipInside(Join(segs, 0.3 * sp.WeldWidth), outl).Where(c => c.Length > 0.5 * sp.WeldWidth).ToList();
            var pat = FromCurves(outl, lines, sp.WeldWidth, 2 / Math.PI, set, r);
            pat.Family = fam.Name; pat.Spacing = sp.Spacing;
            if (skipped > 0) pat.Notes.Add(skipped + " small patches were left plain where the pattern has to turn (stripe defects); check those spots.");
            return pat;
        }

        /// <summary>The parts of the polylines inside the outlines (even-odd).</summary>
        static List<PolyCurve2> ClipInside(List<PolyCurve2> lines, List<List<V2>> outl)
        {
            var edges = new List<V2[]>(); foreach (var o in outl) for (int i = 0; i < o.Count; i++) edges.Add(new[] { o[i], o[(i + 1) % o.Count] });
            Func<V2, bool> inside = p => { bool r = false; foreach (var e in edges) { V2 a = e[0], b = e[1]; if ((a.Y > p.Y) != (b.Y > p.Y) && p.X < a.X + (b.X - a.X) * (p.Y - a.Y) / (b.Y - a.Y)) r = !r; } return r; };
            var res = new List<PolyCurve2>();
            foreach (var c in lines)
            {
                var pts = c.P.ToList(); if (c.Closed) pts.Add(pts[0]); PolyCurve2 cur = null;
                for (int i = 0; i + 1 < pts.Count; i++)
                {
                    V2 a = pts[i], b = pts[i + 1]; var d = b - a; var ts = new List<double> { 0, 1 };
                    foreach (var e in edges)
                    {
                        if (Math.Max(e[0].X, e[1].X) < Math.Min(a.X, b.X) || Math.Min(e[0].X, e[1].X) > Math.Max(a.X, b.X) || Math.Max(e[0].Y, e[1].Y) < Math.Min(a.Y, b.Y) || Math.Min(e[0].Y, e[1].Y) > Math.Max(a.Y, b.Y)) continue;
                        var f = e[1] - e[0]; double den = V2.Cross(d, f); if (Math.Abs(den) < 1e-15) continue; double t = V2.Cross(e[0] - a, f) / den, u = V2.Cross(e[0] - a, d) / den;
                        if (t > 0 && t < 1 && u >= 0 && u <= 1) ts.Add(t);
                    }
                    ts.Sort();
                    for (int k = 0; k + 1 < ts.Count; k++)
                    {
                        if (ts[k + 1] - ts[k] < 1e-12) continue; var pa = a + d * ts[k]; var pb = a + d * ts[k + 1];
                        if (!inside((pa + pb) * 0.5)) { cur = null; continue; }
                        if (cur == null) { cur = new PolyCurve2(); cur.P.Add(pa); res.Add(cur); }
                        cur.P.Add(pb);
                    }
                }
            }
            return res;
        }

        static bool NearSheet(List<List<V2>> outl, V2 p, double band)
        {
            bool inside = false; double best = double.MaxValue;
            foreach (var o in outl) for (int i = 0, j = o.Count - 1; i < o.Count; j = i++)
                {
                    V2 a = o[i], b = o[j]; if ((a.Y > p.Y) != (b.Y > p.Y) && p.X < a.X + (b.X - a.X) * (p.Y - a.Y) / (b.Y - a.Y)) inside = !inside;
                    var d = b - a; double l = V2.Dot(d, d), t = l > 0 ? Math.Max(0, Math.Min(1, V2.Dot(p - a, d) / l)) : 0; best = Math.Min(best, (p - (a + d * t)).Length);
                }
            return inside || best < band;
        }

        /// <summary>Part of segment ab inside the triangle tc (det = its doubled signed area), as parameters along ab.</summary>
        static bool ClipTri(V2[] tc, V2 a, V2 b, double det, out double t0, out double t1)
        {
            t0 = 0; t1 = 1; double sg = det > 0 ? 1 : -1;
            for (int e = 0; e < 3; e++)
            {
                V2 p = tc[e], q = tc[(e + 1) % 3]; double fa = sg * V2.Cross(q - p, a - p), fb = sg * V2.Cross(q - p, b - p); // >= 0 inside
                if (fa < 0 && fb < 0) return false; if (fa >= 0 && fb >= 0) continue;
                double t = fa / (fa - fb); if (fa < 0) t0 = Math.Max(t0, t); else t1 = Math.Min(t1, t);
            }
            return t1 > t0 + 1e-12;
        }
        static V2 Back(V2[] tc, V2[] xs, V2 p, double det)
        {
            double b1 = V2.Cross(p - tc[0], tc[2] - tc[0]) / det, b2 = V2.Cross(tc[1] - tc[0], p - tc[0]) / det;
            return xs[0] + (xs[1] - xs[0]) * b1 + (xs[2] - xs[0]) * b2;
        }

        /// <summary>Joins segments whose ends are within tol into polylines.</summary>
        static List<PolyCurve2> Join(List<V2[]> segs, double tol)
        {
            var pts = new List<V2>(); var grid = new Dictionary<long, List<int>>(); Func<V2, int> id = p =>
            {
                int gx = (int)Math.Floor(p.X / tol), gy = (int)Math.Floor(p.Y / tol);
                for (int dx = -1; dx <= 1; dx++) for (int dy = -1; dy <= 1; dy++) { List<int> l; if (grid.TryGetValue(((long)(gx + dx) << 32) ^ (uint)(gy + dy), out l)) foreach (var k in l) if ((pts[k] - p).Length < tol) return k; }
                pts.Add(p); long key = ((long)gx << 32) ^ (uint)gy; List<int> L; if (!grid.TryGetValue(key, out L)) grid[key] = L = new List<int>(); L.Add(pts.Count - 1); return pts.Count - 1;
            };
            var adj = new Dictionary<int, List<int>>(); var seen = new HashSet<long>();
            foreach (var s in segs)
            {
                int a = id(s[0]), b = id(s[1]); if (a == b) continue; long key = ((long)Math.Min(a, b) << 32) | (uint)Math.Max(a, b); if (!seen.Add(key)) continue;
                List<int> l; if (!adj.TryGetValue(a, out l)) adj[a] = l = new List<int>(); l.Add(b); if (!adj.TryGetValue(b, out l)) adj[b] = l = new List<int>(); l.Add(a);
            }
            var used = new HashSet<long>(); var res = new List<PolyCurve2>();
            Func<int, int, long> ek = (a, b) => ((long)Math.Min(a, b) << 32) | (uint)Math.Max(a, b);
            foreach (var pass in new[] { 1, 2 })
                foreach (var s in adj.Keys.ToList())
                {
                    if (pass == 1 && adj[s].Count == 2) continue;
                    foreach (var first in adj[s])
                    {
                        if (used.Contains(ek(s, first))) continue; var c = new PolyCurve2(); c.P.Add(pts[s]); int prev = s, cur = first; used.Add(ek(s, first));
                        for (; ; )
                        {
                            c.P.Add(pts[cur]); if (adj[cur].Count != 2) break; int nx = adj[cur][0] == prev ? adj[cur][1] : adj[cur][0]; if (used.Contains(ek(cur, nx))) { if (nx == s) { c.Closed = true; c.P.RemoveAt(c.P.Count - 1); } break; }
                            used.Add(ek(cur, nx)); prev = cur; cur = nx;
                        }
                        res.Add(c);
                    }
                }
            return res;
        }
    }
}
