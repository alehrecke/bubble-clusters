using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;

// Flattening for two-sheet (surface-based) inflatables.
// After Panetta, Isvoranu, Chen, Siefert, Roman, Pauly, "Computational Inverse Design of Surface-based Inflatables",
// ACM TOG 40(4), 2021, section 5: find a flat layout whose map from the target stretches by 1 along the tubes and by
// s0 in [sMin, sMax] across them, with smooth directions and tubes that avoid strongly curved directions.
// Written from the paper; the solver differs (L-BFGS with a Laplacian preconditioner and several starting directions).
namespace Pneuhaus.Inflatables
{
    /// <summary>What the welds and tubes can do. All lengths in model units.</summary>
    public class TubeSpec
    {
        public double Spacing = 4, WeldWidth = 0.5, MaxWeldRatio = 0.5;
        /// <summary>true: weld width stays constant, spacing varies. false: spacing constant, weld width varies (the 2021 paper).</summary>
        public bool ConstantWeld = false;
        /// <summary>Width of a flat tube after inflation / before. 2/pi = full circle; raise it if a sample shrinks less.</summary>
        public double TubeRatio = 2 / Math.PI;
        /// <summary>Optional: a repeating weld pattern (Ren et al. 2024) instead of straight tubes. Then the flat sheet may stretch both ways, within what the family can do.</summary>
        public TileSet Tiles;

        /// <summary>Inflated width / flat width, for a weld taking up fraction r of the spacing.</summary>
        public double Ratio(double r) { return TubeRatio * (1 - r) + r; }
        public double MaxFraction { get { return Math.Max(MaxWeldRatio, WeldWidth / Spacing + 0.02); } }
        public double MinRatio { get { return Ratio(WeldWidth / Spacing); } }        // most shrinkage
        public double MaxRatio { get { return Ratio(MaxFraction); } }                // least shrinkage
        public double StretchMin { get { return 1 / MaxRatio; } }
        public double StretchMax { get { return 1 / MinRatio; } }
        /// <summary>Weld fraction needed for a stretch factor (flat / inflated).</summary>
        public double WeldFraction(double stretch)
        {
            double r = (1 / stretch - TubeRatio) / (1 - TubeRatio);
            return Math.Max(WeldWidth / Spacing, Math.Min(MaxFraction, r));
        }
        public void Check()
        {
            if (!(Spacing > 0) || !(WeldWidth > 0)) throw new UserError("Spacing and WeldWidth must be above 0.");
            if (WeldWidth > 0.6 * Spacing) throw new UserError("WeldWidth is more than 60% of Spacing: almost nothing is left to inflate.");
            if (!(TubeRatio > 0.5 && TubeRatio < 0.98)) throw new UserError("TubeRatio must be between 0.5 and 0.98 (0.637 = a full circle).");
            if (!(MaxWeldRatio > 0 && MaxWeldRatio < 0.95)) throw new UserError("MaxWeldRatio must be between 0 and 0.95.");
        }
    }

    public class FlattenSettings
    {
        public double EdgeLength = 0;         // 0 = automatic
        public double Smooth = 1, AvoidBending = 1, GuideWeight = 1;
        public int Iterations = 600;
        /// <summary>Optional wanted tube direction at a point on the target (zero = no preference).</summary>
        public Func<Vec3, Vec3> Guide;
        public Action<string> Progress;
        public CancellationToken Cancel = CancellationToken.None;
    }

    public class FlatResult
    {
        public TriMesh Target; public List<V2> UV = new List<V2>(); public List<List<int>> Loops;
        public double[] Stretch, Along;     // per face: s0 (across the tubes), s1 (along them)
        public V2[] Across;                 // per face: unit direction across the tubes, in the sheet
        public Vec3[] TubeDir;              // per face: unit tube direction on the target
        public double[] Misfit;             // per face: how far outside what the tubes can do (0.05 = 5% strain)
        public TubeSpec Spec; public double EdgeLength, Energy; public int Flipped, DroppedPieces; public bool Overlaps;
        public double ReachableArea;        // fraction of area with Misfit < 5%
        public double P95Misfit; public string StartUsed = "";
        /// <summary>The shape really wanted, vertex for vertex, when Target has been overshot by Refiner. Otherwise the same as Target.</summary>
        public TriMesh Goal;
        /// <summary>Per face: tile parameters (only with a tile pattern).</summary>
        public double[][] Params;
    }

    public class Flattener
    {
        // ---- per-face data of the mesh being flattened
        class Faces
        {
            public int N; public double[] A; public double[,] Gx, Gy; public Vec3[] E1, E2; public double Total;
            public Faces(TriMesh m)
            {
                N = m.F.Count; A = new double[N]; Gx = new double[N, 3]; Gy = new double[N, 3]; E1 = new Vec3[N]; E2 = new Vec3[N];
                for (int t = 0; t < N; t++)
                {
                    var f = m.F[t]; var a = m.V[f[1]] - m.V[f[0]]; var b = m.V[f[2]] - m.V[f[0]]; var n = Vec3.Cross(a, b);
                    E1[t] = a.Normalized(); E2[t] = Vec3.Cross(n.Normalized(), E1[t]);
                    // slivers get a little height so their gradients stay finite
                    double x1 = Math.Max(a.Length, 1e-300), x2 = Vec3.Dot(b, E1[t]), y2 = Math.Max(Vec3.Dot(b, E2[t]), 1e-4 * x1);
                    A[t] = x1 * y2 / 2; Total += A[t];
                    Gx[t, 1] = 1 / x1; Gy[t, 1] = -x2 / (x1 * y2); Gx[t, 2] = 0; Gy[t, 2] = 1 / y2;
                    Gx[t, 0] = -Gx[t, 1]; Gy[t, 0] = -Gy[t, 1] - Gy[t, 2];
                }
            }
        }

        public struct Svd { public double S0, S1; public V2 U0, U1, V0, V1; }
        /// <summary>J = S0 U0 V0' + S1 U1 V1' for J = [a b; c d]; both frames are rotations, so S1 is negative when J flips.</summary>
        public static Svd Decompose(double a, double b, double c, double d)
        {
            double E = (a + d) / 2, F = (a - d) / 2, G = (c + b) / 2, H = (c - b) / 2;
            double Q = Math.Sqrt(E * E + H * H), R = Math.Sqrt(F * F + G * G), a1 = Math.Atan2(G, F), a2 = Math.Atan2(H, E);
            double th = (a2 - a1) / 2, ph = (a2 + a1) / 2, ct = Math.Cos(th), st = Math.Sin(th), cp = Math.Cos(ph), sp = Math.Sin(ph);
            return new Svd { S0 = Q + R, S1 = Q - R, U0 = new V2(cp, sp), U1 = new V2(-sp, cp), V0 = new V2(ct, -st), V1 = new V2(st, ct) };
        }

        static SymMatrix Laplacian(TriMesh m, Faces g, double shift)
        {
            var L = new SymMatrix(m.V.Count);
            for (int t = 0; t < g.N; t++)
            {
                var f = m.F[t]; double w = g.A[t] / g.Total;
                for (int i = 0; i < 3; i++) for (int j = 0; j <= i; j++) L.Add(f[i], f[j], w * (g.Gx[t, i] * g.Gx[t, j] + g.Gy[t, i] * g.Gy[t, j]));
            }
            for (int i = 0; i < L.N; i++) L.Diag[i] += shift;
            return L;
        }
        static double Coord(TriMesh m, int i, int a) { return a == 0 ? m.V[i].X : a == 1 ? m.V[i].Y : m.V[i].Z; }

        static List<int> OuterLoop(TriMesh m, List<List<int>> loops)
        {
            return loops.OrderByDescending(l => Enumerable.Range(0, l.Count).Sum(i => (m.V[l[i]] - m.V[l[(i + 1) % l.Count]]).Length)).First();
        }

        /// <summary>Plain low-distortion flattening: Tutte embedding, then as-rigid-as-possible.</summary>
        static double[] Arap(TriMesh m, Faces g, int iters)
        {
            int n = m.V.Count; var loops = m.Boundary();
            if (loops.Count == 0) throw new UserError("The surface is closed, so it can't lie flat. Draw at least one cut line on it and wire it into Cuts.");
            int chi = n - m.EdgeCount() + m.F.Count;
            if (chi != 2 - loops.Count) throw new UserError("The surface has a handle (like a torus). Add cut lines until it can open out flat.");
            var outer = OuterLoop(m, loops);
            var T = new SymMatrix(n + loops.Count); var pinned = new HashSet<int>(outer);
            var bx = new double[T.N]; var by = new double[T.N]; var cx = new Vec3[T.N];
            for (int i = 0; i < n; i++) cx[i] = m.V[i];
            double len = 0, acc = 0; for (int i = 0; i < outer.Count; i++) len += (m.V[outer[i]] - m.V[outer[(i + 1) % outer.Count]]).Length;
            double R = Math.Sqrt(g.Total / Math.PI);
            foreach (var v in outer) T.Diag[v] = 1;
            var px = new double[n]; var py = new double[n];
            for (int i = 0; i < outer.Count; i++)
            {
                double a = 2 * Math.PI * acc / len; px[outer[i]] = bx[outer[i]] = R * Math.Cos(a); py[outer[i]] = by[outer[i]] = R * Math.Sin(a);
                acc += (m.V[outer[i]] - m.V[outer[(i + 1) % outer.Count]]).Length;
            }
            Action<int, int> link = (a, b) =>
            {
                bool pa = pinned.Contains(a), pb = pinned.Contains(b); if (pa && pb) return;
                if (pa) { T.Diag[b] += 1; bx[b] += px[a]; by[b] += py[a]; } else if (pb) { T.Diag[a] += 1; bx[a] += px[b]; by[a] += py[b]; } else T.AddSpring(a, b, 1);
            };
            var seen = new HashSet<long>();
            foreach (var f in m.F) for (int k = 0; k < 3; k++) if (seen.Add(TriMesh.Key(f[k], f[(k + 1) % 3]))) link(f[k], f[(k + 1) % 3]);
            int h = n;
            foreach (var l in loops)
            {
                if (l == outer) { T.Diag[h++] = 1; continue; }
                var c = Vec3.Zero; foreach (var v in l) { link(v, h); c += m.V[v]; }  // a hole is bridged by one extra point
                cx[h++] = c / l.Count;
            }
            var ch = new SparseChol(T, (i, a) => a == 0 ? cx[i].X : a == 1 ? cx[i].Y : cx[i].Z, 3);
            var X = new double[T.N]; var Y = new double[T.N]; ch.Solve(bx, X); ch.Solve(by, Y);
            var L = Laplacian(m, g, 1e-9 / g.Total); var lu = new SparseChol(L, (i, a) => Coord(m, i, a), 3);
            for (int it = 0; it < iters; it++)
            {
                var rx = new double[n]; var ry = new double[n];
                for (int t = 0; t < g.N; t++)
                {
                    var f = m.F[t]; double a = 0, b = 0, c = 0, d = 0;
                    for (int k = 0; k < 3; k++) { a += X[f[k]] * g.Gx[t, k]; b += X[f[k]] * g.Gy[t, k]; c += Y[f[k]] * g.Gx[t, k]; d += Y[f[k]] * g.Gy[t, k]; }
                    double co = a + d, si = c - b, l = Math.Sqrt(co * co + si * si); if (l < 1e-300) { co = 1; si = 0; } else { co /= l; si /= l; }
                    double w = g.A[t] / g.Total;
                    for (int k = 0; k < 3; k++) { rx[f[k]] += w * (co * g.Gx[t, k] - si * g.Gy[t, k]); ry[f[k]] += w * (si * g.Gx[t, k] + co * g.Gy[t, k]); }
                }
                var nx = new double[n]; var ny = new double[n]; lu.Solve(rx, nx); lu.Solve(ry, ny); X = nx; Y = ny;
            }
            var uv = new double[2 * n]; for (int i = 0; i < n; i++) { uv[2 * i] = X[i]; uv[2 * i + 1] = Y[i]; }
            return uv;
        }

        /// <summary>Even triangles of the wanted size: points spread in the plain flattening, carried back to the surface.</summary>
        static TriMesh Remesh(TriMesh m, double[] uv, double h)
        {
            var P = new List<V2>(); for (int i = 0; i < m.V.Count; i++) P.Add(new V2(uv[2 * i], uv[2 * i + 1]));
            var pts = new List<V2>(); var pos = new List<Vec3>(); var polys = new List<List<V2>>();
            foreach (var loop in m.Boundary())
            {
                int n = loop.Count; var corner = new List<int>();
                for (int i = 0; i < n; i++)
                {
                    var a = P[loop[(i + n - 1) % n]]; var b = P[loop[i]]; var c = P[loop[(i + 1) % n]];
                    if (Math.Abs(Math.Atan2(V2.Cross(b - a, c - b), V2.Dot(b - a, c - b))) > 35 * Math.PI / 180) corner.Add(i);
                }
                if (corner.Count == 0) corner.Add(0);
                var poly = new List<V2>();
                for (int q = 0; q < corner.Count; q++)
                {
                    int i0 = corner[q], i1 = corner[(q + 1) % corner.Count]; if (i1 <= i0) i1 += n;
                    double L = 0; for (int i = i0; i < i1; i++) L += (m.V[loop[i % n]] - m.V[loop[(i + 1) % n]]).Length;
                    int k = Math.Max(corner.Count < 3 ? 4 : 1, (int)Math.Round(L / h)); double s = 0; int e = i0;
                    for (int j = 0; j < k; j++)
                    {
                        double want = L * j / k; double el;
                        while ((el = (m.V[loop[e % n]] - m.V[loop[(e + 1) % n]]).Length) + s < want - 1e-12 * L && e < i1 - 1) { s += el; e++; }
                        double t = el > 0 ? Math.Min(1, (want - s) / el) : 0; int a = loop[e % n], b = loop[(e + 1) % n];
                        var u = P[a] * (1 - t) + P[b] * t; pts.Add(u); poly.Add(u); pos.Add(Vec3.Lerp(m.V[a], m.V[b], t));
                    }
                }
                polys.Add(poly);
            }
            var near = new PointGrid(h); foreach (var p in pts) near.Add(p);
            var loc = new FlatLocator(P, m.F); var w = new double[3]; var rnd = new Random(1);
            double x0 = P.Min(p => p.X), x1 = P.Max(p => p.X), y0 = P.Min(p => p.Y), y1 = P.Max(p => p.Y); int row = 0;
            for (double y = y0; y <= y1; y += h * 0.866, row++)
                for (double x = x0 + (row & 1) * h / 2; x <= x1; x += h)
                {
                    var p = new V2(x + (rnd.NextDouble() - .5) * 1e-3 * h, y + (rnd.NextDouble() - .5) * 1e-3 * h);
                    if (near.Any(p, 0.65 * h)) continue; int t = loc.Find(p, w); if (t < 0 || !Inside(polys, p)) continue;
                    var f = m.F[t]; pts.Add(p); pos.Add(m.V[f[0]] * w[0] + m.V[f[1]] * w[1] + m.V[f[2]] * w[2]);
                }
            var r = new TriMesh { V = pos };
            foreach (var f in Delaunay.Triangulate(pts))
            {
                var c = (pts[f[0]] + pts[f[1]] + pts[f[2]]) * (1 / 3.0); double ar = V2.Cross(pts[f[1]] - pts[f[0]], pts[f[2]] - pts[f[0]]);
                if (ar > 2e-3 * h * h && Inside(polys, c)) r.F.Add(f);
            }
            return r.Compacted();
        }

        public static bool Inside(List<List<V2>> polys, V2 p)
        {
            bool c = false;
            foreach (var q in polys) for (int i = 0, j = q.Count - 1; i < q.Count; j = i++)
                    if ((q[i].Y > p.Y) != (q[j].Y > p.Y) && p.X < (q[j].X - q[i].X) * (p.Y - q[i].Y) / (q[j].Y - q[i].Y) + q[i].X) c = !c;
            return c;
        }

        // ---- the energy
        class Problem
        {
            public TileSet Tiles; public TriMesh M; public Faces G; public double Lo, Hi, Wphi, Wsig, Wk, Wg; public double[] Sxx, Sxy, Syy; public V2[] Guide; public int[] Ei, Ej; public double[] El;
            public double Eval(double[] x, double[] grad)
            {
                int n = G.N; var sv = new Svd[n]; var ds0 = new double[n]; var ds1 = new double[n]; var dphi = new double[n]; double E = 0; Array.Clear(grad, 0, grad.Length);
                for (int t = 0; t < n; t++)
                {
                    var f = M.F[t]; double a = 0, b = 0, c = 0, d = 0;
                    for (int k = 0; k < 3; k++) { int v = 2 * f[k]; a += x[v] * G.Gx[t, k]; b += x[v] * G.Gy[t, k]; c += x[v + 1] * G.Gx[t, k]; d += x[v + 1] * G.Gy[t, k]; }
                    sv[t] = Decompose(a, b, c, d);
                }
                for (int e = 0; e < Ei.Length; e++)
                {
                    int i = Ei[e], j = Ej[e]; double s = V2.Cross(sv[i].U0, sv[j].U0), c = V2.Dot(sv[i].U0, sv[j].U0), w = Wphi * El[e]; // s = sin(phi_j - phi_i)
                    E += 0.5 * w * s * s; dphi[j] += w * s * c; dphi[i] -= w * s * c;
                    double q = sv[i].S0 - sv[j].S0; w = Wsig * El[e]; E += 0.5 * w * q * q; ds0[i] += w * q; ds0[j] -= w * q;
                    if (Tiles != null) { q = sv[i].S1 - sv[j].S1; E += 0.5 * w * q * q; ds1[i] += w * q; ds1[j] -= w * q; }
                }
                for (int t = 0; t < n; t++)
                {
                    var s = sv[t]; double A = G.A[t] / G.Total, r0, r1;
                    if (Tiles != null) { double[] pp; var qq = Tiles.Project(s.S0, s.S1, out pp); r0 = s.S0 - qq.X; r1 = s.S1 - qq.Y; } // nearest stretch pair the pattern can make
                    else { r0 = s.S0 < Lo ? s.S0 - Lo : s.S0 > Hi ? s.S0 - Hi : 0; r1 = s.S1 - 1; }
                    E += 0.5 * A * (r0 * r0 + r1 * r1); double g0 = ds0[t] + A * r0, g1 = ds1[t] + A * r1, gp = dphi[t], ge = 0;
                    double q = Sxx[t] * s.V1.X * s.V1.X + 2 * Sxy[t] * s.V1.X * s.V1.Y + Syy[t] * s.V1.Y * s.V1.Y;  // curvature along the tube
                    double o = Sxx[t] * s.V1.X * s.V0.X + Sxy[t] * (s.V1.X * s.V0.Y + s.V1.Y * s.V0.X) + Syy[t] * s.V1.Y * s.V0.Y;
                    if (Tiles != null && Tiles.HasStiffness)
                    {
                        // the pattern's own stiffness along its lines (kx) and across them (ky), where this triangle's stretch puts it
                        double ky2 = Sxx[t] * s.V0.X * s.V0.X + 2 * Sxy[t] * s.V0.X * s.V0.Y + Syy[t] * s.V0.Y * s.V0.Y; double kx, ky, kx0, kx1, ky0, ky1;
                        Tiles.Project(s.S0, s.S1, out kx, out ky, out kx0, out kx1, out ky0, out ky1);
                        E += 0.25 * Wk * A * (kx * q * q + ky * ky2 * ky2); ge -= Wk * A * o * (kx * q - ky * ky2);
                        g0 += 0.25 * Wk * A * (kx0 * q * q + ky0 * ky2 * ky2); g1 += 0.25 * Wk * A * (kx1 * q * q + ky1 * ky2 * ky2);
                    }
                    else { E += 0.25 * Wk * A * q * q; ge -= Wk * A * q * o; }
                    if (Guide != null) { double p0 = V2.Dot(s.V0, Guide[t]), p1 = V2.Dot(s.V1, Guide[t]); E += 0.5 * Wg * A * p0 * p0; ge += Wg * A * p0 * p1; }
                    double D = Math.Max(s.S0 * s.S0 - s.S1 * s.S1, 0.02);
                    double m10 = (gp * s.S0 + ge * s.S1) / D, m01 = (gp * s.S1 + ge * s.S0) / D;
                    var rx = s.V0 * (g0 * s.U0.X + m10 * s.U1.X) + s.V1 * (g1 * s.U1.X + m01 * s.U0.X);
                    var ry = s.V0 * (g0 * s.U0.Y + m10 * s.U1.Y) + s.V1 * (g1 * s.U1.Y + m01 * s.U0.Y);
                    var f = M.F[t];
                    for (int k = 0; k < 3; k++) { int v = 2 * f[k]; grad[v] += rx.X * G.Gx[t, k] + rx.Y * G.Gy[t, k]; grad[v + 1] += ry.X * G.Gx[t, k] + ry.Y * G.Gy[t, k]; }
                }
                return E;
            }
        }

        static Problem Setup(TriMesh m, Faces g, TubeSpec spec, FlattenSettings set)
        {
            var P = new Problem { Tiles = spec.Tiles, M = m, G = g, Lo = spec.Tiles != null ? spec.Tiles.Lo0 : spec.StretchMin, Hi = spec.Tiles != null ? spec.Tiles.Hi0 : spec.StretchMax, Wphi = 4e-4 * set.Smooth, Wsig = 4e-3 * set.Smooth, Wk = 2e-3 * set.AvoidBending, Wg = 0.05 * set.GuideWeight };
            ShapeOperators(m, g, Math.Sqrt(g.Total), P);
            DualEdges(m, g, P);
            if (set.Guide != null)
            {
                P.Guide = new V2[g.N];
                for (int t = 0; t < g.N; t++) { var f = m.F[t]; var d = set.Guide((m.V[f[0]] + m.V[f[1]] + m.V[f[2]]) / 3); P.Guide[t] = new V2(Vec3.Dot(d, g.E1[t]), Vec3.Dot(d, g.E2[t])).Unit(); }
            }
            return P;
        }

        /// <summary>Largest relative difference between the energy's gradient and finite differences (for the checks).</summary>
        public static double GradientError(TriMesh m, TubeSpec spec)
        {
            spec.Check();
            var g = new Faces(m); var P = Setup(m, g, spec, new FlattenSettings { Guide = p => new Vec3(1, 0.3, 0), Smooth = 50, AvoidBending = 50 });
            var x = Arap(m, g, 10); var r = new Random(2); double h = Math.Sqrt(g.Total / g.N); for (int i = 0; i < x.Length; i += 2) { x[i] = x[i] * 1.5 + .04 * h * r.NextDouble(); x[i + 1] += .04 * h * r.NextDouble(); }
            var gr = new double[x.Length]; var tmp = new double[x.Length]; P.Eval(x, gr); double worst = 0, scale = gr.Max(v => Math.Abs(v));
            for (int k = 0; k < 60; k++) { int i = r.Next(x.Length); double e = 1e-5 * h, o = x[i]; x[i] = o + e; double a = P.Eval(x, tmp); x[i] = o - e; double b = P.Eval(x, tmp); x[i] = o; worst = Math.Max(worst, Math.Abs((a - b) / (2 * e) - gr[i]) / scale); }
            return worst;
        }

        public static FlatResult Run(TriMesh input, IList<IList<Vec3>> cuts, TubeSpec spec, FlattenSettings set)
        {
            spec.Check(); Action<string> say = set.Progress ?? (s => { });
            if (input.F.Count == 0) throw new UserError("The input has no faces.");
            int dropped; var m = input.Cleaned(1e-6 * input.Diagonal(), out dropped);
            if (cuts != null) foreach (var c in cuts) if (c.Count > 1) m.Cut(c);
            say("flattening"); var g0 = new Faces(m); var uv = Arap(m, g0, 40);
            double h = set.EdgeLength > 0 ? set.EdgeLength : Math.Sqrt(g0.Total / 900);
            if (g0.Total / (h * h) > 40000) throw new UserError("EdgeLength is too small for this surface (over 80,000 faces).");
            m = Remesh(m, uv, h); set.Cancel.ThrowIfCancellationRequested();
            if (m.F.Count < 8) throw new UserError("EdgeLength is too large for this surface.");
            var g = new Faces(m); uv = Arap(m, g, 60); int n = m.V.Count; double size = Math.Sqrt(g.Total);
            var P = Setup(m, g, spec, set);
            var lap = new SparseChol(Laplacian(m, g, 1e-7 / g.Total), (i, a) => Coord(m, i, a), 3); var pre = Precondition(lap, n);
            // starts: the sheet stretched uniformly in one of six directions, plus a free local/global fit
            int K = 7; var runs = new Lbfgs[K]; double mid = 0.5 * (P.Lo + P.Hi); int done = 0;
            Parallel.For(0, K, k =>
            {
                var x = (double[])uv.Clone();
                if (k < 6)
                {
                    double c = Math.Cos(k * Math.PI / 6), s = Math.Sin(k * Math.PI / 6);
                    for (int i = 0; i < n; i++) { double q = (mid - 1) * (x[2 * i] * c + x[2 * i + 1] * s); x[2 * i] += q * c; x[2 * i + 1] += q * s; }
                }
                else
                {
                    for (int it = 0; it < 60; it++)
                    {
                        var rx = new double[n]; var ry = new double[n];
                        for (int t = 0; t < g.N; t++)
                        {
                            var f = m.F[t]; double a = 0, b = 0, c = 0, d = 0;
                            for (int j = 0; j < 3; j++) { int v = 2 * f[j]; a += x[v] * g.Gx[t, j]; b += x[v] * g.Gy[t, j]; c += x[v + 1] * g.Gx[t, j]; d += x[v + 1] * g.Gy[t, j]; }
                            var q = Decompose(a, b, c, d); double s0 = Math.Max(P.Lo, Math.Min(P.Hi, q.S0)), s1 = 1, w = g.A[t] / g.Total;
                            if (P.Tiles != null) { double[] pp; var qq = P.Tiles.Project(q.S0, q.S1, out pp); s0 = qq.X; s1 = qq.Y; }
                            var jx = q.V0 * (s0 * q.U0.X) + q.V1 * (s1 * q.U1.X); var jy = q.V0 * (s0 * q.U0.Y) + q.V1 * (s1 * q.U1.Y);
                            for (int j = 0; j < 3; j++) { rx[f[j]] += w * (jx.X * g.Gx[t, j] + jx.Y * g.Gy[t, j]); ry[f[j]] += w * (jy.X * g.Gx[t, j] + jy.Y * g.Gy[t, j]); }
                        }
                        lap.Solve(rx, rx); lap.Solve(ry, ry); for (int i = 0; i < n; i++) { x[2 * i] = rx[i]; x[2 * i + 1] = ry[i]; }
                    }
                }
                var o = new Lbfgs(x, P.Eval, pre) { MaxMove = 0.1 * size };
                for (int it = 0; it < 120 && !o.Stalled; it++) { if (set.Cancel.IsCancellationRequested) return; o.Step(); }
                runs[k] = o; say("trying tube directions " + Interlocked.Increment(ref done) + "/" + K);
            });
            set.Cancel.ThrowIfCancellationRequested();
            var top = Enumerable.Range(0, K).OrderBy(k => runs[k].E).Take(3).ToArray(); done = 0;
            Parallel.ForEach(top, k =>
            {
                var o = runs[k]; double last = o.E;
                for (int it = 0; it < set.Iterations && !o.Stalled; it++)
                {
                    if (set.Cancel.IsCancellationRequested) return;
                    o.Step(); if (it % 40 == 39) { if (last - o.E < 1e-5 * o.E) break; last = o.E; }
                }
                say("refining " + Interlocked.Increment(ref done) + "/" + top.Length);
            });
            set.Cancel.ThrowIfCancellationRequested();
            int bk = top.OrderBy(k => runs[k].E).First();
            var res = Package(m, g, runs[bk], spec, h, bk); res.DroppedPieces = dropped; return res;
        }

        static Action<double[], double[]> Precondition(SparseChol lap, int n)
        {
            return (r, z) =>
            {
                var a = new double[n]; var b = new double[n]; for (int i = 0; i < n; i++) { a[i] = r[2 * i]; b[i] = r[2 * i + 1]; }
                lap.Solve(a, a); lap.Solve(b, b); for (int i = 0; i < n; i++) { z[2 * i] = a[i]; z[2 * i + 1] = b[i]; }
            };
        }

        /// <summary>Flattens a slightly changed target starting from an earlier result: same triangles, same tube layout, adjusted.</summary>
        public static FlatResult Again(FlatResult prev, List<Vec3> target, FlattenSettings set)
        {
            var m = new TriMesh { V = target, F = prev.Target.F }; var g = new Faces(m); int n = m.V.Count; var P = Setup(m, g, prev.Spec, set); var lap = new SparseChol(Laplacian(m, g, 1e-7 / g.Total), (i, a) => Coord(m, i, a), 3);
            var x = new double[2 * n]; for (int i = 0; i < n; i++) { x[2 * i] = prev.UV[i].X; x[2 * i + 1] = prev.UV[i].Y; }
            var o = new Lbfgs(x, P.Eval, Precondition(lap, n)) { MaxMove = 0.1 * Math.Sqrt(g.Total) }; double last = o.E;
            for (int it = 0; it < set.Iterations && !o.Stalled; it++) { set.Cancel.ThrowIfCancellationRequested(); o.Step(); if (it % 40 == 39) { if (last - o.E < 1e-5 * o.E) break; last = o.E; } }
            var r = Package(m, g, o, prev.Spec, prev.EdgeLength, 0); r.StartUsed = prev.StartUsed; r.Goal = prev.Goal; r.DroppedPieces = prev.DroppedPieces; return r;
        }

        static void ShapeOperators(TriMesh m, Faces g, double size, Problem P)
        {
            var nv = m.VertexNormals(); P.Sxx = new double[g.N]; P.Sxy = new double[g.N]; P.Syy = new double[g.N];
            for (int t = 0; t < g.N; t++)
            {
                // II(e) = dn . e along each of the three edges gives (xx, xy, yy)
                var f = m.F[t]; var M = new double[3, 4]; bool ok = true;
                for (int k = 0; k < 3; k++)
                {
                    int i = f[k], j = f[(k + 1) % 3]; var e = m.V[j] - m.V[i]; double l = e.Length, x = Vec3.Dot(e, g.E1[t]) / l, y = Vec3.Dot(e, g.E2[t]) / l, r = Vec3.Dot(nv[j] - nv[i], e) / (l * l);
                    M[k, 0] = x * x; M[k, 1] = 2 * x * y; M[k, 2] = y * y; M[k, 3] = r;
                }
                for (int c = 0; c < 3 && ok; c++)
                {
                    int p = c; for (int r = c + 1; r < 3; r++) if (Math.Abs(M[r, c]) > Math.Abs(M[p, c])) p = r;
                    for (int q = 0; q < 4; q++) { double s = M[c, q]; M[c, q] = M[p, q]; M[p, q] = s; }
                    if (Math.Abs(M[c, c]) < 1e-6) { ok = false; break; }
                    for (int r = 0; r < 3; r++) if (r != c) { double k = M[r, c] / M[c, c]; for (int q = c; q < 4; q++) M[r, q] -= k * M[c, q]; }
                }
                if (ok) { P.Sxx[t] = size * M[0, 3] / M[0, 0]; P.Sxy[t] = size * M[1, 3] / M[1, 1]; P.Syy[t] = size * M[2, 3] / M[2, 2]; }
            }
        }

        static void DualEdges(TriMesh m, Faces g, Problem P)
        {
            var d = new Dictionary<long, int>(); var ei = new List<int>(); var ej = new List<int>(); var el = new List<double>();
            for (int t = 0; t < g.N; t++) for (int k = 0; k < 3; k++)
                {
                    long key = TriMesh.Key(m.F[t][k], m.F[t][(k + 1) % 3]); int u;
                    if (!d.TryGetValue(key, out u)) { d[key] = t; continue; }
                    var a = m.V[m.F[t][k]]; var b = m.V[m.F[t][(k + 1) % 3]]; double L = (a - b).Length;
                    ei.Add(u); ej.Add(t); el.Add(Math.Min(10, L * L / (2.0 / 3 * (g.A[t] + g.A[u])))); // |edge| / distance between face centres
                }
            P.Ei = ei.ToArray(); P.Ej = ej.ToArray(); P.El = el.ToArray();
        }

        static FlatResult Package(TriMesh m, Faces g, Lbfgs o, TubeSpec spec, double h, int start)
        {
            var uv = o.X; int n = m.V.Count; var pts = new List<V2>(); for (int i = 0; i < n; i++) pts.Add(new V2(uv[2 * i], uv[2 * i + 1]));
            // turn so the bounding box is smallest, long side along X, corner at the origin
            var loops = m.Boundary(); var rim = OuterLoop(m, loops).Select(i => pts[i]).ToList(); double best = double.MaxValue, rot = 0;
            for (int k = 0; k < 180; k++)
            {
                double a = k * Math.PI / 180, c = Math.Cos(a), s = Math.Sin(a); double w = rim.Max(p => c * p.X - s * p.Y) - rim.Min(p => c * p.X - s * p.Y), q = rim.Max(p => s * p.X + c * p.Y) - rim.Min(p => s * p.X + c * p.Y);
                if (w >= q * 0.999 && w * q < best * 0.999) { best = w * q; rot = a; }
            }
            { double c = Math.Cos(rot), s = Math.Sin(rot); for (int i = 0; i < n; i++) pts[i] = new V2(c * pts[i].X - s * pts[i].Y, s * pts[i].X + c * pts[i].Y); }
            var lo = new V2(pts.Min(p => p.X), pts.Min(p => p.Y)); for (int i = 0; i < n; i++) pts[i] = pts[i] - lo;
            var r = new FlatResult { Target = m, UV = pts, Loops = loops, Spec = spec, EdgeLength = h, Energy = o.E, Stretch = new double[g.N], Along = new double[g.N], Across = new V2[g.N], TubeDir = new Vec3[g.N], Misfit = new double[g.N], Params = spec.Tiles != null ? new double[g.N][] : null, StartUsed = start < 6 ? (start * 30) + " deg" : "free" };
            double reach = 0;
            for (int t = 0; t < g.N; t++)
            {
                var f = m.F[t]; double a = 0, b = 0, c = 0, d = 0;
                for (int k = 0; k < 3; k++) { var p = pts[f[k]]; a += p.X * g.Gx[t, k]; b += p.X * g.Gy[t, k]; c += p.Y * g.Gx[t, k]; d += p.Y * g.Gy[t, k]; }
                var q = Decompose(a, b, c, d); if (q.S1 <= 0) r.Flipped++;
                r.Stretch[t] = q.S0; r.Along[t] = q.S1; r.Across[t] = q.U0; r.TubeDir[t] = g.E1[t] * q.V1.X + g.E2[t] * q.V1.Y;
                if (spec.Tiles != null) { double[] pp; var qq = spec.Tiles.Project(q.S0, q.S1, out pp); r.Params[t] = pp; r.Misfit[t] = Math.Max(Math.Abs(q.S0 / qq.X - 1), Math.Abs(q.S1 / qq.Y - 1)); }
                else { double over = Math.Max(0, Math.Max(q.S0 / spec.StretchMax - 1, 1 - q.S0 / spec.StretchMin)); r.Misfit[t] = Math.Max(over, Math.Abs(q.S1 - 1)); }
                if (r.Misfit[t] < 0.05) reach += g.A[t];
            }
            r.Goal = m; r.ReachableArea = reach / g.Total; double acc = 0;
            foreach (var t in Enumerable.Range(0, g.N).OrderBy(t => r.Misfit[t])) { acc += g.A[t]; r.P95Misfit = r.Misfit[t]; if (acc > 0.95 * g.Total) break; }
            r.Overlaps = SelfCross(loops.Select(l => l.Select(i => pts[i]).ToList()).ToList());
            return r;
        }

        static bool SelfCross(List<List<V2>> loops)
        {
            var seg = new List<V2[]>(); foreach (var l in loops) for (int i = 0; i < l.Count; i++) seg.Add(new[] { l[i], l[(i + 1) % l.Count] });
            for (int i = 0; i < seg.Count; i++) for (int j = i + 1; j < seg.Count; j++)
                {
                    var a = seg[i][0]; var b = seg[i][1]; var c = seg[j][0]; var d = seg[j][1];
                    if (V2.Cross(b - a, c - a) * V2.Cross(b - a, d - a) < 0 && V2.Cross(d - c, a - c) * V2.Cross(d - c, b - c) < 0) return true;
                }
            return false;
        }
    }

    /// <summary>Points in bins, for "is anything closer than r" (r no larger than the bin size).</summary>
    public class PointGrid
    {
        readonly double h; readonly Dictionary<long, List<V2>> d = new Dictionary<long, List<V2>>();
        public PointGrid(double size) { h = size; }
        static long K(int i, int j) { return ((long)i << 32) ^ (uint)j; }
        public void Add(V2 p) { long k = K((int)Math.Floor(p.X / h), (int)Math.Floor(p.Y / h)); List<V2> l; if (!d.TryGetValue(k, out l)) d[k] = l = new List<V2>(); l.Add(p); }
        public bool Any(V2 p, double r)
        {
            int a = (int)Math.Floor(p.X / h), b = (int)Math.Floor(p.Y / h);
            for (int i = a - 1; i <= a + 1; i++) for (int j = b - 1; j <= b + 1; j++) { List<V2> l; if (d.TryGetValue(K(i, j), out l)) foreach (var q in l) if ((q - p).Length < r) return true; }
            return false;
        }
    }
}
