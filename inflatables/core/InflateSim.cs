using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;

// Inflation of two flat sheets welded along a pattern: the resting shape under pressure.
// Minimises membrane energy - pressure x air volume (+ weight). The membrane is a thin sheet that carries no compression
// (tension field theory: it wrinkles instead), as in Panetta et al. 2021, section 3.3. L-BFGS on a prefactored Laplacian.
namespace Pneuhaus.Inflatables
{
    public class InflateSettings
    {
        /// <summary>Pressure, sheet stiffness (force per length) and sheet weight (force per area, per sheet), in one consistent unit set.</summary>
        public double Pressure = 1, Stiffness = 1000, Weight = 0;
        /// <summary>Triangles across one tube. 5-6 is a preview, 8+ is careful.</summary>
        public int Detail = 6;
        /// <summary>true: start flat with a slight push towards the target. false: start on the target.</summary>
        public bool StartFlat = false;
        public bool HoldEdge = false;
        /// <summary>Optional: points of the target (or sheet, when there is no target) that stay put.</summary>
        public List<Vec3> Anchors = new List<Vec3>();
    }

    public class InflateSim
    {
        public const double Poisson = 0.3, MinStrain = 0.004;
        public readonly WeldPattern Pattern; public readonly InflateSettings Set;
        public List<V2> Rest = new List<V2>(); public List<int[]> Tri = new List<int[]>();   // the flat mesh
        public int[] Top, Bot;               // node of each flat vertex in the two layers (equal where welded)
        public int Nodes; public bool[] WeldTri; public double EffectiveStiffness; public bool Softened; public double SheetEdge;
        Lbfgs opt; int[][] el; double[,] gx, gy; double[] area, mult; int ne; readonly List<int> fixedNode = new List<int>(); readonly List<Vec3> fixedAt = new List<Vec3>(); double hold;
        readonly double scale; MeshTree tree; double lastE; int quiet; Func<V2, Vec3> lift;
        public int Iterations { get { return opt.Iterations; } }
        public bool Converged { get; private set; }
        public double Energy0 { get { return opt.E; } }
        public double LastMove { get { return opt.StepNorm; } }

        public InflateSim(WeldPattern p, InflateSettings s)
        {
            Pattern = p; Set = s; if (!(s.Pressure > 0)) throw new UserError("Pressure must be above 0."); if (!(s.Stiffness > 0)) throw new UserError("Stiffness must be above 0.");
            BuildMesh(); ne = el.Length; scale = Math.Sqrt(area.Sum() / 2);
            // a very stiff sheet at low pressure hardly stretches, but solves slowly: allow at least 0.4% strain in the tubes
            double hoop = s.Pressure * p.Spacing / Math.PI; EffectiveStiffness = Math.Min(s.Stiffness, hoop / MinStrain); Softened = EffectiveStiffness < s.Stiffness;
            var x = Start(); Hold(x);
            var A = new SymMatrix(Nodes); double shift = 1e-4 * EffectiveStiffness;
            for (int t = 0; t < ne; t++) for (int i = 0; i < 3; i++) for (int j = 0; j <= i; j++) A.Add(el[t][i], el[t][j], EffectiveStiffness * mult[t] * area[t] * (gx[t, i] * gx[t, j] + gy[t, i] * gy[t, j]));
            for (int t = 0; t < ne; t++) for (int i = 0; i < 3; i++) A.Diag[el[t][i]] += shift * area[t] / 3 / (scale * scale) * 10;
            hold = 10 * EffectiveStiffness; foreach (var f in fixedNode) A.Diag[f] += hold;
            var where = new V2[Nodes]; for (int i = 0; i < Rest.Count; i++) { where[Top[i]] = Rest[i]; where[Bot[i]] = Rest[i]; }
            var ch = new SparseChol(A, (i, a) => a == 0 ? where[i].X : where[i].Y, 2); int n = Nodes;
            opt = new Lbfgs(x, Energy, (r, z) => Parallel.For(0, 3, a => { var b = new double[n]; for (int i = 0; i < n; i++) b[i] = r[3 * i + a]; ch.Solve(b, b); for (int i = 0; i < n; i++) z[3 * i + a] = b[i]; }), 10) { MaxMove = 0.5 * p.Spacing };
            lastE = opt.E;
        }

        // ---- flat mesh: points along the outline and the weld edges, an even spread between them; welded points belong to both sheets
        void BuildMesh()
        {
            var p = Pattern; double w = Math.Max(p.Spacing - p.WeldWidth, p.WeldWidth), h = w / Math.Max(3, Math.Min(16, Set.Detail)); SheetEdge = h;
            double ar = Math.Abs(p.Outline.Sum(o => Enumerable.Range(0, o.P.Count).Sum(i => V2.Cross(o.P[i], o.P[(i + 1) % o.P.Count]) / 2))); double est = 2 * ar / (0.866 * h * h);
            if (est > 250000) throw new UserError("This would need about " + (int)(est / 1000) + "k points. Lower Detail, or use a wider Spacing for the preview.");
            var glued = new List<bool>(); var grid = new PointGrid(h);
            Action<PolyCurve2, bool> along = (c, rim) =>
            {
                var q = c.Closed ? c.P.Concat(new[] { c.P[0] }).ToList() : c.P; double L = c.Length; int k = Math.Max(3, (int)Math.Round(L / h)); double step = L / k, next = 0, s = 0;
                for (int i = 0; i + 1 < q.Count; i++)
                {
                    double l = (q[i + 1] - q[i]).Length;
                    while (next <= s + l && next < L - 0.5 * step) { var x = q[i] + (q[i + 1] - q[i]) * (l > 0 ? (next - s) / l : 0); next += step; if (!rim && p.D.Sample(x) < 0.4 * h || grid.Any(x, rim ? 1e-6 * h : 0.4 * h)) continue; grid.Add(x); Rest.Add(x); glued.Add(true); }
                    s += l;
                }
            };
            foreach (var o in p.Outline) along(o, true); foreach (var c in p.Welds) along(c, false);
            double x0 = p.Outline.Min(o => o.P.Min(q => q.X)), x1 = p.Outline.Max(o => o.P.Max(q => q.X)), y0 = p.Outline.Min(o => o.P.Min(q => q.Y)), y1 = p.Outline.Max(o => o.P.Max(q => q.Y)); int row = 0; var r = new Random(4);
            for (double y = y0; y <= y1; y += 0.866 * h, row++) for (double x = x0 + (row & 1) * h / 2; x <= x1; x += h)
                {
                    var q = new V2(x + (r.NextDouble() - .5) * 2e-3 * h, y + (r.NextDouble() - .5) * 2e-3 * h); if (p.D.Sample(q) < 0.5 * h || grid.Any(q, 0.68 * h)) continue;
                    Rest.Add(q); glued.Add(p.W.Sample(q) >= 0);
                }
            foreach (var f in Delaunay.Triangulate(Rest))
            {
                var c = (Rest[f[0]] + Rest[f[1]] + Rest[f[2]]) * (1 / 3.0); double a = V2.Cross(Rest[f[1]] - Rest[f[0]], Rest[f[2]] - Rest[f[0]]);
                if (a > 5e-3 * h * h && p.D.Sample(c) > 0) Tri.Add(f);
            }
            var used = new bool[Rest.Count]; foreach (var f in Tri) foreach (var v in f) used[v] = true; var map = new int[Rest.Count]; var rest = new List<V2>(); var gl = new List<bool>();
            for (int i = 0; i < Rest.Count; i++) if (used[i]) { map[i] = rest.Count; rest.Add(Rest[i]); gl.Add(glued[i]); }
            Rest = rest; foreach (var f in Tri) for (int k = 0; k < 3; k++) f[k] = map[f[k]]; if (Tri.Count < 4) throw new UserError("The pattern is too small to mesh.");
            Top = new int[Rest.Count]; Bot = new int[Rest.Count]; for (int i = 0; i < Rest.Count; i++) { Top[i] = Nodes++; Bot[i] = gl[i] ? Top[i] : Nodes++; }
            // elements: both layers; where all three corners are welded, one element of double strength
            var els = new List<int[]>(); var mu = new List<double>(); WeldTri = new bool[Tri.Count]; var src = new List<int>();
            for (int t = 0; t < Tri.Count; t++)
            {
                var f = Tri[t]; WeldTri[t] = gl[f[0]] && gl[f[1]] && gl[f[2]];
                els.Add(new[] { Top[f[0]], Top[f[1]], Top[f[2]] }); mu.Add(WeldTri[t] ? 2 : 1); src.Add(t);
                if (!WeldTri[t]) { els.Add(new[] { Bot[f[0]], Bot[f[1]], Bot[f[2]] }); mu.Add(-1); src.Add(t); } // negative: bottom sheet, faces the other way
            }
            el = els.ToArray(); int n = el.Length; gx = new double[n, 3]; gy = new double[n, 3]; area = new double[n]; mult = new double[n]; side = new double[n];
            for (int t = 0; t < n; t++)
            {
                var f = Tri[src[t]]; var a = Rest[f[0]]; var b = Rest[f[1]]; var c = Rest[f[2]]; double d = V2.Cross(b - a, c - a); area[t] = d / 2; mult[t] = Math.Abs(mu[t]); side[t] = mu[t] == 2 ? 0 : mu[t] > 0 ? 1 : -1;
                gx[t, 0] = (b.Y - c.Y) / d; gy[t, 0] = (c.X - b.X) / d; gx[t, 1] = (c.Y - a.Y) / d; gy[t, 1] = (a.X - c.X) / d; gx[t, 2] = (a.Y - b.Y) / d; gy[t, 2] = (b.X - a.X) / d;
            }
        }
        double[] side;

        // ---- where to start
        double[] Start()
        {
            var p = Pattern; var fl = p.Flat; var x = new double[3 * Nodes]; Func<V2, Vec3> nrm;
            if (fl != null)
            {
                var loc = new FlatLocator(fl.UV, fl.Goal.F); var vn = fl.Goal.VertexNormals(); tree = new MeshTree(fl.Goal); Func<V2, int> nearest = q => { int b = 0; double d = double.MaxValue; for (int i = 0; i < fl.UV.Count; i++) { double e = (fl.UV[i] - q).Length; if (e < d) { d = e; b = i; } } return b; };
                var c = Vec3.Zero; foreach (var v in fl.Goal.V) c += v; c = c / fl.Goal.V.Count; var avg = Vec3.Zero; foreach (var v in vn) avg += v; avg = avg.Normalized(); if (avg.Length < .5) avg = new Vec3(0, 0, 1);
                var w = new double[3]; Func<V2, Vec3[]> at = q => { int t = loc.Find(q, w, 0.5); if (t < 0) { int v = nearest(q); return new[] { fl.Goal.V[v], vn[v] }; } var f = fl.Goal.F[t]; return new[] { fl.Goal.V[f[0]] * w[0] + fl.Goal.V[f[1]] * w[1] + fl.Goal.V[f[2]] * w[2], (vn[f[0]] * w[0] + vn[f[1]] * w[1] + vn[f[2]] * w[2]).Normalized() }; };
                if (!Set.StartFlat) { lift = q => at(q)[0]; nrm = q => at(q)[1]; }
                else
                {   // the sheet laid in the plane facing the target's average normal, matched to it as well as a flat sheet can be, plus 15% of its height
                    Vec3 e1 = Vec3.Zero, e2; var cu = new V2(0, 0); foreach (var q in fl.UV) cu = cu + q; cu = cu * (1.0 / fl.UV.Count);
                    for (int i = 0; i < fl.UV.Count; i++) { var d = fl.Goal.V[i] - c; d -= avg * Vec3.Dot(d, avg); e1 += d * (fl.UV[i].X - cu.X) + Vec3.Cross(d, avg) * (fl.UV[i].Y - cu.Y); }
                    e1 = e1.Normalized(); e2 = Vec3.Cross(avg, e1); lift = q => c + e1 * (q.X - cu.X) + e2 * (q.Y - cu.Y) + avg * (0.15 * Vec3.Dot(at(q)[0] - c, avg)); nrm = q => avg;
                }
            }
            else { lift = q => new Vec3(q.X, q.Y, 0); nrm = q => new Vec3(0, 0, 1); }
            for (int i = 0; i < Rest.Count; i++)
            {
                var P = lift(Rest[i]); double up = Top[i] == Bot[i] ? 0 : 0.35 * Math.Min(Pattern.Spacing / 2, Math.Max(0, Math.Min(-p.W.Sample(Rest[i]), p.D.Sample(Rest[i])))); var n = nrm(Rest[i]) * up;
                Put(x, Top[i], P + n); Put(x, Bot[i], P - n);
            }
            return x;
        }
        static void Put(double[] x, int i, Vec3 v) { x[3 * i] = v.X; x[3 * i + 1] = v.Y; x[3 * i + 2] = v.Z; }
        static Vec3 Get(double[] x, int i) { return new Vec3(x[3 * i], x[3 * i + 1], x[3 * i + 2]); }

        void Hold(double[] x)
        {
            var seen = new HashSet<int>(); var fl = Pattern.Flat;
            if (Set.HoldEdge)
            {
                if (fl != null && Set.StartFlat) { Set.StartFlat = false; var tgt = Start(); Set.StartFlat = true; for (int i = 0; i < Rest.Count; i++) if (Math.Abs(Pattern.D.Sample(Rest[i])) < 0.3 * SheetEdge && seen.Add(Top[i])) { fixedNode.Add(Top[i]); fixedAt.Add(Get(tgt, Top[i])); } }
                else for (int i = 0; i < Rest.Count; i++) if (Math.Abs(Pattern.D.Sample(Rest[i])) < 0.3 * SheetEdge && seen.Add(Top[i])) { fixedNode.Add(Top[i]); fixedAt.Add(Get(x, Top[i])); }
            }
            foreach (var a in Set.Anchors) // the nearest welded point
            {
                int b = -1; double d = double.MaxValue; for (int i = 0; i < Rest.Count; i++) if (Top[i] == Bot[i]) { double q = (Get(x, Top[i]) - a).Length; if (q < d) { d = q; b = Top[i]; } }
                if (b >= 0 && seen.Add(b)) { fixedNode.Add(b); fixedAt.Add(a); }
            }
        }
        public int Held { get { return fixedNode.Count; } }

        // ---- energy
        double Energy(double[] x, double[] g)
        {
            Array.Clear(g, 0, g.Length); double Y = EffectiveStiffness, c = 1 / (1 - Poisson * Poisson), p = Set.Pressure, total = 0; int parts = Math.Max(1, Math.Min(8, Environment.ProcessorCount - 1)); var gs = new double[parts][]; var es = new double[parts];
            Parallel.For(0, parts, k =>
            {
                var G = gs[k] = new double[g.Length]; double E = 0; int lo = (int)((long)ne * k / parts), hi = (int)((long)ne * (k + 1) / parts);
                for (int t = lo; t < hi; t++)
                {
                    int i0 = 3 * el[t][0], i1 = 3 * el[t][1], i2 = 3 * el[t][2]; double a0 = gx[t, 0], a1 = gx[t, 1], a2 = gx[t, 2], b0 = gy[t, 0], b1 = gy[t, 1], b2 = gy[t, 2];
                    double ux = x[i0] * a0 + x[i1] * a1 + x[i2] * a2, uy = x[i0 + 1] * a0 + x[i1 + 1] * a1 + x[i2 + 1] * a2, uz = x[i0 + 2] * a0 + x[i1 + 2] * a1 + x[i2 + 2] * a2;
                    double vx = x[i0] * b0 + x[i1] * b1 + x[i2] * b2, vy = x[i0 + 1] * b0 + x[i1 + 1] * b1 + x[i2 + 1] * b2, vz = x[i0 + 2] * b0 + x[i1 + 2] * b1 + x[i2 + 2] * b2;
                    double A = ux * ux + uy * uy + uz * uz, B = ux * vx + uy * vy + uz * vz, C = vx * vx + vy * vy + vz * vz, m = (A + C) / 2, r = Math.Sqrt((A - C) * (A - C) / 4 + B * B), s0 = Math.Sqrt(m + r);
                    if (s0 > 1)
                    {
                        double s1 = Math.Sqrt(Math.Max(0, m - r)), e0 = s0 - 1, e1 = s1 - 1, th = 0.5 * Math.Atan2(2 * B, A - C), ct = Math.Cos(th), st = Math.Sin(th), w = Y * area[t] * mult[t], t0, t1 = 0;
                        if (e1 < -Poisson * e0) { E += 0.5 * w * e0 * e0; t0 = w * e0; }                                                  // wrinkled: pulls one way only
                        else { E += 0.5 * w * c * (e0 * e0 + e1 * e1 + 2 * Poisson * e0 * e1); t0 = w * c * (e0 + Poisson * e1); t1 = w * c * (e1 + Poisson * e0); }
                        double k0 = t0 / s0, k1 = s1 > 1e-9 ? t1 / s1 : 0, qxx = k0 * ct * ct + k1 * st * st, qxy = (k0 - k1) * ct * st, qyy = k0 * st * st + k1 * ct * ct; // P = F (sum k v v')
                        double px = ux * qxx + vx * qxy, py = uy * qxx + vy * qxy, pz = uz * qxx + vz * qxy, rx = ux * qxy + vx * qyy, ry = uy * qxy + vy * qyy, rz = uz * qxy + vz * qyy;
                        G[i0] += px * a0 + rx * b0; G[i0 + 1] += py * a0 + ry * b0; G[i0 + 2] += pz * a0 + rz * b0; G[i1] += px * a1 + rx * b1; G[i1 + 1] += py * a1 + ry * b1; G[i1 + 2] += pz * a1 + rz * b1; G[i2] += px * a2 + rx * b2; G[i2 + 1] += py * a2 + ry * b2; G[i2 + 2] += pz * a2 + rz * b2;
                    }
                    if (side[t] != 0)
                    {
                        double q = -p * side[t] / 6, x0 = x[i0], y0 = x[i0 + 1], z0 = x[i0 + 2], x1 = x[i1], y1 = x[i1 + 1], z1 = x[i1 + 2], x2 = x[i2], y2 = x[i2 + 1], z2 = x[i2 + 2];
                        double cx = y1 * z2 - z1 * y2, cy = z1 * x2 - x1 * z2, cz = x1 * y2 - y1 * x2; E += q * (x0 * cx + y0 * cy + z0 * cz); G[i0] += q * cx; G[i0 + 1] += q * cy; G[i0 + 2] += q * cz;
                        G[i1] += q * (y2 * z0 - z2 * y0); G[i1 + 1] += q * (z2 * x0 - x2 * z0); G[i1 + 2] += q * (x2 * y0 - y2 * x0); G[i2] += q * (y0 * z1 - z0 * y1); G[i2 + 1] += q * (z0 * x1 - x0 * z1); G[i2 + 2] += q * (x0 * y1 - y0 * x1);
                    }
                    if (Set.Weight != 0) { double f = Set.Weight * area[t] * mult[t] / 3; E += f * (x[i0 + 2] + x[i1 + 2] + x[i2 + 2]); G[i0 + 2] += f; G[i1 + 2] += f; G[i2 + 2] += f; }
                }
                es[k] = E;
            });
            for (int k = 0; k < parts; k++) { total += es[k]; var G = gs[k]; for (int i = 0; i < g.Length; i++) g[i] += G[i]; }
            for (int k = 0; k < fixedNode.Count; k++) { int i = fixedNode[k]; var d = Get(x, i) - fixedAt[k]; total += 0.5 * hold * d.LengthSq; g[3 * i] += hold * d.X; g[3 * i + 1] += hold * d.Y; g[3 * i + 2] += hold * d.Z; }
            return total;
        }

        /// <summary>Largest difference between the gradient and finite differences, relative (for the checks).</summary>
        public double GradientError()
        {
            var r = new Random(1); var x = (double[])opt.X.Clone(); for (int i = 0; i < x.Length; i++) x[i] += 0.05 * SheetEdge * (r.NextDouble() - .5); var g = new double[x.Length]; var tmp = new double[x.Length]; Energy(x, g); double worst = 0, sc = g.Max(v => Math.Abs(v));
            for (int k = 0; k < 60; k++) { int i = r.Next(x.Length); double e = 1e-5 * SheetEdge, o = x[i]; x[i] = o + e; double a = Energy(x, tmp); x[i] = o - e; double b = Energy(x, tmp); x[i] = o; worst = Math.Max(worst, Math.Abs((a - b) / (2 * e) - g[i]) / sc); }
            return worst;
        }

        /// <summary>Runs up to n iterations; stops early once the shape has settled.</summary>
        public void Step(int n, bool force = false)
        {
            for (int i = 0; i < n && (force || !Converged); i++)
            {
                if (!opt.Step()) { Converged = true; return; }
                if (opt.Iterations % 25 == 0) { double ref0 = Set.Pressure * area.Sum() / 2 * Pattern.Spacing; if (Math.Abs(lastE - opt.E) < 2e-6 * ref0) quiet++; else quiet = 0; lastE = opt.E; if (quiet >= 3) Converged = true; }
            }
        }

        // ---- results
        public Vec3[] Positions() { var x = opt.X; var p = new Vec3[Nodes]; for (int i = 0; i < Nodes; i++) p[i] = Get(x, i); return p; }
        /// <summary>The inflated skin: both sheets, welded along the pattern, faces outward.</summary>
        public TriMesh Skin(Vec3[] pos)
        {
            var m = new TriMesh { V = pos.ToList() };
            for (int t = 0; t < Tri.Count; t++) { var f = Tri[t]; m.F.Add(new[] { Top[f[0]], Top[f[1]], Top[f[2]] }); if (!WeldTri[t]) m.F.Add(new[] { Bot[f[0]], Bot[f[2]], Bot[f[1]] }); }
            return m;
        }
        /// <summary>Tension in each face of Skin, as strain.</summary>
        public double[] Strain(Vec3[] pos)
        {
            var r = new List<double>(); for (int t = 0; t < ne; t++) { Vec3 u = Vec3.Zero, v = Vec3.Zero; for (int k = 0; k < 3; k++) { u += pos[el[t][k]] * gx[t, k]; v += pos[el[t][k]] * gy[t, k]; } double A = u.LengthSq, B = Vec3.Dot(u, v), C = v.LengthSq; r.Add(Math.Max(0, Math.Sqrt((A + C) / 2 + Math.Sqrt((A - C) * (A - C) / 4 + B * B)) - 1)); }
            return r.ToArray();
        }
        public double Volume(Vec3[] pos) { double v = 0; for (int t = 0; t < ne; t++) v += side[t] * Vec3.Dot(pos[el[t][0]], Vec3.Cross(pos[el[t][1]], pos[el[t][2]])) / 6; return v; }

        /// <summary>Middle surface between the two sheets, one point per flat vertex.</summary>
        public Vec3[] Middle(Vec3[] pos) { return Enumerable.Range(0, Rest.Count).Select(i => (pos[Top[i]] + pos[Bot[i]]) * 0.5).ToArray(); }

        /// <summary>How far the target itself is from the flattest plane through it, on average: the score of a sheet that did nothing.</summary>
        public static double FlatBaseline(TriMesh t)
        {
            // thinnest direction of the area-weighted points, by power iteration on (trace - covariance)
            var w = new double[t.V.Count]; foreach (var f in t.F) { double a = Vec3.Cross(t.V[f[1]] - t.V[f[0]], t.V[f[2]] - t.V[f[0]]).Length; foreach (var v in f) w[v] += a; } double sw = w.Sum(); var c = Vec3.Zero; for (int i = 0; i < w.Length; i++) c += t.V[i] * w[i]; c = c / sw;
            double tr = 0; for (int i = 0; i < w.Length; i++) tr += w[i] * (t.V[i] - c).LengthSq; double best = double.MaxValue;
            foreach (var s in new[] { new Vec3(1, .1, .2), new Vec3(.2, 1, .1), new Vec3(.1, .2, 1) })
            {
                var n = s.Normalized(); for (int it = 0; it < 300; it++) { var q = n * tr; for (int i = 0; i < w.Length; i++) { var d = t.V[i] - c; q -= d * (w[i] * Vec3.Dot(d, n)); } n = q.Normalized(); }
                double e = 0; for (int i = 0; i < w.Length; i++) e += w[i] * Math.Abs(Vec3.Dot(t.V[i] - c, n)); best = Math.Min(best, e / sw);
            }
            return best;
        }

        /// <summary>Middle surface at points of the flat sheet.</summary>
        public Vec3[] MiddleAt(Vec3[] pos, IList<V2> at)
        {
            var loc = new FlatLocator(Rest, Tri); var w = new double[3]; var mid = Middle(pos); var r = new Vec3[at.Count];
            for (int i = 0; i < r.Length; i++)
            {
                int t = loc.Find(at[i], w, 0.5); if (t >= 0) { var f = Tri[t]; r[i] = mid[f[0]] * w[0] + mid[f[1]] * w[1] + mid[f[2]] * w[2]; continue; }
                int b = 0; double d = double.MaxValue; for (int k = 0; k < Rest.Count; k++) { double e = (Rest[k] - at[i]).Length; if (e < d) { d = e; b = k; } } r[i] = mid[b];
            }
            return r;
        }

        /// <summary>Moves pos rigidly onto the target (unless something is held) and returns the distance to it per flat vertex. Null without a target.</summary>
        public double[] Compare(Vec3[] pos)
        {
            if (tree == null) return null; var mid = Middle(pos);
            if (fixedNode.Count < 3)
            {
                double[] w = new double[mid.Length]; foreach (var f in Tri) { double a = V2.Cross(Rest[f[1]] - Rest[f[0]], Rest[f[2]] - Rest[f[0]]); foreach (var v in f) w[v] += a; }
                for (int it = 0; it < 12; it++)
                {
                    var q = new Vec3[mid.Length]; Parallel.For(0, mid.Length, i => { q[i] = tree.Closest(mid[i]); });
                    Func<Vec3, Vec3> T = Rigid.Fit(mid, q, w); for (int i = 0; i < mid.Length; i++) mid[i] = T(mid[i]); for (int i = 0; i < pos.Length; i++) pos[i] = T(pos[i]);
                }
            }
            var d = new double[mid.Length]; Parallel.For(0, mid.Length, i => { d[i] = (tree.Closest(mid[i]) - mid[i]).Length; }); return d;
        }
    }

    /// <summary>Best rotation + translation between two point sets (Horn's quaternion method).</summary>
    public static class Rigid
    {
        public static Func<Vec3, Vec3> Fit(Vec3[] a, Vec3[] b, double[] w)
        {
            double sw = 0; Vec3 ca = Vec3.Zero, cb = Vec3.Zero; for (int i = 0; i < a.Length; i++) { sw += w[i]; ca += a[i] * w[i]; cb += b[i] * w[i]; } ca = ca / sw; cb = cb / sw; var S = new double[3, 3];
            for (int i = 0; i < a.Length; i++) { var p = (a[i] - ca) * w[i]; var q = b[i] - cb; S[0, 0] += p.X * q.X; S[0, 1] += p.X * q.Y; S[0, 2] += p.X * q.Z; S[1, 0] += p.Y * q.X; S[1, 1] += p.Y * q.Y; S[1, 2] += p.Y * q.Z; S[2, 0] += p.Z * q.X; S[2, 1] += p.Z * q.Y; S[2, 2] += p.Z * q.Z; }
            var N = new double[4, 4] { { S[0, 0] + S[1, 1] + S[2, 2], S[1, 2] - S[2, 1], S[2, 0] - S[0, 2], S[0, 1] - S[1, 0] }, { 0, S[0, 0] - S[1, 1] - S[2, 2], S[0, 1] + S[1, 0], S[2, 0] + S[0, 2] }, { 0, 0, -S[0, 0] + S[1, 1] - S[2, 2], S[1, 2] + S[2, 1] }, { 0, 0, 0, -S[0, 0] - S[1, 1] + S[2, 2] } };
            for (int i = 0; i < 4; i++) for (int j = 0; j < i; j++) N[i, j] = N[j, i]; var V = new double[4, 4]; for (int i = 0; i < 4; i++) V[i, i] = 1;
            for (int sweep = 0; sweep < 30; sweep++) for (int p = 0; p < 3; p++) for (int q = p + 1; q < 4; q++)
                    {
                        if (Math.Abs(N[p, q]) < 1e-300) continue; double th = (N[q, q] - N[p, p]) / (2 * N[p, q]), t = (th >= 0 ? 1 : -1) / (Math.Abs(th) + Math.Sqrt(th * th + 1)), c = 1 / Math.Sqrt(t * t + 1), s = t * c;
                        for (int k = 0; k < 4; k++) { double x = N[k, p], y = N[k, q]; N[k, p] = c * x - s * y; N[k, q] = s * x + c * y; }
                        for (int k = 0; k < 4; k++) { double x = N[p, k], y = N[q, k]; N[p, k] = c * x - s * y; N[q, k] = s * x + c * y; }
                        for (int k = 0; k < 4; k++) { double x = V[k, p], y = V[k, q]; V[k, p] = c * x - s * y; V[k, q] = s * x + c * y; }
                    }
            int m = 0; for (int i = 1; i < 4; i++) if (N[i, i] > N[m, m]) m = i; double q0 = V[0, m], q1 = V[1, m], q2 = V[2, m], q3 = V[3, m];
            var r0 = new Vec3(q0 * q0 + q1 * q1 - q2 * q2 - q3 * q3, 2 * (q1 * q2 - q0 * q3), 2 * (q1 * q3 + q0 * q2)); var r1 = new Vec3(2 * (q1 * q2 + q0 * q3), q0 * q0 - q1 * q1 + q2 * q2 - q3 * q3, 2 * (q2 * q3 - q0 * q1)); var r2 = new Vec3(2 * (q1 * q3 - q0 * q2), 2 * (q2 * q3 + q0 * q1), q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3);
            return v => { v = v - ca; return cb + new Vec3(Vec3.Dot(r0, v), Vec3.Dot(r1, v), Vec3.Dot(r2, v)); };
        }
    }
}
