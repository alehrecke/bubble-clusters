using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;

// Headless runs of the bubble core.
//   dotnet run -- bench            benchmarks with known answers (double/triple/quad + a random cluster)
//   dotnet run -- obj <file.obj>   report on a recorded film mesh (e.g. from a GH run folder)
//   dotnet run -- replay <runDir>  re-run a GH recording from its inputs.txt
public static partial class Program
{
    static readonly CultureInfo CI = CultureInfo.InvariantCulture;

    public static int Main(string[] args)
    {
        string cmd = args.Length > 0 ? args[0] : "bench";
        if (cmd == "solid")
        {
            // Ring Struts solid: solid <mesh.obj> <wire> [boreRadius (axis = Z through the origin; 0 = none)] [voxel] [cell]
            var m = FoamAnalysis.FromObj(File.ReadAllText(args[1]));
            double wire = double.Parse(args[2], CI), boreR = args.Length > 3 ? double.Parse(args[3], CI) : 0;
            double voxel = args.Length > 4 ? double.Parse(args[4], CI) : 0, cell = args.Length > 5 ? double.Parse(args[5], CI) : 0.2;
            var bore = boreR > 0 ? new CylinderHost(Vec3.Zero, new Vec3(0, 0, 1), boreR) : null;
            var bs = BorderClean.Clean(m, cell, new BorderCleanSettings { Spacing = 0.25 * wire, IncludeHost = true });
            var sw = Stopwatch.StartNew();
            var wires = Struts.Prepare(bs, wire, bore);
            var nodes = Struts.Nodes(bs, wires);
            var warn = Struts.Check(m, bs, wires, nodes, wire, 0.3, 1.0);
            long tCheck = sw.ElapsedMilliseconds;
            var sol = Struts.Solid(wires, nodes, wire, 1.35, voxel, bore);
            // Watertightness: every quad edge used exactly twice, in opposite directions.
            var edgeUse = new Dictionary<long, int>(LongKey.Comparer);
            foreach (var q in sol.Quads)
                for (int e = 0; e < 4; e++)
                {
                    int a = q[e], b = q[(e + 1) % 4];
                    long k = ((long)a << 32) | (uint)b;
                    int c; edgeUse.TryGetValue(k, out c); edgeUse[k] = c + 1;
                }
            int open = 0, dup = 0;
            foreach (var kv in edgeUse)
            {
                int a = (int)(kv.Key >> 32), b = (int)(kv.Key & 0xffffffff);
                int back; edgeUse.TryGetValue(((long)b << 32) | (uint)a, out back);
                if (back == 0) open++;
                if (kv.Value > 1) dup++;
            }
            Console.WriteLine(string.Format(CI, "{0} wires, {1} nodes; warnings: {2} (check {3} ms)", wires.Count, nodes.Count,
                string.Join(", ", warn.GroupBy(x => x.Kind).Select(gr => gr.Count() + " " + gr.Key)), tCheck));
            Console.WriteLine(string.Format(CI, "solid: {0} verts, {1} quads, volume {2:F1} mm3 = {3:F2} g sterling, in {4} ms; open edges {5}, repeated edges {6}",
                sol.V.Count, sol.Quads.Count, sol.Volume, sol.Volume / 1000 * 10.36, sw.ElapsedMilliseconds - tCheck, open, dup));
            var sb = new System.Text.StringBuilder();
            foreach (var v in sol.V) sb.Append("v ").Append(v.X.ToString("R", CI)).Append(' ').Append(v.Y.ToString("R", CI)).Append(' ').Append(v.Z.ToString("R", CI)).Append('\n');
            foreach (var q in sol.Quads) sb.Append("f ").Append(q[0] + 1).Append(' ').Append(q[1] + 1).Append(' ').Append(q[2] + 1).Append(' ').Append(q[3] + 1).Append('\n');
            File.WriteAllText("solid.obj", sb.ToString());
            return 0;
        }
        if (cmd == "struts")
        {
            // Castability of the border wireframe as round wire of diameter d (mm): struts <mesh.obj> <d> [cell]
            // short borders (< d: become blobs), clearance between wires that don't meet (< 0.3 mm gap: Shapeways
            // minimum; fused below 0), and the opening left in each film (2 x centre-to-border distance - d).
            var m = FoamAnalysis.FromObj(File.ReadAllText(args[1]));
            double d = double.Parse(args[2], CI), cell = args.Length > 3 ? double.Parse(args[3], CI) : 0.2;
            var bs = BorderClean.Clean(m, cell, new BorderCleanSettings { Spacing = 0.15, IncludeHost = true });
            Func<List<Vec3>, double> len = pl => { double s = 0; for (int i = 1; i < pl.Count; i++) s += (pl[i] - pl[i - 1]).Length; return s; };
            var lens = bs.Select(b => len(b.Points)).OrderBy(x => x).ToList();
            var nodes = new List<Vec3>();
            foreach (var b in bs.Where(b => !b.Closed)) { nodes.Add(b.Points[0]); nodes.Add(b.Points[b.Points.Count - 1]); }
            // Sample points per border; gaps between different borders away from shared nodes.
            var pts = new List<KeyValuePair<int, Vec3>>();
            for (int k = 0; k < bs.Count; k++) foreach (var p in bs[k].Points) pts.Add(new KeyValuePair<int, Vec3>(k, p));
            double g = Math.Max(d + 0.3, 0.5);
            var grid = new Dictionary<long, List<int>>(LongKey.Comparer);
            Func<Vec3, long> key = q => unchecked(((long)Math.Floor(q.X / g) * 73856093L) ^ ((long)Math.Floor(q.Y / g) * 19349663L) ^ ((long)Math.Floor(q.Z / g) * 83492791L));
            for (int i = 0; i < pts.Count; i++) { long kk = key(pts[i].Value); List<int> l; if (!grid.TryGetValue(kk, out l)) grid[kk] = l = new List<int>(); l.Add(i); }
            Func<Vec3, bool> nearNode = q => nodes.Any(n => (n - q).Length < 1.5 * d);
            var worstGap = new Dictionary<long, double>();   // per border pair
            for (int i = 0; i < pts.Count; i++)
            {
                var q = pts[i].Value;
                for (int dx = -1; dx <= 1; dx++) for (int dy = -1; dy <= 1; dy++) for (int dz = -1; dz <= 1; dz++)
                {
                    List<int> l; if (!grid.TryGetValue(key(q + new Vec3(dx * g, dy * g, dz * g)), out l)) continue;
                    foreach (int j in l)
                    {
                        if (pts[j].Key <= pts[i].Key) continue;
                        double gap = (pts[j].Value - q).Length - d;
                        if (gap >= 0.3) continue;
                        if (nearNode(q) || nearNode(pts[j].Value)) continue;
                        long pk = ((long)pts[i].Key << 32) | (uint)pts[j].Key;
                        double prev; if (!worstGap.TryGetValue(pk, out prev) || gap < prev) worstGap[pk] = gap;
                    }
                }
            }
            // Openings: per film, the point on it nearest its area centroid, to its own borders.
            var dual = FoamDual.Build(m);
            var opens = new List<double>();
            foreach (var e in dual.Edges)
            {
                int a = e.A, b2 = e.B;
                var own = bs.Where(b => b.Bubbles.Contains(a) && b.Bubbles.Contains(b2)).ToList();
                if (own.Count == 0) continue;
                double md = own.SelectMany(b => b.Points).Min(p => (p - e.FilmPoint).Length);
                opens.Add(2 * md - d);
            }
            opens.Sort();
            Func<List<double>, double, double> pct = (l, f) => l.Count == 0 ? double.NaN : l[Math.Min(l.Count - 1, (int)(f * l.Count))];
            Console.WriteLine(string.Format(CI, "wire {0} mm: {1} borders ({2} on the finger), {3} nodes", d, bs.Count, bs.Count(b => b.OnHost), nodes.Count / 2));
            Console.WriteLine(string.Format(CI, "  border length: min {0:F2}  10% {1:F2}  median {2:F2}  max {3:F2} mm; shorter than the wire: {4}",
                lens[0], pct(lens, 0.1), pct(lens, 0.5), lens[lens.Count - 1], lens.Count(x => x < d)));
            Console.WriteLine(string.Format(CI, "  wire pairs closer than 0.3 mm (away from nodes): {0} (fused: {1}); worst gap {2:F2} mm",
                worstGap.Count, worstGap.Values.Count(x => x < 0), worstGap.Count > 0 ? worstGap.Values.Min() : double.NaN));
            Console.WriteLine(string.Format(CI, "  film openings (diameter): min {0:F2}  10% {1:F2}  median {2:F2}  max {3:F2} mm; closed (<0.3): {4} of {5}",
                opens[0], pct(opens, 0.1), pct(opens, 0.5), opens[opens.Count - 1], opens.Count(x => x < 0.3), opens.Count));
            var bb = m.V.Aggregate(new[] { double.MaxValue, double.MaxValue, double.MaxValue, double.MinValue, double.MinValue, double.MinValue },
                (a, v) => new[] { Math.Min(a[0], v.X), Math.Min(a[1], v.Y), Math.Min(a[2], v.Z), Math.Max(a[3], v.X), Math.Max(a[4], v.Y), Math.Max(a[5], v.Z) });
            Console.WriteLine(string.Format(CI, "  bounding box {0:F1} x {1:F1} x {2:F1} mm (+ wire)", bb[3] - bb[0] + d, bb[4] - bb[1] + d, bb[5] - bb[2] + d));
            return 0;
        }
        if (cmd == "obj")
        {
            var m = FoamAnalysis.FromObj(File.ReadAllText(args[1]));
            var s = new FoamSolver(m, null);
            s.Area = m.TotalArea();
            Console.WriteLine(FoamAnalysis.Report(s));
            return 0;
        }
        if (cmd == "ring")
        {
            // Ring seed on a finger: ring [size] [steps] [seed]. Seeds, meshes on a CylinderHost, relaxes, reports.
            var rs = new RingSeedSettings { Size = args.Length > 1 ? double.Parse(args[1], CI) : 7, Seed = args.Length > 3 ? int.Parse(args[3]) : 1 };
            int steps = args.Length > 2 ? int.Parse(args[2]) : 1500;
            List<Vec3> c; List<double> r;
            RingSeed.Build(rs, out c, out r);
            var host = new CylinderHost(rs.Origin, rs.Axis, RingSeed.BoreDiameter(rs.Size) / 2);
            double h = 0.2;
            string info;
            var sw = Stopwatch.StartNew();
            var s = new FoamSolver(MobiusMesher.Build(c, r, h, out info, host), new SolverSettings { Rearrange = true }) { Host = host };
            s.SetTargetRadii(r);
            Console.WriteLine(string.Format(CI, "ring size {0}: bore {1:F2} mm, {2} bubbles, r {3:F2}..{4:F2}, {5} tris, built in {6} ms",
                rs.Size, RingSeed.BoreDiameter(rs.Size), c.Count, r.Min(), r.Max(), s.Mesh.T.Count, sw.ElapsedMilliseconds));
            Run(s, steps, "relax");
            bool[] onHost; var piece = Contacts.Pieces(s.Mesh, out onHost);
            var vol = s.Mesh.Volumes();
            int live = Enumerable.Range(1, s.Mesh.BubbleCount).Count(k => vol[k] > 0 && !s.IsDead(k));
            int pieces = piece.Skip(1).Where(x => x > 0).Distinct().Count();
            double minH = s.Mesh.V.Min(v => host.Height(v));
            Console.WriteLine(string.Format(CI, "  live bubbles {0}, pieces {1}, lowest vertex {2:F3} mm off the finger", live, pieces, minH));
            foreach (var l in FoamAnalysis.Report(s).Split('\n').Skip(1).Take(3)) Console.WriteLine("    " + l);
            File.WriteAllText("ring.obj", FoamAnalysis.ToObj(s.Mesh));
            return 0;
        }
        if (cmd == "dual")
        {
            // Foam dual on a recorded mesh: dual <mesh.obj>. Each interior dual edge should cross the mesh only at
            // films between its own two bubbles; counts edges whose straight line / arc crosses a foreign film.
            var m = FoamAnalysis.FromObj(File.ReadAllText(args[1]));
            var sw = Stopwatch.StartNew();
            var d = FoamDual.Build(m);
            Console.WriteLine(string.Format(CI, "{0} bubbles -> {1} dual nodes, {2} edges ({3} interior, {4} stubs) in {5} ms",
                m.BubbleCount, d.Nodes.Count, d.Edges.Count, d.Edges.Count(e => !e.IsStub), d.Edges.Count(e => e.IsStub), sw.ElapsedMilliseconds));
            int straightBad = 0, arcBad = 0;
            foreach (var e in d.Edges.Where(x => !x.IsStub))
            {
                var ca = d.ByBubble[e.A].Center; var cb = d.ByBubble[e.B].Center;
                Func<List<Vec3>, bool> foreign = path =>
                {
                    for (int i = 0; i + 1 < path.Count; i++)
                        foreach (var t in m.T)
                        {
                            if ((t.Neg == e.A || t.Neg == e.B) && (t.Pos == e.A || t.Pos == e.B)) continue;
                            if (SegTri(path[i], path[i + 1], m.V[t.A], m.V[t.B], m.V[t.C])) return true;
                        }
                    return false;
                };
                if (foreign(new List<Vec3> { ca, cb })) straightBad++;
                if (foreign(FoamDual.Arc3(ca, e.FilmPoint, cb, 16))) arcBad++;
            }
            Console.WriteLine(string.Format(CI, "interior edges crossing a foreign film: straight {0}, arc {1} (of {2})",
                straightBad, arcBad, d.Edges.Count(e => !e.IsStub)));
            return 0;
        }
        if (cmd == "debug")
        {
            var clock = Stopwatch.StartNew();
            MobiusMesher.Debug = (stage, mm) =>
            {
                Console.Write(string.Format(CI, "[{0,6} ms] ", clock.ElapsedMilliseconds));
                clock.Restart();
                var h = Remesher.EdgeHistogram(mm);
                int folds = 0;
                foreach (var kv in mm.EdgeTris())
                    if (kv.Value.Count >= 3 && kv.Value.Select(ti => FoamMesh.EdgeKey(mm.T[ti].Neg, mm.T[ti].Pos)).Distinct().Count() < kv.Value.Count) folds++;
                Console.Write("folds " + folds + "  ");
                var vol = mm.Volumes();
                Console.WriteLine(string.Format(CI, "{0,-9} tris {1,6} open {2,4} film {3,6} border {4,4} 4+ {5,3}  vol {6:F4} {7:F4} area {8:F4}",
                    stage, mm.T.Count, h[1], h[2], h[3], h[4] + h[5], vol[1], vol.Length > 2 ? vol[2] : 0, mm.TotalArea()));
            };
            var rnd = new Random(7);
            var c = new List<Vec3>(); var r = new List<double>();
            for (int i = 0; i < 12; i++)
            {
                c.Add(new Vec3(rnd.NextDouble() * 2.4, rnd.NextDouble() * 2.4, rnd.NextDouble() * 1.6));
                r.Add(0.5 + rnd.NextDouble() * 0.6);
            }
            ClusterPacker.Pack(c, r, 1000, 0.01);
            string info;
            clock.Restart();
            MobiusMesher.Build(c, r, 0.08, out info);
            return 0;
        }
        if (cmd == "tune")
        {
            double rA = 1, rB = 0.7, d = Math.Sqrt(1 + 0.49 - 0.7) * 0.8;
            foreach (var mom in new[] { 0.0, 0.8, 0.9, 0.95 })
            {
                string info;
                var mesh = MobiusMesher.Build(new List<Vec3> { new Vec3(0, 0, 0), new Vec3(d, 0, 0) }, new List<double> { rA, rB }, 0.1, out info);
                var s = new FoamSolver(mesh, new SolverSettings { Momentum = mom });
                var sw = Stopwatch.StartNew();
                Console.Write("momentum " + mom + ":");
                for (int i = 1; i <= 4000; i++)
                {
                    s.Step();
                    if (i == 250 || i == 500 || i == 1000 || i == 2000 || i == 4000)
                    {
                        Vec3 c; double fa, fb, fc;
                        FoamAnalysis.FitSphere(FoamAnalysis.PairVertices(s.Mesh, 0, 1), out c, out fa);
                        FoamAnalysis.FitSphere(FoamAnalysis.PairVertices(s.Mesh, 0, 2), out c, out fb);
                        FoamAnalysis.FitSphere(FoamAnalysis.PairVertices(s.Mesh, 1, 2), out c, out fc);
                        double g = fa * fb / (fa - fb);
                        Console.Write(string.Format(CI, "  [{0}] wall err {1:P1} area {2:F5}", i, Math.Abs(fc - g) / g, s.Area));
                    }
                }
                Console.WriteLine(string.Format(CI, "  ({0} ms)", sw.ElapsedMilliseconds));
            }
            return 0;
        }
        if (cmd == "borders")
        {
            double a = 0.62;
            var c = new List<Vec3> { new Vec3(a, a, a), new Vec3(a, -a, -a), new Vec3(-a, a, -a), new Vec3(-a, -a, a) };
            string info;
            var m = MobiusMesher.Build(c, new List<double> { 1, 1, 1, 1 }, 0.12, out info);
            Console.WriteLine(info);
            var kinds = new Dictionary<string, int>();
            foreach (var kv in m.EdgeTris())
            {
                if (kv.Value.Count < 3) continue;
                var pairs = kv.Value.Select(ti => Math.Min(m.T[ti].Neg, m.T[ti].Pos) + "" + Math.Max(m.T[ti].Neg, m.T[ti].Pos)).OrderBy(x => x);
                string k = string.Join(",", pairs);
                kinds[k] = kinds.ContainsKey(k) ? kinds[k] + 1 : 1;
            }
            foreach (var kv in kinds.OrderByDescending(x => x.Value)) Console.WriteLine(kv.Key + "  " + kv.Value);
            var vr = m.VertexRegions();
            Console.WriteLine("vertices touching 4+ regions: " + vr.Count(r => r.Count >= 4) + ", 5 regions: " + vr.Count(r => r.Count >= 5));
            return 0;
        }
        if (cmd == "trace")
        {
            var c = new List<Vec3>(); var r = new List<double>(); double h = 0.1;
            foreach (var line in File.ReadAllLines(Path.Combine(args[1], "inputs.txt")))
            {
                var p = line.Split(' ');
                if (p[0] == "cell") h = double.Parse(p[1], CI);
                if (p[0] == "bubble") { c.Add(new Vec3(double.Parse(p[1], CI), double.Parse(p[2], CI), double.Parse(p[3], CI))); r.Add(double.Parse(p[4], CI)); }
            }
            string info;
            var s = new FoamSolver(MobiusMesher.Build(c, r, h, out info), new SolverSettings { AsyncRearrange = Environment.GetEnvironmentVariable("ASYNC") != null });
            s.SetTargetRadii(r);
            double worstStepMs = 0; int worstStep = 0;
            var total = Stopwatch.StartNew();
            for (int i = 1; i <= int.Parse(args[2]); i++)
            {
                var stepClock = Stopwatch.StartNew();
                s.Step();
                if (stepClock.Elapsed.TotalMilliseconds > worstStepMs) { worstStepMs = stepClock.Elapsed.TotalMilliseconds; worstStep = i; }
                if (stepClock.Elapsed.TotalMilliseconds > 250)
                    Console.WriteLine(string.Format(CI, "   SLOW step {0}: {1:F0} ms{2}{3}{4}", i, stepClock.Elapsed.TotalMilliseconds,
                        s.LastRemesh != null ? " [remesh]" : "", (i - 1) % s.S.MaintainEvery == 0 ? " [maintain]" : "",
                        (i - 1) % s.S.RearrangeEvery == 0 ? " [rearrange check]" : ""));
                foreach (var l in s.RearrangeLog) Console.WriteLine("   REARRANGE " + l);
                s.RearrangeLog.Clear();
                string rm = s.LastRemesh != null ? string.Format(" REMESH s{0}/c{1}/f{2}", s.LastRemesh.Splits, s.LastRemesh.Collapses, s.LastRemesh.Flips) : "";
                s.LastRemesh = null;
                if (i > int.Parse(args[3]))
                    Console.WriteLine(string.Format(CI, "{0} area {1:F6} resid {2:F3} tris {3}{4}  max dev {5:F1}", i, s.Area, s.Residual, s.Mesh.T.Count, rm, FoamAnalysis.BorderAngles(s.Mesh).MaxAbsDev));
            }
            Console.WriteLine(string.Format(CI, "total {0:F1} s, slowest step {1:F0} ms (step {2}), rearrangements {3}", total.Elapsed.TotalSeconds, worstStepMs, worstStep, s.Rearrangements));
            return 0;
        }
        if (cmd == "worst")
        {
            var c = new List<Vec3>(); var r = new List<double>(); double h = 0.1;
            foreach (var line in File.ReadAllLines(Path.Combine(args[1], "inputs.txt")))
            {
                var p = line.Split(' ');
                if (p[0] == "cell") h = double.Parse(p[1], CI);
                if (p[0] == "bubble") { c.Add(new Vec3(double.Parse(p[1], CI), double.Parse(p[2], CI), double.Parse(p[3], CI))); r.Add(double.Parse(p[4], CI)); }
            }
            string info;
            var s = new FoamSolver(MobiusMesher.Build(c, r, h, out info), null);
            s.SetTargetRadii(r);
            int n = int.Parse(args[2]);
            for (int i = 0; i < n; i++) s.Step();
            var m = s.Mesh;
            Console.WriteLine(FoamAnalysis.Report(s));
            foreach (var ev in Rearranger.Detect(s)) Console.WriteLine("  event now: " + ev);
            {
                int folds = 0;
                foreach (var kv in m.EdgeTris())
                {
                    if (kv.Value.Count < 3) continue;
                    var pairs = kv.Value.Select(ti => FoamMesh.EdgeKey(m.T[ti].Neg, m.T[ti].Pos)).Distinct().Count();
                    if (pairs < kv.Value.Count) folds++;
                }
                Console.WriteLine("  fold edges (border edge with a repeated film): " + folds);
            }
            var et = m.EdgeTris();
            {
                var key = FoamMesh.EdgeKey(0, 1);
                Console.WriteLine("edge 308-319 tris: " + (et.ContainsKey(key) ? string.Join(",", et[key].Select(ti => ti + "(" + m.T[ti].A + "," + m.T[ti].B + "," + m.T[ti].C + " " + m.T[ti].Neg + "|" + m.T[ti].Pos + ")")) : "none"));
                foreach (var kv in et) if ((int)(kv.Key >> 32) == 318 || (int)(kv.Key & 0xffffffff) == 318)
                    Console.WriteLine("  edge at 318: " + (kv.Key >> 32) + "-" + (kv.Key & 0xffffffff) + " ntris " + kv.Value.Count);
            }
            for (int rep = 0; rep < 3; rep++)
            {
                double worst = 0; long wk = 0;
                foreach (var kv in et)
                {
                    if (kv.Value.Count != 3) continue;
                    int a = (int)(kv.Key >> 32), b = (int)(kv.Key & 0xffffffff);
                    Vec3 e = (m.V[b] - m.V[a]).Normalized(); Vec3 mid = (m.V[a] + m.V[b]) * 0.5;
                    var dirs = kv.Value.Select(ti => { var t = m.T[ti]; int o = t.A != a && t.A != b ? t.A : (t.B != a && t.B != b ? t.B : t.C); Vec3 d = m.V[o] - mid; return (d - e * Vec3.Dot(d, e)).Normalized(); }).ToList();
                    double dev = 0;
                    for (int x = 0; x < 3; x++) for (int y = x + 1; y < 3; y++) dev = Math.Max(dev, Math.Abs(Math.Acos(Math.Max(-1, Math.Min(1, Vec3.Dot(dirs[x], dirs[y])))) * 180 / Math.PI - 120));
                    if (dev > worst) { worst = dev; wk = kv.Key; }
                }
                int wa = (int)(wk >> 32), wb = (int)(wk & 0xffffffff);
                Console.WriteLine(string.Format(CI, "step {0}: worst border edge {1}-{2} dev {3:F1}, len {4:F4} (L {5:F4}), classes {6},{7}",
                    s.Steps, wa, wb, worst, (m.V[wa] - m.V[wb]).Length, s.EdgeLength, s.VertexClass(wa), s.VertexClass(wb)));
                foreach (int ti in et[wk])
                {
                    var t = m.T[ti];
                    int o = t.A != wa && t.A != wb ? t.A : (t.B != wa && t.B != wb ? t.B : t.C);
                    Console.WriteLine(string.Format(CI, "   tri {0} films {1}|{2} area {3:E2} opp v{4} class {5} dist to edge {6:F4}",
                        ti, t.Neg, t.Pos, m.TriArea(t), o, s.VertexClass(o), Vec3.Cross(m.V[o] - m.V[wa], (m.V[wb] - m.V[wa]).Normalized()).Length));
                }
                s.Step();
            }
            return 0;
        }
        if (cmd == "perf")
        {
            var c = new List<Vec3>(); var r = new List<double>(); double h = 0.1;
            foreach (var line in File.ReadAllLines(Path.Combine(args[1], "inputs.txt")))
            {
                var p = line.Split(' ');
                if (p[0] == "cell") h = double.Parse(p[1], CI);
                if (p[0] == "bubble") { c.Add(new Vec3(double.Parse(p[1], CI), double.Parse(p[2], CI), double.Parse(p[3], CI))); r.Add(double.Parse(p[4], CI)); }
            }
            string info;
            var sw = Stopwatch.StartNew();
            var s = new FoamSolver(MobiusMesher.Build(c, r, h, out info), new SolverSettings { RemeshEvery = Environment.GetEnvironmentVariable("NOREMESH") != null ? 0 : 10 });
            s.SetTargetRadii(r);
            Console.WriteLine("build " + sw.ElapsedMilliseconds + " ms, " + s.Mesh.T.Count + " tris");
            int n = args.Length > 2 ? int.Parse(args[2]) : 100;
            s.Step();
            sw.Restart();
            for (int i = 0; i < n; i++) s.Step();
            Console.WriteLine(string.Format(CI, "{0} steps: {1:F2} ms/step, final area {2:F6}", n, sw.ElapsedMilliseconds / (double)n, s.Area));
            sw.Restart();
            for (int i = 0; i < 20; i++) s.CorrectVolumes();
            Console.WriteLine(string.Format(CI, "  CorrectVolumes {0:F2} ms", sw.ElapsedMilliseconds / 20.0));
            sw.Restart();
            for (int i = 0; i < 20; i++) { var a = s.Mesh.TotalArea(); var v = s.Mesh.Volumes(); }
            Console.WriteLine(string.Format(CI, "  area+volumes {0:F2} ms", sw.ElapsedMilliseconds / 20.0));
            sw.Restart();
            for (int i = 0; i < 20; i++) s.NeedsRemesh();
            Console.WriteLine(string.Format(CI, "  NeedsRemesh {0:F2} ms", sw.ElapsedMilliseconds / 20.0));
            sw.Restart();
            for (int i = 0; i < 5; i++) FoamAnalysis.Report(s);
            Console.WriteLine(string.Format(CI, "  Report {0:F1} ms", sw.Elapsed.TotalMilliseconds / 5));
            sw.Restart();
            List<int> nds;
            for (int i = 0; i < 5; i++) FoamAnalysis.BorderChains(s.Mesh, out nds);
            Console.WriteLine(string.Format(CI, "  BorderChains {0:F1} ms", sw.Elapsed.TotalMilliseconds / 5));
            sw.Restart();
            s.Remesh();
            Console.WriteLine(string.Format(CI, "  Remesh (full) {0:F0} ms", sw.Elapsed.TotalMilliseconds));
            sw.Restart();
            s.Maintain();
            Console.WriteLine(string.Format(CI, "  Maintain {0:F0} ms", sw.Elapsed.TotalMilliseconds));
            sw.Restart();
            for (int i = 0; i < 5; i++) Remesher.FlipDelaunay(s.Mesh);
            Console.WriteLine(string.Format(CI, "  FlipDelaunay {0:F2} ms", sw.ElapsedMilliseconds / 5.0));
            return 0;
        }
        if (cmd == "remeshperf")
        {
            // Building blocks of the remesher on a relaxed fixture mesh (where rebuild time goes).
            List<double> rr;
            var s = LoadFixture(args[1], out rr, new SolverSettings { Rearrange = false });
            for (int i = 0; i < 100; i++) s.Step();
            var m = s.Mesh;
            Console.WriteLine("mesh " + m.V.Count + " verts, " + m.T.Count + " tris");
            Action<string, Action> time = (label, a) =>
            {
                a(); var sw = Stopwatch.StartNew(); for (int i = 0; i < 5; i++) a();
                Console.WriteLine(string.Format(CI, "  {0,-28} {1,8:F1} ms", label, sw.Elapsed.TotalMilliseconds / 5));
            };
            time("EdgeTris", () => m.EdgeTris());
            time("VertexRegions", () => m.VertexRegions());
            time("BorderVertices", () => Remesher.BorderVertices(m, m.EdgeTris()));
            time("Clean", () => m.Clone().Clean());
            double L = s.TargetEdge;
            time("SplitLong (1 pass, copy)", () => Remesher.SplitLong(m.Clone(), 4.0 / 3.0 * L, true, s.RegionScale, 1));
            time("CollapseShort (1 pass, copy)", () => Remesher.CollapseShort(m.Clone(), 0.8 * L, 4.0 / 3.0 * L, s.RegionScale, 1));
            time("FlipDelaunay (1 pass, copy)", () => Remesher.FlipDelaunay(m.Clone(), 1));
            time("Remesher.Run (1 it, copy)", () => Remesher.Run(m.Clone(), L, 1, s.RegionScale, 6));
            return 0;
        }
        if (cmd == "fit")
        {
            var c = new List<Vec3>(); var r = new List<double>(); double h = 0.1;
            foreach (var line in File.ReadAllLines(Path.Combine(args[1], "inputs.txt")))
            {
                var p = line.Split(' ');
                if (p[0] == "cell") h = double.Parse(p[1], CI);
                if (p[0] == "bubble") { c.Add(new Vec3(double.Parse(p[1], CI), double.Parse(p[2], CI), double.Parse(p[3], CI))); r.Add(double.Parse(p[4], CI)); }
            }
            string info;
            var s = new FoamSolver(MobiusMesher.Build(c, r, h, out info), new SolverSettings { Rearrange = false });
            s.SetTargetRadii(r);
            int n = int.Parse(args[2]);
            for (int i = 0; i < n; i++) s.Step();
            var fn = Rearranger.Fit(s, s.S.FitPrior);
            var m = s.Mesh;
            // Per bubble: fitted function value on its own outer film (should be ~0) and at its centroid (should be < 0).
            for (int k = 1; k <= m.BubbleCount; k++)
            {
                double outerRms = 0; int no = 0; double wallRms = 0; int nw = 0;
                Vec3 cen = Vec3.Zero; int nc = 0;
                foreach (var t in m.T)
                {
                    if (t.Neg != k && t.Pos != k) continue;
                    Vec3 x = (m.V[t.A] + m.V[t.B] + m.V[t.C]) / 3;
                    cen = cen + x; nc++;
                    int other = t.Neg == k ? t.Pos : t.Neg;
                    if (other == 0) { double f = fn.F(k, x); outerRms += f * f; no++; }
                    else { double f = fn.F(k, x) - fn.F(other, x); wallRms += f * f; nw++; }
                }
                cen = cen / nc;
                Console.WriteLine(string.Format(CI, "bubble {0,2}: A {1,8:F3} |B| {2,7:F3} D {3,8:F3}  outer rms {4:F4} (n{5}) wall rms {6:F4} (n{7})  f(centroid) {8:F3}  p {9:F2}",
                    k, fn.A[k - 1], fn.B[k - 1].Length, fn.D[k - 1], Math.Sqrt(outerRms / Math.Max(1, no)), no, Math.Sqrt(wallRms / Math.Max(1, nw)), nw, fn.F(k, cen), s.Pressure[k]));
            }
            var lo = new Vec3(-5, -5, -5); var hi = new Vec3(5, 5, 5);
            foreach (var p in m.V) { }
            string inf2;
            Vec3 l2 = new Vec3(m.V.Min(p => p.X), m.V.Min(p => p.Y), m.V.Min(p => p.Z)), h2 = new Vec3(m.V.Max(p => p.X), m.V.Max(p => p.Y), m.V.Max(p => p.Z));
            var rebuilt = MobiusMesher.Build(fn, l2 - new Vec3(0.2, 0.2, 0.2), h2 + new Vec3(0.2, 0.2, 0.2), s.TargetEdge, out inf2);
            var v0 = m.Volumes(); var v1 = rebuilt.Volumes();
            Console.WriteLine("rebuilt volumes / current: " + string.Join(" ", Enumerable.Range(1, m.BubbleCount).Select(k => (v1[k] / v0[k]).ToString("F2", CI))));
            return 0;
        }
        if (cmd == "rebuildperf")
        {
            var c = new List<Vec3>(); var r = new List<double>(); double h = 0.1;
            foreach (var line in File.ReadAllLines(Path.Combine(args[1], "inputs.txt")))
            {
                var p = line.Split(' ');
                if (p[0] == "cell") h = double.Parse(p[1], CI);
                if (p[0] == "bubble") { c.Add(new Vec3(double.Parse(p[1], CI), double.Parse(p[2], CI), double.Parse(p[3], CI))); r.Add(double.Parse(p[4], CI)); }
            }
            string info;
            var s = new FoamSolver(MobiusMesher.Build(c, r, h, out info), new SolverSettings { Rearrange = false });
            s.SetTargetRadii(r);
            for (int i = 0; i < int.Parse(args[2]); i++) s.Step();
            Console.WriteLine("mesh " + s.Mesh.T.Count + " tris");
            var sw = Stopwatch.StartNew();
            var fn = Rearranger.Fit(s, s.S.FitPrior);
            Console.WriteLine("fit " + sw.ElapsedMilliseconds + " ms");
            var clock = Stopwatch.StartNew();
            MobiusMesher.Debug = (stage, mm) => { Console.WriteLine(string.Format(CI, "  {0,-9} {1,6} ms  tris {2}", stage, clock.ElapsedMilliseconds, mm.T.Count)); clock.Restart(); };
            var m = s.Mesh;
            Vec3 lo = new Vec3(m.V.Min(p => p.X), m.V.Min(p => p.Y), m.V.Min(p => p.Z)), hi = new Vec3(m.V.Max(p => p.X), m.V.Max(p => p.Y), m.V.Max(p => p.Z));
            sw.Restart(); clock.Restart();
            var pad = new Vec3(2 * s.TargetEdge, 2 * s.TargetEdge, 2 * s.TargetEdge);
            double gf = args.Length > 3 ? double.Parse(args[3], CI) : 1;
            int its = args.Length > 4 ? int.Parse(args[4]) : 3;
            var mesh = MobiusMesher.Build(fn, lo - pad, hi + pad, s.TargetEdge, out info, s.RegionScale, gf, its);
            Console.WriteLine("build total " + sw.ElapsedMilliseconds + " ms: " + info);
            // Quality of the rebuilt mesh, then relax it a little and report again.
            var s2 = new FoamSolver(mesh, new SolverSettings { Rearrange = false });
            s2.SetTargetRadii(r);
            for (int i = 0; i < 150; i++) s2.Step();
            Console.WriteLine("after 150 steps: " + FoamAnalysis.Report(s2).Replace('\n', ' '));
            return 0;
        }
        if (cmd == "boxleak") { BoxLeak(args[1], int.Parse(args[2])); return 0; }
        if (cmd == "replaylive") { ReplayLive(args[1], args.Length > 2 ? int.Parse(args[2]) : 3000); return 0; }
        if (cmd == "live")
        {
            string which = args.Length > 1 ? args[1] : "all";
            if (which == "all" || which == "resize") LiveResize();
            if (which == "all" || which == "pull") LivePull();
            if (which == "all" || which == "add") LiveAdd();
            if (which == "addfix") AddFix();
            if (which == "addmany") AddMany();
            if (which == "all" || which == "pop") LivePop();
            if (which == "all" || which == "raft") LiveRaft();
            return 0;
        }
        if (cmd == "host") { HostTests(args.Length > 1 ? args[1] : "all"); return 0; }
        if (cmd == "big") { BigTests(args.Length > 1 ? args[1] : "all"); return 0; }
        if (cmd == "rebuilddebug") { RebuildDebug(args[1], int.Parse(args[2]), int.Parse(args[3])); return 0; }
        if (cmd == "failrepro") { FailRepro(args[1], int.Parse(args[2]), args.Length > 3 ? args[3] : "any"); return 0; }
        if (cmd == "lattice")
        {
            // harness lattice <SC|BCC|FCC|HCP|WP|Hex|all> [ball radius in spacings, default 2.2] [steps, default 3000]
            string which = args.Length > 1 ? args[1] : "all";
            double ballR = args.Length > 2 ? double.Parse(args[2], CI) : 2.2;
            int steps = args.Length > 3 ? int.Parse(args[3]) : 3000;
            double jitter = args.Length > 4 ? double.Parse(args[4], CI) : 0;
            var kinds = which == "all" ? new[] { LatticeKind.BCC, LatticeKind.WP, LatticeKind.FCC, LatticeKind.HCP, LatticeKind.SC }
                                       : new[] { (LatticeKind)Enum.Parse(typeof(LatticeKind), which, true) };
            foreach (var kind in kinds) LatticeTest(kind, ballR, steps, jitter);
            return 0;
        }
        if (cmd == "graded")
        {
            // harness graded [steps]: graded scatter in a ball of radius 5, base radius 0.9, point attractor at (-5,0,0)
            // (Near 0.35 -> Far 1.3 over 8 units) plus a little noise.
            int steps = args.Length > 1 ? int.Parse(args[1]) : 2000;
            var f = new SizeField { Near = 0.35, Far = 1.3, Falloff = 8, Noise = 0.15, NoiseScale = 3, Min = 0.2, Max = 3 };
            f.Points.Add(new Vec3(-5, 0, 0));
            List<Vec3> c; List<double> r;
            Seeding.Scatter(p => p.LengthSq <= 25, new Vec3(-5, -5, -5), new Vec3(5, 5, 5), 0.9, f, 3, 400, out c, out r);
            Console.WriteLine(string.Format(CI, "scatter: {0} bubbles, r {1:F2}..{2:F2}", c.Count, r.Min(), r.Max()));
            for (int b = 0; b < 5; b++)
            {
                double x0 = -5 + 2 * b, x1 = x0 + 2;
                var sel = Enumerable.Range(0, c.Count).Where(i => c[i].X >= x0 && c[i].X < x1).Select(i => r[i]).ToList();
                if (sel.Count > 0) Console.WriteLine(string.Format(CI, "  x {0,4:F0}..{1,3:F0}: {2,3} bubbles, mean r {3:F2}", x0, x1, sel.Count, sel.Average()));
            }
            ClusterPacker.Pack(c, r, 1000, 0.01);
            double h = Math.Max(r.Min() / 5, Math.Sqrt(r.Sum(x => 4 * Math.PI * x * x) / (0.433 * 90000)));
            string info;
            var s0 = new FoamSolver(MobiusMesher.Build(c, r, h, out info), new SolverSettings { Rearrange = true });
            s0.SetTargetRadii(r);
            Console.WriteLine(string.Format(CI, "  cell {0:F3}, {1} tris", h, s0.Mesh.T.Count));
            int rb = 0;
            for (int i = 0; i < steps; i++) { s0.Step(); rb += s0.RearrangeLog.Count(l => l.Contains("rebuilt")); s0.RearrangeLog.Clear(); }
            bool[] onHost; var piece = Contacts.Pieces(s0.Mesh, out onHost);
            Console.WriteLine(string.Format(CI, "  relaxed {0} steps, {1} rebuilds, pieces {2}", steps, rb, piece.Skip(1).Where(x => x > 0).Distinct().Count()));
            foreach (var l in FoamAnalysis.Report(s0).Split('\n').Skip(1).Take(3)) Console.WriteLine("    " + l);
            File.WriteAllText("graded.obj", FoamAnalysis.ToObj(s0.Mesh));
            return 0;
        }
        if (cmd == "packed")
        {
            // harness packed [ballR 3.5] [baseR 0.55] [noise 0.3] [steps 3000] [seed 1] [triBudget 200000]
            // A packed 3D foam for the macro renders (2026-12-06): blue-noise bubbles of similar, gently varying size
            // (value noise, no attractor) filling a ball, solved; writes packed_<seed>.obj. Looks like a scoop of real foam.
            double ballR = args.Length > 1 ? double.Parse(args[1], CI) : 3.5, baseR = args.Length > 2 ? double.Parse(args[2], CI) : 0.55;
            double noise = args.Length > 3 ? double.Parse(args[3], CI) : 0.3;
            int steps = args.Length > 4 ? int.Parse(args[4]) : 3000, seed = args.Length > 5 ? int.Parse(args[5]) : 1;
            int budget = args.Length > 6 ? int.Parse(args[6]) : 200000;
            var f = new SizeField { Noise = noise, NoiseScale = 2.5, Seed = seed, Min = 0.4, Max = 2.5 };
            List<Vec3> c; List<double> r;
            Seeding.Scatter(p => p.LengthSq <= ballR * ballR, new Vec3(-ballR, -ballR, -ballR), new Vec3(ballR, ballR, ballR), baseR, f, seed, 2000, out c, out r);
            ClusterPacker.Pack(c, r, 1000, 0.01);
            double h = Math.Max(r.Min() / 5, Math.Sqrt(r.Sum(x => 4 * Math.PI * x * x) / (0.433 * budget)));
            Console.WriteLine(string.Format(CI, "packed: {0} bubbles, r {1:F2}..{2:F2}, cell {3:F3}", c.Count, r.Min(), r.Max(), h));
            string info;
            var s0 = new FoamSolver(MobiusMesher.Build(c, r, h, out info), new SolverSettings { Rearrange = true });
            s0.SetTargetRadii(r);
            Console.WriteLine(string.Format(CI, "  {0} tris", s0.Mesh.T.Count));
            var sw = System.Diagnostics.Stopwatch.StartNew(); int rb = 0;
            for (int i = 0; i < steps; i++)
            {
                s0.Step(); rb += s0.RearrangeLog.Count(l => l.Contains("rebuilt")); s0.RearrangeLog.Clear();
                if ((i + 1) % 250 == 0) Console.WriteLine(string.Format(CI, "  step {0}: area {1:F3}, {2} rebuilds, {3:F0} s", i + 1, s0.Area, rb, sw.Elapsed.TotalSeconds));
            }
            foreach (var l in FoamAnalysis.Report(s0).Split('\n').Skip(1).Take(3)) Console.WriteLine("    " + l);
            File.WriteAllText("packed_" + seed + ".obj", FoamAnalysis.ToObj(s0.Mesh));
            return 0;
        }
        if (cmd == "age")
        {
            // harness age <outDir> [ballR 2.5] [baseR 0.4] [noise 0.45] [kappa 0.002] [maxSteps 12000] [every 25] [seed 1] [triBudget 120000] [leak 0]
            // Foam ageing (2026-12-07): a packed ball of foam relaxed at fixed volumes, then gas diffusion on
            // (SolverSettings.Coarsening): small bubbles shrink and vanish, big ones grow. Frames every `every` steps go to
            // <outDir>/cache (m*.bin + index.txt, the format render/macro_anim.py reads) until a quarter of the bubbles are left;
            // also writes age_start.obj / age_end.obj and a size log (age.log: step, bubbles alive, mean / max radius).
            string od = args[1];
            double ballR = args.Length > 2 ? double.Parse(args[2], CI) : 2.5, baseR = args.Length > 3 ? double.Parse(args[3], CI) : 0.4;
            double noise = args.Length > 4 ? double.Parse(args[4], CI) : 0.45, kappa = args.Length > 5 ? double.Parse(args[5], CI) : 0.002;
            int maxSteps = args.Length > 6 ? int.Parse(args[6]) : 12000, every = args.Length > 7 ? int.Parse(args[7]) : 25;
            int seed = args.Length > 8 ? int.Parse(args[8]) : 1, budget = args.Length > 9 ? int.Parse(args[9]) : 120000;
            double leak = args.Length > 10 ? double.Parse(args[10], CI) : 0;
            string cache = Path.Combine(od, "cache");
            Directory.CreateDirectory(cache);
            var f = new SizeField { Noise = noise, NoiseScale = 2.0, Seed = seed, Min = 0.35, Max = 2.8 };
            List<Vec3> c; List<double> r;
            Seeding.Scatter(p => p.LengthSq <= ballR * ballR, new Vec3(-ballR, -ballR, -ballR), new Vec3(ballR, ballR, ballR), baseR, f, seed, 2000, out c, out r);
            ClusterPacker.Pack(c, r, 1000, 0.01);
            double h = Math.Max(r.Min() / 5, Math.Sqrt(r.Sum(x => 4 * Math.PI * x * x) / (0.433 * budget)));
            string info;
            var s0 = new FoamSolver(MobiusMesher.Build(c, r, h, out info), new SolverSettings { Rearrange = true });
            s0.SetTargetRadii(r);
            var log = new System.Text.StringBuilder();
            Action<string> say = l => { Console.WriteLine(l); log.AppendLine(l); File.WriteAllText(Path.Combine(od, "age.log"), log.ToString()); };
            say(string.Format(CI, "age: {0} bubbles, r {1:F2}..{2:F2}, cell {3:F3}, {4} tris, kappa {5}, leak {6}", c.Count, r.Min(), r.Max(), h, s0.Mesh.T.Count, kappa, leak));
            var sw = System.Diagnostics.Stopwatch.StartNew();
            for (int i = 0; i < 1500; i++) { s0.Step(); s0.RearrangeLog.Clear(); }
            say(string.Format(CI, "  relaxed at fixed volume: area {0:F3}, {1} rearrangements, {2:F0} s", s0.Area, s0.Rearrangements, sw.Elapsed.TotalSeconds));
            File.WriteAllText(Path.Combine(od, "age_start.obj"), FoamAnalysis.ToObj(s0.Mesh));
            s0.S.Coarsening = kappa; s0.S.OuterLeak = leak;
            int alive0 = c.Count, frame = 0;
            var idx = new System.Text.StringBuilder();
            Func<int> alive = () => s0.Mesh.BubbleCount - s0.DeadBubbles.Count;
            for (int i = 0; i <= maxSteps; i++)
            {
                if (i % every == 0)
                {
                    var m = s0.Mesh;
                    string fn = string.Format("m{0:00000}.bin", frame);
                    using (var bw = new BinaryWriter(File.Create(Path.Combine(cache, fn))))
                    {
                        bw.Write(m.BubbleCount); bw.Write(m.V.Count); bw.Write(m.T.Count);
                        foreach (var v in m.V) { bw.Write((float)v.X); bw.Write((float)v.Y); bw.Write((float)v.Z); }
                        foreach (var t in m.T) { bw.Write(t.A); bw.Write(t.B); bw.Write(t.C); bw.Write((short)t.Neg); bw.Write((short)t.Pos); }
                    }
                    var mn = new Vec3(double.MaxValue, double.MaxValue, double.MaxValue); var mx = mn * -1;
                    foreach (var v in m.V) { mn = Vec3.Min(mn, v); mx = Vec3.Max(mx, v); }
                    idx.AppendLine(string.Format(CI, "{0} {1} {2} {3} {4} {5} {6} {7}", frame, fn, mn.X, mn.Y, mn.Z, mx.X, mx.Y, mx.Z));
                    File.WriteAllText(Path.Combine(cache, "index.txt"), idx.ToString());
                    frame++;
                }
                if (i % 250 == 0)
                {
                    var rr = new List<double>();
                    for (int k = 1; k <= s0.Mesh.BubbleCount; k++) if (!s0.IsDead(k)) rr.Add(Math.Pow(3 * s0.TargetVolume[k] / (4 * Math.PI), 1.0 / 3));
                    say(string.Format(CI, "  step {0}: {1} bubbles alive, mean r {2:F3}, max r {3:F3}, total gas {4:F2}, area {5:F2}, {6} rearr, {7} tris, {8:F0} s",
                        i, rr.Count, rr.Average(), rr.Max(), rr.Sum(x => 4.18879 * x * x * x), s0.Area, s0.Rearrangements, s0.Mesh.T.Count, sw.Elapsed.TotalSeconds));
                }
                if (alive() <= alive0 / 4) { say("  stop: a quarter of the bubbles left at step " + i); break; }
                s0.Step(); s0.RearrangeLog.Clear();
            }
            File.WriteAllText(Path.Combine(od, "age_end.obj"), FoamAnalysis.ToObj(s0.Mesh));
            foreach (var l in FoamAnalysis.Report(s0).Split('\n').Skip(1).Take(3)) say("    " + l);
            say(string.Format(CI, "  {0} frames, {1} bubbles aged away, {2:F0} s", frame, s0.AgedAway, sw.Elapsed.TotalSeconds));
            return 0;
        }
        if (cmd == "film") return Film(args);
        if (cmd == "scene")
        {
            // harness scene <name> <out.obj> [centreRatio 1.0] [steps 3000] [cell 0.06]
            // Geometry-primer scenes (2026-12-07): equal bubbles in the classic arrangements.
            //   plate<n>  (n 0..7): a centre dome on a plate (z = 0) + a ring of n equal domes; n 0 = the single dome.
            //   tetra / octa / cube / icosa: a free centre bubble + neighbours at that polyhedron's vertices. The centre
            //   cell becomes the DUAL polyhedron (octa -> cube, cube -> octahedron?, icosa -> dodecahedron) when Plateau allows.
            // centreRatio scales the centre bubble's radius. Reports the centre's face count and junction angles.
            string name = args[1], outObj = args[2];
            double cr = args.Length > 3 ? double.Parse(args[3], CI) : 1.0;
            int steps = args.Length > 4 ? int.Parse(args[4]) : 3000;
            double cell = args.Length > 5 ? double.Parse(args[5], CI) : 0.06;
            var c = new List<Vec3>(); var r = new List<double>(); HostSurface host = null;
            double R = 1.0;
            if (name.StartsWith("plate"))
            {
                int n = int.Parse(name.Substring(5));
                host = new PlaneHost(new Vec3(0, 0, 0), new Vec3(0, 0, 1));
                c.Add(new Vec3(0, 0, 0)); r.Add(R * cr);
                // dome radius is 2^(1/3) R; neighbouring domes meet when centres are ~1.7 x that apart
                double rd = Math.Pow(2, 1.0 / 3) * R * (1 + cr) / 2;                       // mean dome radius, centre to ring
                double d = n == 0 ? 0 : 1.7 * rd * Math.Max(1, 1 / (2 * Math.Sin(Math.PI / Math.Max(n, 2))));
                for (int i = 0; i < n; i++) { double a = 2 * Math.PI * i / n; c.Add(new Vec3(d * Math.Cos(a), d * Math.Sin(a), 0)); r.Add(R); }
            }
            else
            {
                List<Vec3> dirs;
                double t = (1 + Math.Sqrt(5)) / 2;
                if (name == "tetra") dirs = new List<Vec3> { new Vec3(1, 1, 1), new Vec3(1, -1, -1), new Vec3(-1, 1, -1), new Vec3(-1, -1, 1) };
                else if (name == "octa") dirs = new List<Vec3> { new Vec3(1, 0, 0), new Vec3(-1, 0, 0), new Vec3(0, 1, 0), new Vec3(0, -1, 0), new Vec3(0, 0, 1), new Vec3(0, 0, -1) };
                else if (name == "cube") { dirs = new List<Vec3>(); for (int i = 0; i < 8; i++) dirs.Add(new Vec3((i & 1) * 2 - 1, (i & 2) - 1, (i & 4) / 2 - 1)); }
                else if (name == "icosa")
                {
                    dirs = new List<Vec3>();
                    foreach (int s1 in new[] { -1, 1 }) foreach (int s2 in new[] { -1, 1 })
                        { dirs.Add(new Vec3(0, s1, s2 * t)); dirs.Add(new Vec3(s1, s2 * t, 0)); dirs.Add(new Vec3(s2 * t, 0, s1)); }
                }
                else { Console.WriteLine("unknown scene " + name); return 1; }
                c.Add(new Vec3(0, 0, 0)); r.Add(R * cr);
                double d = R * (1 + cr) * 0.95;
                foreach (var u in dirs) { c.Add(u * (d / u.Length)); r.Add(R); }
            }
            ClusterPacker.Pack(c, r, 300, 0.01);
            string info;
            var sc = new FoamSolver(MobiusMesher.Build(c, r, cell, out info, host), new SolverSettings { Rearrange = true }) { Host = host };
            sc.SetTargetRadii(r);
            var sw = System.Diagnostics.Stopwatch.StartNew();
            for (int i = 0; i < steps; i++) { sc.Step(); sc.RearrangeLog.Clear(); }
            var g = Measure(sc.Mesh, sc.Pressure);
            var cg = g.ContainsKey(1) ? g[1] : null;
            var nb = new HashSet<int>();
            foreach (var tt in sc.Mesh.T) { if (tt.Neg == 1 && tt.Pos > 0) nb.Add(tt.Pos); if (tt.Pos == 1 && tt.Neg > 0) nb.Add(tt.Neg); }
            Console.WriteLine(string.Format(CI, "scene {0} (centre x{1}): {2} bubbles, {3} tris, {4} rearrangements, {5:F0} s; centre touches {6} bubbles, plate {7}",
                name, cr, c.Count, sc.Mesh.T.Count, sc.Rearrangements, sw.Elapsed.TotalSeconds, nb.Count, sc.Mesh.T.Any(tt => (tt.Neg == 1 || tt.Pos == 1) && FoamMesh.IsSolid(tt)) ? "yes" : "no"));
            foreach (var l in FoamAnalysis.Report(sc).Split('\n').Skip(1).Take(3)) Console.WriteLine("    " + l);
            File.WriteAllText(outObj, FoamAnalysis.ToObj(sc.Mesh));
            return 0;
        }
        if (cmd == "msval")
        {
            // harness msval <outDir> [ballR 3.0] [baseR 0.4] [noise 0.45] [kappa 0.0002] [seed 1] [triBudget 150000]
            // Validates foam ageing against MacPherson & Srolovitz (2007), Nature 446: for a cell D fully surrounded by
            // other cells, dV/dt = -2 pi mu gamma (L(D) - M(D)/6), L = mean width, M = triple-line length. In our units
            // (gamma 1, p = 2 H with H the average mean curvature, flux kappa x area x dp) that reads
            //   sum_j A_ij (p_i - p_j) = 2 Int H dA = 4 pi (L - l/12)      (the 1/12 vs 1/6 is only L's normalisation)
            // Left side: the solver's pressures (what Age() uses). Right side: geometry only: L = (1/2pi) x the polyhedral
            // integral mean curvature, 1/2 sum over the cell's edges of length x signed exterior dihedral angle (exact
            // mean width of the polyhedron, convex or not), l = the cell's border length, 120 degree borders assumed.
            // Snapshots: relaxed (no ageing), then during ageing; also the measured volume change over the next 100 steps.
            string od = args[1]; Directory.CreateDirectory(od);
            double ballR = args.Length > 2 ? double.Parse(args[2], CI) : 3.0, baseR = args.Length > 3 ? double.Parse(args[3], CI) : 0.4;
            double noise = args.Length > 4 ? double.Parse(args[4], CI) : 0.45, kappa = args.Length > 5 ? double.Parse(args[5], CI) : 0.0002;
            int seed = args.Length > 6 ? int.Parse(args[6]) : 1, budget = args.Length > 7 ? int.Parse(args[7]) : 150000;
            var f = new SizeField { Noise = noise, NoiseScale = 2.0, Seed = seed, Min = 0.35, Max = 2.8 };
            List<Vec3> c; List<double> r;
            Seeding.Scatter(p => p.LengthSq <= ballR * ballR, new Vec3(-ballR, -ballR, -ballR), new Vec3(ballR, ballR, ballR), baseR, f, seed, 2000, out c, out r);
            ClusterPacker.Pack(c, r, 1000, 0.01);
            double h = Math.Max(r.Min() / 5, Math.Sqrt(r.Sum(x => 4 * Math.PI * x * x) / (0.433 * budget)));
            string info;
            var s0 = new FoamSolver(MobiusMesher.Build(c, r, h, out info), new SolverSettings { Rearrange = true });
            s0.SetTargetRadii(r);
            var rep = new System.Text.StringBuilder();
            Action<string> say = l => { Console.WriteLine(l); rep.AppendLine(l); File.WriteAllText(Path.Combine(od, "msval.txt"), rep.ToString()); };
            say(string.Format(CI, "msval: {0} bubbles, cell {1:F3}, {2} tris, kappa {3}", c.Count, h, s0.Mesh.T.Count, kappa));
            var csv = new System.Text.StringBuilder("snapshot,bubble,faces,volume,area,border_len,mean_width,rate_solver,rate_ms,border_angle_mean,measured_rate\n");

            // Sphere check of the conventions: 4 pi L for a ball = 4 pi (2R) = 8 pi R = (2/R) 4 pi R^2.
            var sph = MobiusMesher.Build(new List<Vec3> { new Vec3(0, 0, 0) }, new List<double> { 1.0 }, 0.05, out info);
            var sm = Measure(sph, new double[] { 0, 2.0 });
            say(string.Format(CI, "  sphere r 1 (mesh): 4 pi L = {0:F4} vs 8 pi = {1:F4} ({2:+0.00;-0.00} %); Young-Laplace side {3:F4}",
                4 * Math.PI * sm[1].L, 8 * Math.PI, 100 * (4 * Math.PI * sm[1].L / (8 * Math.PI) - 1), sm[1].RateSolver));

            var sw = System.Diagnostics.Stopwatch.StartNew();
            for (int i = 0; i < 2000; i++) { s0.Step(); s0.RearrangeLog.Clear(); }
            say(string.Format(CI, "  relaxed 2000 steps: {0} rearrangements, {1:F0} s", s0.Rearrangements, sw.Elapsed.TotalSeconds));
            string[] names = { "relaxed", "ageing+300", "ageing+1200" };
            int[] at = { 0, 300, 1200 };
            int aged = 0;
            for (int snap = 0; snap < names.Length; snap++)
            {
                if (snap > 0) { s0.S.Coarsening = kappa; while (aged < at[snap]) { s0.Step(); s0.RearrangeLog.Clear(); aged++; } }
                var m = s0.Mesh;
                var res = Measure(m, s0.Pressure);
                // measured: actual target-volume change over the next 100 ageing steps (whole loop: Age + volume enforcement)
                var v0 = (double[])s0.TargetVolume.Clone();
                var meas = new Dictionary<int, double>();
                if (snap > 0)
                {
                    int alive0 = m.BubbleCount;
                    for (int i = 0; i < 100; i++) { s0.Step(); s0.RearrangeLog.Clear(); aged++; }
                    foreach (var kv in res) if (!s0.IsDead(kv.Key) && s0.Mesh.BubbleCount == alive0) meas[kv.Key] = -(s0.TargetVolume[kv.Key] - v0[kv.Key]) / (100 * kappa);
                }
                var inner = res.Values.Where(q => q.Interior && q.BadEdges == 0).ToList();
                foreach (var q in inner)
                    csv.AppendLine(string.Format(CI, "{0},{1},{2},{3:G6},{4:G6},{5:G6},{6:G6},{7:G6},{8:G6},{9:F2},{10}", names[snap], q.Id, q.Faces, q.Volume, q.Area,
                        q.BorderLen, q.L, q.RateSolver, q.RateMS, q.BorderAngle, meas.ContainsKey(q.Id) ? meas[q.Id].ToString("G6", CI) : ""));
                File.WriteAllText(Path.Combine(od, "msval.csv"), csv.ToString());
                // agreement: relative to the typical |rate| (rates cross zero, so per-bubble % errors blow up near 0)
                double scale = Math.Sqrt(inner.Average(q => q.RateMS * q.RateMS));
                var err = inner.Select(q => (q.RateSolver - q.RateMS) / scale).ToList();
                double mx = inner.Average(q => q.RateMS), my = inner.Average(q => q.RateSolver);
                double sxy = inner.Sum(q => (q.RateMS - mx) * (q.RateSolver - my)), sxx = inner.Sum(q => (q.RateMS - mx) * (q.RateMS - mx)), syy = inner.Sum(q => (q.RateSolver - my) * (q.RateSolver - my));
                int signOk = inner.Count(q => Math.Sign(q.RateSolver) == Math.Sign(q.RateMS));
                say(string.Format(CI, "  [{0}] {1} interior bubbles ({2} skipped: odd edges): slope {3:F3}, r {4:F4}, rms diff {5:F3} of rms rate, same sign {6}/{1}, border angle {7:F2} deg",
                    names[snap], inner.Count, res.Values.Count(q => q.Interior && q.BadEdges > 0), sxy / sxx, sxy / Math.Sqrt(sxx * syy), Math.Sqrt(err.Average(e => e * e)), signOk,
                    inner.Average(q => q.BorderAngle)));
                if (meas.Count > 0)
                {
                    var pm = inner.Where(q => meas.ContainsKey(q.Id)).ToList();
                    double e2 = Math.Sqrt(pm.Average(q => Math.Pow((meas[q.Id] - q.RateMS) / scale, 2)));
                    say(string.Format(CI, "      measured volume change (next 100 steps) vs MS: rms diff {0:F3} of rms rate ({1} bubbles)", e2, pm.Count));
                }
                // 3D von Neumann by face count: normalised growth G = -rate / V^(1/3) (grows if > 0), mean per F; zero crossing
                var byF = inner.GroupBy(q => q.Faces).OrderBy(g => g.Key).Select(g => new { F = g.Key, n = g.Count(), G = g.Average(q => -q.RateMS / Math.Pow(q.Volume, 1.0 / 3)) }).ToList();
                say("      F: " + string.Join("  ", byF.Select(b => string.Format(CI, "{0}:{1:+0.0;-0.0}(n{2})", b.F, b.G, b.n))));
                double fx = inner.Average(q => (double)q.Faces), gy = inner.Average(q => -q.RateMS / Math.Pow(q.Volume, 1.0 / 3));
                double bxy = inner.Sum(q => (q.Faces - fx) * (-q.RateMS / Math.Pow(q.Volume, 1.0 / 3) - gy)), bxx = inner.Sum(q => (q.Faces - fx) * (q.Faces - fx));
                say(string.Format(CI, "      linear fit G(F): zero crossing at F = {0:F1}", fx - gy / (bxy / bxx)));
            }
            File.WriteAllText(Path.Combine(od, "msval_end.obj"), FoamAnalysis.ToObj(s0.Mesh));
            return 0;
        }
        if (cmd == "stepcheck")
        {
            // harness stepcheck [n 40] [cell 0.1] [steps 600] [seed 1]: the same solve with SolverSettings.Threads 1 and 0 (all
            // cores), rearrangements on; every 100 steps positions + area must match exactly. Prints ms/step for both.
            int n = args.Length > 1 ? int.Parse(args[1]) : 40;
            double cell = args.Length > 2 ? double.Parse(args[2], CI) : 0.1;
            int steps = args.Length > 3 ? int.Parse(args[3]) : 600, seed = args.Length > 4 ? int.Parse(args[4]) : 1;
            var rnd = new Random(seed);
            var c = new List<Vec3>(); var r = new List<double>();
            for (int i = 0; i < n; i++) { r.Add(0.2 + 0.8 * Math.Pow(rnd.NextDouble(), 2)); c.Add(new Vec3(rnd.NextDouble() * 4, rnd.NextDouble() * 4, rnd.NextDouble() * 2)); }
            ClusterPacker.Pack(c, r, 600, 0.01);
            string info;
            var m0 = MobiusMesher.Build(c, r, cell, out info);
            var solvers = new FoamSolver[2];
            var ms = new double[2];
            for (int q = 0; q < 2; q++)
            {
                solvers[q] = new FoamSolver(FoamAnalysis.FromObj(FoamAnalysis.ToObj(m0)), new SolverSettings { Rearrange = true, Threads = q == 0 ? 1 : 0 });
                solvers[q].SetTargetRadii(r);
            }
            Console.WriteLine(string.Format(CI, "stepcheck: {0} bubbles, {1} tris", n, m0.T.Count));
            bool ok = true;
            for (int blk = 0; blk < steps / 100 && ok; blk++)
            {
                for (int q = 0; q < 2; q++)
                {
                    var sw = System.Diagnostics.Stopwatch.StartNew();
                    for (int i = 0; i < 100; i++) solvers[q].Step();
                    ms[q] += sw.Elapsed.TotalMilliseconds;
                }
                var a = solvers[0]; var b = solvers[1];
                int diff = 0;
                if (a.Mesh.V.Count != b.Mesh.V.Count) diff = -1;
                else for (int i = 0; i < a.Mesh.V.Count; i++) if (a.Mesh.V[i].X != b.Mesh.V[i].X || a.Mesh.V[i].Y != b.Mesh.V[i].Y || a.Mesh.V[i].Z != b.Mesh.V[i].Z) diff++;
                ok = diff == 0 && a.Area == b.Area;
                Console.WriteLine(string.Format(CI, "  step {0}: area {1:F6} / {2:F6}, {3} tris, {4} rearr, {5}", a.Steps, a.Area, b.Area, a.Mesh.T.Count, a.Rearrangements,
                    ok ? "identical" : (diff < 0 ? "vertex counts differ" : diff + " vertices differ")));
            }
            Console.WriteLine(string.Format(CI, "{0}: serial {1:F1} ms/step, threaded {2:F1} ms/step ({3:F2}x; includes rebuilds/remesh)",
                ok ? "IDENTICAL" : "DIFFERENT", ms[0] / solvers[0].Steps, ms[1] / solvers[1].Steps, ms[0] / ms[1]));
            Console.WriteLine("  serial:   " + solvers[0].Prof.Report());
            Console.WriteLine("  threaded: " + solvers[1].Prof.Report());
            return 0;
        }
        if (cmd == "chopcheck")
        {
            // harness chopcheck [n 120] [cell 0.067] [seed 1]: the mesher serial vs threaded (MobiusMesher.Threads) on the same
            // random cluster; meshes must match exactly; prints per-stage times for both.
            int n = args.Length > 1 ? int.Parse(args[1]) : 120;
            double cell = args.Length > 2 ? double.Parse(args[2], CI) : 0.067;
            int seed = args.Length > 3 ? int.Parse(args[3]) : 1;
            var rnd = new Random(seed);
            var c = new List<Vec3>(); var r = new List<double>();
            for (int i = 0; i < n; i++) { r.Add(0.12 + 1.0 * Math.Pow(rnd.NextDouble(), 2)); c.Add(new Vec3(rnd.NextDouble() * 5, rnd.NextDouble() * 7, rnd.NextDouble() * 2)); }
            ClusterPacker.Pack(c, r, 600, 0.01);
            FoamMesh[] res = new FoamMesh[2];
            foreach (int threads in new[] { 1, Environment.ProcessorCount })
            {
                MobiusMesher.Threads = threads; Remesher.ProfReset();
                var st = new System.Text.StringBuilder();
                var sw = System.Diagnostics.Stopwatch.StartNew(); long last = 0;
                MobiusMesher.StageTimer = name => { st.Append(name).Append(' ').Append(sw.ElapsedMilliseconds - last).Append(" ms  "); last = sw.ElapsedMilliseconds; };
                string info;
                res[threads == 1 ? 0 : 1] = MobiusMesher.Build(c, r, cell, out info);
                MobiusMesher.StageTimer = null;
                Console.WriteLine(string.Format(CI, "threads {0,2}: {1} ms total  ({2})  {3} tris", threads, sw.ElapsedMilliseconds, st.ToString().Trim(), res[threads == 1 ? 0 : 1].T.Count)); Console.WriteLine("    remesher: " + Remesher.ProfReport());
            }
            MobiusMesher.Threads = Environment.ProcessorCount;
            var a = res[0]; var b = res[1];
            bool same = a.V.Count == b.V.Count && a.T.Count == b.T.Count;
            int diffV = 0, diffT = 0;
            if (same)
            {
                for (int i = 0; i < a.V.Count; i++) if (a.V[i].X != b.V[i].X || a.V[i].Y != b.V[i].Y || a.V[i].Z != b.V[i].Z) diffV++;
                for (int i = 0; i < a.T.Count; i++) { var p = a.T[i]; var q = b.T[i]; if (p.A != q.A || p.B != q.B || p.C != q.C || p.Neg != q.Neg || p.Pos != q.Pos) diffT++; }
            }
            Console.WriteLine(same && diffV == 0 && diffT == 0 ? "IDENTICAL" : string.Format("DIFFERENT: V {0}/{1}, T {2}/{3}, {4} verts and {5} tris differ", a.V.Count, b.V.Count, a.T.Count, b.T.Count, diffV, diffT));
            return 0;
        }
        if (cmd == "cull")
        {
            // harness cull [ballR 4.5] [baseR 0.5] [cullR 0.6] [rounds 3] [seed 1] [triBudget 250000]
            // Interior foam for macro close-ups (2026-12-06): a big blue-noise cluster, small bubbles inside growing to
            // large ones outside (point attractor at the centre), relaxed with Gather on so it packs tight; then the
            // large outer bubbles are popped (a bubble with outer film pops into outside air; its walls become its
            // neighbours' outer films) and the foam re-settles, `rounds` times. Writes cull_<seed>.obj (+ _gathered).
            double ballR = args.Length > 1 ? double.Parse(args[1], CI) : 4.5, baseR = args.Length > 2 ? double.Parse(args[2], CI) : 0.5;
            double cullR = args.Length > 3 ? double.Parse(args[3], CI) : 0.6;
            int rounds = args.Length > 4 ? int.Parse(args[4]) : 3, seed = args.Length > 5 ? int.Parse(args[5]) : 1;
            int budget = args.Length > 6 ? int.Parse(args[6]) : 250000;
            var f = new SizeField { Near = 0.6, Far = 1.8, Falloff = ballR, Noise = 0.2, NoiseScale = 2.5, Seed = seed, Min = 0.3, Max = 3 };
            f.Points.Add(Vec3.Zero);
            List<Vec3> c; List<double> r;
            Seeding.Scatter(p => p.LengthSq <= ballR * ballR, new Vec3(-ballR, -ballR, -ballR), new Vec3(ballR, ballR, ballR), baseR, f, seed, 3000, out c, out r);
            ClusterPacker.Pack(c, r, 1000, 0.01);
            double h = Math.Max(r.Min() / 5, Math.Sqrt(r.Sum(x => 4 * Math.PI * x * x) / (0.433 * budget)));
            Console.WriteLine(string.Format(CI, "cull: {0} bubbles, r {1:F2}..{2:F2} (cull outer > {3:F2}), cell {4:F3}", c.Count, r.Min(), r.Max(), cullR, h));
            string info;
            var s0 = new FoamSolver(MobiusMesher.Build(c, r, h, out info), new SolverSettings { Rearrange = true, Gather = 0.3, GatherTo = Vec3.Zero });
            s0.SetTargetRadii(r);
            var sw = System.Diagnostics.Stopwatch.StartNew();
            Action<int, string> run = (n, what) =>
            {
                int rb = 0;
                for (int i = 0; i < n; i++) { s0.Step(); rb += s0.RearrangeLog.Count(l => l.Contains("rebuilt")); s0.RearrangeLog.Clear(); }
                Console.WriteLine(string.Format(CI, "  {0}: {1} steps, {2} rebuilds, area {3:F3}, {4} tris, {5:F0} s", what, n, rb, s0.Area, s0.Mesh.T.Count, sw.Elapsed.TotalSeconds));
            };
            run(2000, "gathered relax");
            s0.S.Gather = 0; run(600, "gather off");
            File.WriteAllText("cull_" + seed + "_gathered.obj", FoamAnalysis.ToObj(s0.Mesh));
            for (int round = 1; round <= rounds; round++)
            {
                var outer = new HashSet<int>();
                foreach (var t in s0.Mesh.T) { if (t.Neg == 0 && t.Pos > 0) outer.Add(t.Pos); if (t.Pos == 0 && t.Neg > 0) outer.Add(t.Neg); }
                var pop = outer.Where(k => k - 1 < r.Count && r[k - 1] > cullR && !s0.IsDead(k)).ToList();
                if (pop.Count == 0) { Console.WriteLine("  round " + round + ": no large outer bubbles left"); break; }
                foreach (int k in pop) s0.RequestPop(k);
                int guard = 0; while (s0.PendingPops > 0 && guard++ < 5000) { s0.Step(); s0.RearrangeLog.Clear(); }
                run(800, "round " + round + ": popped " + pop.Count + " of " + outer.Count + " outer bubbles");
            }
            run(1000, "final relax");
            foreach (var l in FoamAnalysis.Report(s0).Split('\n').Skip(1).Take(3)) Console.WriteLine("    " + l);
            File.WriteAllText("cull_" + seed + ".obj", FoamAnalysis.ToObj(s0.Mesh));
            return 0;
        }
        if (cmd == "gravity")
        {
            // A small bubble stuck high on the flank of a dome on a plane. gravity <g> [stepsOn] [stepsOff]
            double g = double.Parse(args[1], CI);
            int on = args.Length > 2 ? int.Parse(args[2]) : 2000, off = args.Length > 3 ? int.Parse(args[3]) : 1000;
            var plane = new PlaneHost(Vec3.Zero, new Vec3(0, 0, 1));
            var c = new List<Vec3> { new Vec3(0, 0, 0.2), new Vec3(1.15, 0, 1.25) };
            var r = new List<double> { 1.0, 0.5 };
            string info;
            var s = new FoamSolver(MobiusMesher.Build(c, r, 0.1, out info, plane), new SolverSettings()) { Host = plane };
            s.SetTargetRadii(r);
            Run(s, 600, "settle, no gravity");
            Func<string> where = () =>
            {
                var cen = s.Centroids();
                bool[] onHost; var piece = Contacts.Pieces(s.Mesh, out onHost);
                bool foot = s.Mesh.T.Any(t => FoamMesh.IsSolid(t) && (t.Neg == 2 || t.Pos == 2));
                return string.Format(CI, "small bubble centroid z {0:F3}{1}", cen[2].Z, foot ? " (touching the plane)" : "");
            };
            Console.WriteLine("  " + where());
            s.S.Gravity = g;
            for (int i = 0; i < on; i += 500) Run(s, 500, "gravity " + g);
            Console.WriteLine("  with gravity: " + where());
            s.S.Gravity = 0;
            for (int i = 0; i < off; i += 500) Run(s, 500, "gravity off");
            Console.WriteLine("  after gravity off: " + where() + "; " + FoamAnalysis.ContactAngles(s.Mesh));
            return 0;
        }
        if (cmd == "clean")
        {
            // Border cleanup on a recorded mesh: clean <mesh.obj> <cellSize> [iterations] [arcTol]
            var m = FoamAnalysis.FromObj(File.ReadAllText(args[1]));
            double cell = double.Parse(args[2], CI);
            var set = new BorderCleanSettings { Iterations = args.Length > 3 ? int.Parse(args[3]) : 12, ArcTolerance = args.Length > 4 ? double.Parse(args[4], CI) : 0.5 };
            var sw = Stopwatch.StartNew();
            var cb = BorderClean.Clean(m, cell, set);
            Console.WriteLine(string.Format(CI, "{0} borders in {1} ms; arcs {2} ({3:P0}); host outlines {4}", cb.Count, sw.ElapsedMilliseconds,
                cb.Count(b => b.IsArc), cb.Count(b => b.IsArc) / (double)Math.Max(1, cb.Count), cb.Count(b => b.OnHost)));
            Console.WriteLine(string.Format(CI, "mean turning per vertex: raw {0:F2} deg -> clean {1:F2} deg", cb.Average(b => b.RawTurning), cb.Average(b => b.CleanTurning)));
            var devs = cb.Where(b => !double.IsNaN(b.ArcDeviation)).Select(b => b.ArcDeviation / cell).OrderBy(x => x).ToList();
            if (devs.Count > 0) Console.WriteLine(string.Format(CI, "arc deviation / CellSize: median {0:F2}, 90% {1:F2}, max {2:F2}", devs[devs.Count / 2], devs[(int)(devs.Count * 0.9)], devs[devs.Count - 1]));
            // Node continuity: all borders ending at a node end on the same point.
            var ends = new Dictionary<int, List<Vec3>>();
            foreach (var b in cb.Where(b => !b.Closed))
            {
                if (!ends.ContainsKey(b.StartNode)) ends[b.StartNode] = new List<Vec3>();
                if (!ends.ContainsKey(b.EndNode)) ends[b.EndNode] = new List<Vec3>();
                ends[b.StartNode].Add(b.Points[0]); ends[b.EndNode].Add(b.Points[b.Points.Count - 1]);
            }
            double gap = ends.Values.Max(l => l.Max(q => (q - l[0]).Length));
            Console.WriteLine(string.Format(CI, "nodes {0}; largest gap between border ends at a node {1:G2}", ends.Count, gap));
            return 0;
        }
        if (cmd == "stream")
        {
            // Stream bed: 3 domes on a plane, bubbles spawned upstream drift along +x and collect.
            //   stream [steps] [seed] [flow] [sink]
            int steps = args.Length > 1 ? int.Parse(args[1]) : 6000, seed = args.Length > 2 ? int.Parse(args[2]) : 1;
            var plane = new PlaneHost(Vec3.Zero, new Vec3(0, 0, 1));
            var c = new List<Vec3> { new Vec3(0, 0, 0.3), new Vec3(1.4, 0.6, 0.3), new Vec3(0.8, -1.2, 0.3) };
            var r = new List<double> { 0.8, 0.7, 0.6 };
            string info;
            var s = new FoamSolver(MobiusMesher.Build(c, r, 0.12, out info, plane),
                new SolverSettings { AsyncRearrange = true, SimulatedDelay = int.Parse(Environment.GetEnvironmentVariable("DELAY") ?? "60") }) { Host = plane };
            s.SetTargetRadii(r);
            var set = new StreamSettings
            {
                Source = new Vec3(-6, 0, 1.0), Flow = new Vec3(args.Length > 3 ? double.Parse(args[3], CI) : 0.5, 0, 0),
                Spread = 1.5, Every = 80, RMin = 0.3, RMax = 0.6, Sink = args.Length > 4 ? double.Parse(args[4], CI) : 0.25, Exit = 10, MaxFree = 6,
            };
            var rng = new Random(seed); var st = new StreamBed.State();
            var sw = Stopwatch.StartNew();
            int refused = 0, rebuilt = 0; string last = "";
            for (int i = 0; i < steps; i++)
            {
                if (i % 25 == 0) last = StreamBed.Tick(s, set, rng, st);   // GH: once per tick (~25-50 steps)
                s.Step();
                foreach (var l in s.RearrangeLog)
                {
                    if (l.Contains("refused")) { refused++; Console.WriteLine("   " + (l.Length > 220 ? l.Substring(0, 220) : l)); }
                    if (l.Contains("-> rebuilt")) rebuilt++;
                }
                s.RearrangeLog.Clear();
                if ((i + 1) % 1000 == 0)
                {
                    var rep = FoamAnalysis.Report(s).Split('\n');
                    Console.WriteLine(string.Format(CI, "  step {0}: {1}; rebuilds {2}, refused {3}, tris {4}, {5:F0} s | {6}", s.Steps, last, rebuilt, refused, s.Mesh.T.Count, sw.Elapsed.TotalSeconds, rep[2]));
                }
            }
            var vol = s.Mesh.Volumes();
            var live = Enumerable.Range(1, s.Mesh.BubbleCount).Where(k => !s.IsDead(k) && vol[k] > 0).ToList();
            Console.WriteLine("  volume/desired (live): " + string.Join(" ", live.Select(k => (vol[k] / s.DesiredVolume[k]).ToString("F2", CI))));
            return 0;
        }
        if (cmd == "gen")
        {
            // Border Detail generator: batches on a fixture, synchronous (deterministic), then relax.
            //   gen <fixture> [seed] [batches] [where]
            string fx = args.Length > 1 ? args[1] : "fixtures/pack15_gh";
            int seed = args.Length > 2 ? int.Parse(args[2]) : 1, batches = args.Length > 3 ? int.Parse(args[3]) : 4;
            List<double> r;
            var s = LoadFixture(fx, out r, new SolverSettings());
            Run(s, 400, "settle, " + s.Mesh.BubbleCount + " bubbles");
            var set = new BorderDetailSettings { PerBatch = 6, Where = args.Length > 4 ? int.Parse(args[4]) : 0 };
            var rng = new Random(seed);
            int asked = 0;
            for (int b = 0; b < batches; b++)
            {
                var picks = BorderDetail.Choose(s, set, rng);
                asked += picks.Count;
                Console.WriteLine(string.Format(CI, "  batch {0}: {1} seeds, radii {2}", b, picks.Count, string.Join(" ", picks.Select(p => p.Radius.ToString("F2", CI)))));
                s.RequestAddBatch(picks.Select(p => p.At).ToList(), picks.Select(p => p.Radius).ToList(), "border detail");
                Run(s, 300, "after batch " + b + ", bubbles " + s.Mesh.BubbleCount + " (" + s.DeadBubbles.Count + " dead)");
            }
            Run(s, 600, "relax");
            Run(s, 600, "relax");
            var vol = s.Mesh.Volumes();
            int alive = Enumerable.Range(1, s.Mesh.BubbleCount).Count(k => !s.IsDead(k));
            double worst = Enumerable.Range(1, s.Mesh.BubbleCount).Where(k => !s.IsDead(k)).Max(k => Math.Abs(vol[k] / s.DesiredVolume[k] - 1));
            Console.WriteLine(string.Format(CI, "seed {0}: asked {1}, bubbles alive {2} (started {3}), worst volume error {4:P2}, area {5:F4}, tris {6}",
                seed, asked, alive, r.Count, worst, s.Area, s.Mesh.T.Count));
            return 0;
        }
        if (cmd == "budget")
        {
            // Triangle budget of a recorded run's cluster with the current meshing, and what an add would cost.
            List<double> r;
            var s = LoadFixture(args[1], out r, new SolverSettings { Rearrange = false });
            for (int i = 0; i < 400; i++) s.Step();
            double h = s.TargetEdge;
            Console.WriteLine(string.Format(CI, "cluster: {0} bubbles, {1} tris (CellSize {2:G3})", s.Mesh.BubbleCount, s.Mesh.T.Count, h));
            foreach (double rad in new[] { 3.0, 5.27, 7.26, 10, 15, 20 })
            {
                double e = h * MobiusMesher.ScaleFor(rad, h, s.S.EdgesPerRadius);
                Console.WriteLine(string.Format(CI, "  add r {0,5:G3}: edge {1:G3}, about {2:N0} tris", rad, e, 4 * Math.PI * rad * rad / (0.433 * e * e)));
            }
            return 0;
        }
        if (cmd == "replay") { Replay(args[1], args.Length > 2 ? int.Parse(args[2]) : 2000); return 0; }
        string only = args.Length > 1 ? args[1] : null;
        if (only == null || only == "double") DoubleBubble(1.0, 0.7, 1.0);
        if (only == null || only == "double") DoubleBubble(1.0, 0.7, 0.8);
        if (only == null || only == "triple") Triple();
        if (only == null || only == "quad") Quad();
        if (only == null || only == "random") RandomCluster(12, 7);
        return 0;
    }

    static FoamSolver Relax(List<Vec3> c, List<double> r, double h, int maxSteps, SolverSettings set = null, bool sphereVolumes = false)
    {
        int remeshes = 0;
        string info;
        var sw = Stopwatch.StartNew();
        var mesh = MobiusMesher.Build(c, r, h, out info);
        Console.WriteLine("  mesh: " + info + " (" + sw.ElapsedMilliseconds + " ms)");
        var s = new FoamSolver(mesh, set);
        if (sphereVolumes) s.SetTargetRadii(r);
        s.Area = mesh.TotalArea();
        {
            var deg = new Dictionary<int, int>();
            foreach (int nd in s.Nodes)
            {
                int d = 0;
                foreach (var kv in mesh.EdgeTris())
                    if (kv.Value.Count >= 3 && ((int)(kv.Key >> 32) == nd || (int)(kv.Key & 0xffffffff) == nd)) d++;
                deg[d] = deg.ContainsKey(d) ? deg[d] + 1 : 1;
            }
            var edgeKinds = Remesher.EdgeHistogram(mesh);
            Console.WriteLine("  node border-degree histogram: " + string.Join(", ", deg.OrderBy(k => k.Key).Select(k => "deg" + k.Key + "=" + k.Value)) +
                              "; regions per vertex max " + mesh.VertexRegions().Max(l => l.Count));
        }
        Console.WriteLine("  initial: border " + FoamAnalysis.BorderAngles(mesh) + " | node " + FoamAnalysis.NodeAngles(mesh, 2));
        sw.Restart();
        double lastArea = double.MaxValue;
        for (int i = 0; i < maxSteps; i++)
        {
            int before = s.Mesh.T.Count;
            s.Step();
            if (s.LastRemesh != null) { remeshes++; s.LastRemesh = null; }
            if ((i + 1) % 200 == 0)
            {
                Console.WriteLine(string.Format(CI, "  step {0}: area {1:F6} residual {2:G3} volErr {3:E2}  border {4}",
                    s.Steps, s.Area, s.Residual, s.MaxVolumeError, FoamAnalysis.BorderAngles(s.Mesh)));
                if (Math.Abs(lastArea - s.Area) < 2e-5 * s.Area) break;
                lastArea = s.Area;
            }
        }
        Console.WriteLine(string.Format(CI, "  {0} steps in {1} ms ({2:F2} ms/step), {3} remeshes", s.Steps, sw.ElapsedMilliseconds,
                                        sw.ElapsedMilliseconds / (double)Math.Max(1, s.Steps), remeshes));
        Console.WriteLine("  " + FoamAnalysis.Report(s).Replace("\n", "\n  "));
        return s;
    }

    static FoamSolver LoadFixture(string dir, out List<double> radii, SolverSettings set = null)
    {
        var c = new List<Vec3>(); var r = new List<double>(); double h = 0.1;
        HostSurface host = null;
        foreach (var line in File.ReadAllLines(Path.Combine(dir, "inputs.txt")))
        {
            var p = line.Split(' ');
            if (p[0] == "cell") h = double.Parse(p[1], CI);
            if (p[0] == "bubble") { c.Add(new Vec3(double.Parse(p[1], CI), double.Parse(p[2], CI), double.Parse(p[3], CI))); r.Add(double.Parse(p[4], CI)); }
            if (p[0] == "host" && p[1] == "plane")
                host = new PlaneHost(new Vec3(double.Parse(p[2], CI), double.Parse(p[3], CI), double.Parse(p[4], CI)),
                                     new Vec3(double.Parse(p[5], CI), double.Parse(p[6], CI), double.Parse(p[7], CI)));
            if (p[0] == "host" && p[1] == "finger")
                host = new CylinderHost(new Vec3(double.Parse(p[2], CI), double.Parse(p[3], CI), double.Parse(p[4], CI)),
                                        new Vec3(double.Parse(p[5], CI), double.Parse(p[6], CI), double.Parse(p[7], CI)), double.Parse(p[8], CI));
        }
        // CLAMP=1: apply the GH build's radius floor (1.5 x CellSize).
        if (Environment.GetEnvironmentVariable("CLAMP") != null) r = r.Select(x => Math.Max(x, 1.5 * h)).ToList();
        string info;
        var s = new FoamSolver(MobiusMesher.Build(c, r, h, out info, host),
                               set ?? new SolverSettings { AsyncRearrange = Environment.GetEnvironmentVariable("ASYNC") != null }) { Host = host };
        if (host != null) Console.WriteLine("  host: plane");
        s.SetTargetRadii(r);
        if (Environment.GetEnvironmentVariable("NOTRANSFER") != null) s.S.TransferShape = false; // A/B against ShapeTransfer
        if (s.DeadBubbles.Count > 0) Console.WriteLine("  dead bubbles (no volume at build): " + string.Join(", ", s.DeadBubbles));
        radii = r;
        return s;
    }

    static void Run(FoamSolver s, int n, string label)
    {
        var sw = Stopwatch.StartNew();
        for (int i = 0; i < n; i++)
        {
            s.Step();
            foreach (var l in s.RearrangeLog) Console.WriteLine("   " + l);
            s.RearrangeLog.Clear();
        }
        var rep = FoamAnalysis.Report(s).Split('\n');
        Console.WriteLine(string.Format(CI, "  {0}: {1} steps, {2:F1} s | {3} | {4} | {5}", label, n, sw.Elapsed.TotalSeconds, rep[1], rep[2], rep[3]));
    }

    static void LiveResize()
    {
        Console.WriteLine("\n== live resize: double bubble, B 0.7 -> 0.9 ==");
        List<double> r;
        var s = LoadFixture("fixtures/double_gh", out r);
        Run(s, 300, "settle");
        s.SetDesiredRadii(new List<double> { 1.0, 0.9 });
        Run(s, 800, "after resize");
        var vol = s.Mesh.Volumes();
        Console.WriteLine(string.Format(CI, "  volume B {0:F4} vs desired {1:F4}", vol[2], 4.0 / 3 * Math.PI * 0.729));
        Vec3 c; double fa, fb, fc;
        FoamAnalysis.FitSphere(FoamAnalysis.PairVertices(s.Mesh, 0, 1), out c, out fa);
        FoamAnalysis.FitSphere(FoamAnalysis.PairVertices(s.Mesh, 0, 2), out c, out fb);
        FoamAnalysis.FitSphere(FoamAnalysis.PairVertices(s.Mesh, 1, 2), out c, out fc);
        double g = fa * fb / Math.Abs(fa - fb);
        Console.WriteLine(string.Format(CI, "  wall {0:F3} vs Glassner {1:F3} ({2:P1})", fc, g, Math.Abs(fc - g) / g));
    }

    static void LivePull()
    {
        Console.WriteLine("\n== live pull: pack10, bubble 1 pulled +2 in x ==");
        List<double> r;
        var s = LoadFixture("fixtures/pack10_gh", out r);
        Run(s, 300, "settle");
        var c0 = s.Centroids()[1];
        s.S.Pull = 1;
        s.PullOn[1] = true;
        s.PullTarget[1] = c0 + new Vec3(2, 0, 0);
        int rounds = Environment.GetEnvironmentVariable("ROUNDS") != null ? int.Parse(Environment.GetEnvironmentVariable("ROUNDS")) : 4;
        for (int round = 0; round < rounds; round++)
        {
            Run(s, 250, "pull round " + round);
            var c = s.Centroids()[1];
            Console.WriteLine(string.Format(CI, "    bubble 1 centroid moved {0:F3} toward target (of 2.0)", c.X - c0.X));
        }
    }

    // GH run 2026-10-15_005230: adds refused ("bubble 9 would shrink to 0-46%"). Rebuild the live
    // state (inputs + last radii event), then measure per-bubble survival of a rebuild per grid factor.
    static void AddFix()
    {
        List<double> r;
        var s = LoadFixture("fixtures/live15_gh", out r, new SolverSettings { Rearrange = false });
        var live = new List<double> { 1.3, 0.719, 0.271, 1.52, 1.53, 0.472, 0.578, 0.611, 0.443, 1.53, 1.43, 1.53, 1.14, 0.453, 1.51 };
        s.SetDesiredRadii(live);
        Run(s, 600, "settle with live radii");
        if (Environment.GetEnvironmentVariable("GRIDS") == null)
        {
            // Full scenario in GH mode: background rebuilds, then add a bubble and let it settle.
            s.S.Rearrange = true; s.S.AsyncRearrange = true;
            Run(s, 300, "with rearrangement");
            s.RequestAdd(1.0, 1);
            int before = s.Mesh.BubbleCount;
            for (int round = 0; round < 6; round++) Run(s, 250, "after add, round " + round + ", bubbles " + s.Mesh.BubbleCount);
            if (s.Mesh.BubbleCount > before)
            {
                var vol = s.Mesh.Volumes();
                Console.WriteLine(string.Format(CI, "  new bubble volume {0:F3} vs desired {1:F3}", vol[s.Mesh.BubbleCount], s.DesiredVolume[s.Mesh.BubbleCount]));
                var worst = Enumerable.Range(1, s.Mesh.BubbleCount).Select(k => vol[k] / s.DesiredVolume[k]).Min();
                Console.WriteLine(string.Format(CI, "  smallest volume / desired over all bubbles: {0:P1}", worst));
            }
            return;
        }
        {
            var vol = s.Mesh.Volumes();
            var fn = Rearranger.Fit(s, s.S.FitPrior);
            var m = s.Mesh;
            for (int k = 1; k <= m.BubbleCount; k++)
            {
                double outer = 0, wall = 0; int no = 0, nw = 0; Vec3 cen = Vec3.Zero; int nc = 0;
                foreach (var t in m.T)
                {
                    if (t.Neg != k && t.Pos != k) continue;
                    Vec3 x = (m.V[t.A] + m.V[t.B] + m.V[t.C]) / 3; cen = cen + x; nc++;
                    int o = t.Neg == k ? t.Pos : t.Neg;
                    if (o == 0) { double f = fn.F(k, x); outer += f * f; no++; } else { double f = fn.F(k, x) - fn.F(o, x); wall += f * f; nw++; }
                }
                Console.WriteLine(string.Format(CI, "  b{0,2}: vol {1,7:F4} desired {2,7:F4} p {3,6:F2}  A {4,6:F3}  outer rms {5:F4} (n{6}) wall rms {7:F4} (n{8}) f(cen) {9:F3}",
                    k, vol[k], s.DesiredVolume[k], s.Pressure[k], fn.A[k - 1], Math.Sqrt(outer / Math.Max(1, no)), no, Math.Sqrt(wall / Math.Max(1, nw)), nw, fn.F(k, cen / nc)));
            }
        }
        foreach (double gf in new[] { 1.5 })
        {
            s.S.RebuildGridFactor = gf;
            var job = Rearranger.Prepare(s, "test");
            job.Run();
            var v = job.Mesh != null ? job.Mesh.Volumes() : null;
            string ratios = v == null ? job.Fail : string.Join(" ", Enumerable.Range(1, s.Mesh.BubbleCount).Select(k => (v[k] / job.CurrentVolume[k]).ToString("F2", CI)));
            Console.WriteLine(string.Format(CI, "  grid {0}: {1} ms, {2} | {3}", gf, job.Ms, job.Mesh != null ? job.Mesh.T.Count + " tris" : "", ratios));
            Console.WriteLine("     " + job.Calibration);
            var add = Rearranger.PrepareAdd(s, s.Mesh.V[s.Nodes[0]], 1.25 * s.TargetEdge * s.S.RebuildGridFactor, 1.0); // as StartAdd
            add.Run();
            Console.WriteLine("     add: " + (add.Fail ?? "ok, new bubble volume " + add.Mesh.Volumes()[s.Mesh.BubbleCount + 1].ToString("G3", CI)));
            if (add.Candidate != null)
                foreach (var kv in add.Candidate.EdgeTris())
                {
                    if (kv.Value.Count < 4) continue;
                    var cm = add.Candidate;
                    int ea = (int)(kv.Key >> 32), eb = (int)(kv.Key & 0xffffffff);
                    Console.WriteLine("     4+ edge " + ea + "-" + eb + " len " + (cm.V[ea] - cm.V[eb]).Length.ToString("G3", CI) + " films: " +
                        string.Join(", ", kv.Value.Select(ti => cm.T[ti].Neg + "|" + cm.T[ti].Pos + " area " + cm.TriArea(cm.T[ti]).ToString("G2", CI))) +
                        "; seed at distance " + (cm.V[ea] - add.AddAt).Length.ToString("G3", CI) + ", seed r0 " + add.AddR0.ToString("G3", CI) +
                        ", new bubble volume " + cm.Volumes()[cm.BubbleCount].ToString("G3", CI));
                }
        }
    }

    // GH run 2026-10-15_011442: adds of r 0.8, 1.4, 0.4 worked; later 0.4/0.3/0.1 failed ("no volume").
    static void AddMany()
    {
        List<double> r;
        var s = LoadFixture("fixtures/live15_gh", out r, new SolverSettings { AsyncRearrange = true });
        var live = new List<double> { 1.3, 0.719, 0.271, 1.52, 1.53, 0.472, 0.578, 0.611, 0.443, 1.53, 1.03, 1.53, 1.14, 0.453, 1.51 };
        s.SetDesiredRadii(live);
        Run(s, 300, "settle");
        foreach (double rad in new[] { 0.8, 1.4, 0.4, 0.4, 0.4, 0.1, 0.3, 0.3 })
        {
            s.RequestAdd(rad, 1);
            Run(s, 50, "requested r " + rad);
        }
        for (int round = 0; round < 12 && (s.PendingAdds > 0 || s.RebuildPending); round++) Run(s, 250, "draining queue, bubbles " + s.Mesh.BubbleCount + ", queued " + s.PendingAdds);
        Run(s, 500, "settle, bubbles " + s.Mesh.BubbleCount);
        var vol = s.Mesh.Volumes();
        Console.WriteLine("  bubbles " + s.Mesh.BubbleCount + " (want 23); volume/desired: " +
            string.Join(" ", Enumerable.Range(1, s.Mesh.BubbleCount).Select(k => (vol[k] / s.DesiredVolume[k]).ToString("F2", CI))));
    }

    // Replay a GH recording including its live actions (adds, radii changes, drags) at the
    // recorded solver steps, in background-rebuild mode like GH. Rebuild timing differs from GH,
    // so it's a faithful scenario, not a bit-exact replay.
    //   dotnet run -- replaylive <runDir> [steps]
    // Relax a lattice ball and count faces (distinct neighbouring bubbles) of the interior bubbles, i.e. those
    // with no film to the outside. Kelvin (BCC) interior cells have 14; Weaire-Phelan 12 and 14 (1 : 3).
    static void LatticeTest(LatticeKind kind, double ballR, int steps, double jitter = 0)
    {
        var sw = System.Diagnostics.Stopwatch.StartNew();
        var set = new LatticeSettings { Kind = kind, Spacing = 2, BallRadius = ballR * 2, Jitter = jitter };
        List<Vec3> c; List<double> r;
        Seeding.Lattice(set, out c, out r);
        double h = r.Min() / 5;
        string info;
        var mesh = MobiusMesher.Build(c, r, h, out info);
        var s = new FoamSolver(mesh, new SolverSettings { Rearrange = true });
        s.SetTargetRadii(r);
        Console.WriteLine(string.Format(CI, "{0}: {1} bubbles, r {2:F3}, cell {3:F3}, {4} tris", kind, c.Count, r[0], h, mesh.T.Count));
        int rearr = 0;
        for (int i = 0; i < steps; i++)
        {
            s.Step();
            foreach (var l in s.RearrangeLog) if (l.Contains("rebuilt")) { rearr++; Console.WriteLine("   " + l.Substring(0, Math.Min(160, l.Length))); }
            s.RearrangeLog.Clear();
        }
        while (s.RebuildPending) { s.Step(); s.RearrangeLog.Clear(); }
        var m = s.Mesh;
        var nb = new Dictionary<int, HashSet<int>>();
        var outer = new HashSet<int>();
        foreach (var t in m.T)
        {
            if (t.Neg == 0 || t.Pos == 0) { outer.Add(t.Neg); outer.Add(t.Pos); continue; }
            if (t.Neg < 0 || t.Pos < 0) continue;
            HashSet<int> hs;
            if (!nb.TryGetValue(t.Neg, out hs)) nb[t.Neg] = hs = new HashSet<int>(); hs.Add(t.Pos);
            if (!nb.TryGetValue(t.Pos, out hs)) nb[t.Pos] = hs = new HashSet<int>(); hs.Add(t.Neg);
        }
        var hist = new SortedDictionary<int, int>();
        foreach (var kv in nb) { if (outer.Contains(kv.Key)) continue; int f = kv.Value.Count; int cnt; hist.TryGetValue(f, out cnt); hist[f] = cnt + 1; }
        var rep = FoamAnalysis.Report(s).Split('\n');
        Console.WriteLine(string.Format(CI, "  {0}: interior bubbles {1}, faces histogram [{2}], rebuilds {3}, {4:F0} s",
            kind, hist.Values.Sum(), string.Join(", ", hist.Select(kv => kv.Key + ":" + kv.Value)), rearr, sw.Elapsed.TotalSeconds));
        foreach (var l in rep.Skip(1).Take(3)) Console.WriteLine("    " + l);
        File.WriteAllText("lattice_" + kind + ".obj", FoamAnalysis.ToObj(s.Mesh));
    }

    static void ReplayLive(string dir, int steps)
    {
        List<double> r;
        var s = LoadFixture(dir, out r, new SolverSettings { AsyncRearrange = true, SimulatedDelay = int.Parse(Environment.GetEnvironmentVariable("DELAY") ?? "60") });
        var adds = new SortedDictionary<int, List<double>>();
        var addAts = new Dictionary<int, List<Vec3>>();              // parallel to adds; NaN X = no point
        var gathers = new SortedDictionary<int, double>();
        var radii = new SortedDictionary<int, List<double>>();
        var pops = new SortedDictionary<int, List<Vec3>>();
        var batches = new SortedDictionary<int, List<Tuple<string, List<Vec3>, List<double>>>>();
        var streams = new SortedDictionary<int, string>();   // step -> stream generator settings ("" = off)
        var pulls = new SortedDictionary<int, KeyValuePair<double, Dictionary<int, Vec3>>>();
        var stepRx = new System.Text.RegularExpressions.Regex(@"^step (\d+): (.*)$");
        foreach (var line in File.ReadLines(Path.Combine(dir, "log.jsonl")))
        {
            if (!line.Contains("\"type\":\"tick\"")) continue;
            int tickStep = int.Parse(System.Text.RegularExpressions.Regex.Match(line, "\"step\":(\\d+)").Groups[1].Value);
            foreach (System.Text.RegularExpressions.Match em in System.Text.RegularExpressions.Regex.Matches(line, "\"(step \\d+: [^\"]*)\""))
            {
                var m = stepRx.Match(em.Groups[1].Value);
                if (!m.Success) continue;
                int st = int.Parse(m.Groups[1].Value);
                string what = m.Groups[2].Value;
                var am = System.Text.RegularExpressions.Regex.Match(what, @"^add requested \(r ([0-9.eE+-]+)\)");
                if (am.Success)
                {
                    if (!adds.ContainsKey(st)) { adds[st] = new List<double>(); addAts[st] = new List<Vec3>(); }
                    adds[st].Add(double.Parse(am.Groups[1].Value, CI));
                    var atm = System.Text.RegularExpressions.Regex.Match(what, @"\) at (\S+) (\S+) (\S+)");
                    addAts[st].Add(atm.Success ? new Vec3(double.Parse(atm.Groups[1].Value, CI), double.Parse(atm.Groups[2].Value, CI), double.Parse(atm.Groups[3].Value, CI))
                                               : new Vec3(double.NaN, 0, 0));
                }
                if (what.StartsWith("gather -> "))
                {
                    gathers[st] = double.Parse(what.Substring(10), CI);
                }
                if (what.StartsWith("stream generator seed ")) streams[st] = what.Substring("stream generator ".Length);
                if (what == "stream generator off") streams[st] = "";
                // Generator batches: "batch of N requested by LABEL: x y z r R; x y z r R; ..."
                var bm = System.Text.RegularExpressions.Regex.Match(what, @"^batch of \d+ requested by ([^:]*): (.*)$");
                if (bm.Success)
                {
                    var pts = new List<Vec3>(); var rs = new List<double>();
                    foreach (var part in bm.Groups[2].Value.Split(';'))
                    {
                        var f = part.Trim().Split(' ');
                        if (f.Length < 5) continue;
                        pts.Add(new Vec3(double.Parse(f[0], CI), double.Parse(f[1], CI), double.Parse(f[2], CI)));
                        rs.Add(double.Parse(f[4], CI));
                    }
                    if (!batches.ContainsKey(st)) batches[st] = new List<Tuple<string, List<Vec3>, List<double>>>();
                    batches[st].Add(Tuple.Create(bm.Groups[1].Value, pts, rs));
                }
                // An add requested by a generator script (Foam.Add) replays like an AddAt add.
                var gm = System.Text.RegularExpressions.Regex.Match(what, @"^add requested by a generator \(r ([0-9.eE+-]+)\) at (\S+) (\S+) (\S+)");
                if (gm.Success)
                {
                    if (!adds.ContainsKey(st)) { adds[st] = new List<double>(); addAts[st] = new List<Vec3>(); }
                    adds[st].Add(double.Parse(gm.Groups[1].Value, CI));
                    addAts[st].Add(new Vec3(double.Parse(gm.Groups[2].Value, CI), double.Parse(gm.Groups[3].Value, CI), double.Parse(gm.Groups[4].Value, CI)));
                }
                var pm2 = System.Text.RegularExpressions.Regex.Match(what, @"^pop requested(?: by a generator)? at (\S+) (\S+) (\S+)");
                if (pm2.Success)
                {
                    if (!pops.ContainsKey(st)) pops[st] = new List<Vec3>();
                    pops[st].Add(new Vec3(double.Parse(pm2.Groups[1].Value, CI), double.Parse(pm2.Groups[2].Value, CI), double.Parse(pm2.Groups[3].Value, CI)));
                }
                if (what.StartsWith("radii -> "))
                    radii[st] = what.Substring(9).Split(' ').Select(x => double.Parse(x, CI)).ToList();
            }
            var pm = System.Text.RegularExpressions.Regex.Match(line, "\"pull\":([0-9.eE+-]+),\"pullTargets\":\\{([^}]*)\\}");
            if (pm.Success)
            {
                var targets = new Dictionary<int, Vec3>();
                foreach (System.Text.RegularExpressions.Match tm in System.Text.RegularExpressions.Regex.Matches(pm.Groups[2].Value, "\"(\\d+)\":\\[([^,]+),([^,]+),([^\\]]+)\\]"))
                    targets[int.Parse(tm.Groups[1].Value)] = new Vec3(double.Parse(tm.Groups[2].Value, CI), double.Parse(tm.Groups[3].Value, CI), double.Parse(tm.Groups[4].Value, CI));
                pulls[tickStep] = new KeyValuePair<double, Dictionary<int, Vec3>>(double.Parse(pm.Groups[1].Value, CI), targets);
            }
        }
        Console.WriteLine(string.Format("replaylive: {0} bubbles, {1} add events, {2} radii events, {3} pops, {4} ticks with pull info",
            r.Count, adds.Values.Sum(l => l.Count), radii.Count, pops.Values.Sum(l => l.Count), pulls.Count));
        var sw = Stopwatch.StartNew();
        int rebuilds = 0;
        for (int i = 0; i < steps; i++)
        {
            int st = s.Steps;
            List<double> a;
            if (adds.TryGetValue(st, out a))
                for (int ai = 0; ai < a.Count; ai++)
                {
                    var at = addAts[st][ai];
                    if (double.IsNaN(at.X)) s.RequestAdd(a[ai], 1); else s.RequestAdd(a[ai], 1, true, at);
                }
            double gv; if (gathers.TryGetValue(st, out gv)) s.S.Gather = gv;
            if (s.S.Gather > 0 && st % 10 == 0)
            {
                // GH's default target (GatherTo not connected): the cluster's volume-weighted centre.
                var gc = s.Centroids(); var gvol = s.Mesh.Volumes(); Vec3 sum = Vec3.Zero; double vs = 0;
                for (int k = 1; k < gc.Length; k++) if (gvol[k] > 0) { sum = sum + gc[k] * gvol[k]; vs += gvol[k]; }
                if (vs > 0) s.S.GatherTo = sum / vs;
            }
            List<double> rr; if (radii.TryGetValue(st, out rr)) s.SetDesiredRadii(rr);
            List<Vec3> pp; if (pops.TryGetValue(st, out pp)) foreach (var p in pp) s.RequestPop(0, p);
            string sg;
            if (streams.TryGetValue(st, out sg))
            {
                if (sg == "") { streamSet = null; s.ExtForce = null; }
                else
                {
                    // "seed S source x y z flow x y z spread a every n rmin a rmax b sink c exit d maxfree m"
                    var f = sg.Split(' ');
                    Func<int, double> d = fi => double.Parse(f[fi], CI);
                    streamRng = new Random(int.Parse(f[1]));
                    streamState = new StreamBed.State();
                    streamSet = new StreamSettings
                    {
                        Source = new Vec3(d(3), d(4), d(5)), Flow = new Vec3(d(7), d(8), d(9)), Spread = d(11), Every = int.Parse(f[13]),
                        RMin = d(15), RMax = d(17), Sink = d(19), Exit = d(21), MaxFree = int.Parse(f[23]),
                    };
                }
            }
            if (streamSet != null && st % 25 == 0)
            {
                StreamBed.Tick(s, streamSet, streamRng, streamState);
                foreach (var l in streamState.Log) Console.WriteLine("   " + l);
                streamState.Log.Clear();
            }
            List<Tuple<string, List<Vec3>, List<double>>> bb;
            if (batches.TryGetValue(st, out bb)) foreach (var bt in bb) s.RequestAddBatch(bt.Item2, bt.Item3, bt.Item1);
            KeyValuePair<double, Dictionary<int, Vec3>> pv;
            if (pulls.TryGetValue(st, out pv))
            {
                s.S.Pull = pv.Key;
                for (int k = 1; k < s.PullOn.Length; k++) s.PullOn[k] = pv.Value.ContainsKey(k);
                foreach (var kv in pv.Value) if (kv.Key < s.PullTarget.Length) s.PullTarget[kv.Key] = kv.Value;
            }
            s.Step();
            if (ReplayStop != null && ReplayStop(s)) { foreach (var l in s.RearrangeLog) Console.WriteLine("   " + l); s.RearrangeLog.Clear(); break; }
            foreach (var l in s.RearrangeLog)
            {
                if (l.Contains("rebuilt")) rebuilds++;
                Console.WriteLine("   " + (l.Length > 200 && Environment.GetEnvironmentVariable("LONG") == null ? l.Substring(0, 200) + "..." : l));
            }
            s.RearrangeLog.Clear();
            if ((i + 1) % 250 == 0)
            {
                var rep = FoamAnalysis.Report(s).Split('\n');
                Console.WriteLine(string.Format(CI, "  step {0}: {1} bubbles, {2} rebuilds so far, {3:F0} s | {4} | {5} | {6}",
                    s.Steps, s.Mesh.BubbleCount, rebuilds, sw.Elapsed.TotalSeconds, rep[1], rep[2], rep[3]));
            }
        }
        var vol = s.Mesh.Volumes();
        Console.WriteLine("  volume/desired: " + string.Join(" ", Enumerable.Range(1, s.Mesh.BubbleCount).Select(k => (vol[k] / s.DesiredVolume[k]).ToString("F2", CI))));
        LastReplay = s;
    }

    static FoamSolver LastReplay;
    static StreamSettings streamSet; static Random streamRng; static StreamBed.State streamState;
    static Func<FoamSolver, bool> ReplayStop;

    // Replay until the first refused rebuild (optionally of a given kind), then re-run exactly that rebuild
    // synchronously, with the swallowed-bubble rescue off and on, and describe the failure.
    static void FailRepro(string dir, int steps, string kind)
    {
        ReplayStop = sv => sv.LastFailedJob != null && (kind == "any" || sv.LastFailedJob.Fail.Contains(kind));
        // NORESCUE=1: replay with the swallowed-bubble rescue off (to reach the original failure).
        Rearranger.RescueSwallowed = Environment.GetEnvironmentVariable("NORESCUE") == null;
        ReplayLive(dir, steps);
        ReplayStop = null;
        var s = LastReplay;
        var job = s.LastFailedJob;
        if (job == null) { Console.WriteLine("no refused rebuild in " + steps + " steps"); return; }
        Console.WriteLine("\nrefused at step " + job.Step + ": " + job.What + "\n  -> " + job.Fail + "\n  " + job.Calibration);
        var iters = (Environment.GetEnvironmentVariable("CALIT") ?? "16").Split(',').Select(int.Parse).ToArray();
        foreach (int itc in iters)
        foreach (bool rescue in new[] { false, true })
        {
            Rearranger.RescueSwallowed = rescue;
            Rearranger.CalibrateIterations = itc;
            Console.Write("\n[calibration iterations " + itc + "]");
            var j = job.Retry();
            j.Run();
            Console.WriteLine(string.Format(CI, "\nrerun, rescue {0}: {1}; {2}; {3}", rescue ? "on" : "off", j.Fail ?? "OK", j.Calibration, j.Timing));
            var m = j.Candidate;
            if (m == null) continue;
            var v = m.Volumes();
            Console.WriteLine("  volume vs snapshot: " + string.Join(" ", Enumerable.Range(1, Math.Min(m.BubbleCount, j.CurrentVolume.Length - 1)).Select(k => k + ":" + (v[k] / j.CurrentVolume[k]).ToString("F2", CI))));
            int shown = 0;
            foreach (var kv in m.EdgeTris())
            {
                if (kv.Value.Count != 1 && kv.Value.Count < 4) continue;
                int a = (int)(kv.Key >> 32), b = (int)(kv.Key & 0xffffffff);
                Vec3 mid = (m.V[a] + m.V[b]) * 0.5;
                Console.WriteLine(string.Format(CI, "  {0} edge at ({1:F2}, {2:F2}, {3:F2}){4}: films {5}", kv.Value.Count == 1 ? "open" : "4+",
                    mid.X, mid.Y, mid.Z, s.Host != null ? string.Format(CI, " height {0:G3}", s.Host.Height(mid)) : "",
                    string.Join(", ", kv.Value.Select(ti => m.T[ti].Neg + "|" + m.T[ti].Pos))));
                if (++shown >= 6) break;
            }
        }
        Rearranger.RescueSwallowed = true;
    }

    // Replay a run to `steps`, then run one rebuild by hand and report what happens to bubble k at each stage.
    static void RebuildDebug(string dir, int steps, int k)
    {
        ReplayLive(dir, steps);
        var s = LastReplay;
        while (s.RebuildPending) s.Step();
        var m = s.Mesh;
        var vol = m.Volumes();
        double outer = 0, foot = 0; var walls = new Dictionary<int, double>();
        foreach (var t in m.T)
        {
            if (t.Neg != k && t.Pos != k) continue;
            int o = t.Neg == k ? t.Pos : t.Neg;
            double a = m.TriArea(t);
            if (o == 0) outer += a; else if (o == FoamMesh.Solid) foot += a; else { double w; walls.TryGetValue(o, out w); walls[o] = w + a; }
        }
        Console.WriteLine(string.Format(CI, "\nbubble {0}: volume {1:G4} (desired {2:G4}), pressure {3:G4}; outer film {4:G3}, footprint {5:G3}, walls: {6}",
            k, vol[k], s.DesiredVolume[k], s.Pressure[k], outer, foot, string.Join(", ", walls.Select(kv => kv.Key + ":" + kv.Value.ToString("G3", CI)))));
        Console.WriteLine(string.Format(CI, "edge {0:G3}, rebuild grid {1:G3}, region scale {2:G3}", s.TargetEdge, s.TargetEdge * s.S.RebuildGridFactor, s.RegionScale[k]));
        var job = Rearranger.Prepare(s, "debug");
        var fn = job.Fn;
        var cen = s.Centroids()[k];
        Console.WriteLine(string.Format(CI, "fit: A {0:G4} (sphere radius {1:G4}), f_k at centroid {2:G4}; rival f at centroid: {3}",
            fn.A[k - 1], 1 / (2 * fn.A[k - 1]), fn.F(k, cen),
            string.Join(", ", Enumerable.Range(1, fn.Count).Where(j => j != k && fn.F(j, cen) < 0).Select(j => j + ":" + fn.F(j, cen).ToString("G3", CI)))));
        job.Run();
        Console.WriteLine("calibration: " + job.Calibration + "; fail: " + (job.Fail ?? "none") + "; " + job.Timing);
        Console.WriteLine(string.Format(CI, "after calibration: f_k at centroid {0:G4}, A {1:G4}", fn.F(k, cen), fn.A[k - 1]));
        if (job.Candidate != null)
        {
            var v2 = job.Candidate.Volumes();
            Console.WriteLine(string.Format(CI, "rebuilt volume of {0}: {1:G4}", k, v2[k]));
        }
    }

    // Which bubbles' functions win on the faces of the rebuild box (a region leaking out of the
    // box gets cut there → open edges)? Before and after volume calibration.
    static void BoxLeak(string dir, int steps)
    {
        List<double> r;
        var s = LoadFixture(dir, out r, new SolverSettings { Rearrange = false });
        for (int i = 0; i < steps; i++) s.Step();
        var job = Rearranger.Prepare(s, "boxleak");
        Action<string> report = label =>
        {
            var hits = new Dictionary<int, int>();
            int n = 40;
            for (int a = 0; a <= n; a++)
                for (int b = 0; b <= n; b++)
                    for (int face = 0; face < 6; face++)
                    {
                        double u = a / (double)n, v = b / (double)n;
                        double x = job.Lo.X + (job.Hi.X - job.Lo.X) * (face == 0 ? 0 : face == 1 ? 1 : u);
                        double y = job.Lo.Y + (job.Hi.Y - job.Lo.Y) * (face == 2 ? 0 : face == 3 ? 1 : (face < 2 ? u : v));
                        double z = job.Lo.Z + (job.Hi.Z - job.Lo.Z) * (face == 4 ? 0 : face == 5 ? 1 : v);
                        var p = new Vec3(x, y, z);
                        int best = 0; double bf = 0;
                        for (int k = 1; k <= job.Fn.Count; k++) { double f = job.Fn.F(k, p); if (f < bf) { bf = f; best = k; } }
                        if (best > 0) hits[best] = hits.ContainsKey(best) ? hits[best] + 1 : 1;
                    }
            Console.WriteLine("  " + label + ": bubbles winning on the box faces: " +
                (hits.Count == 0 ? "none" : string.Join(", ", hits.Select(kv => kv.Key + " (" + kv.Value + " samples, A " + job.Fn.A[kv.Key - 1].ToString("F3", CI) + ")"))));
        };
        report("after fit");
        Console.WriteLine("  " + Rearranger.CalibrateVolumes(job.Fn, job.Lo, job.Hi, job.H * job.GridFactor / 1.5, job.CurrentVolume, job.Fn.Count));
        report("after calibration");
    }

    // Pop an outer bubble (air escapes), then an interior one (merges with a neighbour), then one by
    // point. Every other bubble must keep its volume exactly and the foam must stay valid.
    static void LivePop()
    {
        string fx = Environment.GetEnvironmentVariable("FIXTURE") ?? "fixtures/pack15_gh";
        Console.WriteLine("\n== live pop: " + fx + " ==");
        List<double> r;
        var s = LoadFixture(fx, out r, new SolverSettings { AsyncRearrange = Environment.GetEnvironmentVariable("ASYNC") != null });
        Run(s, 600, "settle");
        Func<int, bool> interior = k => !s.Mesh.T.Any(t => (t.Neg == k && t.Pos == 0) || (t.Pos == k && t.Neg == 0)) && s.Mesh.T.Any(t => t.Neg == k || t.Pos == k);
        int outerK = Enumerable.Range(1, s.Mesh.BubbleCount).First(k => !interior(k) && !s.IsDead(k));
        var inner = Enumerable.Range(1, s.Mesh.BubbleCount).Where(interior).ToList();
        Console.WriteLine("  interior bubbles: " + (inner.Count == 0 ? "none" : string.Join(", ", inner)));
        var pops = new List<KeyValuePair<int, Vec3>> { new KeyValuePair<int, Vec3>(outerK, Vec3.Zero) };
        pops.Add(new KeyValuePair<int, Vec3>(-1, Vec3.Zero)); // -1: the first bubble that is interior at that moment
        pops.Add(new KeyValuePair<int, Vec3>(0, s.Centroids()[s.Mesh.BubbleCount])); // by point: the last bubble's centroid
        foreach (var p in pops)
        {
            int pk = p.Key;
            if (pk < 0)
            {
                inner = Enumerable.Range(1, s.Mesh.BubbleCount).Where(interior).ToList();
                if (inner.Count == 0) { Console.WriteLine("  no interior bubble left"); continue; }
                pk = inner[0];
            }
            s.RequestPop(pk, p.Value);
            Run(s, 1, "pop " + (pk > 0 ? "bubble " + pk : "at point"));
            var hist = Remesher.EdgeHistogram(s.Mesh);
            Console.WriteLine("  edges: open " + hist[1] + ", 4+ films " + (hist[4] + hist[5]) + "; dead " + string.Join(",", s.DeadBubbles));
            for (int round = 0; round < 4; round++) Run(s, 300, "relax round " + round);
            var vol = s.Mesh.Volumes();
            double worst = 0; int wk = 0;
            for (int k = 1; k <= s.Mesh.BubbleCount; k++)
            {
                if (s.IsDead(k)) continue;
                double e = Math.Abs(vol[k] - s.DesiredVolume[k]) / s.DesiredVolume[k];
                if (e > worst) { worst = e; wk = k; }
            }
            Console.WriteLine(string.Format(CI, "  worst volume vs desired: bubble {0} {1:P2}", wk, worst));
        }
    }

    // Alex's "bubbles on a plane, added one at a time": three bubbles on z = 0, then bubbles added
    // at points in the open around them (AddAt), with Gather pulling everything toward the origin.
    // Every bubble should join one piece, keep its volume, and the raft should stay near the plane.
    // Last: an AddAt inside the foam, which seeds at the nearest border.
    static void LiveRaft()
    {
        Console.WriteLine("\n== live raft: AddAt in the open + Gather ==");
        double h = 0.12;
        var c = new List<Vec3> { new Vec3(-0.75, 0, 0), new Vec3(0.75, 0, 0), new Vec3(0, 1.2, 0) };
        var r = new List<double> { 0.8, 0.8, 0.8 };
        string info;
        var s = new FoamSolver(MobiusMesher.Build(c, r, h, out info), new SolverSettings { AsyncRearrange = Environment.GetEnvironmentVariable("ASYNC") != null });
        if (Environment.GetEnvironmentVariable("NOTRANSFER") != null) s.S.TransferShape = false;
        s.SetTargetRadii(r);
        s.S.Gather = double.Parse(Environment.GetEnvironmentVariable("GATHER") ?? "0.5", CI);
        s.S.GatherTo = Vec3.Zero;
        Run(s, 300, "settle 3");
        var spots = new[] { new Vec3(2.6, 0.6, 0), new Vec3(-2.6, 0.8, 0), new Vec3(0.2, -2.4, 0), new Vec3(1.8, 2.6, 0), new Vec3(-1.6, 2.8, 0), new Vec3(-2.2, -1.8, 0) };
        foreach (var p in spots)
        {
            s.RequestAdd(0.7, 1, true, p);
            for (int round = 0; round < 8; round++)
            {
                Run(s, 200, "added at " + p + ", bubbles " + s.Mesh.BubbleCount + ", pieces " + Pieces(s));
                if (s.PendingAdds == 0 && !s.RebuildPending && Pieces(s) == 1 && round >= 2) break;
            }
        }
        Console.WriteLine(string.Format(CI, "  before the inside add: max |z| of centroids {0:F3}", s.Centroids().Skip(1).Max(q => Math.Abs(q.Z))));
        s.RequestAdd(0.4, 1, true, new Vec3(0, 0.4, 0.1)); // inside the foam
        for (int round = 0; round < 4; round++) Run(s, 250, "inside add, bubbles " + s.Mesh.BubbleCount);
        s.S.Gather = 0;
        for (int round = 0; round < 4; round++) Run(s, 250, "Gather off, relaxing");
        var vol = s.Mesh.Volumes();
        double zmax = s.Centroids().Skip(1).Max(q => Math.Abs(q.Z));
        Console.WriteLine(string.Format(CI, "  bubbles {0} (want 10), pieces {1}, max |z| of centroids {2:F3}; volume/desired: {3}",
            s.Mesh.BubbleCount, Pieces(s), zmax, string.Join(" ", Enumerable.Range(1, s.Mesh.BubbleCount).Select(k => (vol[k] / s.DesiredVolume[k]).ToString("F2", CI)))));
    }

    static int Pieces(FoamSolver s)
    {
        var m = s.Mesh;
        var parent = Enumerable.Range(0, m.BubbleCount + 1).ToArray();
        Func<int, int> find = null;
        find = x => parent[x] == x ? x : (parent[x] = find(parent[x]));
        var alive = new bool[m.BubbleCount + 1];
        foreach (var t in m.T)
        {
            if (t.Neg > 0) alive[t.Neg] = true;
            if (t.Pos > 0) alive[t.Pos] = true;
            if (t.Neg > 0 && t.Pos > 0) parent[find(t.Neg)] = find(t.Pos);
        }
        return Enumerable.Range(1, m.BubbleCount).Where(k => alive[k]).Select(find).Distinct().Count();
    }

    // Phase 5: bubbles resting on a host surface.
    static void HostTests(string which)
    {
        var plane = new PlaneHost(Vec3.Zero, new Vec3(0, 0, 1));
        Func<List<Vec3>, List<double>, double, HostSurface, bool, FoamSolver> make = (c, r, h, host, async) =>
        {
            string info;
            var mesh = MobiusMesher.Build(c, r, h, out info, host);
            Console.WriteLine("  mesh: " + info);
            var s = new FoamSolver(mesh, new SolverSettings { AsyncRearrange = async }) { Host = host };
            s.SetTargetRadii(r);
            return s;
        };
        if (which == "all" || which == "dome")
        {
            Console.WriteLine("\n== host: one bubble (r 1) on a plane -> hemisphere R = 2^(1/3) = 1.2599, p = 2/R = 1.5874 ==");
            var s = make(new List<Vec3> { new Vec3(0, 0, 0.3) }, new List<double> { 1.0 }, 0.1, plane, false);
            Run(s, 600, "relax");
            Vec3 c; double R;
            FoamAnalysis.FitSphere(FoamAnalysis.PairVertices(s.Mesh, 0, 1), out c, out R);
            Console.WriteLine(string.Format(CI, "  dome radius {0:F4} (want 1.2599), centre z {1:F4} (want 0), pressure {2:F4} (want 2/R = {3:F4}), volume {4:F4} (want {5:F4})",
                R, c.Z, s.Pressure[1], 2 / R, s.Mesh.Volumes()[1], 4.0 / 3 * Math.PI));
            Console.WriteLine("  " + FoamAnalysis.ContactAngles(s.Mesh));
        }
        if (which == "all" || which == "hover")
        {
            Console.WriteLine("\n== host: a bubble hovering 0.03 above the plane (inside the landing distance, not touching) -> one landing, then a dome ==");
            var s = make(new List<Vec3> { new Vec3(0, 0, 1.03) }, new List<double> { 1.0 }, 0.1, plane, false);
            int landings = 0;
            for (int i = 0; i < 800; i++)
            {
                s.Step();
                foreach (var l in s.RearrangeLog) { if (l.Contains("lands on")) landings++; Console.WriteLine("   " + (l.Length > 160 ? l.Substring(0, 160) + "..." : l)); }
                s.RearrangeLog.Clear();
            }
            Vec3 c; double R;
            FoamAnalysis.FitSphere(FoamAnalysis.PairVertices(s.Mesh, 0, 1), out c, out R);
            Console.WriteLine(string.Format(CI, "  landings {0} (want 1), on host {1}, dome radius {2:F4} (want 1.2599), centre z {3:F4}, volume {4:F4} (want {5:F4})",
                landings, OnHost(s), R, c.Z, s.Mesh.Volumes()[1], 4.0 / 3 * Math.PI));
        }
        if (which == "all" || which == "double")
        {
            Console.WriteLine("\n== host: two bubbles (r 1, 0.8) on a plane ==");
            var s = make(new List<Vec3> { new Vec3(-0.6, 0, 0.2), new Vec3(0.7, 0, 0.2) }, new List<double> { 1.0, 0.8 }, 0.1, plane, false);
            Run(s, 800, "relax");
            Console.WriteLine("  contact " + FoamAnalysis.ContactAngles(s.Mesh));
        }
        if (which == "all" || which == "raft")
        {
            Console.WriteLine("\n== host: raft. 3 bubbles on the plane, 5 dropped above it, Gather toward a point on the plane ==");
            var c = new List<Vec3> { new Vec3(-0.8, 0, 0.2), new Vec3(0.8, 0, 0.2), new Vec3(0, 1.3, 0.2),
                                     new Vec3(2.8, 0.5, 1.5), new Vec3(-2.8, 1.0, 1.2), new Vec3(0.3, -2.8, 1.8), new Vec3(2.2, 2.9, 1.0), new Vec3(-2.0, -2.2, 1.4) };
            var r = Enumerable.Repeat(0.7, c.Count).ToList();
            var s = make(c, r, 0.12, plane, Environment.GetEnvironmentVariable("ASYNC") != null);
            s.S.Gather = 0.5; s.S.GatherTo = new Vec3(0, 0.3, 0);
            for (int round = 0; round < 14; round++)
            {
                Run(s, 250, "gather round " + round + ", pieces " + Pieces(s) + ", on host " + OnHost(s) + "/" + c.Count);
                if (round >= 4 && Pieces(s) == 1 && OnHost(s) == c.Count && !s.RebuildPending) break;
            }
            s.S.Gather = 0;
            for (int round = 0; round < 3; round++) Run(s, 250, "Gather off");
            var vol = s.Mesh.Volumes();
            double ztop = s.Mesh.V.Max(p => p.Z);
            Console.WriteLine(string.Format(CI, "  pieces {0}, on host {1}/{2}, highest point z {3:F3} (a one-layer raft of r-0.7 bubbles ~ 1.1); volume/desired: {4}",
                Pieces(s), OnHost(s), c.Count, ztop, string.Join(" ", Enumerable.Range(1, s.Mesh.BubbleCount).Select(k => (vol[k] / s.DesiredVolume[k]).ToString("F2", CI)))));
            Console.WriteLine("  contact " + FoamAnalysis.ContactAngles(s.Mesh));
        }
        if (which == "all" || which == "ball")
        {
            Console.WriteLine("\n== host: 4 bubbles (r 0.8) on a ball of radius 3 (curved host) ==");
            var ball = new SphereHost(Vec3.Zero, 3);
            var dirs = new[] { new Vec3(0, 0, 1), new Vec3(0.45, 0, 0.89), new Vec3(-0.22, 0.39, 0.89), new Vec3(-0.22, -0.39, 0.89) };
            var c = dirs.Select(d => d.Normalized() * 3.2).ToList();
            var r = Enumerable.Repeat(0.8, c.Count).ToList();
            var s = make(c, r, 0.1, ball, false);
            Run(s, 800, "relax");
            double off = s.Mesh.T.Where(FoamMesh.IsSolid).SelectMany(t => new[] { t.A, t.B, t.C }).Distinct().Max(v => Math.Abs(ball.Height(s.Mesh.V[v])));
            Console.WriteLine(string.Format(CI, "  footprint vertices off the ball by at most {0:G2}; contact {1}", off, FoamAnalysis.ContactAngles(s.Mesh)));
            var vol = s.Mesh.Volumes();
            Console.WriteLine("  volume/desired: " + string.Join(" ", Enumerable.Range(1, s.Mesh.BubbleCount).Select(k => (vol[k] / s.DesiredVolume[k]).ToString("F3", CI))));
        }
    }

    // Big bubbles are meshed coarser (MobiusMesher.ScaleFor up to 4x CellSize).
    static void BigTests(string which)
    {
        if (which == "all" || which == "double")
        {
            Console.WriteLine("\n== big: double bubble r 3 + r 0.6 at CellSize 0.1 (big one meshed 4x coarser) ==");
            var c = new List<Vec3> { new Vec3(0, 0, 0), new Vec3(3.0, 0, 0) };
            var r = new List<double> { 3.0, 0.6 };
            var s = Relax(c, r, 0.1, 1200, new SolverSettings { Smooth = double.Parse(Environment.GetEnvironmentVariable("SMOOTH") ?? "0.3", CI) }, true);
            int extra = int.Parse(Environment.GetEnvironmentVariable("EXTRA") ?? "0");
            for (int done = 0; done < extra; done += 500) Run(s, 500, "extra relax");
            Vec3 cc; double fa, fb, fw;
            FoamAnalysis.FitSphere(FoamAnalysis.PairVertices(s.Mesh, 0, 1), out cc, out fa);
            FoamAnalysis.FitSphere(FoamAnalysis.PairVertices(s.Mesh, 0, 2), out cc, out fb);
            FoamAnalysis.FitSphere(FoamAnalysis.PairVertices(s.Mesh, 1, 2), out cc, out fw);
            double g = fa * fb / Math.Abs(fa - fb);
            Console.WriteLine(string.Format(CI, "  tris {0}; outer radii {1:F4} / {2:F4}; wall {3:F4} vs Glassner {4:F4} ({5:P2}); pressures {6:F4} vs 2/r {7:F4}, {8:F4} vs {9:F4}",
                s.Mesh.T.Count, fa, fb, fw, g, Math.Abs(fw - g) / g, s.Pressure[1], 2 / fa, s.Pressure[2], 2 / fb));
            // Per border edge: worst angle deviation and the height of the triangle on each film (0|1 big outer, 0|2 small outer, 1|2 wall).
            var m = s.Mesh;
            var rows = new List<Tuple<double, string>>();
            foreach (var kv in m.EdgeTris())
            {
                if (kv.Value.Count != 3) continue;
                int a = (int)(kv.Key >> 32), b = (int)(kv.Key & 0xffffffff);
                Vec3 e = (m.V[b] - m.V[a]).Normalized(), mid = (m.V[a] + m.V[b]) * 0.5;
                var dirs = new List<Vec3>(); var info2 = new List<string>();
                foreach (int ti in kv.Value)
                {
                    var t = m.T[ti];
                    int o = t.A != a && t.A != b ? t.A : (t.B != a && t.B != b ? t.B : t.C);
                    Vec3 d = m.V[o] - mid; Vec3 dp = d - e * Vec3.Dot(d, e);
                    dirs.Add(dp.Normalized());
                    info2.Add(string.Format(CI, "{0}|{1} h{2:F3}", Math.Min(t.Neg, t.Pos), Math.Max(t.Neg, t.Pos), dp.Length));
                }
                double worst = 0;
                for (int i = 0; i < 3; i++) for (int j = i + 1; j < 3; j++)
                    worst = Math.Max(worst, Math.Abs(Math.Acos(Math.Max(-1, Math.Min(1, Vec3.Dot(dirs[i], dirs[j])))) * 180 / Math.PI - 120));
                rows.Add(Tuple.Create(worst, string.Format(CI, "edge {0:F3}: ", (m.V[b] - m.V[a]).Length) + string.Join(", ", info2.OrderBy(x => x))));
            }
            rows.Sort((x, y) => y.Item1.CompareTo(x.Item1));
            Console.WriteLine(string.Format(CI, "  border edges {0}; > 10 deg off: {1}; worst five:", rows.Count, rows.Count(x => x.Item1 > 10)));
            foreach (var row in rows.Take(5)) Console.WriteLine(string.Format(CI, "    {0,5:F1} deg  {1}", row.Item1, row.Item2));
            Console.WriteLine("    median: " + rows[rows.Count / 2].Item2 + string.Format(CI, " ({0:F1} deg)", rows[rows.Count / 2].Item1));
        }
        if (which == "all" || which == "add")
        {
            Console.WriteLine("\n== big: Alex's cluster (big_gh) + an r 7.07 bubble dropped next to it (refused in GH before) ==");
            List<double> r;
            var s = LoadFixture("fixtures/big_gh", out r, new SolverSettings { AsyncRearrange = true });
            Run(s, 400, "settle, tris " + s.Mesh.T.Count);
            s.S.Gather = 0.5; s.S.GatherTo = new Vec3(0, -1.5, 0);
            s.RequestAdd(7.07, 1, true, new Vec3(-2.7, -1.4, 9.0));
            for (int round = 0; round < 12; round++) Run(s, 250, "after r 7.07 add, round " + round + ", tris " + s.Mesh.T.Count + ", pieces " + Pieces(s));
            s.S.Gather = 0;
            for (int round = 0; round < 4; round++) Run(s, 250, "Gather off, tris " + s.Mesh.T.Count);
            var vol = s.Mesh.Volumes();
            Console.WriteLine("  bubbles " + s.Mesh.BubbleCount + ", pieces " + Pieces(s) + ", tris " + s.Mesh.T.Count + "; volume/desired: " +
                string.Join(" ", Enumerable.Range(1, s.Mesh.BubbleCount).Select(k => (vol[k] / s.DesiredVolume[k]).ToString("F2", CI))));
        }
    }

    static int OnHost(FoamSolver s)
    {
        var on = new HashSet<int>();
        foreach (var t in s.Mesh.T) if (FoamMesh.IsSolid(t)) on.Add(t.Neg == FoamMesh.Solid ? t.Pos : t.Neg);
        return on.Count;
    }

    static void LiveAdd()
    {
        Console.WriteLine("\n== live add: pack10 + bubble r 0.6 at an interior node ==");
        List<double> r;
        var s = LoadFixture("fixtures/pack10_gh", out r);
        Run(s, 300, "settle");
        s.RequestAdd(0.6, 1);
        Run(s, 1, "add");
        Console.WriteLine("  bubbles now " + s.Mesh.BubbleCount);
        Run(s, 400, "inflating");
        Run(s, 400, "settling");
        var vol = s.Mesh.Volumes();
        int k = s.Mesh.BubbleCount;
        Console.WriteLine(string.Format(CI, "  new bubble volume {0:F4} vs desired {1:F4}, pressure {2:F2}", vol[k], 4.0 / 3 * Math.PI * 0.216, s.Pressure[k]));
    }

    static void DoubleBubble(double rA, double rB, double spacing)
    {
        double d = Math.Sqrt(rA * rA + rB * rB - rA * rB) * spacing;
        Console.WriteLine(string.Format(CI, "\n== Double bubble rA={0} rB={1}, start spacing {2}x Glassner ==", rA, rB, spacing));
        var s = Relax(new List<Vec3> { new Vec3(0, 0, 0), new Vec3(d, 0, 0) }, new List<double> { rA, rB }, rB / 7, 3000);
        Vec3 c; double fa, fb, fc;
        FoamAnalysis.FitSphere(FoamAnalysis.PairVertices(s.Mesh, 0, 1), out c, out fa);
        FoamAnalysis.FitSphere(FoamAnalysis.PairVertices(s.Mesh, 0, 2), out c, out fb);
        FoamAnalysis.FitSphere(FoamAnalysis.PairVertices(s.Mesh, 1, 2), out c, out fc);
        Console.WriteLine(string.Format(CI, "  fitted radii: outer A {0:F4}, outer B {1:F4}, wall {2:F4}", fa, fb, fc));
        Console.WriteLine(string.Format(CI, "  Glassner wall from fitted A,B: {0:F4} (error {1:P2})", fa * fb / (fa - fb), Math.Abs(fc - fa * fb / (fa - fb)) / fc));
        Console.WriteLine(string.Format(CI, "  pressure A {0:F4} vs 2/rA {1:F4}; B {2:F4} vs 2/rB {3:F4}", s.Pressure[1], 2 / fa, s.Pressure[2], 2 / fb));
    }

    static void Triple()
    {
        Console.WriteLine("\n== Triple bubble r = 1, 0.85, 0.7 (triangle placement) ==");
        var c = new List<Vec3> { new Vec3(0, 0, 0), new Vec3(1.0, 0, 0), new Vec3(0.45, 0.85, 0) };
        Relax(c, new List<double> { 1.0, 0.85, 0.7 }, 0.07, 4000);
    }

    static void Quad()
    {
        Console.WriteLine("\n== Quadruple bubble, equal, tetrahedral placement ==");
        double a = 1 / (2 * Math.Sqrt(2)); // tetra edge = r: equal spheres meeting at 60 degrees
        var c = new List<Vec3> { new Vec3(a, a, a), new Vec3(a, -a, -a), new Vec3(-a, a, -a), new Vec3(-a, -a, a) };
        Relax(c, new List<double> { 1, 1, 1, 1 }, 0.1, 4000);
    }

    static void RandomCluster(int n, int seed)
    {
        Console.WriteLine("\n== Random cluster n=" + n + " seed=" + seed + " ==");
        var rnd = new Random(seed);
        var c = new List<Vec3>(); var r = new List<double>();
        for (int i = 0; i < n; i++)
        {
            c.Add(new Vec3(rnd.NextDouble() * 2.4, rnd.NextDouble() * 2.4, rnd.NextDouble() * 1.6));
            r.Add(0.5 + rnd.NextDouble() * 0.6);
        }
        double worst = ClusterPacker.Pack(c, r, 1000, 0.01);
        Console.WriteLine(string.Format(CI, "  packed: worst touching-pair spacing error {0:P1}", worst));
        Relax(c, r, 0.08, 1000);
    }

    // inputs.txt: "cell <h>" then one "bubble x y z r" line per bubble.
    static void Replay(string dir, int steps)
    {
        var c = new List<Vec3>(); var r = new List<double>(); double h = 0.1;
        foreach (var line in File.ReadAllLines(Path.Combine(dir, "inputs.txt")))
        {
            var p = line.Split(' ');
            if (p[0] == "cell") h = double.Parse(p[1], CI);
            if (p[0] == "bubble")
            {
                c.Add(new Vec3(double.Parse(p[1], CI), double.Parse(p[2], CI), double.Parse(p[3], CI)));
                r.Add(double.Parse(p[4], CI));
            }
        }
        Console.WriteLine("Replaying " + c.Count + " bubbles, cell " + h);
        var s = Relax(c, r, h, steps, null, true);
        string outPath = Path.Combine(dir, "replay_result.obj");
        File.WriteAllText(outPath, FoamAnalysis.ToObj(s.Mesh));
        Console.WriteLine("  wrote " + outPath);
    }

    // Per-bubble geometry for msval (MacPherson-Srolovitz check).
    class CellGeom
    {
        public int Id, Faces, BadEdges; public bool Interior;
        public double Volume, Area, BorderLen, L, RateSolver, RateMS, BorderAngle;
    }
    static Dictionary<int, CellGeom> Measure(FoamMesh m, double[] pressure)
    {
        var tris = new Dictionary<int, List<int>>();
        for (int t = 0; t < m.T.Count; t++)
        {
            var ft = m.T[t];
            if (ft.Neg > 0) { if (!tris.ContainsKey(ft.Neg)) tris[ft.Neg] = new List<int>(); tris[ft.Neg].Add(t); }
            if (ft.Pos > 0) { if (!tris.ContainsKey(ft.Pos)) tris[ft.Pos] = new List<int>(); tris[ft.Pos].Add(t); }
        }
        var vol = m.Volumes();
        var res = new Dictionary<int, CellGeom>();
        foreach (var kv in tris)
        {
            int k = kv.Key;
            var g = new CellGeom { Id = k, Interior = true, Volume = k < vol.Length ? vol[k] : 0 };
            var nbr = new HashSet<int>();
            var edges = new Dictionary<long, List<int>>();
            Func<int, int> other = t => m.T[t].Neg == k ? m.T[t].Pos : m.T[t].Neg;
            // outward unit normal of triangle t for cell k ((B-A)x(C-A) points out of Neg)
            Func<int, Vec3> nrm = t =>
            {
                var ft = m.T[t]; var n = Vec3.Cross(m.V[ft.B] - m.V[ft.A], m.V[ft.C] - m.V[ft.A]);
                n = n * (1 / Math.Max(1e-30, n.Length)); return ft.Neg == k ? n : n * -1;
            };
            foreach (int t in kv.Value)
            {
                var ft = m.T[t]; int o = other(t);
                if (o <= 0) g.Interior = false; else nbr.Add(o);
                double a = 0.5 * Vec3.Cross(m.V[ft.B] - m.V[ft.A], m.V[ft.C] - m.V[ft.A]).Length;
                g.Area += a;
                double po = o > 0 && o < pressure.Length ? pressure[o] : 0;
                g.RateSolver += a * (pressure[k] - po);
                int[] vv = { ft.A, ft.B, ft.C };
                for (int e = 0; e < 3; e++)
                {
                    int p = vv[e], q = vv[(e + 1) % 3];
                    long key = (long)Math.Min(p, q) * 4000000000L + Math.Max(p, q);
                    if (!edges.ContainsKey(key)) edges[key] = new List<int>();
                    edges[key].Add(t);
                }
            }
            double imc = 0, angSum = 0; int angN = 0;
            foreach (var e in edges)
            {
                if (e.Value.Count != 2) { g.BadEdges++; continue; }
                int t1 = e.Value[0], t2 = e.Value[1];
                int p = (int)(e.Key / 4000000000L), q = (int)(e.Key % 4000000000L);
                double len = (m.V[p] - m.V[q]).Length;
                var n1 = nrm(t1); var n2 = nrm(t2);
                double th = Math.Acos(Math.Max(-1, Math.Min(1, Vec3.Dot(n1, n2))));
                var f2 = m.T[t2]; int opp = f2.A != p && f2.A != q ? f2.A : f2.B != p && f2.B != q ? f2.B : f2.C;
                if (Vec3.Dot(m.V[opp] - m.V[p], n1) > 0) th = -th;     // concave (reflex) edge
                imc += 0.5 * len * th;
                if (other(t1) != other(t2)) { g.BorderLen += len; angSum += (Math.PI - Math.Abs(th)) * len; angN++; }
            }
            g.Faces = nbr.Count;
            g.L = imc / (2 * Math.PI);
            g.RateMS = 4 * Math.PI * (g.L - g.BorderLen / 12);
            g.BorderAngle = g.BorderLen > 0 ? angSum / g.BorderLen * 180 / Math.PI : 0;
            res[k] = g;
        }
        return res;
    }

    // Segment p-q against triangle a-b-c (Moller-Trumbore), strictly inside both.
    static bool SegTri(Vec3 p, Vec3 q, Vec3 a, Vec3 b, Vec3 c)
    {
        var d = q - p; var e1 = b - a; var e2 = c - a;
        var h = Vec3.Cross(d, e2); double det = Vec3.Dot(e1, h);
        if (Math.Abs(det) < 1e-14) return false;
        double f = 1 / det; var s0 = p - a;
        double u = f * Vec3.Dot(s0, h); if (u < 1e-9 || u > 1 - 1e-9) return false;
        var qv = Vec3.Cross(s0, e1);
        double v = f * Vec3.Dot(d, qv); if (v < 1e-9 || u + v > 1 - 1e-9) return false;
        double t = f * Vec3.Dot(e2, qv);
        return t > 1e-9 && t < 1 - 1e-9;
    }
}
