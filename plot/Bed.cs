using System;
using System.Collections.Generic;
using System.Linq;

// Foam bed (Alex, 2026-10-19): the A3 sheet IS the plane the bubbles sit on. Bubbles are dropped onto it one at
// a time, each settling into the lowest hollow of the pile, so the foam builds up several layers deep; we look
// up at it from below, through the plane. The foam runs off the edges of the sheet (the pile is deposited over a
// larger area than the window). Many bubbles, wide size range.
//   mist     transparent stipple: walls and skin in dots, every Plateau border as a run of dots, the borders on
//            the plane (the footprint pattern, nearest to us) densest, borders higher up the pile sparser
//   lattice  borders only, thickened: every border drawn with parallel passes, thickest on the plane and thinning
//            with height, so the pile reads in depth
public class BedSettings
{
    public int Count = 120;
    public double RMin = 0.12, RMax = 1.2, SizeSkew = 2.2;   // ~10:1 sizes, mostly small
    public double Layers = 3.0;          // footprint area of all bubbles / deposition area: how deep the pile gets
    public double Overlap = 0.8;         // centre distance between touching bubbles, as a fraction of r1 + r2
    public int Candidates = 8;           // drop positions tried per bubble; the lowest wins
    public int TriangleBudget = 200000;
    public bool Draft;
    // --coarse k (2026-12-06): solve the topology on a mesh k x coarser (about 1/k^2 the triangles: every step, rebuild
    // and remesh is cheaper), then refine the SAME mesh to the normal cell by splitting edges and finish there.
    // 1 = off (the old single-resolution solve).
    // Starting arrangement (2026-12-07, A/B against the drop): Settle = relax the dropped centres as soft spheres at foam
    // packing spacing (0.9 (r1 + r2)) with gravity onto the bed; Calibrate = shift each bubble's cell
    // boundary before meshing so every cell starts at its target volume (no inflation phase). --start drop|settle|calibrate|both
    public bool StartSettle, StartCalibrate;
    public bool Probe;
    // --age k [--age-keep f] (2026-12-07): after the coarse relax, age the pile (gas diffusion, SolverSettings.Coarsening = k)
    // until a fraction f of the bubbles is left, then settle. Gives the size spread a real ageing foam has instead of the
    // drawn radius range. 0 = off.
    public double Age = 0, AgeKeep = 0.5;                   // --probe: stop after the coarse relax (no settle passes, no refine): quick A/B of starts
    public double Coarse = 2;   // default since 2026-12-07 (bed 3311: 57 min clean vs 2 h 4 min pinched); --coarse 1 = old single-resolution solve
    public bool Box;                     // --box: an open glass box (floor + 4 walls) = the window + Inset per side; walls cropped out
    public double Inset = 0.6;           // box margin outside the window, x RMax                   // --draft: coarse mesh, short relax, no settle pass (composition preview)
    public double Margin = 10;           // mm of paper around the drawing (plotter safety)
    // Filled in by Generate: the window (world units, on the plane z = 0) the sheet shows.
    public double WinW, WinH;
}

public static partial class Edition
{
    public static FoamSolver GenerateBed(EditionSettings e, BedSettings b, Action<string> log)
    {
        var rng = new Random(e.Seed);
        int n = b.Count;
        var r = new List<double>();
        for (int i = 0; i < n; i++) r.Add(b.RMin + (b.RMax - b.RMin) * Math.Pow(rng.NextDouble(), b.SizeSkew));
        // Window with the sheet's aspect; deposition area = window + a rim, sized so the footprints cover it
        // b.Layers times over.
        double aspect = (e.SheetH - 2 * b.Margin) / (e.SheetW - 2 * b.Margin);
        double rim = (b.Box ? b.Inset : 0.6) * b.RMax, A = r.Sum(x => Math.PI * x * x) / b.Layers;
        double qa = aspect, qb = 2 * rim * (1 + aspect), qc = 4 * rim * rim - A;
        double w = (-qb + Math.Sqrt(qb * qb - 4 * qa * qc)) / (2 * qa);
        b.WinW = w; b.WinH = w * aspect;
        double dx = w / 2 + rim, dy = b.WinH / 2 + rim;
        // Deposition: each bubble tries a few drop positions and lands as low as it can, resting on the plane
        // (centre 0.3 r above it: a dome) or on the bubbles below it.
        var c = new List<Vec3>();
        for (int i = 0; i < n; i++)
        {
            Vec3 best = Vec3.Zero; double bz = double.MaxValue;
            for (int t = 0; t < b.Candidates; t++)
            {
                // box: centres kept inside the walls (a bubble may touch a wall, not straddle it)
                double ix = b.Box ? Math.Max(0, dx - 0.7 * r[i]) : dx, iy = b.Box ? Math.Max(0, dy - 0.7 * r[i]) : dy;
                double x = (rng.NextDouble() * 2 - 1) * ix, y = (rng.NextDouble() * 2 - 1) * iy, z = 0.3 * r[i];
                for (int j = 0; j < c.Count; j++)
                {
                    double reach = b.Overlap * (r[i] + r[j]);
                    double hx = x - c[j].X, hy = y - c[j].Y, d2 = hx * hx + hy * hy;
                    if (d2 < reach * reach) z = Math.Max(z, c[j].Z + Math.Sqrt(reach * reach - d2));
                }
                if (z < bz) { bz = z; best = new Vec3(x, y, z); }
            }
            c.Add(best);
        }
        if (b.StartSettle) SettleCentres(c, r, b.Box ? dx : double.MaxValue, b.Box ? dy : double.MaxValue, log);
        HostSurface plane = b.Box ? (HostSurface)new BoxHost(0, 0, dx, dy) : new PlaneHost(Vec3.Zero, new Vec3(0, 0, 1));
        double area = r.Sum(x => 4 * Math.PI * x * x);
        double h = Math.Max(r.Min() / 5, Math.Sqrt(area / (0.433 * b.TriangleBudget)));
        string info;
        double hb = b.Coarse > 1 && !b.Draft ? h * b.Coarse : h;
        FoamMesh mesh;
        if (b.StartCalibrate)
        {
            var sw0 = System.Diagnostics.Stopwatch.StartNew();
            var fn = BubbleFunctions.FromSpheres(c, r, plane);
            double pad = 0.5 * r.Max() + 2 * hb;
            Vec3 lo = new Vec3(c.Min(p => p.X) - r.Max() - pad, c.Min(p => p.Y) - r.Max() - pad, -2 * hb);
            Vec3 hi = new Vec3(c.Max(p => p.X) + r.Max() + pad, c.Max(p => p.Y) + r.Max() + pad, c.Max(p => p.Z) + r.Max() + pad);
            var target = new double[n + 1];
            for (int k = 1; k <= n; k++) target[k] = 4.0 / 3.0 * Math.PI * r[k - 1] * r[k - 1] * r[k - 1];
            string cal = Rearranger.CalibrateVolumes(fn, lo, hi, hb / 1.5, target, n);
            mesh = MobiusMesher.Build(fn, lo, hi, hb, out info, MobiusMesher.SizeScale(r, hb, 6));
            log(string.Format(CI, "  start: cells calibrated to target volumes in {0:F1} s ({1})", sw0.Elapsed.TotalSeconds, cal));
        }
        else mesh = MobiusMesher.Build(c, r, hb, out info, plane);
        var s = new FoamSolver(mesh, new SolverSettings { Rearrange = true }) { Host = plane };
        s.SetTargetRadii(r);
        Snap(s, hb > h ? "built (coarse)" : "built");
        if (b.Box) log(string.Format(CI, "  glass box {0:F2} x {1:F2} (window + {2:F2} per side, cropped out)", 2 * dx, 2 * dy, dx - w / 2));
        log(string.Format(CI, "foam bed (seed {0}): {1} bubbles, r {2:F2}..{3:F2}, pile height {4:F2}, window {5:F1} x {6:F1}, cell {7:F3}, {8} triangles",
            e.Seed, n, r.Min(), r.Max(), c.Max(p => p.Z + 0), b.WinW, b.WinH, h, mesh.T.Count));
        if (b.Draft) { Relax(s, log, 300); log("  draft: settle pass skipped"); Snap(s, "draft done"); }
        else if (hb > h)
        {
            var sw = System.Diagnostics.Stopwatch.StartNew();
            log(string.Format(CI, "  coarse phase: cell {0:F3} ({1}x), {2} triangles", hb, b.Coarse, mesh.T.Count));
            Relax(s, log, 1200);
            if (b.Probe)
            {
                var st = MeasureStress(s);
                log(string.Format(CI, "  probe: coarse relax {0:F0} s, {1} steps, {2} rearrangements, area {3:F3}, {4}", sw.Elapsed.TotalSeconds, s.Steps, s.Rearrangements, s.Area, st));
                Snap(s, "settled (probe)");
                return s;
            }
            if (b.Age > 0)
            {
                var swa = System.Diagnostics.Stopwatch.StartNew();
                int alive0 = n - s.DeadBubbles.Count, keep = Math.Max(4, (int)Math.Round(b.AgeKeep * alive0));
                s.S.Coarsening = b.Age;
                int st0 = s.Steps;
                while (s.Mesh.BubbleCount - s.DeadBubbles.Count > keep && s.Steps - st0 < 20000)
                {
                    for (int i = 0; i < 200; i++) s.Step();
                    s.RearrangeLog.Clear();
                    Snap(s, "ageing");
                }
                s.S.Coarsening = 0;
                log(string.Format(CI, "  aged: {0} -> {1} bubbles in {2} steps ({3:F0} s)", alive0, s.Mesh.BubbleCount - s.DeadBubbles.Count, s.Steps - st0, swa.Elapsed.TotalSeconds));
                Relax(s, log, 400);
            }
            Settle(s, log, "coarse");
            log(string.Format(CI, "  coarse phase done in {0:F0} s ({1} steps, {2} rearrangements)", sw.Elapsed.TotalSeconds, s.Steps, s.Rearrangements));
            // Refine: split the coarse mesh's edges down to the normal size (no rebuild: same films, same topology), then a
            // fresh solver at the fine size; volumes snap back through its Newton correction.
            sw.Restart();
            var fine = s.Mesh.Clone();
            // targets from the coarse solver's volumes (same as r unless the pile was aged; dead bubbles -> 0)
            var rNow = new List<double>();
            for (int k = 1; k <= n; k++) rNow.Add(s.IsDead(k) ? 0 : Math.Pow(3 * Math.Max(0, s.TargetVolume[k]) / (4 * Math.PI), 1.0 / 3));
            var res = Remesher.Run(fine, h, 3, MobiusMesher.SizeScale(rNow, h, new SolverSettings().EdgesPerRadius));
            var s2 = new FoamSolver(fine, new SolverSettings { Rearrange = true }) { Host = plane };
            s2.SetTargetRadii(rNow);
            s2.Prof = s.Prof; s2.RebuildProf = s.RebuildProf;   // one profile for the whole solve
            s2.Prof.Add("refine", sw.Elapsed.TotalSeconds);
            log(string.Format(CI, "  refined: {0} -> {1} triangles ({2} splits, {3} collapses, {4} flips) in {5:F1} s",
                s.Mesh.T.Count, fine.T.Count, res.Splits, res.Collapses, res.Flips, sw.Elapsed.TotalSeconds));
            Snap(s2, "refined");
            Relax(s2, log, 600);
            Settle(s2, log);
            s = s2;
        }
        else { Relax(s, log, 1200); Settle(s, log); }
        return s;
    }

    // Soft-sphere settle of the dropped centres: pairs pushed apart to 0.9 (r1 + r2), about the spacing at which
    // foam cells hold their target volumes, moves split by volume (the big bubble moves less), gravity pulls every bubble down
    // toward its floor height (0.3 r, as the drop uses), box walls keep centres inside. No pull between pairs: piles only
    // compact under gravity, as the bubbles of a real bed do.
    static void SettleCentres(List<Vec3> c, List<double> r, double wx, double wy, Action<string> log)
    {
        int n = c.Count;
        var x = c.ToArray();
        // Gravity ramps from g0 to 0 over the first 400 iterations, then overlap removal alone until no pair overlaps by
        // more than 1% (a constant pull crushed the pile into the floor: worst overlap 22%, top 2.81 -> 0.74).
        double rMean = r.Average(), g0 = 0.005 * rMean;
        double worst = 0; int it;
        for (it = 0; it < 3000; it++)
        {
            double g = it < 400 ? g0 * (1 - it / 400.0) : 0;
            var mv = new Vec3[n];
            var wsum = new double[n];
            worst = 0;
            for (int i = 0; i < n; i++)
                for (int j = i + 1; j < n; j++)
                {
                    double d0 = 0.9 * (r[i] + r[j]);   // foam packing: each cell ~ its target volume (the double-bubble d^2 = r1^2+r2^2-r1 r2 is far tighter and starved every cell)
                    Vec3 dv = x[j] - x[i];
                    double d = dv.Length;
                    if (d >= d0) continue;
                    worst = Math.Max(worst, (d0 - d) / d0);
                    Vec3 u = d > 1e-9 ? dv * (1 / d) : new Vec3(0, 0, 1);
                    double vi = r[i] * r[i] * r[i], vj = r[j] * r[j] * r[j], over = d0 - d;
                    mv[i] = mv[i] - u * (over * vj / (vi + vj)); mv[j] = mv[j] + u * (over * vi / (vi + vj));
                    wsum[i] += 1; wsum[j] += 1;
                }
            for (int i = 0; i < n; i++)
            {
                Vec3 p = x[i];
                if (wsum[i] > 0) p = p + mv[i] * (0.8 / wsum[i]);
                p = new Vec3(p.X, p.Y, p.Z - g);
                double floor = 0.3 * r[i];
                if (p.Z < floor) p = new Vec3(p.X, p.Y, floor);
                double ix = Math.Max(0, wx - 0.7 * r[i]), iy = Math.Max(0, wy - 0.7 * r[i]);
                p = new Vec3(Math.Max(-ix, Math.Min(ix, p.X)), Math.Max(-iy, Math.Min(iy, p.Y)), p.Z);
                x[i] = p;
            }
            if (it >= 400 && worst < 0.01) break;
        }
        double z0 = c.Max(p => p.Z), z1 = x.Max(p => p.Z);
        for (int i = 0; i < n; i++) c[i] = x[i];
        log(string.Format(CI, "  start: soft-sphere settle, {0} iterations, worst overlap {1:P1}, pile top {2:F2} -> {3:F2}", it, worst, z0, z1));
    }

    public static Plot BedSheet(FoamSolver s, BedSettings b, string kind, HatchStyle baseSt, EditionSettings e, int seed)
    {
        var p = NewPlot(e);
        var rng = new Random(seed * 7 + 3);
        // Looking straight up through the plane. Window corners fit the frame exactly (same aspect).
        var v = new View { Forward = new Vec3(0, 0, 1), Seed = seed };
        double[] fr = { b.Margin / p.Width, b.Margin / p.Height, 1 - 2 * b.Margin / p.Width, 1 - 2 * b.Margin / p.Height };
        var fit = new List<Vec3> { new Vec3(-b.WinW / 2, -b.WinH / 2, 0), new Vec3(b.WinW / 2, b.WinH / 2, 0) };
        double x0 = b.Margin, y0 = b.Margin, x1 = p.Width - b.Margin, y1 = p.Height - b.Margin;

        // Every Plateau border, the footprint outlines on the plane included, in 3D (the foam is transparent:
        // no hidden-line removal), with its height above the plane.
        var skin = Frame(s, v, 0, fr, p, e, baseSt, fit);
        double zTop = s.Mesh.V.Max(q => q.Z);
        var borders = BorderClean.Clean(s.Mesh, s.TargetEdge, new BorderCleanSettings { Spacing = s.TargetEdge * 0.5, IncludeHost = true });
        if (kind == "meniscus" || kind == "wet-lattice" || kind == "deep-stipple" || kind == "depth-hatch" || kind == "windows" || kind == "deep-windows")
            return Meniscus(s, b, skin, borders, zTop, v, fr, fit, p, e, baseSt, seed, kind);
        var lines = new List<KeyValuePair<double, List<V2>>>();   // (height 0..1, sheet polyline)
        foreach (var bd in borders)
        {
            var pts = new List<Vec3>(bd.Points);
            if (bd.Closed && pts.Count > 0) pts.Add(pts[0]);
            if (pts.Count < 2) continue;
            double hgt = bd.OnHost ? 0 : Math.Max(0, Math.Min(1, pts.Average(q => q.Z) / zTop));
            foreach (var run in ClipRect(new List<List<V2>> { Smooth2(pts.Select(skin.Project).ToList()) }, x0, y0, x1, y1))
                lines.Add(new KeyValuePair<double, List<V2>>(hgt, run));
        }

        if (kind == "mist")
        {
            // Round 1 (0.30 mm dots, tone 0.9/0.75) filled the sheet an even grey (229k dots): seen from below the
            // whole sheet is foam, so the dots must be much sparser and keep the paper in the lights.
            var ms = new MarkSettings { DotMin = 0.36, DotGamma = 1.8 };
            // Interior walls (the nearest one at each point), sparser dots, behind.
            var classic = Clone(e); classic.Light = "classic";
            var inner = Frame(s, v, -1, fr, p, classic, Clone(baseSt), fit);
            var inMs = new MarkSettings { DotMin = ms.DotMin * 1.4, DotMax = ms.DotMax, DotGamma = ms.DotGamma, DotLength = ms.DotLength };
            p.Layer("inner").AddRange(ClipRect(Stipple(inner, inMs, rng, 0.66), x0, y0, x1, y1));
            // Borders as runs of dots: the footprint pattern on the plane tight, higher borders sparser.
            foreach (var kv in lines)
            {
                double sp = 0.28 + 0.55 * kv.Key;
                p.Layer(kv.Key == 0 ? "hatch" : "innerborders").AddRange(DotLines(new List<List<V2>> { kv.Value }, sp, 0.05, ms, rng));
            }
            // The outer skin (where the pile's outside faces us), denser dots.
            p.Layer("hatch").AddRange(ClipRect(Stipple(skin, ms, rng, 0.8), x0, y0, x1, y1));
        }
        else
        {
            // Lattice: thickness from height: up to 4 parallel passes 0.17 mm apart on the plane, 1 at the top.
            foreach (var kv in lines)
            {
                int passes = Math.Max(1, (int)Math.Round(1 + 3 * Math.Pow(1 - kv.Key, 1.6)));
                p.Layer(passes >= 3 ? "outline" : "innerborders").AddRange(Thicken(kv.Value, passes, 0.17));
            }
        }
        AddLabel(p, MarkSettings.NameOf(kind) + "  (FOAM BED " + kind + ")  " + s.Mesh.BubbleCount + " BUBBLES  SEED " + seed);
        return p;
    }

    // Parallel copies of a polyline, `passes` of them `gap` mm apart, centred on it.
    static List<List<V2>> Thicken(List<V2> l, int passes, double gap)
    {
        var res = new List<List<V2>>();
        var pts = Densify(l, 0.3).ToList();
        if (pts.Count < 2) return res;
        for (int k = 0; k < passes; k++)
        {
            double off = (k - (passes - 1) / 2.0) * gap;
            var o = new List<V2>(pts.Count);
            for (int i = 0; i < pts.Count; i++)
            {
                int j = Math.Min(pts.Count - 1, i + 1), m = Math.Max(0, i - 1);
                var d = (pts[j] - pts[m]).Normalized();
                o.Add(pts[i] + new V2(-d.Y, d.X) * off);
            }
            if (k % 2 == 1) o.Reverse();   // boustrophedon: the pen comes back along the next pass
            res.Add(Hatcher.Simplify(o, 0.01));
        }
        return res;
    }

    // Polylines cut to a rectangle (point sampling at 0.2 mm; fine for drawing).
    static List<List<V2>> ClipRect(List<List<V2>> lines, double x0, double y0, double x1, double y1)
    {
        var res = new List<List<V2>>();
        foreach (var l in lines)
        {
            var cur = new List<V2>();
            foreach (var q in Densify(l, 0.2))
            {
                if (q.X >= x0 && q.X <= x1 && q.Y >= y0 && q.Y <= y1) cur.Add(q);
                else { if (cur.Count >= 2) res.Add(Hatcher.Simplify(cur, 0.01)); cur = new List<V2>(); }
            }
            if (cur.Count >= 2) res.Add(Hatcher.Simplify(cur, 0.01));
        }
        return res;
    }
}
