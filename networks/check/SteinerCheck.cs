// Checks for SteinerFinder.cs: closed-form Steiner trees, then star vs MST vs Physarum-seeded starts on random points.
using System;
using System.Collections.Generic;
using System.Linq;
using Rhino.Geometry;
using Pneuhaus.Networks;

static class SteinerCheck
{
    static int fails = 0;
    static void Expect(string name, double got, double want, double tol)
    {
        bool ok = Math.Abs(got - want) <= tol * Math.Abs(want);
        if (!ok) fails++;
        Console.WriteLine("  [{0}] {1}: {2:F4} (expected {3:F4})", ok ? "ok" : "FAIL", name, got, want);
    }

    static SteinerSolver Solve(List<Point3d> pts, List<Polyline> seed, int start)
    {
        var s = new SteinerSolver();
        s.Init(pts, seed, start);
        s.MinLength = 1e-3 * s.Scale; s.Tolerance = 1e-6 * s.Scale;
        s.Solve(200000, 20000);
        return s;
    }

    public static int Run(string[] args)
    {
        int seed = args.Length > 1 ? int.Parse(args[1]) : 1;
        int npts = args.Length > 2 ? int.Parse(args[2]) : 12;

        Console.WriteLine("closed-form cases:");
        var tri = new List<Point3d> { new Point3d(0, 0, 0), new Point3d(1, 0, 0), new Point3d(0.5, Math.Sqrt(3) / 2, 0) };
        foreach (int st in new[] { 0, 1 }) { var s = Solve(tri, null, st); Expect("equilateral triangle, start " + st, s.Length(), Math.Sqrt(3), 0.002); }
        var sq = new List<Point3d> { new Point3d(0, 0, 0), new Point3d(1, 0, 0), new Point3d(1, 1, 0), new Point3d(0, 1, 0) };
        foreach (int st in new[] { 0, 1 }) { var s = Solve(sq, null, st); Expect("unit square, start " + st, s.Length(), 1 + Math.Sqrt(3), 0.002); }
        // obtuse triangle (angle > 120 at one corner): no Steiner point, SMT = MST
        var obt = new List<Point3d> { new Point3d(0, 0, 0), new Point3d(2, 0, 0), new Point3d(1, 0.2, 0) };
        { var s = Solve(obt, null, 0); Expect("obtuse triangle (SMT = MST)", s.Length(), s.TerminalMst(), 0.002); }
        // regular tetrahedron corners (3D): SMT/MST ~ 0.8130 (2 Steiner points; Smith 1992)
        var tet = new List<Point3d> { new Point3d(1, 1, 1), new Point3d(1, -1, -1), new Point3d(-1, 1, -1), new Point3d(-1, -1, 1) };
        { var s = Solve(tet, null, 0); Expect("regular tetrahedron", s.Length() / s.TerminalMst(), 0.8130, 0.002); }

        Console.WriteLine("random points in the LVL3 box (seed {0}, {1} points):", seed, npts);
        var rnd = new Random(seed);
        var pts = new List<Point3d>();
        for (int i = 0; i < npts; i++) pts.Add(new Point3d(10 + rnd.NextDouble() * 118, 10 + rnd.NextDouble() * 172, 4 + rnd.NextDouble() * 28));
        foreach (int st in new[] { 0, 1 })
        {
            var sw = System.Diagnostics.Stopwatch.StartNew();
            var s = Solve(pts, null, st);
            Console.Write(s.Report()); Console.WriteLine("  ({0} ms)", sw.ElapsedMilliseconds);
        }

        // seeded from a Physarum run (curved, loops kept: the solver relaxes it and handles loops)
        var e = new PhysarumEngine();
        e.Init(pts, new Box(new BoundingBox(0, 0, 0, 138, 192, 36)), 0, PhysarumEngine.DefaultPopulation, seed);
        e.SetTerminals(pts);
        for (int k = 0; k < 1600; k++) e.Step();
        foreach (double minLoop in new[] { 1000.0, 0.0 })
        {
            var g = NetworkExtractor.Extract(e, new ExtractSettings { MinLoop = minLoop });
            List<Polyline> pl; List<Point3d> np; List<int> deg, term, ea, eb;
            g.ToWorld(e, out pl, out np, out deg, out term, out ea, out eb);
            var s = Solve(pts, pl, 0);
            Console.WriteLine("-- seeded from Physarum (MinLoop {0}):", minLoop);
            Console.Write(s.Report());
        }

        Console.WriteLine(fails == 0 ? "ALL CLOSED-FORM CHECKS PASS" : fails + " CHECK(S) FAILED");
        return fails == 0 ? 0 : 1;
    }
}
