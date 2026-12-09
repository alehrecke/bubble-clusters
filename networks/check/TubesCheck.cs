// Checks for NetworkTubes.cs: closed all-quad manifold, outward normals, genus = graph loops, junction poles,
// no folded quads, across planar Y, tetrahedral 4-way, 5-way, curved loops, and a Physarum network. PNG views.
using System;
using System.Collections.Generic;
using System.Drawing;
using System.Drawing.Imaging;
using System.IO;
using System.Linq;
using Rhino.Geometry;
using Pneuhaus.Networks;

static class TubesCheck
{
    static int fails = 0;
    static void Ok(string name, bool ok, string detail) { if (!ok) fails++; Console.WriteLine("  [{0}] {1}: {2}", ok ? "ok" : "FAIL", name, detail); }

    static List<Point3d> Arc(Point3d a, Point3d b, Vector3d bulge, int n)
    {
        var r = new List<Point3d>();
        for (int i = 0; i <= n; i++) { double t = (double)i / n; r.Add(a + (b - a) * t + bulge * (4 * t * (1 - t))); }
        return r;
    }

    static void Case(string name, List<List<Point3d>> polys, double radius, int expectLoops, string outDir, int sub = 2)
    {
        Console.WriteLine("== " + name);
        var tb = new TubeBuilder { Radius = radius, Spacing = radius * 0.8 };
        string err = tb.Build(polys);
        if (err != null) { Ok("build", false, err); return; }
        var m = tb.Subdivided(sub);
        var meshes = new[] { Tuple.Create("cage", tb.V, tb.F), Tuple.Create("subdivided", m.V, m.F) };
        foreach (var mesh in meshes)
        {
            int be, nm, eu; double vol; int[] hist;
            TubeBuilder.TopologyStats(mesh.Item2, mesh.Item3, out be, out nm, out eu, out vol, out hist);
            int junctions = tb.NodeDeg.Count(d => d >= 3);
            Ok(mesh.Item1 + " closed manifold", be == 0 && nm == 0, string.Format("{0} open, {1} non-manifold edges", be, nm));
            Ok(mesh.Item1 + " genus", eu == 2 - 2 * expectLoops, string.Format("euler {0}, expected {1} (graph loops {2})", eu, 2 - 2 * expectLoops, expectLoops));
            Ok(mesh.Item1 + " outward", vol > 0, string.Format("volume {0:G4}", vol));
            Ok(mesh.Item1 + " junction vertices", hist.Skip(5).Sum() == tb.ExpectedJunctionVerts, string.Format("{0} vertices of valence >= 5, expected {1} for {2} junctions", hist.Skip(5).Sum(), tb.ExpectedJunctionVerts, junctions));
        }
        Ok("no folded quads", tb.Folded == 0, tb.Folded + " folded");
        Ok("12-sided rings", tb.Rings.All(rs => rs.All(r => r.Length == TubeBuilder.S)), "every ring has " + TubeBuilder.S + " vertices");
        foreach (var fn in tb.FoldNotes.Distinct()) Console.WriteLine("     fold: " + fn);
        Console.Write(tb.Report(m));
        Render(m, Path.Combine(outDir, name + ".png"));
    }

    public static int Run(string[] args)
    {
        string outDir = args.Length > 1 ? args[1] : "out_tubes";
        Directory.CreateDirectory(outDir);
        var o = new Point3d(0, 0, 0);

        // planar Y
        var y = new List<List<Point3d>>();
        for (int i = 0; i < 3; i++) { double a = i * 2 * Math.PI / 3; y.Add(new List<Point3d> { o, new Point3d(10 * Math.Cos(a), 10 * Math.Sin(a), 0) }); }
        Case("Y_planar", y, 1.0, 0, outDir);

        // tetrahedral 4-way (109.47 deg), deliberately rotated off the axes
        var tet = new[] { new Vector3d(1, 1, 1), new Vector3d(1, -1, -1), new Vector3d(-1, 1, -1), new Vector3d(-1, -1, 1) };
        var ax = new Vector3d(0.3, 0.8, 0.2); ax /= ax.Length; double th = 0.7;
        Func<Vector3d, Vector3d> rot = v => v * Math.Cos(th) + Vector3d.CrossProduct(ax, v) * Math.Sin(th) + ax * (ax * v) * (1 - Math.Cos(th)); // Rodrigues
        var t4 = tet.Select(d => { var v = rot(d); return new List<Point3d> { o, o + v / v.Length * 10 }; }).ToList();
        Case("tetrahedral_4way", t4, 1.0, 0, outDir);
        Case("tetrahedral_closeup", t4.Select(l => new List<Point3d> { l[0], l[0] + (l[1] - l[0]) * 0.35 }).ToList(), 1.0, 0, outDir, 1);
        var tight = new List<List<Point3d>> { new List<Point3d> { o, new Point3d(10, 0, 0) }, new List<Point3d> { o, new Point3d(10 * Math.Cos(0.5), 10 * Math.Sin(0.5), 0) }, new List<Point3d> { o, new Point3d(-10, 0, 0) } };
        Case("tight_Y_29deg", tight, 1.0, 0, outDir, 1);

        // octahedral 6-way (quad faces), triangular bipyramid 5-way (mixed tri + quad), cube-corner 8-way (tri faces)
        Func<IEnumerable<Vector3d>, List<List<Point3d>>> star = ds => ds.Select(d => new List<Point3d> { o, o + d / d.Length * 8 }).ToList();
        Case("octahedral_6way", star(new[] { Vector3d.XAxis, -Vector3d.XAxis, Vector3d.YAxis, -Vector3d.YAxis, Vector3d.ZAxis, -Vector3d.ZAxis }.Select(rot)), 1.0, 0, outDir, 1);
        Case("bipyramid_5way", star(new[] { new Vector3d(1, 0, 0), new Vector3d(-0.5, 0.866, 0), new Vector3d(-0.5, -0.866, 0), Vector3d.ZAxis, -Vector3d.ZAxis }), 1.0, 0, outDir, 1);
        var cube = new List<Vector3d>();
        foreach (int sx in new[] { -1, 1 }) foreach (int sy in new[] { -1, 1 }) foreach (int sz in new[] { -1, 1 }) cube.Add(new Vector3d(sx, sy, sz));
        Case("cube_8way", star(cube), 0.8, 0, outDir, 1);
        Case("tripod_down", star(new[] { new Vector3d(1, 0, -0.8), new Vector3d(-0.5, 0.866, -0.8), new Vector3d(-0.5, -0.866, -0.8) }), 1.0, 0, outDir, 1);
        Case("planar_4way", star(new[] { Vector3d.XAxis, -Vector3d.XAxis, Vector3d.YAxis, -Vector3d.YAxis }), 1.0, 0, outDir, 1);

        // 5-way, irregular 3D
        var rnd = new Random(3);
        var f5 = new List<List<Point3d>>();
        for (int i = 0; i < 5; i++) { var v = new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5); f5.Add(new List<Point3d> { o, o + v / v.Length * 10 }); }
        Case("random_5way", f5, 0.8, 0, outDir);

        // theta graph: two 3-way junctions joined by three curved 3D arcs (2 loops)
        var A = new Point3d(0, 0, 0); var B = new Point3d(20, 0, 0);
        var theta = new List<List<Point3d>> { Arc(A, B, new Vector3d(0, 8, 3), 30), Arc(A, B, new Vector3d(0, -5, 6), 30), Arc(A, B, new Vector3d(0, -2, -7), 30) };
        Case("theta_curved_loops", theta, 1.0, 2, outDir);

        // a Physarum tree (curved) and with loops
        var pts = new List<Point3d>(); var r2 = new Random(1);
        for (int i = 0; i < 12; i++) pts.Add(new Point3d(10 + r2.NextDouble() * 118, 10 + r2.NextDouble() * 172, 4 + r2.NextDouble() * 28));
        var e = new PhysarumEngine();
        e.Init(pts, new Box(new BoundingBox(0, 0, 0, 138, 192, 36)), 0, PhysarumEngine.DefaultPopulation, 1);
        e.SetTerminals(pts);
        for (int k = 0; k < 1600; k++) e.Step();
        foreach (var ml in new[] { 1000.0, 0.0 })
        {
            var g = NetworkExtractor.Extract(e, new ExtractSettings { MinLoop = ml, RelaxIterations = 20, LeafLength = 8 });
            List<Polyline> pl; List<Point3d> np; List<int> deg, term, ea, eb;
            g.ToWorld(e, out pl, out np, out deg, out term, out ea, out eb);
            int loops = ea.Count - np.Count + 1;
            Case(ml > 0 ? "physarum_tree" : "physarum_loops", pl.Select(p => p.ToList()).ToList(), 2.5, loops, outDir);
        }
        Console.WriteLine(fails == 0 ? "ALL TUBE CHECKS PASS" : fails + " TUBE CHECK(S) FAILED");
        return fails == 0 ? 0 : 1;
    }

    // two views, painter's algorithm, quads shaded; back faces (inward) drawn red
    static void Render(TubeMeshData m, string path)
    {
        var bb = new BoundingBox(m.V);
        var yaws = new[] { 0.6, 2.2 }; var pitches = new[] { 0.5, -0.3 };
        int W = 520, H = 520;
        using (var bmp = new Bitmap(W * 2, H))
        using (var g = Graphics.FromImage(bmp))
        {
            g.Clear(Color.White);
            g.SmoothingMode = System.Drawing.Drawing2D.SmoothingMode.AntiAlias;
            for (int vi = 0; vi < 2; vi++)
            {
                double cy = Math.Cos(yaws[vi]), sy = Math.Sin(yaws[vi]), cp = Math.Cos(pitches[vi]), sp = Math.Sin(pitches[vi]);
                Func<Point3d, double[]> proj = p =>
                {
                    var q = p - bb.Center;
                    double x = cy * q.X - sy * q.Y, y0 = sy * q.X + cy * q.Y;
                    double yy = cp * q.Z - sp * y0, z = sp * q.Z + cp * y0;
                    return new[] { x, yy, z };
                };
                double ext = bb.Diagonal.Length * 0.55, s = (W / 2.0) / ext;
                var faces = m.F.Select(f => new { f, z = f.Average(i => proj(m.V[i])[2]) }).OrderBy(a => a.z).ToList(); // z towards the viewer: far first
                var light = new Vector3d(0.3, 0.5, 0.8); light /= light.Length;
                foreach (var a in faces)
                {
                    var P = a.f.Select(i => proj(m.V[i])).ToArray();
                    var n = Vector3d.CrossProduct(new Vector3d(P[1][0] - P[0][0], P[1][1] - P[0][1], P[1][2] - P[0][2]), new Vector3d(P[3][0] - P[0][0], P[3][1] - P[0][1], P[3][2] - P[0][2]));
                    double l = n.Length; if (l < 1e-12) continue; n /= l;
                    double sh = Math.Max(0.15, Math.Abs(n * light));
                    int c = (int)(80 + 160 * sh);
                    var pts2 = P.Select(p => new PointF((float)(W * vi + W / 2 + p[0] * s), (float)(H / 2 - p[1] * s))).ToArray();
                    var col = Color.FromArgb(c, c, (int)(c * 0.85)); // orientation is checked numerically (volume), not visually
                    using (var br = new SolidBrush(col)) g.FillPolygon(br, pts2);
                    using (var pen = new Pen(Color.FromArgb(70, 40, 40, 60), 0.6f)) g.DrawPolygon(pen, pts2);
                }
            }
            bmp.Save(path, ImageFormat.Png);
        }
    }
}
