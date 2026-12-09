// Headless check for PhysarumNetwork.cs: runs the simulation in a box the size of the LVL3_GSP volume
// (138 x 192 x 36 in = 11'6" x 16' x 3'), extracts the graph at a few step counts, prints the report and
// writes top (XY) + side (XZ) PNG views: trail max-projection in grey, edges red, terminals blue, junctions green.
// Usage: check.exe [outDir] [steps] [seed] [nPoints]. Env overrides: SA RA SO POP FOOD DEP DECAY THR MINLOOP RELAX STRAIGHT CELL
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.Drawing.Imaging;
using System.IO;
using System.Linq;
using Rhino.Geometry;
using Pneuhaus.Networks;

static class Program
{
    static double Env(string k, double d) { var s = Environment.GetEnvironmentVariable(k); double v; return s != null && double.TryParse(s, out v) ? v : d; }

    static int Main(string[] args)
    {
        if (args.Length > 0 && args[0] == "steiner") return SteinerCheck.Run(args);
        if (args.Length > 0 && args[0] == "tubes") return TubesCheck.Run(args);
        string outDir = args.Length > 0 ? args[0] : "out";
        int steps = args.Length > 1 ? int.Parse(args[1]) : 1500;
        int seed = args.Length > 2 ? int.Parse(args[2]) : 1;
        int npts = args.Length > 3 ? int.Parse(args[3]) : 12;
        Directory.CreateDirectory(outDir);

        var box = new Box(new BoundingBox(0, 0, 0, 138, 192, 36));
        var rnd = new Random(seed);
        var pts = new List<Point3d>();
        for (int i = 0; i < npts; i++)
            pts.Add(new Point3d(10 + rnd.NextDouble() * 118, 10 + rnd.NextDouble() * 172, Env("ZTOP", 0) > 0 ? 36 : 4 + rnd.NextDouble() * 28));

        var e = new PhysarumEngine();
        string err = e.Init(pts, box, Env("CELL", 0), Env("POP", PhysarumEngine.DefaultPopulation), seed);
        if (err != null) { Console.WriteLine("ERROR " + err); return 1; }
        e.SetTerminals(pts);
        e.SensorAngleDeg = Env("SA", 45); e.RotationAngleDeg = Env("RA", 45); e.SensorOffset = Env("SO", 7);
        e.AbsorbingWalls = Env("WALLS", 1) > 0;
        e.FoodWeight = Env("FOOD", PhysarumEngine.DefaultFood); e.Deposit = Env("DEP", 5); e.Decay = Env("DECAY", 0.1);

        var xs = new ExtractSettings
        {
            Threshold = Env("THR", ExtractSettings.DefaultThreshold),
            MinLoop = Env("MINLOOP", 0),
            RelaxIterations = (int)Env("RELAX", 0),
            Straighten = Env("STRAIGHT", 0) > 0,
            LeafLength = Env("LEAF", 0),
        };

        var marks = new[] { steps / 4, steps / 2, steps };
        var sw = Stopwatch.StartNew();
        for (int s = 1; s <= steps; s++)
        {
            e.Step();
            if (!marks.Contains(s)) continue;
            Console.WriteLine("=== step {0} ({1:F1} s)", s, sw.Elapsed.TotalSeconds);
            var t = Stopwatch.StartNew();
            var g = NetworkExtractor.Extract(e, xs);
            Console.Write(e.Report());
            {
                int nearWall = 0, nearEdge = 0; const int r = 4;
                for (int i = 0; i < e.NA; i++)
                {
                    int w = 0;
                    if (e.PX[i] < r || e.PX[i] > e.NX - r) w++;
                    if (e.PY[i] < r || e.PY[i] > e.NY - r) w++;
                    if (e.PZ[i] < r || e.PZ[i] > e.NZ - r) w++;
                    if (w >= 1) nearWall++;
                    if (w >= 2) nearEdge++;
                }
                double vol = (double)e.NX * e.NY * e.NZ;
                double inner = (double)(e.NX - 2 * r) * (e.NY - 2 * r) * (e.NZ - 2 * r);
                Console.WriteLine("agents within {0} voxels of a wall: {1:P1} (uniform would be {2:P1}); of an edge/corner: {3:P1}",
                    r, (double)nearWall / e.NA, 1 - inner / vol, (double)nearEdge / e.NA);
            }
            Console.Write(g.Report);
            Console.WriteLine("extract {0} ms", t.ElapsedMilliseconds);
            Render(e, g, Path.Combine(outDir, string.Format("step{0:D5}.png", s)));
            List<Polyline> pl; List<Point3d> np; List<int> deg, term, ea, eb;
            g.ToWorld(e, out pl, out np, out deg, out term, out ea, out eb);
            int bad = 0;
            for (int i = 0; i < pl.Count; i++)
                if (pl[i][0].DistanceTo(np[ea[i]]) > 1e-9 || pl[i][pl[i].Count - 1].DistanceTo(np[eb[i]]) > 1e-9) bad++;
            int termDeg1 = 0; double minArm = double.MaxValue;
            for (int i = 0; i < np.Count; i++) if (term[i] >= 0 && deg[i] == 1) termDeg1++;
            for (int i = 0; i < pl.Count; i++) if (term[ea[i]] >= 0 || term[eb[i]] >= 0) minArm = Math.Min(minArm, pl[i].Length);
            Console.WriteLine("terminals that are arm ends: {0}/{1}, shortest terminal edge {2:F2}", termDeg1, pts.Count, minArm);
            Console.WriteLine("output: {0} polylines, {1} nodes, {2} endpoint mismatches, terminals in output {3}/{4}",
                pl.Count, np.Count, bad, term.Count(x => x >= 0), pts.Count);
        }
        return 0;
    }

    static void Render(PhysarumEngine e, NetGraph g, string path)
    {
        int s = 4, W = e.NX * s, H1 = e.NY * s, H2 = e.NZ * s, gap = 10;
        using (var bmp = new Bitmap(W, H1 + gap + H2))
        using (var gr = Graphics.FromImage(bmp))
        {
            gr.Clear(Color.White);
            double ridge = e.RidgeLevel();
            var top = new float[e.NX * e.NY]; var side = new float[e.NX * e.NZ];
            for (int i = 0; i < e.N; i++)
            {
                int x = i % e.NX, y = (i / e.NX) % e.NY, z = i / (e.NX * e.NY);
                float v = e.Trail[i];
                if (v > top[x + e.NX * y]) top[x + e.NX * y] = v;
                if (v > side[x + e.NX * z]) side[x + e.NX * z] = v;
            }
            Action<float[], int, int> paint = (arr, h, oy) =>
            {
                for (int y = 0; y < h; y++)
                    for (int x = 0; x < e.NX; x++)
                    {
                        double f = Math.Min(1, arr[x + e.NX * y] / (2 * ridge));
                        int c = (int)(255 - 200 * f);
                        using (var b = new SolidBrush(Color.FromArgb(c, c, c))) gr.FillRectangle(b, x * s, oy + (h - 1 - y) * s, s, s);
                    }
            };
            paint(top, e.NY, 0);
            paint(side, e.NZ, H1 + gap);
            Func<Point3d, PointF> pTop = p => new PointF((float)(p.X * s), (float)(H1 - p.Y * s));
            Func<Point3d, PointF> pSide = p => new PointF((float)(p.X * s), (float)(H1 + gap + H2 - p.Z * s));
            var inc = g.Incidence();
            using (var pen = new Pen(Color.Red, 2))
            using (var bridge = new Pen(Color.Magenta, 2) { DashStyle = System.Drawing.Drawing2D.DashStyle.Dash })
                foreach (var E in g.Edges)
                {
                    if (!E.Alive) continue;
                    gr.DrawLines(E.Bridge ? bridge : pen, E.Pts.Select(pTop).ToArray());
                    gr.DrawLines(E.Bridge ? bridge : pen, E.Pts.Select(pSide).ToArray());
                }
            for (int n = 0; n < g.Nodes.Count; n++)
            {
                var N = g.Nodes[n]; if (!N.Alive) continue;
                var c = N.Term >= 0 ? Color.Blue : (inc[n].Count >= 4 ? Color.Orange : Color.Green);
                int r = N.Term >= 0 ? 6 : 4;
                using (var b = new SolidBrush(c))
                {
                    var a = pTop(N.P); gr.FillEllipse(b, a.X - r, a.Y - r, 2 * r, 2 * r);
                    var d = pSide(N.P); gr.FillEllipse(b, d.X - r, d.Y - r, 2 * r, 2 * r);
                }
            }
            bmp.Save(path, ImageFormat.Png);
        }
    }
}
