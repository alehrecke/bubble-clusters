using System;
using System.Linq;
using System.Text;
using System.Collections.Generic;
using System.Diagnostics;
using System.Threading.Tasks;
using System.Globalization;
using Rhino.Geometry;

// SteinerFinder: port of David Reeves' SteinerFinder (SpatialSlur, github.com/davreev/SpatialSlur, MIT License, (c) 2014 David Reeves), extended with an MST start and a seed network.
// Moved from Pneuhaus/Lab/tools/physarum-network/SteinerFinder.cs (2026-12-08) when the tool went into the Pneuhaus plugin.
// Pure managed code: no RhinoCommon calls that need native Rhino (they fail in the offline check).
namespace Pneuhaus.Networks
{
public class SfNode { public Point3d P; public Vector3d V, F; public int Term = -1; public bool Alive = true; }
public class SfEdge { public int A, B; public bool Alive = true; }

public class SteinerSolver
{
    public const string Build = "2026-11-11b";
    public List<SfNode> Nodes = new List<SfNode>();
    public List<SfEdge> Edges = new List<SfEdge>();
    public List<Point3d> Terminals = new List<Point3d>();
    public double Scale = 1, MinLength, Damping = 0.5, Tolerance, TimeStep = 1.0;
    public int RefineEvery = 10, StepCount, Zips, Collapses;
    public bool Converged;
    double maxV2 = double.MaxValue;
    string startNote = "";
    List<int>[] inc;

    public void Init(List<Point3d> pts, List<Polyline> seed, int start)
    {
        Terminals = new List<Point3d>(pts);
        var bb = new BoundingBox(pts);
        Scale = Math.Max(1e-9, bb.Min.DistanceTo(bb.Max));
        Nodes.Clear(); Edges.Clear(); StepCount = 0; Zips = 0; Collapses = 0; Converged = false; maxV2 = double.MaxValue;

        var seedLines = seed == null ? new List<Polyline>() : seed.Where(p => p != null && p.Count >= 2).ToList();
        if (seedLines.Count > 0) { InitFromSeed(seedLines); return; }

        for (int t = 0; t < pts.Count; t++) Nodes.Add(new SfNode { P = pts[t], Term = t });
        if (start != 1)
        {
            // default: MST between terminals (Prim). Measured: 0.945-0.974 x MST vs ~1.0 from the star
            // MST between terminals (Prim)
            int n = pts.Count; var inTree = new bool[n]; var best = Enumerable.Repeat(double.MaxValue, n).ToArray(); var from = new int[n];
            best[0] = 0; from[0] = -1;
            for (int k = 0; k < n; k++)
            {
                int u = -1;
                for (int i = 0; i < n; i++) if (!inTree[i] && (u < 0 || best[i] < best[u])) u = i;
                inTree[u] = true;
                if (from[u] >= 0) AddEdge(from[u], u);
                for (int i = 0; i < n; i++)
                {
                    double d = pts[u].DistanceTo(pts[i]);
                    if (!inTree[i] && d < best[i]) { best[i] = d; from[i] = u; }
                }
            }
            startNote = "start: MST of the points";
        }
        else
        {
            // Reeves: a star, every terminal joined to one vertex at their mean
            var c = new Point3d(pts.Average(p => p.X), pts.Average(p => p.Y), pts.Average(p => p.Z));
            int ci = Nodes.Count; Nodes.Add(new SfNode { P = c });
            for (int t = 0; t < pts.Count; t++) AddEdge(t, ci);
            startNote = "start: star from the points' centre (Reeves)";
        }
    }

    void InitFromSeed(List<Polyline> lines)
    {
        double weld = 1e-4 * Scale;
        var map = new Dictionary<long, List<int>>();
        Func<Point3d, int> nodeAt = p =>
        {
            long kx = (long)Math.Floor(p.X / weld), ky = (long)Math.Floor(p.Y / weld), kz = (long)Math.Floor(p.Z / weld);
            for (long dx = -1; dx <= 1; dx++)
                for (long dy = -1; dy <= 1; dy++)
                    for (long dz = -1; dz <= 1; dz++)
                    {
                        long key = unchecked(((kx + dx) * 73856093L) ^ ((ky + dy) * 19349663L) ^ ((kz + dz) * 83492791L));
                        List<int> l;
                        if (map.TryGetValue(key, out l)) foreach (int i in l) if (Nodes[i].P.DistanceTo(p) <= weld) return i;
                    }
            int id = Nodes.Count; Nodes.Add(new SfNode { P = p });
            long k0 = unchecked((kx * 73856093L) ^ (ky * 19349663L) ^ (kz * 83492791L));
            List<int> lst; if (!map.TryGetValue(k0, out lst)) { lst = new List<int>(); map[k0] = lst; }
            lst.Add(id);
            return id;
        };
        foreach (var pl in lines)
        {
            int a = nodeAt(pl[0]), b = nodeAt(pl[pl.Count - 1]);
            if (a != b) AddEdge(a, b);
        }
        // terminals: nearest seed node within 1% of the size, else a new node joined to the nearest node
        int added = 0;
        for (int t = 0; t < Terminals.Count; t++)
        {
            int best = -1; double bd = double.MaxValue;
            for (int i = 0; i < Nodes.Count; i++)
            {
                if (Nodes[i].Term >= 0) continue;
                double d = Nodes[i].P.DistanceTo(Terminals[t]);
                if (d < bd) { bd = d; best = i; }
            }
            if (best >= 0 && bd <= 0.01 * Scale) { Nodes[best].Term = t; Nodes[best].P = Terminals[t]; }
            else
            {
                int id = Nodes.Count; Nodes.Add(new SfNode { P = Terminals[t], Term = t });
                if (best >= 0) AddEdge(id, best);
                added++;
            }
        }
        int loops = Edges.Count - Nodes.Count + Components();
        startNote = string.Format("start: seed network, {0} lines -> {1} nodes{2}{3}", lines.Count, Nodes.Count,
            added > 0 ? string.Format(", {0} terminal(s) not on the seed were joined to its nearest node", added) : "",
            loops > 0 ? string.Format(", WARNING: {0} loop(s); tension will try to shrink them", loops) : "");
    }

    void AddEdge(int a, int b) { Edges.Add(new SfEdge { A = a, B = b }); }

    void BuildIncidence()
    {
        inc = new List<int>[Nodes.Count];
        for (int i = 0; i < inc.Length; i++) inc[i] = new List<int>();
        for (int e = 0; e < Edges.Count; e++) { var E = Edges[e]; if (!E.Alive) continue; inc[E.A].Add(e); inc[E.B].Add(e); }
    }

    int Components()
    {
        var parent = Enumerable.Range(0, Nodes.Count).ToArray();
        Func<int, int> find = x => { while (parent[x] != x) { parent[x] = parent[parent[x]]; x = parent[x]; } return x; };
        foreach (var E in Edges) if (E.Alive) parent[find(E.A)] = find(E.B);
        var roots = new HashSet<int>();
        for (int i = 0; i < Nodes.Count; i++) if (Nodes[i].Alive) roots.Add(find(i));
        return roots.Count;
    }

    public void Solve(int maxSteps, int maxMs)
    {
        var sw = Stopwatch.StartNew();
        while (!Converged && StepCount < maxSteps && sw.ElapsedMilliseconds < maxMs) Step();
    }

    public void Step()
    {
        if (++StepCount % RefineEvery == 0) Refine();
        if (inc == null) BuildIncidence();
        // constant tension: each free node is pulled along its unit edge directions, scaled by its shortest edge
        foreach (var N in Nodes) N.F = Vector3d.Zero;
        for (int n = 0; n < Nodes.Count; n++)
        {
            var N = Nodes[n];
            if (!N.Alive || N.Term >= 0) continue;
            var f = Vector3d.Zero; double dmin = double.MaxValue; int k = 0;
            foreach (int ei in inc[n])
            {
                var E = Edges[ei]; int o = E.A == n ? E.B : E.A;
                var v = Nodes[o].P - N.P; double d = v.Length;
                if (d > 0) { f += v / d; dmin = Math.Min(dmin, d); k++; }
            }
            if (k > 0) N.F = f * (dmin / k);
        }
        maxV2 = 0;
        foreach (var N in Nodes)
        {
            if (!N.Alive || N.Term >= 0) continue;
            N.V *= (1.0 - Damping);
            N.V += N.F * TimeStep;
            N.P += N.V * TimeStep;
            maxV2 = Math.Max(maxV2, N.V.SquareLength);
        }
        Converged = StepCount > RefineEvery && maxV2 < Tolerance * Tolerance;
    }

    void Refine()
    {
        BuildIncidence();
        bool changed = false;
        // self-loops and duplicate edges
        var seen = new HashSet<long>();
        foreach (var E in Edges)
        {
            if (!E.Alive) continue;
            if (E.A == E.B) { E.Alive = false; changed = true; continue; }
            long key = (long)Math.Min(E.A, E.B) * 100000000L + Math.Max(E.A, E.B);
            if (!seen.Add(key)) { E.Alive = false; changed = true; }
        }
        if (changed) BuildIncidence();
        // collapse degree-2 / degree-1 free nodes and short edges (the free end merges into the other)
        for (int e = 0; e < Edges.Count; e++)
        {
            var E = Edges[e]; if (!E.Alive) continue;
            int a = E.A, b = E.B;
            if (a == b) { E.Alive = false; continue; } // an earlier collapse in this pass turned it into a self-loop
            var A = Nodes[a]; var B = Nodes[b];
            int drop = -1, keep = -1;
            if (A.Term < 0 && inc[a].Count <= 2) { drop = a; keep = b; }
            else if (B.Term < 0 && inc[b].Count <= 2) { drop = b; keep = a; }
            else if (A.P.DistanceTo(B.P) < MinLength)
            {
                if (A.Term < 0) { drop = a; keep = b; }
                else if (B.Term < 0) { drop = b; keep = a; }
            }
            if (drop < 0) continue;
            E.Alive = false;
            foreach (int x in inc[drop])
            {
                var F = Edges[x]; if (!F.Alive) continue;
                if (F.A == drop) F.A = keep;
                if (F.B == drop) F.B = keep;
                inc[keep].Add(x);
            }
            inc[keep].Remove(e);
            inc[drop].Clear();
            Nodes[drop].Alive = false;
            Collapses++;
        }
        BuildIncidence();
        // zip: a node whose closest pair of edges is under 120 deg apart gives that pair to a new node at the same spot
        int n0 = Nodes.Count;
        for (int n = 0; n < n0; n++)
        {
            var N = Nodes[n];
            if (!N.Alive) continue;
            int deg = inc[n].Count;
            if (deg < (N.Term >= 0 ? 2 : 4)) continue;
            double xmax = -0.5; int e1 = -1, e2 = -1;
            var tans = new Vector3d[deg];
            for (int i = 0; i < deg; i++)
            {
                var E = Edges[inc[n][i]]; int o = E.A == n ? E.B : E.A;
                var v = Nodes[o].P - N.P; double d = v.Length;
                tans[i] = d > 0 ? v / d : Vector3d.Zero;
            }
            for (int i = 0; i < deg; i++)
                for (int j = i + 1; j < deg; j++)
                {
                    if (tans[i].IsZero || tans[j].IsZero) continue;
                    double x = tans[i] * tans[j];
                    if (x > xmax) { xmax = x; e1 = inc[n][i]; e2 = inc[n][j]; }
                }
            if (e1 < 0) continue;
            int w = Nodes.Count;
            Nodes.Add(new SfNode { P = N.P });
            foreach (int x in new[] { e1, e2 })
            {
                var F = Edges[x];
                if (F.A == n) F.A = w; else F.B = w;
            }
            AddEdge(n, w);
            Zips++;
        }
        BuildIncidence();
    }

    public void Output(out List<Line> edges, out List<Point3d> nodes, out List<int> degree, out List<int> term, out List<int> ea, out List<int> eb)
    {
        BuildIncidence();
        var map = new int[Nodes.Count];
        nodes = new List<Point3d>(); degree = new List<int>(); term = new List<int>();
        for (int i = 0; i < Nodes.Count; i++)
        {
            map[i] = -1;
            if (!Nodes[i].Alive || (inc[i].Count == 0 && Nodes[i].Term < 0)) continue;
            map[i] = nodes.Count; nodes.Add(Nodes[i].P); degree.Add(inc[i].Count); term.Add(Nodes[i].Term);
        }
        edges = new List<Line>(); ea = new List<int>(); eb = new List<int>();
        foreach (var E in Edges)
        {
            if (!E.Alive) continue;
            edges.Add(new Line(Nodes[E.A].P, Nodes[E.B].P)); ea.Add(map[E.A]); eb.Add(map[E.B]);
        }
    }

    public double Length() { return Edges.Where(E => E.Alive).Sum(E => Nodes[E.A].P.DistanceTo(Nodes[E.B].P)); }

    public double TerminalMst()
    {
        int n = Terminals.Count; if (n < 2) return 0;
        var inTree = new bool[n]; var best = Enumerable.Repeat(double.MaxValue, n).ToArray();
        best[0] = 0; double sum = 0;
        for (int k = 0; k < n; k++)
        {
            int u = -1;
            for (int i = 0; i < n; i++) if (!inTree[i] && (u < 0 || best[i] < best[u])) u = i;
            inTree[u] = true; sum += best[u];
            for (int i = 0; i < n; i++) if (!inTree[i]) best[i] = Math.Min(best[i], Terminals[u].DistanceTo(Terminals[i]));
        }
        return sum;
    }

    public string Report()
    {
        BuildIncidence();
        int steiner = 0, leaves = 0, termPass = 0, high = 0, nodes = 0;
        double dev = 0; int ndev = 0;
        for (int n = 0; n < Nodes.Count; n++)
        {
            var N = Nodes[n]; if (!N.Alive) continue;
            int d = inc[n].Count; if (d == 0 && N.Term < 0) continue;
            nodes++;
            if (N.Term >= 0) { if (d == 1) leaves++; else termPass++; }
            else if (d == 3) steiner++;
            else if (d >= 4) high++;
            if (N.Term < 0 && d == 3)
            {
                var t = new List<Vector3d>();
                foreach (int ei in inc[n]) { var E = Edges[ei]; var v = Nodes[E.A == n ? E.B : E.A].P - N.P; if (v.Length > 0) t.Add(v / v.Length); }
                for (int i = 0; i < t.Count; i++)
                    for (int j = i + 1; j < t.Count; j++) { dev += Math.Abs(Math.Acos(Math.Max(-1, Math.Min(1, t[i] * t[j]))) * 180 / Math.PI - 120); ndev++; }
            }
        }
        double len = Length(), mst = TerminalMst();
        int edges = Edges.Count(E => E.Alive);
        var sb = new StringBuilder();
        sb.AppendLine("SteinerFinder build " + Build + " (after D. Reeves, SpatialSlur)");
        sb.AppendLine(startNote);
        sb.AppendFormat("{0} after {1} steps ({2} zips, {3} collapses)\n", Converged ? "converged" : "NOT converged yet", StepCount, Zips, Collapses);
        sb.AppendFormat("{0} nodes: {1} terminals ({2} arm ends, {3} with 2+ edges), {4} Steiner points, {5} 4+-junctions; {6} edges, {7} loops, {8} piece(s)\n",
            nodes, Terminals.Count, leaves, termPass, steiner, high, edges, edges - nodes + Components(), Components());
        sb.AppendFormat("length {0:G5} = {1:F3} x terminal MST ({2:G5})\n", len, mst > 0 ? len / mst : 0, mst);
        if (ndev > 0) sb.AppendFormat("Steiner point angle deviation from 120: mean {0:F2} deg\n", dev / ndev);
        return sb.ToString();
    }
}
}
