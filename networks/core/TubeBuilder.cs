using System;
using System.Linq;
using System.Text;
using System.Collections.Generic;
using System.Diagnostics;
using System.Threading.Tasks;
using System.Globalization;
using Rhino.Geometry;

// NetworkTubes: line/curve network -> welded all-quad 12-sided tube cage (+ Catmull-Clark). See the header of Lab/tools/physarum-network/NetworkTubes.cs for the junction scheme.
// Moved from Pneuhaus/Lab/tools/physarum-network/NetworkTubes.cs (2026-12-08) when the tool went into the Pneuhaus plugin.
// Pure managed code: no RhinoCommon calls that need native Rhino (they fail in the offline check).
namespace Pneuhaus.Networks
{
public class TubeMeshData
{
    public List<Point3d> V = new List<Point3d>();
    public List<int[]> F = new List<int[]>();
    public List<List<int[]>> Rings = new List<List<int[]>>();  // per strut: closed vertex loops (A end -> B end)
    public List<List<int[]>> Seams = new List<List<int[]>>();  // per strut: 12 longitudinal tracks A -> B
}

public class TubeBuilder
{
    public const string BuildId = "2026-11-12b";
    public const int S = 12;  // sides of every tube
    public double Radius, Spacing, Tolerance;
    public int CapMode = 2;  // 0 open, 1 flat, 2 round
    public List<Point3d> SizePoints = new List<Point3d>();
    public List<double> SizeRadii = new List<double>();

    // graph
    public List<Point3d> NodeP = new List<Point3d>();
    public List<int> NodeDeg = new List<int>();
    public double[] NodeR;
    List<List<Point3d>> edgePts = new List<List<Point3d>>();
    List<int> edgeA = new List<int>(), edgeB = new List<int>();
    List<List<int[]>> slots;  // per node: (edge, end 0=A/1=B)

    // mesh
    public List<Point3d> V = new List<Point3d>();
    public List<int[]> F = new List<int[]>();
    public List<List<int[]>> Rings = new List<List<int[]>>();
    public List<List<int[]>> Seams = new List<List<int[]>>();
    public List<bool[]> RingIsCut = new List<bool[]>();      // per strut: [first ring is a junction section, last ring is]
    public double MaxTwistDeg, MeanAxisClearanceDeg = 90, MinAxisClearanceDeg = 90;
    public int Folded, Short, HullCores, FlatCores, ExpectedJunctionVerts;
    public List<string> FoldNotes = new List<string>();
    public List<string> CoreNotes = new List<string>();
    string curNote = "";
    int[][][] slotRing;  // per node, per slot: the 12 section vertex ids, CCW about the slot's outgoing direction
    Dictionary<long, int[]> edgeInterior = new Dictionary<long, int[]>();
    double scale = 1;

    static Vector3d Unit(Vector3d v) { double l = v.Length; return l > 1e-15 ? v / l : Vector3d.Zero; }
    static Vector3d AnyPerp(Vector3d t) { var a = Math.Abs(t.X) < 0.9 ? Vector3d.XAxis : Vector3d.YAxis; return Unit(Vector3d.CrossProduct(t, a)); }
    static double Ang(Vector3d a, Vector3d b) { a = Unit(a); b = Unit(b); return Math.Acos(Math.Max(-1, Math.Min(1, a * b))); }
    static double Wrap(double a) { while (a > Math.PI) a -= 2 * Math.PI; while (a < -Math.PI) a += 2 * Math.PI; return a; }
    static long Key(int a, int b) { return a < b ? ((long)a << 32) | (uint)b : ((long)b << 32) | (uint)a; }

    public string Build(List<List<Point3d>> polys)
    {
        // ---- weld endpoints into nodes ----
        var all = polys.SelectMany(p => p).ToList();
        if (all.Count < 2) return "no geometry";
        var bb = new BoundingBox(all);
        scale = Math.Max(1e-9, bb.Min.DistanceTo(bb.Max));
        if (Tolerance <= 0) Tolerance = 1e-4 * scale;
        if (Radius <= 0) Radius = 0.02 * scale;
        if (Spacing <= 0) Spacing = Radius;
        Func<Point3d, int> node = p =>
        {
            for (int i = 0; i < NodeP.Count; i++) if (NodeP[i].DistanceTo(p) <= Tolerance) return i;
            NodeP.Add(p); return NodeP.Count - 1;
        };
        foreach (var pl in polys)
        {
            var pts = new List<Point3d>();
            foreach (var p in pl) if (pts.Count == 0 || pts[pts.Count - 1].DistanceTo(p) > Tolerance * 0.5) pts.Add(p);
            if (pts.Count < 2) continue;
            int a = node(pts[0]), b = node(pts[pts.Count - 1]);
            if (a == b && pts.Count < 4) continue;   // degenerate loop
            pts[0] = NodeP[a]; pts[pts.Count - 1] = NodeP[b];
            edgePts.Add(pts); edgeA.Add(a); edgeB.Add(b);
        }
        if (edgePts.Count == 0) return "no usable edges";
        slots = Enumerable.Range(0, NodeP.Count).Select(i => new List<int[]>()).ToList();
        for (int e = 0; e < edgePts.Count; e++) { slots[edgeA[e]].Add(new[] { e, 0 }); slots[edgeB[e]].Add(new[] { e, 1 }); }
        NodeDeg = slots.Select(s => s.Count).ToList();

        // ---- radii: pinned by SizePoints (nearest node), harmonic blend elsewhere ----
        NodeR = Enumerable.Repeat(Radius, NodeP.Count).ToArray();
        var pinned = new bool[NodeP.Count];
        for (int i = 0; i < SizePoints.Count && i < SizeRadii.Count; i++)
        {
            int best = -1; double bd = double.MaxValue;
            for (int n = 0; n < NodeP.Count; n++) { double d = NodeP[n].DistanceTo(SizePoints[i]); if (d < bd) { bd = d; best = n; } }
            if (best >= 0 && SizeRadii[i] > 0) { NodeR[best] = SizeRadii[i]; pinned[best] = true; }
        }
        if (pinned.Any(x => x))
            for (int it = 0; it < 300; it++)
            {
                var nr = (double[])NodeR.Clone();
                for (int n = 0; n < NodeP.Count; n++)
                {
                    if (pinned[n] || slots[n].Count == 0) continue;
                    double s = 0; foreach (var sl in slots[n]) s += NodeR[sl[1] == 0 ? edgeB[sl[0]] : edgeA[sl[0]]];
                    nr[n] = s / slots[n].Count;
                }
                NodeR = nr;
            }

        // ---- junction cores ----
        slotRing = new int[NodeP.Count][][];
        double clearSum = 0; int clearN = 0;
        for (int n = 0; n < NodeP.Count; n++)
        {
            int k = slots[n].Count;
            slotRing[n] = new int[k][];
            if (k < 2) continue; // leaves get their section from the strut
            var dirs = slots[n].Select(sl => OutDir(sl[0], sl[1], NodeR[n])).ToList();
            int verts0 = V.Count;
            int corners;
            if (k >= 4 && HullCore(n, dirs, out corners)) { HullCores++; if (k >= 3) ExpectedJunctionVerts += corners; }
            else
            {
                var axis = BestAxis(dirs);
                double clear = dirs.Min(d => Math.Acos(Math.Min(1, Math.Abs(d * axis))) * 180 / Math.PI); // angle from the pole axis
                if (k >= 3) { clearSum += clear; clearN++; MinAxisClearanceDeg = Math.Min(MinAxisClearanceDeg, clear); FlatCores++; ExpectedJunctionVerts += 2; }
                FlatCore(n, dirs, axis);
            }
        }
        MeanAxisClearanceDeg = clearN > 0 ? clearSum / clearN : 90;

        // ---- struts ----
        for (int e = 0; e < edgePts.Count; e++) BuildStrut(e);
        return null;
    }

    int AddV(Point3d p) { V.Add(p); return V.Count - 1; }

    // the w-1 interior points of core edge a-b, shared by both faces using it, curved around the node centre
    int[] EdgeInterior(int a, int b, int w, Point3d c)
    {
        long key = Key(a, b);
        int[] pts;
        if (!edgeInterior.TryGetValue(key, out pts))
        {
            int lo = Math.Min(a, b), hi = Math.Max(a, b);
            var da = V[lo] - c; var db = V[hi] - c;
            double ra = da.Length, rb = db.Length, th = Ang(da, db);
            var ua = Unit(da); var ub = Unit(db);
            pts = new int[w - 1];
            for (int i = 1; i < w; i++)
            {
                double t = (double)i / w;
                Vector3d dir;
                if (th < 1e-6 || th > Math.PI - 1e-3) dir = Unit(ua * (1 - t) + ub * t);
                else dir = (Math.Sin((1 - t) * th) * ua + Math.Sin(t * th) * ub) / Math.Sin(th);
                pts[i - 1] = AddV(c + dir * (ra + (rb - ra) * t));
            }
            edgeInterior[key] = pts;
        }
        return a < b ? pts : pts.Reverse().ToArray();
    }

    // corners CCW about direction d (seen looking along d from the node), then 12 points with the given segment counts
    int[] FaceRing(int n, int[] corners, Func<int, int, int> segments)
    {
        int m = corners.Length;
        var ring = new List<int>(S);
        for (int j = 0; j < m; j++)
        {
            int a = corners[j], b = corners[(j + 1) % m];
            ring.Add(a);
            ring.AddRange(EdgeInterior(a, b, segments(a, b), NodeP[n]));
        }
        return ring.ToArray();
    }

    int[] SortCcw(int[] ids, Point3d c, Vector3d t)
    {
        var x = AnyPerp(t); var y = Vector3d.CrossProduct(t, x);
        return ids.OrderBy(i => { var d = V[i] - c; d -= (d * t) * t; return Math.Atan2(d * y, d * x); }).ToArray();
    }

    // two-pole core: poles on the best axis, one point between each pair of angularly neighbouring arms; 4-sided faces, 3 per side
    void FlatCore(int n, List<Vector3d> dirs, Vector3d axis)
    {
        int k = dirs.Count;
        var x = Unit(dirs[0] - (dirs[0] * axis) * axis);
        if (x.IsZero) x = AnyPerp(axis);
        var y = Vector3d.CrossProduct(axis, x);
        var ang = dirs.Select(d => { var p = d - (d * axis) * axis; return Math.Atan2(p * y, p * x); }).ToArray();
        var order = Enumerable.Range(0, k).OrderBy(i => ang[i]).ToArray();
        double r = NodeR[n];
        var c = NodeP[n];
        int north = AddV(c + axis * r), south = AddV(c - axis * r);
        var bis = new int[k]; // bis[q] between order[q] and order[q+1]
        for (int q = 0; q < k; q++)
        {
            double a0 = ang[order[q]], a1 = ang[order[(q + 1) % k]];
            double gap = a1 - a0; if (q == k - 1) gap += 2 * Math.PI;
            double mid = a0 + gap / 2;
            // tight gaps push the between-arm point out (a webbed crotch) so the two tubes separate cleanly; capped at 4r
            double dist = r / Math.Max(Math.Sin(Math.Min(gap, Math.PI) / 2), 0.25);
            // ...but never past 60% of the shorter of the two arms (short leaf arms would otherwise end inside the crotch)
            double armLen = Math.Min(Length(edgePts[slots[n][order[q]][0]]), Length(edgePts[slots[n][order[(q + 1) % k]][0]]));
            dist = Math.Max(Math.Min(dist, 0.6 * armLen), Math.Min(r, dist));
            bis[q] = AddV(c + (Math.Cos(mid) * x + Math.Sin(mid) * y) * dist);
        }
        for (int q = 0; q < k; q++)
        {
            int si = order[q];
            var corners = SortCcw(new[] { north, bis[q], south, bis[(q - 1 + k) % k] }, c, dirs[si]);
            slotRing[n][si] = FaceRing(n, corners, (a, b) => S / 4);
        }
    }

    // core = polyhedron with one face perpendicular to each arm (dual of the convex hull of the arm directions).
    // Returns false (caller falls back to the two-pole core) if the arms don't surround the node or 12 can't be split.
    bool HullCore(int n, List<Vector3d> d, out int cornerCount)
    {
        cornerCount = 0;
        int k = d.Count;
        var planes = new List<Tuple<Vector3d, double, int[]>>();
        var seen = new HashSet<string>();
        for (int i = 0; i < k; i++)
            for (int j = i + 1; j < k; j++)
                for (int l = j + 1; l < k; l++)
                {
                    var nu = Vector3d.CrossProduct(d[j] - d[i], d[l] - d[i]);
                    double len = nu.Length; if (len < 1e-9) continue;
                    nu /= len;
                    double c = nu * d[i];
                    if (c < 0) { nu = -nu; c = -c; }
                    bool hull = true;
                    for (int p = 0; p < k && hull; p++) if (d[p] * nu > c + 1e-7) hull = false;
                    if (!hull) continue;
                    var members = Enumerable.Range(0, k).Where(p => Math.Abs(d[p] * nu - c) < 1e-6).ToArray();
                    string id = string.Join(",", members);
                    if (!seen.Add(id)) continue;
                    planes.Add(Tuple.Create(nu, c, members));
                }
        if (planes.Count < 4 || planes.Any(p => p.Item2 < 0.25)) return false;   // arms don't surround the node well
        var faceCorners = new List<int>[k];
        for (int i = 0; i < k; i++) faceCorners[i] = new List<int>();
        for (int f = 0; f < planes.Count; f++) foreach (int i in planes[f].Item3) faceCorners[i].Add(f);
        if (faceCorners.Any(fc => fc.Count < 3 || fc.Count > S)) return false;

        // corner positions at h = 1, scaled so the faces are about the tube's size
        var x1 = planes.Select(p => p.Item1 / p.Item2).ToList();
        double R1 = 0; int nR = 0;
        for (int i = 0; i < k; i++) foreach (int f in faceCorners[i]) { var v = x1[f] - (x1[f] * d[i]) * d[i]; R1 += v.Length; nR++; }
        R1 /= nR;
        double r = NodeR[n], h = 1.1 * r / R1;
        var c0 = NodeP[n];

        // order corners around each arm (CCW looking along the arm)
        var order = new int[k][];
        for (int i = 0; i < k; i++)
        {
            var t = d[i]; var ax = AnyPerp(t); var ay = Vector3d.CrossProduct(t, ax);
            order[i] = faceCorners[i].OrderBy(f => { var v = x1[f] - (x1[f] * t) * t; return Math.Atan2(v * ay, v * ax); }).ToArray();
        }
        // segment counts per core edge (pair of corners), each face summing to 12
        var edgeVar = new Dictionary<long, int>();
        var faceVars = new List<int>[k];
        var varFaces = new List<List<int>>();
        for (int i = 0; i < k; i++)
        {
            faceVars[i] = new List<int>();
            for (int j = 0; j < order[i].Length; j++)
            {
                long key = Key(order[i][j], order[i][(j + 1) % order[i].Length]);
                int vi; if (!edgeVar.TryGetValue(key, out vi)) { vi = varFaces.Count; edgeVar[key] = vi; varFaces.Add(new List<int>()); }
                faceVars[i].Add(vi); varFaces[vi].Add(i);
            }
        }
        if (varFaces.Any(f => f.Count != 2)) return false;
        var w = SolveSegments(faceVars, varFaces, k);
        if (w == null) return false;

        var cid = x1.Select(p => AddV(c0 + p * h)).ToArray();
        cornerCount = cid.Length;
        var segOf = new Dictionary<long, int>();
        foreach (var kv in edgeVar)
        {
            int fa = (int)(kv.Key >> 32), fb = (int)(kv.Key & 0xffffffff);
            segOf[Key(cid[fa], cid[fb])] = w[kv.Value];
        }
        for (int i = 0; i < k; i++)
            slotRing[n][i] = FaceRing(n, order[i].Select(f => cid[f]).ToArray(), (a, b) => segOf[Key(a, b)]);
        CoreNotes.Add(string.Format("{0}-way: {1}", k, string.Join("+", order.Select(o => o.Length).GroupBy(m => m).OrderBy(g => g.Key)
            .Select(g => g.Count() + "x" + (g.Key == 3 ? "tri" : g.Key == 4 ? "quad" : g.Key + "-gon")))));
        return true;
    }

    // positive integer segments per core edge so every face sums to 12; prefers 12/m on m-gons. Depth-first, bounded.
    static int[] SolveSegments(List<int>[] faceVars, List<List<int>> varFaces, int k)
    {
        int nv = varFaces.Count;
        var pref = new int[nv];
        for (int v = 0; v < nv; v++) pref[v] = Math.Max(1, (int)Math.Round(varFaces[v].Average(f => (double)S / faceVars[f].Count)));
        var w = new int[nv];
        var sum = new int[k]; var open = faceVars.Select(f => f.Count).ToArray();
        int budget = 200000;
        Func<int, bool> dfs = null;
        dfs = v =>
        {
            if (--budget < 0) return false;
            if (v == nv) return sum.All(s => s == S);
            var cand = new List<int> { pref[v] };
            for (int dlt = 1; dlt < S; dlt++) { cand.Add(pref[v] - dlt); cand.Add(pref[v] + dlt); }
            foreach (int val in cand)
            {
                if (val < 1 || val > S - 2) continue;
                bool ok = true;
                foreach (int f in varFaces[v])
                {
                    int s2 = sum[f] + val, o2 = open[f] - 1;
                    if (s2 + o2 > S || (o2 == 0 && s2 != S) || s2 + o2 * (S - 2) < S) { ok = false; break; }
                }
                if (!ok) continue;
                foreach (int f in varFaces[v]) { sum[f] += val; open[f]--; }
                w[v] = val;
                if (dfs(v + 1)) return true;
                foreach (int f in varFaces[v]) { sum[f] -= val; open[f]++; }
            }
            return false;
        };
        return dfs(0) ? w : null;
    }

    // direction leaving node along edge e from end (0=A,1=B), measured to a point ~r along the curve
    Vector3d OutDir(int e, int end, double r)
    {
        var pts = edgePts[e];
        var seq = end == 0 ? pts : Enumerable.Reverse(pts).ToList();
        double target = Math.Min(r, Length(pts) / 3), run = 0;
        for (int i = 1; i < seq.Count; i++)
        {
            double l = seq[i].DistanceTo(seq[i - 1]);
            if (run + l >= target) { var p = seq[i - 1] + (seq[i] - seq[i - 1]) * ((target - run) / Math.Max(l, 1e-15)); return Unit(p - seq[0]); }
            run += l;
        }
        return Unit(seq[seq.Count - 1] - seq[0]);
    }

    static double Length(List<Point3d> p) { double s = 0; for (int i = 1; i < p.Count; i++) s += p[i].DistanceTo(p[i - 1]); return s; }

    // axis as far from every arm as possible (max of min angle to the axis line), then best spread of the arms around it
    static Vector3d BestAxis(List<Vector3d> dirs)
    {
        Func<Vector3d, double> score = n =>
        {
            double worst = dirs.Max(d => Math.Abs(d * n));
            var x = AnyPerp(n); var y = Vector3d.CrossProduct(n, x);
            var a = dirs.Select(d => Math.Atan2(d * y, d * x)).OrderBy(v => v).ToArray();
            double gap = 2 * Math.PI;
            for (int i = 0; i < a.Length; i++) gap = Math.Min(gap, (i + 1 < a.Length ? a[i + 1] : a[0] + 2 * Math.PI) - a[i]);
            return (1 - worst) + 0.25 * gap / (2 * Math.PI / a.Length);
        };
        Vector3d best = Vector3d.ZAxis; double bs = double.MinValue;
        for (int i = 0; i < dirs.Count; i++)
            for (int j = i + 1; j < dirs.Count; j++)
            {
                var n = Unit(Vector3d.CrossProduct(dirs[i], dirs[j])); if (n.IsZero) continue;
                double s = score(n); if (s > bs) { bs = s; best = n; }
            }
        int N = 600; double ga = Math.PI * (3 - Math.Sqrt(5));
        for (int i = 0; i < N; i++)
        {
            double z = 1 - (i + 0.5) / N, rr = Math.Sqrt(1 - z * z), th = ga * i;
            var n = new Vector3d(rr * Math.Cos(th), rr * Math.Sin(th), z);
            double s = score(n); if (s > bs) { bs = s; best = n; }
        }
        double step = 0.05;
        for (int it = 0; it < 60; it++)
        {
            var u = AnyPerp(best); var v = Vector3d.CrossProduct(best, u); bool imp = false;
            foreach (var dd in new[] { u, -u, v, -v })
            {
                var n = Unit(best + dd * step); double s = score(n);
                if (s > bs + 1e-12) { bs = s; best = n; imp = true; }
            }
            if (!imp) step *= 0.5;
            if (step < 1e-5) break;
        }
        return best;
    }

    // ---- frames along a polyline (double reflection, Wang et al. 2008) ----
    static void Frames(List<Point3d> p, Vector3d u0, out Vector3d[] T, out Vector3d[] U)
    {
        int n = p.Count; T = new Vector3d[n]; U = new Vector3d[n];
        for (int i = 0; i < n; i++)
        {
            Vector3d t = i == 0 ? p[1] - p[0] : (i == n - 1 ? p[n - 1] - p[n - 2] : Unit(p[i + 1] - p[i]) + Unit(p[i] - p[i - 1]));
            T[i] = Unit(t);
        }
        U[0] = Unit(u0 - (u0 * T[0]) * T[0]);
        for (int i = 0; i + 1 < n; i++)
        {
            var v1 = p[i + 1] - p[i]; double c1 = v1 * v1;
            if (c1 < 1e-24) { U[i + 1] = U[i]; continue; }
            var rL = U[i] - (2 / c1) * (v1 * U[i]) * v1;
            var tL = T[i] - (2 / c1) * (v1 * T[i]) * v1;
            var v2 = T[i + 1] - tL; double c2 = v2 * v2;
            U[i + 1] = c2 < 1e-24 ? rL : rL - (2 / c2) * (v2 * rL) * v2;
            U[i + 1] = Unit(U[i + 1] - (U[i + 1] * T[i + 1]) * T[i + 1]);
        }
    }

    static void Eval(List<Point3d> p, double[] cum, Vector3d[] T, Vector3d[] U, double s, out Point3d P, out Vector3d t, out Vector3d u)
    {
        double L = cum[cum.Length - 1], d = s * L;
        int i = 0; while (i < cum.Length - 2 && cum[i + 1] < d) i++;
        double f = (d - cum[i]) / Math.Max(cum[i + 1] - cum[i], 1e-15); f = Math.Max(0, Math.Min(1, f));
        P = p[i] + (p[i + 1] - p[i]) * f;
        t = Unit(T[i] * (1 - f) + T[i + 1] * f);
        u = U[i] * (1 - f) + U[i + 1] * f; u = Unit(u - (u * t) * t);
        if (u.IsZero) u = AnyPerp(t);
    }

    static double Smooth(double x) { x = Math.Max(0, Math.Min(1, x)); return x * x * (3 - 2 * x); }

    void BuildStrut(int e)
    {
        var pts = edgePts[e];
        int na = edgeA[e], nb = edgeB[e];
        var cum = new double[pts.Count];
        for (int i = 1; i < pts.Count; i++) cum[i] = cum[i - 1] + pts[i].DistanceTo(pts[i - 1]);
        double L = cum[pts.Count - 1];
        double rA = NodeR[na], rB = NodeR[nb];
        bool leafA = slots[na].Count == 1, leafB = slots[nb].Count == 1;
        int slotA = slots[na].FindIndex(s => s[0] == e && s[1] == 0), slotB = slots[nb].FindIndex(s => s[0] == e && s[1] == 1);

        // end sections, CCW about the A->B direction
        int[] cA = leafA ? null : slotRing[na][slotA];
        int[] cB = leafB ? null : slotRing[nb][slotB].Reverse().ToArray();   // stored CCW about B->A

        Vector3d t0 = Unit(pts[1] - pts[0]);
        Vector3d uref = cA != null ? V[cA[0]] - pts[0] : AnyPerp(t0);
        if (Unit(uref - (uref * t0) * t0).IsZero) uref = AnyPerp(t0);
        Vector3d[] T, U; Frames(pts, uref, out T, out U);

        Func<int[], Point3d, Vector3d, Vector3d, double[]> angles = (cs, c, t, u) =>
        {
            var v = Vector3d.CrossProduct(t, u);
            return cs.Select(i => { var dd = V[i] - c; return Math.Atan2(dd * v, dd * u); }).ToArray();
        };
        int last = pts.Count - 1;
        double[] phA = cA != null ? angles(cA, pts[0], T[0], U[0]) : null;
        double[] phB = cB != null ? angles(cB, pts[last], T[last], U[last]) : null;

        // match B's ring to A's (cyclic shift with least twist); the twist left over is spread along the strut
        double twist = 0;
        if (phA != null && phB != null)
        {
            double bestErr = double.MaxValue; int bestK = 0;
            for (int k = 0; k < S; k++)
            {
                double sx = 0, sy = 0;
                for (int j = 0; j < S; j++) { double dd = Wrap(phB[(j + k) % S] - phA[j]); sx += Math.Cos(dd); sy += Math.Sin(dd); }
                double mean = Math.Atan2(sy, sx);
                double err = 0; for (int j = 0; j < S; j++) { double dd = Wrap(phB[(j + k) % S] - phA[j] - mean); err += dd * dd; }
                err += S * mean * mean * 0.05;
                if (err < bestErr) { bestErr = err; bestK = k; twist = mean; }
            }
            var cBs = new int[S]; var phBs = new double[S];
            for (int j = 0; j < S; j++) { cBs[j] = cB[(j + bestK) % S]; phBs[j] = phB[(j + bestK) % S]; }
            cB = cBs; phB = phBs;
        }
        MaxTwistDeg = Math.Max(MaxTwistDeg, Math.Abs(twist) * 180 / Math.PI);
        Func<double[], double> baseAngle = ph =>
        {
            double sx = 0, sy = 0;
            for (int j = 0; j < S; j++) { double a = ph[j] - j * 2 * Math.PI / S; sx += Math.Cos(a); sy += Math.Sin(a); }
            return Math.Atan2(sy, sx);
        };
        double psi0 = phA != null ? baseAngle(phA) : (phB != null ? baseAngle(phB) - twist : 0);

        Func<int[], Point3d, Vector3d, Vector3d, double, Vector3d[]> local = (cs, c, t, u, rot) =>
        {
            var v = Vector3d.CrossProduct(t, u);
            var ur = Math.Cos(rot) * u + Math.Sin(rot) * v; var vr = Vector3d.CrossProduct(t, ur);
            return cs.Select(i => { var dd = V[i] - c; return new Vector3d(dd * t, dd * ur, dd * vr); }).ToArray();
        };
        var offA = cA != null ? local(cA, pts[0], T[0], U[0], 0) : null;
        var offB = cB != null ? local(cB, pts[last], T[last], U[last], twist) : null;

        int m = Math.Max(2, (int)Math.Round(L / Spacing));
        if (L < 2 * Math.Max(rA, rB)) Short++;
        // a junction section can reach forward along the strut; interior rings start beyond it so the first band can't fold
        double dA = offA != null ? Math.Max(0, offA.Max(o => o.X)) : 0;
        double dB = offB != null ? Math.Max(0, offB.Max(o => -o.X)) : 0;
        if (dA + dB > 0.8 * L) { double z = 0.8 * L / (dA + dB); dA *= z; dB *= z; }
        double zoneA = Math.Min(dA + 1.5 * rA, L / 2), zoneB = Math.Min(dB + 1.5 * rB, L / 2);
        var ringS = new double[m + 1];
        for (int i = 0; i <= m; i++) ringS[i] = i == 0 ? 0 : (i == m ? 1 : (dA + (L - dA - dB) * i / m) / L);
        var rings = new List<int[]>();
        for (int i = 0; i <= m; i++)
        {
            double s = ringS[i];
            if (i == 0 && cA != null) { rings.Add(cA); continue; }
            if (i == m && cB != null) { rings.Add(cB); continue; }
            Point3d P; Vector3d t, u; Eval(pts, cum, T, U, s, out P, out t, out u);
            double rot = twist * s;
            var v0 = Vector3d.CrossProduct(t, u);
            var ur = Math.Cos(rot) * u + Math.Sin(rot) * v0; var vr = Vector3d.CrossProduct(t, ur);
            double r = rA + (rB - rA) * Smooth(s);
            double d = s * L;
            double wA = cA != null ? Smooth(1 - d / Math.Max(zoneA, 1e-12)) : 0;
            double wB = cB != null ? Smooth(1 - (L - d) / Math.Max(zoneB, 1e-12)) : 0;
            if (wA + wB > 1) { double z = wA + wB; wA /= z; wB /= z; }
            double wM = 1 - wA - wB;
            var ring = new int[S];
            for (int j = 0; j < S; j++)
            {
                double a = psi0 + j * 2 * Math.PI / S;
                var off = (Math.Cos(a) * ur + Math.Sin(a) * vr) * (r * wM);
                if (wA > 0) off += (offA[j].X * t + offA[j].Y * ur + offA[j].Z * vr) * wA;
                if (wB > 0) off += (offB[j].X * t + offB[j].Y * ur + offB[j].Z * vr) * wB;
                ring[j] = AddV(P + off);
            }
            rings.Add(ring);
        }
        Func<int, int, double> minNbAngle = (nn, end) =>
        {
            if (slots[nn].Count < 2) return 180;
            var my = OutDir(e, end, NodeR[nn]);
            return slots[nn].Where(sl => !(sl[0] == e && sl[1] == end)).Min(sl => Ang(my, OutDir(sl[0], sl[1], NodeR[nn]))) * 180 / Math.PI;
        };
        string note = string.Format("strut {0} ({1}-way to {2}-way, length {3:G3}, radius {4:G3}/{5:G3}): tightest arm {6:F0} deg at A, {7:F0} deg at B",
            e, slots[na].Count, slots[nb].Count, L, rA, rB, minNbAngle(na, 0), minNbAngle(nb, 1));
        for (int i = 0; i < m; i++)
        {
            curNote = note + string.Format(", band {0}/{1}", i, m);
            Point3d c0 = MidAxis(pts, cum, T, U, ringS[i]), c1 = MidAxis(pts, cum, T, U, ringS[i + 1]);
            for (int j = 0; j < S; j++)
            {
                int j1 = (j + 1) % S;
                AddFace(rings[i][j], rings[i][j1], rings[i + 1][j1], rings[i + 1][j], c0, c0, c1, c1);
            }
        }
        if (cA == null) Cap(rings, true, pts[0], -T[0], rA);
        if (cB == null) Cap(rings, false, pts[last], T[last], rB);
        Rings.Add(rings);
        RingIsCut.Add(new[] { cA != null, cB != null });
        Seams.Add(Enumerable.Range(0, S).Select(j => rings.Select(rg => rg[j]).ToArray()).ToList());
    }

    Point3d MidAxis(List<Point3d> p, double[] cum, Vector3d[] T, Vector3d[] U, double s)
    { Point3d P; Vector3d t, u; Eval(p, cum, T, U, s, out P, out t, out u); return P; }

    // folded = the quad's normal points against the outward directions of its corners, each from the centre of its own ring
    void AddFace(int a, int b, int c, int d, Point3d ca, Point3d cb, Point3d cc, Point3d cd)
    {
        F.Add(new[] { a, b, c, d });
        var n = Vector3d.CrossProduct(V[b] - V[a], V[d] - V[a]) + Vector3d.CrossProduct(V[d] - V[c], V[b] - V[c]);
        var outw = Unit(V[a] - ca) + Unit(V[b] - cb) + Unit(V[c] - cc) + Unit(V[d] - cd);
        if (n * outw <= 0) { Folded++; if (FoldNotes.Count < 20) FoldNotes.Add(curNote); }
    }

    // close a 12-gon (CCW about A->B) with a strip of 5 quads: no interior vertex, nothing above valence 4
    void Strip(int[] q, bool atA)
    {
        for (int i = 0; i < S / 2 - 1; i++)
        {
            int a = q[i], b = q[i + 1], c = q[S - 2 - i], d = q[S - 1 - i];
            if (atA) F.Add(new[] { d, c, b, a }); else F.Add(new[] { a, b, c, d });
        }
    }

    void Cap(List<int[]> rings, bool atA, Point3d c, Vector3d outward, double r)
    {
        if (CapMode == 0) return;
        var ring = atA ? rings[0] : rings[rings.Count - 1];
        if (CapMode == 1) { Strip(ring, atA); return; }
        // round: two shrinking rings, then the strip
        var steps = new[] { new[] { 0.45, 0.85 }, new[] { 0.8, 0.5 } };  // {offset along outward x r, scale}
        var prev = ring;
        foreach (var st in steps)
        {
            var nr = new int[S];
            for (int j = 0; j < S; j++) nr[j] = AddV(c + outward * (st[0] * r) + (V[ring[j]] - c) * st[1]);
            for (int j = 0; j < S; j++)
            {
                int j1 = (j + 1) % S;
                if (atA) F.Add(new[] { nr[j], nr[j1], prev[j1], prev[j] });
                else F.Add(new[] { prev[j], prev[j1], nr[j1], nr[j] });
            }
            if (atA) rings.Insert(0, nr); else rings.Add(nr);
            prev = nr;
        }
        Strip(prev, atA);
    }

    // junction sections (where the mesh splits into struts), mapped into a subdivided mesh
    public List<int[]> CutRings(TubeMeshData sub)
    {
        var res = new List<int[]>(); var seen = new HashSet<string>();
        for (int e = 0; e < Rings.Count; e++)
        {
            var rs = sub.Rings[e];
            int capA = RingIsCut[e][0] ? 0 : -1, capB = RingIsCut[e][1] ? rs.Count - 1 : -1;
            foreach (int idx in new[] { capA, capB })
            {
                if (idx < 0) continue;
                string key = string.Join(",", rs[idx].OrderBy(x => x));
                if (seen.Add(key)) res.Add(rs[idx]);
            }
        }
        return res;
    }

    // ---- Catmull-Clark (all-quad input), propagating rings and seams ----
    public TubeMeshData Subdivided(int levels)
    {
        var d = new TubeMeshData { V = new List<Point3d>(V), F = F.Select(f => (int[])f.Clone()).ToList(),
                                   Rings = Rings.Select(r => r.Select(x => (int[])x.Clone()).ToList()).ToList(),
                                   Seams = Seams.Select(r => r.Select(x => (int[])x.Clone()).ToList()).ToList() };
        for (int l = 0; l < levels; l++) d = CatmullClark(d);
        return d;
    }

    static TubeMeshData CatmullClark(TubeMeshData m)
    {
        int nv = m.V.Count;
        var facePt = m.F.Select(f => new Point3d((m.V[f[0]].X + m.V[f[1]].X + m.V[f[2]].X + m.V[f[3]].X) / 4,
                                                 (m.V[f[0]].Y + m.V[f[1]].Y + m.V[f[2]].Y + m.V[f[3]].Y) / 4,
                                                 (m.V[f[0]].Z + m.V[f[1]].Z + m.V[f[2]].Z + m.V[f[3]].Z) / 4)).ToList();
        var edgeFaces = new Dictionary<long, List<int>>();
        for (int fi = 0; fi < m.F.Count; fi++)
            for (int j = 0; j < 4; j++)
            {
                long k = Key(m.F[fi][j], m.F[fi][(j + 1) % 4]);
                List<int> l; if (!edgeFaces.TryGetValue(k, out l)) { l = new List<int>(2); edgeFaces[k] = l; }
                l.Add(fi);
            }
        var res = new TubeMeshData();
        var vAdjF = new List<int>[nv]; var vAdjV = new HashSet<int>[nv];
        for (int i = 0; i < nv; i++) { vAdjF[i] = new List<int>(); vAdjV[i] = new HashSet<int>(); }
        for (int fi = 0; fi < m.F.Count; fi++)
            for (int j = 0; j < 4; j++) { int a = m.F[fi][j], b = m.F[fi][(j + 1) % 4]; vAdjF[a].Add(fi); vAdjV[a].Add(b); vAdjV[b].Add(a); }
        var boundary = new bool[nv];
        foreach (var kv in edgeFaces) if (kv.Value.Count == 1) { boundary[(int)(kv.Key >> 32)] = true; boundary[(int)(kv.Key & 0xffffffff)] = true; }
        for (int i = 0; i < nv; i++)
        {
            int n = vAdjV[i].Count;
            if (n == 0) { res.V.Add(m.V[i]); continue; }
            if (boundary[i])
            {
                var bn = vAdjV[i].Where(j => edgeFaces[Key(i, j)].Count == 1).ToList();
                if (bn.Count == 2) { res.V.Add(m.V[i] * 0.75 + (m.V[bn[0]] + m.V[bn[1]]) * 0.125); continue; }
                res.V.Add(m.V[i]); continue;
            }
            var Fp = new Point3d(0, 0, 0); foreach (int fi in vAdjF[i]) Fp += facePt[fi]; Fp /= vAdjF[i].Count;
            var Rp = new Point3d(0, 0, 0); foreach (int j in vAdjV[i]) Rp += (m.V[i] + m.V[j]) * 0.5; Rp /= n;
            res.V.Add((Fp + 2 * Rp + (n - 3) * m.V[i]) / n);
        }
        var edgeIdx = new Dictionary<long, int>();
        foreach (var kv in edgeFaces)
        {
            int a = (int)(kv.Key >> 32), b = (int)(kv.Key & 0xffffffff);
            Point3d p = kv.Value.Count == 2 ? (m.V[a] + m.V[b] + facePt[kv.Value[0]] + facePt[kv.Value[1]]) / 4 : (m.V[a] + m.V[b]) / 2;
            edgeIdx[kv.Key] = res.V.Count; res.V.Add(p);
        }
        int f0 = res.V.Count; res.V.AddRange(facePt);
        for (int fi = 0; fi < m.F.Count; fi++)
        {
            var f = m.F[fi]; int fc = f0 + fi;
            for (int j = 0; j < 4; j++)
            {
                int a = f[j], b = f[(j + 1) % 4], z = f[(j + 3) % 4];
                res.F.Add(new[] { a, edgeIdx[Key(a, b)], fc, edgeIdx[Key(z, a)] });
            }
        }
        Func<int[], bool, int[]> refine = (loop, closed) =>
        {
            var o = new List<int>();
            for (int i = 0; i < loop.Length; i++)
            {
                o.Add(loop[i]);
                if (i + 1 < loop.Length || closed)
                {
                    int b = loop[(i + 1) % loop.Length]; int idx;
                    if (edgeIdx.TryGetValue(Key(loop[i], b), out idx)) o.Add(idx);
                }
            }
            return o.ToArray();
        };
        res.Rings = m.Rings.Select(rs => rs.Select(r => refine(r, true)).ToList()).ToList();
        res.Seams = m.Seams.Select(ss => ss.Select(s => refine(s, false)).ToList()).ToList();
        return res;
    }

    // ---- checks / report ----
    public static void TopologyStats(List<Point3d> Vv, List<int[]> Ff, out int boundaryEdges, out int nonManifold, out int euler, out double volume, out int[] valenceHist)
    {
        var ec = new Dictionary<long, int>();
        var adj = new Dictionary<int, HashSet<int>>();
        foreach (var f in Ff)
            for (int j = 0; j < 4; j++)
            {
                int a = f[j], b = f[(j + 1) % 4]; long k = Key(a, b);
                int c; ec.TryGetValue(k, out c); ec[k] = c + 1;
                HashSet<int> s; if (!adj.TryGetValue(a, out s)) adj[a] = s = new HashSet<int>(); s.Add(b);
                if (!adj.TryGetValue(b, out s)) adj[b] = s = new HashSet<int>(); s.Add(a);
            }
        boundaryEdges = ec.Count(kv => kv.Value == 1); nonManifold = ec.Count(kv => kv.Value > 2);
        euler = adj.Count - ec.Count + Ff.Count;
        volume = 0;
        foreach (var f in Ff)
            foreach (var tri in new[] { new[] { f[0], f[1], f[2] }, new[] { f[0], f[2], f[3] } })
            {
                var a = Vv[tri[0]]; var b = Vv[tri[1]]; var c = Vv[tri[2]];
                volume += (new Vector3d(a) * Vector3d.CrossProduct(new Vector3d(b), new Vector3d(c))) / 6;
            }
        valenceHist = new int[40];
        foreach (var kv in adj) valenceHist[Math.Min(39, kv.Value.Count)]++;
    }

    public string Report(TubeMeshData sub)
    {
        int be, nm, eu; double vol; int[] hist;
        TopologyStats(sub.V, sub.F, out be, out nm, out eu, out vol, out hist);
        var sb = new StringBuilder();
        sb.AppendLine("NetworkTubes build " + BuildId + " (12-sided)");
        var degs = NodeDeg.Where(d => d >= 3).GroupBy(d => d).OrderBy(g => g.Key).Select(g => g.Count() + "x" + g.Key + "-way");
        sb.AppendFormat("graph: {0} nodes, {1} struts, junctions: {2}\n", NodeP.Count, edgeA.Count, string.Join(", ", degs.DefaultIfEmpty("none")));
        sb.AppendFormat("cores: {0} polyhedral (face per arm{1}), {2} two-pole (4-sided faces)\n", HullCores,
            CoreNotes.Count > 0 ? ": " + string.Join("; ", CoreNotes.Distinct()) : "", FlatCores);
        sb.AppendFormat("cage: {0} vertices, {1} quads; mesh: {2} vertices, {3} quads\n", V.Count, F.Count, sub.V.Count, sub.F.Count);
        sb.AppendFormat("closed: {0}, non-manifold edges: {1}, volume {2:G4} ({3})\n", be == 0 ? "yes" : be + " open edges", nm, vol, vol > 0 ? "normals out" : "normals IN");
        sb.AppendFormat("junction vertices (valence >= 5): {0} (expected {1})\n", hist.Skip(5).Sum(), ExpectedJunctionVerts);
        if (FlatCores > 0) sb.AppendFormat("two-pole axis clearance from the nearest arm: min {0:F1} deg, mean {1:F1} deg\n", MinAxisClearanceDeg, MeanAxisClearanceDeg);
        sb.AppendFormat("max twist spread along a strut: {0:F1} deg\n", MaxTwistDeg);
        if (Folded > 0) sb.AppendFormat("WARNING: {0} cage quad(s) face inward (sections folding: junctions too tight for the radius?)\n", Folded);
        if (Short > 0) sb.AppendFormat("WARNING: {0} strut(s) shorter than 2 x radius: their junctions will merge\n", Short);
        return sb.ToString();
    }
}
}
