using System;
using System.Collections.Generic;
using System.Linq;

// Small geometry kit for the inflatables tools: 2D vector, triangle mesh, Delaunay, closest point. Pure C# 7.3.
namespace Pneuhaus.Inflatables
{
    public struct V2
    {
        public double X, Y;
        public V2(double x, double y) { X = x; Y = y; }
        public static V2 operator +(V2 a, V2 b) { return new V2(a.X + b.X, a.Y + b.Y); }
        public static V2 operator -(V2 a, V2 b) { return new V2(a.X - b.X, a.Y - b.Y); }
        public static V2 operator *(V2 a, double s) { return new V2(a.X * s, a.Y * s); }
        public static double Dot(V2 a, V2 b) { return a.X * b.X + a.Y * b.Y; }
        public static double Cross(V2 a, V2 b) { return a.X * b.Y - a.Y * b.X; }
        public double Length { get { return Math.Sqrt(X * X + Y * Y); } }
        public V2 Unit() { double l = Length; return l > 1e-300 ? new V2(X / l, Y / l) : new V2(0, 0); }
        public V2 Perp() { return new V2(-Y, X); }
    }

    public class UserError : Exception { public UserError(string m) : base(m) { } }

    public class TriMesh
    {
        public List<Vec3> V = new List<Vec3>();
        public List<int[]> F = new List<int[]>();

        public static long Key(int a, int b) { return a < b ? ((long)a << 32) | (uint)b : ((long)b << 32) | (uint)a; }

        public double Area()
        {
            double s = 0; foreach (var f in F) s += Vec3.Cross(V[f[1]] - V[f[0]], V[f[2]] - V[f[0]]).Length / 2; return s;
        }
        public double Diagonal()
        {
            if (V.Count == 0) return 0;
            var lo = V[0]; var hi = V[0]; foreach (var p in V) { lo = Vec3.Min(lo, p); hi = Vec3.Max(hi, p); }
            return (hi - lo).Length;
        }

        /// <summary>Merge vertices closer than tol, drop degenerate and unused ones, make the winding consistent, keep the largest piece.</summary>
        public TriMesh Cleaned(double tol, out int droppedPieces)
        {
            var grid = new Dictionary<Tuple<long, long, long>, List<int>>(); var map = new int[V.Count]; var m = new TriMesh();
            for (int i = 0; i < V.Count; i++)
            {
                long x = (long)Math.Floor(V[i].X / tol), y = (long)Math.Floor(V[i].Y / tol), z = (long)Math.Floor(V[i].Z / tol);
                int found = -1;
                for (long a = -1; a < 2 && found < 0; a++) for (long b = -1; b < 2 && found < 0; b++) for (long c = -1; c < 2 && found < 0; c++)
                        {
                            List<int> l; if (!grid.TryGetValue(Tuple.Create(x + a, y + b, z + c), out l)) continue;
                            foreach (var j in l) if ((m.V[j] - V[i]).Length <= tol) { found = j; break; }
                        }
                if (found < 0)
                {
                    found = m.V.Count; m.V.Add(V[i]);
                    var k = Tuple.Create(x, y, z); List<int> l; if (!grid.TryGetValue(k, out l)) grid[k] = l = new List<int>(); l.Add(found);
                }
                map[i] = found;
            }
            var seen = new HashSet<Tuple<int, int, int>>();
            foreach (var f in F)
            {
                int a = map[f[0]], b = map[f[1]], c = map[f[2]];
                if (a == b || b == c || a == c) continue;
                var s = new[] { a, b, c }; Array.Sort(s);
                if (seen.Add(Tuple.Create(s[0], s[1], s[2]))) m.F.Add(new[] { a, b, c });
            }
            var ef = new Dictionary<long, List<int>>();
            for (int t = 0; t < m.F.Count; t++) for (int k = 0; k < 3; k++)
                {
                    long key = Key(m.F[t][k], m.F[t][(k + 1) % 3]); List<int> l;
                    if (!ef.TryGetValue(key, out l)) ef[key] = l = new List<int>(2); l.Add(t);
                }
            if (ef.Values.Any(l => l.Count > 2)) throw new UserError("The surface branches (an edge shared by three or more faces). Give one clean skin.");
            var comp = new int[m.F.Count]; int nc = 0; var areas = new List<double>();
            for (int s = 0; s < m.F.Count; s++)
            {
                if (comp[s] != 0) continue;
                nc++; comp[s] = nc; double ar = 0; var q = new Queue<int>(); q.Enqueue(s);
                while (q.Count > 0)
                {
                    int t = q.Dequeue(); var f = m.F[t]; ar += Vec3.Cross(m.V[f[1]] - m.V[f[0]], m.V[f[2]] - m.V[f[0]]).Length;
                    for (int k = 0; k < 3; k++)
                        foreach (var u in ef[Key(f[k], f[(k + 1) % 3])])
                        {
                            if (u == t || comp[u] != 0) continue;
                            comp[u] = nc; var g = m.F[u];
                            for (int j = 0; j < 3; j++) if (g[j] == f[k] && g[(j + 1) % 3] == f[(k + 1) % 3]) { int x = g[0]; g[0] = g[1]; g[1] = x; break; }
                            q.Enqueue(u);
                        }
                }
                areas.Add(ar);
            }
            droppedPieces = Math.Max(0, nc - 1);
            int best = 0; for (int i = 1; i < areas.Count; i++) if (areas[i] > areas[best]) best = i;
            var outm = new TriMesh(); var re = new Dictionary<int, int>();
            for (int t = 0; t < m.F.Count; t++)
            {
                if (comp[t] != best + 1) continue;
                var g = new int[3];
                for (int k = 0; k < 3; k++) { int id; if (!re.TryGetValue(m.F[t][k], out id)) { id = outm.V.Count; re[m.F[t][k]] = id; outm.V.Add(m.V[m.F[t][k]]); } g[k] = id; }
                outm.F.Add(g);
            }
            return outm;
        }

        /// <summary>Same mesh without unused vertices.</summary>
        public TriMesh Compacted()
        {
            var m = new TriMesh(); var re = new Dictionary<int, int>();
            foreach (var f in F)
            {
                var g = new int[3];
                for (int k = 0; k < 3; k++) { int id; if (!re.TryGetValue(f[k], out id)) { id = m.V.Count; re[f[k]] = id; m.V.Add(V[f[k]]); } g[k] = id; }
                m.F.Add(g);
            }
            return m;
        }

        /// <summary>Boundary loops as vertex indices, in the direction of the faces (material on the left).</summary>
        public List<List<int>> Boundary()
        {
            var half = new HashSet<long>(); Func<int, int, long> dk = (a, b) => ((long)a << 32) | (uint)b;
            foreach (var f in F) for (int k = 0; k < 3; k++) half.Add(dk(f[k], f[(k + 1) % 3]));
            var next = new Dictionary<int, List<int>>();
            foreach (var f in F) for (int k = 0; k < 3; k++)
                {
                    int a = f[k], b = f[(k + 1) % 3]; if (half.Contains(dk(b, a))) continue;
                    List<int> l; if (!next.TryGetValue(a, out l)) next[a] = l = new List<int>(1); l.Add(b);
                }
            var loops = new List<List<int>>();
            foreach (var s in next.Keys.ToList())
                while (next[s].Count > 0)
                {
                    var loop = new List<int>(); int v = s;
                    do { loop.Add(v); var l = next[v]; int w = l[l.Count - 1]; l.RemoveAt(l.Count - 1); v = w; } while (v != s && next[v].Count > 0);
                    loops.Add(loop);
                }
            return loops;
        }
        public int EdgeCount() { var s = new HashSet<long>(); foreach (var f in F) for (int k = 0; k < 3; k++) s.Add(Key(f[k], f[(k + 1) % 3])); return s.Count; }

        public Vec3[] VertexNormals()
        {
            var n = new Vec3[V.Count];
            foreach (var f in F)
                for (int k = 0; k < 3; k++)
                {
                    var a = V[f[(k + 1) % 3]] - V[f[k]]; var b = V[f[(k + 2) % 3]] - V[f[k]]; var c = Vec3.Cross(a, b);
                    double ang = Math.Atan2(c.Length, Vec3.Dot(a, b)); n[f[k]] += c.Normalized() * ang;
                }
            for (int i = 0; i < n.Length; i++) n[i] = n[i].Normalized();
            return n;
        }

        /// <summary>Cut open along a polyline: shortest edge path between its points, then pulled onto the line.</summary>
        public void Cut(IList<Vec3> line)
        {
            var adj = new List<int>[V.Count]; for (int i = 0; i < V.Count; i++) adj[i] = new List<int>();
            var es = new HashSet<long>();
            foreach (var f in F) for (int k = 0; k < 3; k++) { int a = f[k], b = f[(k + 1) % 3]; if (es.Add(Key(a, b))) { adj[a].Add(b); adj[b].Add(a); } }
            var border = new HashSet<int>(Boundary().SelectMany(l => l));
            double step = 0; foreach (var e in es) step += (V[(int)(e >> 32)] - V[(int)(uint)e]).Length; step /= Math.Max(1, es.Count);
            Func<Vec3, int> near = p => { int b = 0; double d = double.MaxValue; for (int i = 0; i < V.Count; i++) { double q = (V[i] - p).LengthSq; if (q < d) { d = q; b = i; } } return b; };
            int start = near(line[0]), end = near(line[line.Count - 1]);
            // an end close to a border runs all the way to it
            foreach (int which in new[] { 0, 1 })
            {
                var p = which == 0 ? line[0] : line[line.Count - 1]; int b = -1; double d = 2.5 * step;
                foreach (var i in border) { double q = (V[i] - p).Length; if (q < d) { d = q; b = i; } }
                if (b >= 0) { if (which == 0) start = b; else end = b; }
            }
            if (start == end && border.Contains(start)) throw new UserError("A cut starts and ends at the same point.");
            // Dijkstra, edges weighted by how far they stray from the line
            Func<Vec3, double> off = p => { double d = double.MaxValue; for (int i = 0; i + 1 < line.Count; i++) d = Math.Min(d, (ClosestOnSegment(p, line[i], line[i + 1]) - p).Length); return d; };
            bool closed = start == end; int mid = closed ? near(line[line.Count / 2]) : -1;
            var path = new List<int>();
            var cost = V.Select(off).ToArray();
            if (!closed) path = Shortest(adj, cost, step, start, end, null);
            else { path = Shortest(adj, cost, step, start, mid, null); var back = Shortest(adj, cost, step, mid, start, new HashSet<int>(path.Skip(1).Take(path.Count - 2))); path.AddRange(back.Skip(1)); }
            foreach (var i in path)
            {
                if (border.Contains(i)) continue;
                Vec3 best = V[i]; double d = step;
                for (int k = 0; k + 1 < line.Count; k++) { var c = ClosestOnSegment(V[i], line[k], line[k + 1]); double q = (c - V[i]).Length; if (q < d) { d = q; best = c; } }
                V[i] = best;
            }
            Open(path, border);
        }

        List<int> Shortest(List<int>[] adj, double[] cost, double step, int s, int t, HashSet<int> avoid)
        {
            var dist = new Dictionary<int, double> { { s, 0 } }; var prev = new Dictionary<int, int>();
            var q = new SortedSet<Tuple<double, int>> { Tuple.Create(0.0, s) };
            while (q.Count > 0)
            {
                var top = q.Min; q.Remove(top); int v = top.Item2; if (v == t) break;
                foreach (var w in adj[v])
                {
                    if (avoid != null && avoid.Contains(w)) continue;
                    double c = top.Item1 + (V[v] - V[w]).Length * (1 + 4 * (cost[v] + cost[w]) / step), o;
                    if (dist.TryGetValue(w, out o)) { if (o <= c) continue; q.Remove(Tuple.Create(o, w)); }
                    dist[w] = c; prev[w] = v; q.Add(Tuple.Create(c, w));
                }
            }
            if (!prev.ContainsKey(t)) throw new UserError("Could not trace a cut across the surface.");
            var p = new List<int> { t }; while (p[p.Count - 1] != s) p.Add(prev[p[p.Count - 1]]);
            p.Reverse(); return p;
        }

        void Open(List<int> path, HashSet<int> border)
        {
            var cut = new HashSet<long>(); for (int i = 0; i + 1 < path.Count; i++) cut.Add(Key(path[i], path[i + 1]));
            var vf = new Dictionary<int, List<int>>(); foreach (var v in path) vf[v] = new List<int>();
            for (int t = 0; t < F.Count; t++) foreach (var v in F[t]) if (vf.ContainsKey(v)) vf[v].Add(t);
            foreach (var v in vf.Keys.ToList())
            {
                // split the fan of faces round v into sectors separated by cut edges; each sector after the first gets its own copy of v
                var left = new HashSet<int>(vf[v]); bool first = true;
                while (left.Count > 0)
                {
                    var sector = new List<int> { left.First() }; left.Remove(sector[0]);
                    for (int i = 0; i < sector.Count; i++)
                        foreach (var u in left.ToList())
                        {
                            int shared = Root(F[sector[i]]).Intersect(Root(F[u])).Where(w => w != v).DefaultIfEmpty(-1).First();
                            if (shared >= 0 && !cut.Contains(Key(v, shared))) { sector.Add(u); left.Remove(u); }
                        }
                    if (!first)
                    {
                        int nv = V.Count; V.Add(V[v]); root[nv] = v;
                        foreach (var t in sector) for (int k = 0; k < 3; k++) if (F[t][k] == v) F[t][k] = nv;
                    }
                    first = false;
                }
            }
            root.Clear();
        }
        readonly Dictionary<int, int> root = new Dictionary<int, int>();  // copies made while opening a cut -> the vertex they came from
        int[] Root(int[] f) { return f.Select(v => root.ContainsKey(v) ? root[v] : v).ToArray(); }

        public static Vec3 ClosestOnSegment(Vec3 p, Vec3 a, Vec3 b)
        {
            var d = b - a; double l = d.LengthSq; double t = l > 0 ? Math.Max(0, Math.Min(1, Vec3.Dot(p - a, d) / l)) : 0; return a + d * t;
        }
    }

    /// <summary>Incremental Delaunay triangulation (Lawson flips).</summary>
    public static class Delaunay
    {
        public static List<int[]> Triangulate(IList<V2> pts)
        {
            int n = pts.Count; var P = new V2[n + 3];
            double x0 = double.MaxValue, y0 = x0, x1 = -x0, y1 = -x0;
            foreach (var p in pts) { x0 = Math.Min(x0, p.X); x1 = Math.Max(x1, p.X); y0 = Math.Min(y0, p.Y); y1 = Math.Max(y1, p.Y); }
            double s = Math.Max(x1 - x0, y1 - y0); double cx = (x0 + x1) / 2, cy = (y0 + y1) / 2; if (s <= 0) return new List<int[]>();
            for (int i = 0; i < n; i++) P[i] = new V2((pts[i].X - cx) / s, (pts[i].Y - cy) / s);
            P[n] = new V2(-300, -200); P[n + 1] = new V2(300, -200); P[n + 2] = new V2(0, 400);
            var T = new List<int[]> { new[] { n, n + 1, n + 2 } }; var N = new List<int[]> { new[] { -1, -1, -1 } }; // N[t][k] is across edge k -> k+1
            int cells = Math.Max(1, (int)Math.Sqrt(n / 3.0));
            var order = Enumerable.Range(0, n).OrderBy(i => { int r = (int)((P[i].Y + 0.5) * cells); double x = P[i].X; return r * 4.0 + ((r & 1) == 0 ? x : -x); }).ToArray();
            int at = 0; var stack = new Stack<int[]>();
            Func<int, int, int, double> orient = (a, b, c) => V2.Cross(P[b] - P[a], P[c] - P[a]);
            foreach (var i in order)
            {
                int guard = 0;
                for (; ; )
                {
                    bool moved = false; var t = T[at];
                    for (int kk = 0; kk < 3; kk++) { int k = (kk + guard) % 3; if (orient(t[k], t[(k + 1) % 3], i) < 0 && N[at][k] >= 0) { at = N[at][k]; moved = true; break; } } // rotating the first edge tried stops cycles on near-ties
                    if (!moved) break;
                    if (++guard > 4 * T.Count + 10)
                    {
                        // still lost (round-off): take the triangle the point is least outside of
                        double best = double.MinValue; for (int q = 0; q < T.Count; q++) { if (T[q] == null) continue; var u = T[q]; double m = Math.Min(orient(u[0], u[1], i), Math.Min(orient(u[1], u[2], i), orient(u[2], u[0], i))); if (m > best) { best = m; at = q; } }
                        break;
                    }
                }
                var f = T[at]; var nb = N[at]; int A = f[0], B = f[1], C = f[2], t0 = at, t1 = T.Count, t2 = t1 + 1;
                T[t0] = new[] { A, B, i }; T.Add(new[] { B, C, i }); T.Add(new[] { C, A, i });
                N[t0] = new[] { nb[0], t1, t2 }; N.Add(new[] { nb[1], t2, t0 }); N.Add(new[] { nb[2], t0, t1 });
                Swap(N, nb[1], t0, t1); Swap(N, nb[2], t0, t2);
                stack.Push(new[] { t0, 0 }); stack.Push(new[] { t1, 0 }); stack.Push(new[] { t2, 0 });
                while (stack.Count > 0)
                {
                    // triangle t = (a, b, i); opposite triangle u = (b, a, d)
                    int t = stack.Pop()[0]; var tt = T[t]; int ki = tt[0] == i ? 0 : tt[1] == i ? 1 : 2; int e = (ki + 1) % 3;
                    int u = N[t][e]; if (u < 0) continue;
                    int a = tt[e], b = tt[(e + 1) % 3]; var uu = T[u]; int ku = uu[0] != a && uu[0] != b ? 0 : uu[1] != a && uu[1] != b ? 1 : 2; int d = uu[ku];
                    if (!InCircle(P[a], P[b], P[i], P[d])) continue;
                    if (orient(i, a, d) <= 0 || orient(i, d, b) <= 0) continue;
                    int nai = N[t][(e + 2) % 3], nbi = N[t][(e + 1) % 3]; // across (i,a), across (b,i)
                    int nbd = N[u][(ku + 2) % 3], nda = N[u][ku];         // u = (d, b, a): across (a,d)... see below
                    // u wound as (d, b, a) -> edge d-b is index ku, edge b-a is ku+1, edge a-d is ku+2
                    int ndb = nda, nad = nbd;
                    T[t] = new[] { a, d, i }; N[t] = new[] { nad, u, nai };
                    T[u] = new[] { d, b, i }; N[u] = new[] { ndb, nbi, t };
                    Swap(N, nad, u, t); Swap(N, nbi, t, u);
                    stack.Push(new[] { t, 0 }); stack.Push(new[] { u, 0 });
                }
            }
            return T.Where(t => t[0] < n && t[1] < n && t[2] < n).ToList();
        }
        static void Swap(List<int[]> N, int t, int from, int to) { if (t < 0) return; var x = N[t]; for (int k = 0; k < 3; k++) if (x[k] == from) { x[k] = to; return; } }
        static bool InCircle(V2 a, V2 b, V2 c, V2 d)
        {
            double ax = a.X - d.X, ay = a.Y - d.Y, bx = b.X - d.X, by = b.Y - d.Y, cx = c.X - d.X, cy = c.Y - d.Y;
            double det = (ax * ax + ay * ay) * (bx * cy - cx * by) - (bx * bx + by * by) * (ax * cy - cx * ay) + (cx * cx + cy * cy) * (ax * by - bx * ay);
            return det > 1e-18;
        }
    }

    /// <summary>Closest point on a triangle mesh (bounding-box tree).</summary>
    public class MeshTree
    {
        readonly TriMesh m; readonly int[] idx; readonly List<double[]> box = new List<double[]>(); readonly List<int[]> node = new List<int[]>(); // node: lo, hi, left, right
        public MeshTree(TriMesh mesh)
        {
            m = mesh; idx = Enumerable.Range(0, m.F.Count).ToArray(); if (idx.Length > 0) Build(0, idx.Length);
        }
        static double C(Vec3 p, int a) { return a == 0 ? p.X : a == 1 ? p.Y : p.Z; }
        int Build(int lo, int hi)
        {
            var b = new[] { 1e300, 1e300, 1e300, -1e300, -1e300, -1e300 };
            for (int i = lo; i < hi; i++) foreach (var v in m.F[idx[i]]) for (int a = 0; a < 3; a++) { b[a] = Math.Min(b[a], C(m.V[v], a)); b[a + 3] = Math.Max(b[a + 3], C(m.V[v], a)); }
            int id = node.Count; box.Add(b); node.Add(new[] { lo, hi, -1, -1 });
            if (hi - lo <= 4) return id;
            int ax = 0; for (int a = 1; a < 3; a++) if (b[a + 3] - b[a] > b[ax + 3] - b[ax]) ax = a;
            var key = new double[hi - lo]; for (int i = lo; i < hi; i++) { var f = m.F[idx[i]]; key[i - lo] = C(m.V[f[0]], ax) + C(m.V[f[1]], ax) + C(m.V[f[2]], ax); }
            var sub = new int[hi - lo]; Array.Copy(idx, lo, sub, 0, sub.Length); Array.Sort(key, sub); Array.Copy(sub, 0, idx, lo, sub.Length); int mid = (lo + hi) / 2;
            int l = Build(lo, mid), r = Build(mid, hi); node[id][2] = l; node[id][3] = r; return id;
        }
        double Dist2(int n, Vec3 p) { var b = box[n]; double s = 0; for (int a = 0; a < 3; a++) { double c = C(p, a), d = c < b[a] ? b[a] - c : c > b[a + 3] ? c - b[a + 3] : 0; s += d * d; } return s; }
        public Vec3 Closest(Vec3 p)
        {
            double best = double.MaxValue; var bp = p; var st = new Stack<int>(); st.Push(0);
            while (st.Count > 0)
            {
                int n = st.Pop(); if (Dist2(n, p) >= best) continue; var nd = node[n];
                if (nd[2] < 0) { for (int i = nd[0]; i < nd[1]; i++) { var f = m.F[idx[i]]; var c = OnTri(p, m.V[f[0]], m.V[f[1]], m.V[f[2]]); double d = (c - p).LengthSq; if (d < best) { best = d; bp = c; } } continue; }
                if (Dist2(nd[2], p) < Dist2(nd[3], p)) { st.Push(nd[3]); st.Push(nd[2]); } else { st.Push(nd[2]); st.Push(nd[3]); }
            }
            return bp;
        }
        static Vec3 OnTri(Vec3 p, Vec3 a, Vec3 b, Vec3 c)
        {
            var ab = b - a; var ac = c - a; var n = Vec3.Cross(ab, ac); double l = n.LengthSq;
            if (l > 0)
            {
                var ap = p - a; double v = Vec3.Dot(Vec3.Cross(ap, ac), n) / l, w = Vec3.Dot(Vec3.Cross(ab, ap), n) / l;
                if (v >= 0 && w >= 0 && v + w <= 1) return a + ab * v + ac * w;
            }
            var q0 = TriMesh.ClosestOnSegment(p, a, b); var q1 = TriMesh.ClosestOnSegment(p, b, c); var q2 = TriMesh.ClosestOnSegment(p, c, a);
            double d0 = (q0 - p).LengthSq, d1 = (q1 - p).LengthSq, d2 = (q2 - p).LengthSq;
            return d0 <= d1 && d0 <= d2 ? q0 : d1 <= d2 ? q1 : q2;
        }
    }

    /// <summary>Finds the triangle of a flat mesh under a point (uniform bins).</summary>
    public class FlatLocator
    {
        readonly IList<V2> P; readonly IList<int[]> F; readonly Dictionary<long, List<int>> bins = new Dictionary<long, List<int>>(); readonly double h, x0, y0;
        public FlatLocator(IList<V2> p, IList<int[]> f)
        {
            P = p; F = f; double s = 0; x0 = p.Min(q => q.X); y0 = p.Min(q => q.Y);
            foreach (var t in f) s += (P[t[1]] - P[t[0]]).Length; h = 1.5 * s / Math.Max(1, f.Count);
            for (int t = 0; t < f.Count; t++)
            {
                var a = P[f[t][0]]; var b = P[f[t][1]]; var c = P[f[t][2]];
                for (int i = I(Math.Min(a.X, Math.Min(b.X, c.X)) - x0); i <= I(Math.Max(a.X, Math.Max(b.X, c.X)) - x0); i++)
                    for (int j = I(Math.Min(a.Y, Math.Min(b.Y, c.Y)) - y0); j <= I(Math.Max(a.Y, Math.Max(b.Y, c.Y)) - y0); j++)
                    { long k = K(i, j); List<int> l; if (!bins.TryGetValue(k, out l)) bins[k] = l = new List<int>(); l.Add(t); }
            }
        }
        int I(double v) { return (int)Math.Floor(v / h); }
        static long K(int i, int j) { return ((long)i << 32) ^ (uint)j; }
        /// <summary>Triangle index and barycentric weights, or -1. Slack: how far outside (barycentric) still counts.</summary>
        public int Find(V2 p, double[] w, double slack = 1e-9)
        {
            List<int> l; if (!bins.TryGetValue(K(I(p.X - x0), I(p.Y - y0)), out l)) return -1;
            int best = -1; double bm = -slack; double b0 = 0, b1 = 0, b2 = 0;
            foreach (var t in l)
            {
                var a = P[F[t][0]]; var b = P[F[t][1]]; var c = P[F[t][2]]; double ar = V2.Cross(b - a, c - a); if (Math.Abs(ar) < 1e-300) continue;
                double wa = V2.Cross(b - p, c - p) / ar, wb = V2.Cross(c - p, a - p) / ar, wc = 1 - wa - wb, mn = Math.Min(wa, Math.Min(wb, wc));
                if (mn >= bm) { bm = mn; best = t; b0 = wa; b1 = wb; b2 = wc; if (mn >= 0) break; }
            }
            w[0] = b0; w[1] = b1; w[2] = b2; return best;
        }
    }
}
