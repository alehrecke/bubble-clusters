using System;
using System.Linq;
using System.Text;
using System.Collections.Generic;
using System.Diagnostics;
using System.Threading.Tasks;
using System.Globalization;
using System.Drawing;
using Rhino.Geometry;

// Physarum (Jones 2010/2011 particle model, 3D) -> voxel skeleton -> clean branching graph.
// Moved from Pneuhaus/Lab/tools/physarum-network/PhysarumNetwork.cs (2026-12-08) when the tool went into the Pneuhaus plugin.
// Pure managed code: no RhinoCommon calls that need native Rhino (they fail in the offline check).
namespace Pneuhaus.Networks
{
// =====================================================================================================
// Simulation: Jones's particle model, extended to 3D. Units inside are voxels (cell = 1); the frame maps to world.
// =====================================================================================================
public class PhysarumEngine
{
    public const string Build = "2026-12-08a (plugin)";
    public const double DefaultPopulation = 5;   // % of voxels
    public const double DefaultFood = 10;        // added per step to each food voxel (agents deposit 5 per move)
    public const int MaxVoxels = 8000000;

    // grid
    public int NX, NY, NZ, N;
    public double H;
    public Point3d O;
    public Vector3d AX, AY, AZ;
    public float[] Trail, Tmp;
    public int[] Occ;

    // agents
    public int NA;
    public float[] PX, PY, PZ, HX, HY, HZ;
    uint[] rng;
    int[] order;
    Random master;

    // terminals
    public List<Point3d> TerminalsWorld = new List<Point3d>();
    public List<Point3d> TerminalsGrid = new List<Point3d>();
    public int[] TerminalVoxel = new int[0];
    List<int> foodCells = new List<int>();
    string termSig;
    public int ClampedTerminals;
    public double ClampedMaxDist;

    // parameters (live)
    public double SensorAngleDeg = 45, RotationAngleDeg = 45, SensorOffset = 7, Deposit = 5, Decay = 0.1;
    public double FoodWeight = DefaultFood, FoodRadius = 2.0;
    public int Sensors = 6;
    public bool Exclusion = true;
    // true: trail diffuses out through the walls and is lost (zero outside), so walls and corners stay weak.
    // false (build 2026-11-11b and earlier): zero-flux walls; trail pools along walls and most of all in corners.
    public bool AbsorbingWalls = true;

    public int StepCount;
    double msTotal;
    int msSteps;

    public string Init(List<Point3d> pts, Box box, double cell, double popPct, int seed)
    {
        if (!BoxOk(box))
        {
            var bb = new BoundingBox(pts);
            double pad = Math.Max(bb.Diagonal.Length * 0.08, 1e-3);
            bb.Inflate(pad);
            box = new Box(bb);
        }
        O = box.PointAt(0, 0, 0);
        Vector3d vx = box.PointAt(1, 0, 0) - O, vy = box.PointAt(0, 1, 0) - O, vz = box.PointAt(0, 0, 1) - O;
        double lx = vx.Length, ly = vy.Length, lz = vz.Length;
        if (lx < 1e-9 || ly < 1e-9 || lz < 1e-9) return "Bounds box is flat; give it some depth in all three directions.";
        vx /= lx; vy /= ly; vz /= lz;
        AX = vx; AY = vy; AZ = vz;
        if (cell <= 0) cell = Math.Max(lx, Math.Max(ly, lz)) / 120.0;
        H = cell;
        NX = Math.Max(3, (int)Math.Ceiling(lx / H));
        NY = Math.Max(3, (int)Math.Ceiling(ly / H));
        NZ = Math.Max(3, (int)Math.Ceiling(lz / H));
        long n = (long)NX * NY * NZ;
        if (n > MaxVoxels) return string.Format("{0}x{1}x{2} = {3:N0} voxels is over the {4:N0} limit; raise CellSize.", NX, NY, NZ, n, MaxVoxels);
        N = (int)n;
        Trail = new float[N]; Tmp = new float[N]; Occ = new int[N];

        master = new Random(seed);
        NA = (int)Math.Max(1, Math.Min(N * 0.9, N * popPct / 100.0));
        PX = new float[NA]; PY = new float[NA]; PZ = new float[NA];
        HX = new float[NA]; HY = new float[NA]; HZ = new float[NA];
        rng = new uint[NA]; order = new int[NA];
        for (int i = 0; i < NA; i++)
        {
            int c;
            do { c = master.Next(N); } while (Occ[c] != 0);
            Occ[c] = i + 1;
            int x = c % NX, y = (c / NX) % NY, z = c / (NX * NY);
            PX[i] = x + 0.5f; PY[i] = y + 0.5f; PZ[i] = z + 0.5f;
            rng[i] = (uint)master.Next(1, int.MaxValue);
            RandomHeading(i);
            order[i] = i;
        }
        StepCount = 0; msTotal = 0; msSteps = 0; termSig = null;
        return null;
    }

    public void SetTerminals(List<Point3d> pts)
    {
        var sb = new StringBuilder();
        foreach (var p in pts) sb.Append(p.ToString()).Append(';');
        string s = sb.ToString();
        if (s == termSig) return;
        termSig = s;
        TerminalsWorld = new List<Point3d>(pts);
        TerminalsGrid = new List<Point3d>();
        TerminalVoxel = new int[pts.Count];
        ClampedTerminals = 0; ClampedMaxDist = 0;
        for (int t = 0; t < pts.Count; t++)
        {
            Vector3d d = pts[t] - O;
            double gx = d * AX / H, gy = d * AY / H, gz = d * AZ / H;
            double cx = Clamp(gx, 0.5, NX - 0.5), cy = Clamp(gy, 0.5, NY - 0.5), cz = Clamp(gz, 0.5, NZ - 0.5);
            if (Math.Abs(cx - gx) > 1e-9 || Math.Abs(cy - gy) > 1e-9 || Math.Abs(cz - gz) > 1e-9)
            {
                ClampedTerminals++;
                double dx = cx - gx, dy = cy - gy, dz = cz - gz;
                ClampedMaxDist = Math.Max(ClampedMaxDist, Math.Sqrt(dx * dx + dy * dy + dz * dz) * H);
            }
            TerminalsGrid.Add(new Point3d(cx, cy, cz));
            TerminalVoxel[t] = Idx((int)cx, (int)cy, (int)cz);
        }
        foodCells.Clear();
        int r = (int)Math.Ceiling(FoodRadius);
        var seen = new HashSet<int>();
        foreach (var g in TerminalsGrid)
            for (int dz = -r; dz <= r; dz++)
                for (int dy = -r; dy <= r; dy++)
                    for (int dx = -r; dx <= r; dx++)
                    {
                        int x = (int)g.X + dx, y = (int)g.Y + dy, z = (int)g.Z + dz;
                        if (!In(x, y, z)) continue;
                        double ex = x + 0.5 - g.X, ey = y + 0.5 - g.Y, ez = z + 0.5 - g.Z;
                        if (ex * ex + ey * ey + ez * ez > FoodRadius * FoodRadius + 0.25) continue;
                        int c = Idx(x, y, z);
                        if (seen.Add(c)) foodCells.Add(c);
                    }
    }

    // managed validity test (Box.IsValid calls into Rhino's native core)
    public static bool BoxOk(Box b)
    {
        return b.X.IsValid && b.Y.IsValid && b.Z.IsValid && b.Plane.Origin.IsValid
            && Math.Abs(b.X.Length) > 1e-12 && Math.Abs(b.Y.Length) > 1e-12 && Math.Abs(b.Z.Length) > 1e-12;
    }

    static double Clamp(double v, double a, double b) { return v < a ? a : (v > b ? b : v); }
    public bool In(int x, int y, int z) { return x >= 0 && y >= 0 && z >= 0 && x < NX && y < NY && z < NZ; }
    public int Idx(int x, int y, int z) { return x + NX * (y + NY * z); }

    static uint NextU(ref uint s) { unchecked { s ^= s << 13; s ^= s >> 17; s ^= s << 5; return s; } }
    static float NextF(ref uint s) { return (NextU(ref s) >> 8) * (1.0f / 16777216f); }

    void RandomHeading(int i)
    {
        // uniform on the sphere
        float z = 2 * NextF(ref rng[i]) - 1, a = (float)(2 * Math.PI) * NextF(ref rng[i]);
        float r = (float)Math.Sqrt(Math.Max(0, 1 - z * z));
        HX[i] = r * (float)Math.Cos(a); HY[i] = r * (float)Math.Sin(a); HZ[i] = z;
    }

    float Sample(float x, float y, float z)
    {
        if (x < 0 || y < 0 || z < 0) return -1f;
        int ix = (int)x, iy = (int)y, iz = (int)z;
        if (ix >= NX || iy >= NY || iz >= NZ) return -1f;
        return Trail[ix + NX * (iy + NY * iz)];
    }

    public void Step()
    {
        var sw = Stopwatch.StartNew();
        float food = (float)FoodWeight;
        foreach (int c in foodCells) Trail[c] += food;

        // sensory stage (parallel; each agent has its own RNG stream, so results don't depend on threading)
        float sa = (float)(SensorAngleDeg * Math.PI / 180), ra = (float)(RotationAngleDeg * Math.PI / 180);
        float csa = (float)Math.Cos(sa), ssa = (float)Math.Sin(sa), cra = (float)Math.Cos(ra), sra = (float)Math.Sin(ra);
        float so = (float)SensorOffset;
        int K = Math.Max(2, Sensors);
        Parallel.For(0, (NA + 2047) / 2048, chunk =>
        {
            int i1 = Math.Min(NA, (chunk + 1) * 2048);
            for (int i = chunk * 2048; i < i1; i++)
            {
                float hx = HX[i], hy = HY[i], hz = HZ[i];
                float px = PX[i], py = PY[i], pz = PZ[i];
                // perpendicular basis u, v
                float ax = Math.Abs(hx) < 0.9f ? 1f : 0f, ay = 1f - ax;
                float ux = hy * 0 - hz * ay, uy = hz * ax - hx * 0, uz = hx * ay - hy * ax;
                float ul = (float)Math.Sqrt(ux * ux + uy * uy + uz * uz); ux /= ul; uy /= ul; uz /= ul;
                float vx = hy * uz - hz * uy, vy = hz * ux - hx * uz, vz = hx * uy - hy * ux;
                float F = Sample(px + so * hx, py + so * hy, pz + so * hz);
                float phase = (float)(2 * Math.PI) * NextF(ref rng[i]);
                float best = float.MinValue, bwx = 0, bwy = 0, bwz = 0;
                for (int k = 0; k < K; k++)
                {
                    float ang = phase + k * (float)(2 * Math.PI) / K;
                    float c = (float)Math.Cos(ang), s = (float)Math.Sin(ang);
                    float wx = c * ux + s * vx, wy = c * uy + s * vy, wz = c * uz + s * vz;
                    float dx = csa * hx + ssa * wx, dy = csa * hy + ssa * wy, dz = csa * hz + ssa * wz;
                    float val = Sample(px + so * dx, py + so * dy, pz + so * dz);
                    if (val > best) { best = val; bwx = wx; bwy = wy; bwz = wz; }
                }
                if (best > F)
                {
                    float nx = cra * hx + sra * bwx, ny = cra * hy + sra * bwy, nz = cra * hz + sra * bwz;
                    float l = (float)Math.Sqrt(nx * nx + ny * ny + nz * nz);
                    HX[i] = nx / l; HY[i] = ny / l; HZ[i] = nz / l;
                }
            }
        });

        // motor stage (sequential, random order, Jones: one agent per voxel)
        for (int k = NA - 1; k > 0; k--) { int j = master.Next(k + 1); int t = order[k]; order[k] = order[j]; order[j] = t; }
        float dep = (float)Deposit;
        for (int k = 0; k < NA; k++)
        {
            int i = order[k];
            float nx = PX[i] + HX[i], ny = PY[i] + HY[i], nz = PZ[i] + HZ[i];
            if (nx < 0 || ny < 0 || nz < 0 || nx >= NX || ny >= NY || nz >= NZ) { RandomHeading(i); continue; }
            int cur = (int)PX[i] + NX * ((int)PY[i] + NY * (int)PZ[i]);
            int ci = (int)nx + NX * ((int)ny + NY * (int)nz);
            if (ci != cur)
            {
                if (Exclusion && Occ[ci] != 0) { RandomHeading(i); continue; }
                Occ[cur] = 0; Occ[ci] = i + 1;
            }
            PX[i] = nx; PY[i] = ny; PZ[i] = nz;
            Trail[ci] += dep;
        }

        Diffuse((float)(1 - Decay));
        StepCount++;
        msTotal += sw.Elapsed.TotalMilliseconds; msSteps++;
        if (msSteps > 200) { msTotal *= 0.5; msSteps /= 2; }
    }

    // 3x3x3 mean filter (separable, normalised at the walls) then decay
    void Diffuse(float keep)
    {
        int nx = NX, ny = NY, nz = NZ;
        bool absorb = AbsorbingWalls;
        float[] a = Trail, b = Tmp;
        Parallel.For(0, ny * nz, line =>
        {
            int o = line * nx;
            for (int x = 0; x < nx; x++)
            {
                float s = a[o + x]; int c = 1;
                if (x > 0) { s += a[o + x - 1]; c++; }
                if (x < nx - 1) { s += a[o + x + 1]; c++; }
                b[o + x] = s / (absorb ? 3f : c);
            }
        });
        Parallel.For(0, nz, z =>
        {
            for (int y = 0; y < ny; y++)
            {
                int o = nx * (y + ny * z);
                for (int x = 0; x < nx; x++)
                {
                    float s = b[o + x]; int c = 1;
                    if (y > 0) { s += b[o + x - nx]; c++; }
                    if (y < ny - 1) { s += b[o + x + nx]; c++; }
                    a[o + x] = s / (absorb ? 3f : c);
                }
            }
        });
        int plane = nx * ny;
        Parallel.For(0, nz, z =>
        {
            int o = plane * z;
            for (int i = 0; i < plane; i++)
            {
                float s = a[o + i]; int c = 1;
                if (z > 0) { s += a[o + i - plane]; c++; }
                if (z < nz - 1) { s += a[o + i + plane]; c++; }
                b[o + i] = s / (absorb ? 3f : c) * keep;
            }
        });
        Trail = b; Tmp = a;
    }

    public Point3d ToWorld(double gx, double gy, double gz) { return O + AX * (gx * H) + AY * (gy * H) + AZ * (gz * H); }
    public Point3d ToWorld(Point3d g) { return ToWorld(g.X, g.Y, g.Z); }

    public Box WorldBox()
    {
        var pl = new Plane(O, AX, AY);
        return new Box(pl, new Interval(0, NX * H), new Interval(0, NY * H), new Interval(0, NZ * H));
    }

    // typical trail strength on the network: median trail under the agents
    public double RidgeLevel()
    {
        var v = new float[NA];
        for (int i = 0; i < NA; i++) v[i] = Trail[(int)PX[i] + NX * ((int)PY[i] + NY * (int)PZ[i])];
        Array.Sort(v);
        return Math.Max(1e-6, v[NA / 2]);
    }

    public PointCloud AgentCloud()
    {
        var pc = new PointCloud();
        int stride = Math.Max(1, NA / 200000);
        var pts = new List<Point3d>(NA / stride + 1);
        for (int i = 0; i < NA; i += stride) pts.Add(ToWorld(PX[i], PY[i], PZ[i]));
        pc.AddRange(pts);
        return pc;
    }

    public PointCloud TrailCloud(double threshold)
    {
        double t = threshold * RidgeLevel();
        double top = 3 * RidgeLevel();
        var pc = new PointCloud();
        int count = 0;
        for (int i = 0; i < N && count < 300000; i++)
        {
            float v = Trail[i];
            if (v < t) continue;
            int x = i % NX, y = (i / NX) % NY, z = i / (NX * NY);
            double f = Math.Min(1, (v - t) / (top - t + 1e-9));
            int g = (int)(80 + 175 * f);
            pc.Add(ToWorld(x + 0.5, y + 0.5, z + 0.5), Color.FromArgb(g, (int)(g * 0.85), 255 - g / 2));
            count++;
        }
        return pc;
    }

    public string Report()
    {
        var sb = new StringBuilder();
        sb.AppendFormat("grid {0}x{1}x{2} = {3:N0} voxels, cell {4:G4}\n", NX, NY, NZ, N, H);
        sb.AppendFormat("agents {0:N0}, step {1}, {2:F1} ms/step\n", NA, StepCount, msSteps > 0 ? msTotal / msSteps : 0);
        sb.AppendFormat("terminals {0}{1}\n", TerminalsWorld.Count, ClampedTerminals > 0 ? string.Format(" (WARNING: {0} on or outside the Bounds faces, moved up to {1:G3} inside{2})", ClampedTerminals, ClampedMaxDist,
            ClampedMaxDist > 2 * H ? "; they are really OUTSIDE: the output edges stretch out to them, so move the Box or the points" : "; on a face is OK, grow the Box a little to silence this") : "");
        return sb.ToString();
    }
}

// =====================================================================================================
// Extraction: trail field -> threshold -> curve skeleton (topology-preserving thinning) -> graph -> cleanup
// =====================================================================================================
public class ExtractSettings
{
    public const double DefaultThreshold = 0.5;
    public double Threshold = DefaultThreshold;  // x ridge level (median trail under the agents)
    public double MinLoop;                       // model units; loops shorter than this lose their longest edge. 0 = keep all
    public bool Straighten;
    public int RelaxIterations;
    public int SmoothIterations = 12;
    public double LeafLength;                    // model units; > 0 = every terminal is the end of its own arm at least this long
    public string Signature() { return string.Join("|", Threshold.ToString("R"), MinLoop.ToString("R"), Straighten, RelaxIterations, SmoothIterations, LeafLength.ToString("R")); }
}

public class GNode { public Point3d P; public int Term = -1; public bool Alive = true; public Point3d Home; public double Leash = -1; public int StubOf = -1; public double StubLen; }
public class GEdge
{
    public int A, B; public List<Point3d> Pts; public bool Alive = true; public double Strength; public bool Bridge;
    public double Length() { double s = 0; for (int i = 1; i < Pts.Count; i++) s += Pts[i].DistanceTo(Pts[i - 1]); return s; }
}

public class NetGraph
{
    public List<GNode> Nodes = new List<GNode>();
    public List<GEdge> Edges = new List<GEdge>();
    public string Report = "";

    public List<int>[] Incidence()
    {
        var inc = new List<int>[Nodes.Count];
        for (int i = 0; i < inc.Length; i++) inc[i] = new List<int>();
        for (int e = 0; e < Edges.Count; e++)
        {
            var E = Edges[e]; if (!E.Alive) continue;
            inc[E.A].Add(e); inc[E.B].Add(e);
        }
        return inc;
    }

    public GEdge AddEdge(int a, int b, List<Point3d> pts, double strength)
    {
        var E = new GEdge { A = a, B = b, Pts = pts, Strength = strength };
        Edges.Add(E);
        return E;
    }

    public void ToWorld(PhysarumEngine e, out List<Polyline> edges, out List<Point3d> nodes, out List<int> degree,
                        out List<int> term, out List<int> ea, out List<int> eb)
    {
        var map = new int[Nodes.Count];
        nodes = new List<Point3d>(); degree = new List<int>(); term = new List<int>();
        var inc = Incidence();
        for (int i = 0; i < Nodes.Count; i++)
        {
            map[i] = -1;
            if (!Nodes[i].Alive) continue;
            map[i] = nodes.Count;
            nodes.Add(Nodes[i].Term >= 0 ? e.TerminalsWorld[Nodes[i].Term] : e.ToWorld(Nodes[i].P));
            degree.Add(inc[i].Count);
            term.Add(Nodes[i].Term);
        }
        edges = new List<Polyline>(); ea = new List<int>(); eb = new List<int>();
        foreach (var E in Edges)
        {
            if (!E.Alive) continue;
            var pl = new Polyline(E.Pts.Count);
            for (int k = 0; k < E.Pts.Count; k++) pl.Add(e.ToWorld(E.Pts[k]));
            pl[0] = nodes[map[E.A]]; pl[pl.Count - 1] = nodes[map[E.B]];
            edges.Add(pl); ea.Add(map[E.A]); eb.Add(map[E.B]);
        }
    }
}

public static class NetworkExtractor
{
    // ---- 3x3x3 neighbourhood tables ----
    static readonly int[] OX = new int[27], OY = new int[27], OZ = new int[27];
    static readonly int[][] Adj26 = new int[27][];
    static readonly int[][] Adj6in18 = new int[27][];
    static readonly bool[] InN18 = new bool[27];
    static readonly int[] Face6 = { 4, 22, 10, 16, 12, 14 }; // -z,+z,-y,+y,-x,+x

    static NetworkExtractor()
    {
        for (int i = 0; i < 27; i++) { OX[i] = i % 3 - 1; OY[i] = (i / 3) % 3 - 1; OZ[i] = i / 9 - 1; }
        for (int i = 0; i < 27; i++)
        {
            int m = Math.Abs(OX[i]) + Math.Abs(OY[i]) + Math.Abs(OZ[i]);
            InN18[i] = i != 13 && m <= 2;
        }
        for (int i = 0; i < 27; i++)
        {
            var a = new List<int>(); var b = new List<int>();
            for (int j = 0; j < 27; j++)
            {
                if (j == i || j == 13 || i == 13) continue;
                int dx = Math.Abs(OX[i] - OX[j]), dy = Math.Abs(OY[i] - OY[j]), dz = Math.Abs(OZ[i] - OZ[j]);
                if (Math.Max(dx, Math.Max(dy, dz)) <= 1) a.Add(j);
                if (InN18[i] && InN18[j] && dx + dy + dz == 1) b.Add(j);
            }
            Adj26[i] = a.ToArray(); Adj6in18[i] = b.ToArray();
        }
    }

    static readonly int[] lbl = new int[27];
    static readonly int[] stk = new int[27];

    // Simple point (Bertrand & Malandain): exactly one 26-component of object in N26*, and exactly one
    // 6-component of background in N18 that is 6-adjacent to the centre.
    static bool IsSimple(bool[] nb)
    {
        Array.Clear(lbl, 0, 27);
        int comps = 0;
        for (int i = 0; i < 27; i++)
        {
            if (i == 13 || !nb[i] || lbl[i] != 0) continue;
            if (++comps > 1) return false;
            int sp = 0; stk[sp++] = i; lbl[i] = comps;
            while (sp > 0) { int c = stk[--sp]; foreach (int j in Adj26[c]) if (nb[j] && lbl[j] == 0) { lbl[j] = comps; stk[sp++] = j; } }
        }
        if (comps != 1) return false;
        Array.Clear(lbl, 0, 27);
        comps = 0;
        foreach (int f in Face6)
        {
            if (nb[f] || lbl[f] != 0) continue;
            if (++comps > 1) return false;
            int sp = 0; stk[sp++] = f; lbl[f] = comps;
            while (sp > 0) { int c = stk[--sp]; foreach (int j in Adj6in18[c]) if (!nb[j] && lbl[j] == 0) { lbl[j] = comps; stk[sp++] = j; } }
        }
        return comps == 1;
    }

    static int Gather(PhysarumEngine e, bool[] fg, int v, bool[] nb)
    {
        int x = v % e.NX, y = (v / e.NX) % e.NY, z = v / (e.NX * e.NY), cnt = 0;
        for (int i = 0; i < 27; i++)
        {
            int xx = x + OX[i], yy = y + OY[i], zz = z + OZ[i];
            bool f = e.In(xx, yy, zz) && fg[e.Idx(xx, yy, zz)];
            nb[i] = f;
            if (f && i != 13) cnt++;
        }
        return cnt;
    }

    public static NetGraph Extract(PhysarumEngine e, ExtractSettings s)
    {
        int N = e.N, NX = e.NX, NY = e.NY, NZ = e.NZ;
        var rep = new StringBuilder();
        double ridge = e.RidgeLevel();
        float thr = (float)(s.Threshold * ridge);

        // 1. threshold + forced terminal voxels
        var fg = new bool[N];
        var anchor = new bool[N];
        for (int i = 0; i < N; i++) fg[i] = e.Trail[i] >= thr;
        var anchorTerm = new Dictionary<int, int>();
        for (int t = 0; t < e.TerminalVoxel.Length; t++)
        {
            int v = e.TerminalVoxel[t];
            fg[v] = true; anchor[v] = true;
            if (!anchorTerm.ContainsKey(v)) anchorTerm[v] = t;
        }

        // 2. keep only 26-components that contain a terminal
        var comp = new int[N];
        var queue = new Queue<int>();
        int ncomp = 0;
        var keep = new List<bool> { false };
        for (int i = 0; i < N; i++)
        {
            if (!fg[i] || comp[i] != 0) continue;
            ncomp++; bool hasT = false;
            comp[i] = ncomp; queue.Enqueue(i);
            while (queue.Count > 0)
            {
                int c = queue.Dequeue(); if (anchor[c]) hasT = true;
                int x = c % NX, y = (c / NX) % NY, z = c / (NX * NY);
                for (int k = 0; k < 27; k++)
                {
                    int xx = x + OX[k], yy = y + OY[k], zz = z + OZ[k];
                    if (!e.In(xx, yy, zz)) continue;
                    int j = e.Idx(xx, yy, zz);
                    if (fg[j] && comp[j] == 0) { comp[j] = ncomp; queue.Enqueue(j); }
                }
            }
            keep.Add(hasT);
        }
        int fgCount = 0;
        for (int i = 0; i < N; i++) { if (fg[i] && !keep[comp[i]]) fg[i] = false; if (fg[i]) fgCount++; }

        // 3. fill cavities (background not 6-connected to the grid boundary)
        var outside = new bool[N];
        for (int z = 0; z < NZ; z++)
            for (int y = 0; y < NY; y++)
                for (int x = 0; x < NX; x++)
                {
                    if (x != 0 && y != 0 && z != 0 && x != NX - 1 && y != NY - 1 && z != NZ - 1) continue;
                    int i = e.Idx(x, y, z);
                    if (!fg[i] && !outside[i]) { outside[i] = true; queue.Enqueue(i); }
                }
        while (queue.Count > 0)
        {
            int c = queue.Dequeue();
            int x = c % NX, y = (c / NX) % NY, z = c / (NX * NY);
            foreach (int f in Face6)
            {
                int xx = x + OX[f], yy = y + OY[f], zz = z + OZ[f];
                if (!e.In(xx, yy, zz)) continue;
                int j = e.Idx(xx, yy, zz);
                if (!fg[j] && !outside[j]) { outside[j] = true; queue.Enqueue(j); }
            }
        }
        int filled = 0;
        var list = new List<int>();
        for (int i = 0; i < N; i++) { if (!fg[i] && !outside[i]) { fg[i] = true; filled++; } if (fg[i]) list.Add(i); }
        outside = null;

        // 4. thinning to a curve skeleton (directional sub-iterations, sequential re-check)
        var nb = new bool[27];
        var cand = new List<int>();
        int passes = 0;
        bool changed = true;
        while (changed && passes < 500)
        {
            changed = false; passes++;
            foreach (int f in Face6)
            {
                cand.Clear();
                foreach (int v in list)
                {
                    if (!fg[v] || anchor[v]) continue;
                    int x = v % NX, y = (v / NX) % NY, z = v / (NX * NY);
                    int xx = x + OX[f], yy = y + OY[f], zz = z + OZ[f];
                    if (e.In(xx, yy, zz) && fg[e.Idx(xx, yy, zz)]) continue; // not a border point in this direction
                    if (Gather(e, fg, v, nb) <= 1) continue;               // keep curve ends
                    if (IsSimple(nb)) cand.Add(v);
                }
                foreach (int v in cand)
                {
                    if (Gather(e, fg, v, nb) <= 1) continue;
                    if (IsSimple(nb)) { fg[v] = false; changed = true; }
                }
            }
            list.RemoveAll(v => !fg[v]);
        }

        // 5. skeleton -> graph
        var g = new NetGraph();
        var deg = new Dictionary<int, int>();
        foreach (int v in list) deg[v] = Gather(e, fg, v, nb);
        var nodeOf = new Dictionary<int, int>();
        var isNodeVox = new HashSet<int>();
        foreach (int v in list) if (deg[v] != 2 || anchor[v]) isNodeVox.Add(v);

        Func<int, List<int>> neigh = v =>
        {
            var r = new List<int>(8);
            int x = v % NX, y = (v / NX) % NY, z = v / (NX * NY);
            for (int k = 0; k < 27; k++)
            {
                if (k == 13) continue;
                int xx = x + OX[k], yy = y + OY[k], zz = z + OZ[k];
                if (!e.In(xx, yy, zz)) continue;
                int j = e.Idx(xx, yy, zz);
                if (fg[j]) r.Add(j);
            }
            return r;
        };
        Func<int, Point3d> center = v => new Point3d(v % NX + 0.5, (v / NX) % NY + 0.5, v / (NX * NY) + 0.5);

        Action<int> makeCluster = seed =>
        {
            int id = g.Nodes.Count;
            var members = new List<int>();
            var st = new Stack<int>(); st.Push(seed); nodeOf[seed] = id;
            while (st.Count > 0)
            {
                int c = st.Pop(); members.Add(c);
                foreach (int j in neigh(c)) if (isNodeVox.Contains(j) && !nodeOf.ContainsKey(j)) { nodeOf[j] = id; st.Push(j); }
            }
            var n = new GNode();
            double sx = 0, sy = 0, sz = 0;
            foreach (int m in members) { var p = center(m); sx += p.X; sy += p.Y; sz += p.Z; }
            n.P = new Point3d(sx / members.Count, sy / members.Count, sz / members.Count);
            foreach (int m in members)
            {
                int t;
                if (anchor[m] && anchorTerm.TryGetValue(m, out t)) { n.Term = t; n.P = e.TerminalsGrid[t]; break; }
            }
            g.Nodes.Add(n);
        };
        foreach (int v in list) if (isNodeVox.Contains(v) && !nodeOf.ContainsKey(v)) makeCluster(v);

        var visited = new HashSet<int>();
        var directPairs = new HashSet<long>();
        Action<int> traceFrom = nv =>
        {
            int na = nodeOf[nv];
            foreach (int w in neigh(nv))
            {
                int nw;
                if (nodeOf.TryGetValue(w, out nw))
                {
                    if (nw == na) continue;
                    long key = (long)Math.Min(na, nw) * 1000000L + Math.Max(na, nw);
                    if (directPairs.Add(key))
                        g.AddEdge(na, nw, new List<Point3d> { g.Nodes[na].P, g.Nodes[nw].P }, Math.Min(e.Trail[nv], e.Trail[w]));
                    continue;
                }
                if (visited.Contains(w)) continue;
                var pts = new List<Point3d> { g.Nodes[na].P };
                double str = 0; int ns = 0;
                int prev = nv, cur = w, end = -1;
                while (true)
                {
                    visited.Add(cur); pts.Add(center(cur)); str += e.Trail[cur]; ns++;
                    int next = -1;
                    foreach (int j in neigh(cur)) if (j != prev) { next = j; break; } // cur has exactly 2 skeleton neighbours
                    if (next < 0) break;
                    if (nodeOf.ContainsKey(next)) { end = nodeOf[next]; break; }
                    if (visited.Contains(next)) break;
                    prev = cur; cur = next;
                }
                if (end < 0) continue;
                pts.Add(g.Nodes[end].P);
                g.AddEdge(na, end, pts, ns > 0 ? str / ns : 0);
            }
        };
        foreach (int v in list) if (nodeOf.ContainsKey(v)) traceFrom(v);
        // node-free closed loops: promote one voxel to a node and trace it
        foreach (int v in list)
        {
            if (nodeOf.ContainsKey(v) || visited.Contains(v)) continue;
            isNodeVox.Add(v); makeCluster(v); traceFrom(v);
        }
        int rawNodes = g.Nodes.Count, rawEdges = g.Edges.Count;

        // 6. cleanup
        double mergeLen = 1.5;
        Cleanup(g, mergeLen);
        int smallLoops = 0;
        if (s.MinLoop > 0) { smallLoops = RemoveSmallLoops(g, s.MinLoop / e.H); Cleanup(g, mergeLen); }
        int bridges = Bridge(g, e);
        Cleanup(g, mergeLen);

        // 7. geometry: smooth / straighten, then relax junctions
        foreach (var E in g.Edges)
        {
            if (!E.Alive) continue;
            if (s.Straighten) E.Pts = new List<Point3d> { g.Nodes[E.A].P, g.Nodes[E.B].P };
            else { Smooth(E.Pts, s.SmoothIterations); E.Pts = Simplify(E.Pts, 0.35); }
        }
        int inserted = 0, leafSplits = 0;
        double leaf = s.LeafLength > 0 ? Math.Max(1.5, s.LeafLength / e.H) : 0;
        if (leaf > 0) leafSplits = MakeLeaves(g, e, leaf);
        if (s.RelaxIterations > 0)
        {
            SetLeashes(g);
            Relax(g, e, s.RelaxIterations);
            Cleanup(g, 0.75);
            if (s.Straighten) StraightenAll(g);
            if (leaf > 0) leafSplits += MakeLeaves(g, e, leaf);
            // Steiner insertion: where two edges leave a node less than 120 deg apart, split them with a new junction,
            // relax again, and let Cleanup merge it back if it gained nothing. Repeat while it helps.
            for (int round = 0; s.Straighten && round < 12; round++)
            {
                int k = InsertSteiner(g, leaf > 0);
                if (k == 0) break;
                inserted += k;
                Relax(g, e, s.RelaxIterations);
                Cleanup(g, 0.75);
                if (s.Straighten) StraightenAll(g);
                if (leaf > 0) leafSplits += MakeLeaves(g, e, leaf);
            }
        }

        // 8. report
        var inc = g.Incidence();
        int nodes = 0, terms = 0, j3 = 0, j4 = 0, leaves = 0;
        var compId = Components(g, out int ncomps);
        double len = 0;
        foreach (var E in g.Edges) if (E.Alive) len += E.Length();
        int edges = g.Edges.Count(E => E.Alive);
        for (int i = 0; i < g.Nodes.Count; i++)
        {
            if (!g.Nodes[i].Alive) continue;
            nodes++;
            int d = inc[i].Count;
            if (g.Nodes[i].Term >= 0) terms++;
            else if (d == 3) j3++;
            else if (d >= 4) j4++;
            else if (d <= 1) leaves++;
        }
        int loops = edges - nodes + ncomps;
        double mst = TerminalMst(e.TerminalsGrid);
        double angDev = JunctionAngleDev(g, inc);
        rep.AppendFormat("threshold {0:G3} x ridge {1:G3}; {2:N0} voxels kept, {3} cavities filled, {4} thinning passes\n", s.Threshold, ridge, fgCount, filled, passes);
        rep.AppendFormat("skeleton {0} voxels -> raw graph {1} nodes / {2} edges\n", list.Count, rawNodes, rawEdges);
        rep.AppendFormat("network: {0} nodes ({1}/{2} terminals, {3} Y-junctions, {4} 4+-junctions), {5} edges, {6} loops, {7} piece(s)\n",
                         nodes, terms, e.TerminalsGrid.Count, j3, j4, edges, loops, ncomps);
        if (leaf > 0) rep.AppendFormat("terminals as arm ends: {0} split(s) off the network, arms >= {1:G3}\n", leafSplits, leaf * e.H);
        if (inserted > 0) rep.AppendFormat("Steiner insertion: {0} split(s) tried\n", inserted);
        if (smallLoops > 0) rep.AppendFormat("removed {0} loop edges shorter than MinLoop\n", smallLoops);
        if (bridges > 0) rep.AppendFormat("WARNING: {0} straight bridge edge(s) added to reach terminals the trail didn't connect (run longer?)\n", bridges);
        rep.AppendFormat("length {0:G5} = {1:F3} x terminal MST ({2:G5})\n", len * e.H, mst > 0 ? len / mst : 0, mst * e.H);
        if (j3 > 0) rep.AppendFormat("Y-junction angle deviation from 120: mean {0:F1} deg\n", angDev);
        g.Report = rep.ToString();
        return g;
    }

    // ---- graph cleanup: drop self-loops, prune non-terminal leaves, dissolve degree-2 nodes, merge very short edges ----
    static void Cleanup(NetGraph g, double mergeLen)
    {
        for (int pass = 0; pass < 10000; pass++)
        {
            bool changed = false;
            foreach (var E in g.Edges) if (E.Alive && E.A == E.B) { E.Alive = false; changed = true; }
            var inc = g.Incidence();
            var touched = new bool[g.Nodes.Count];
            for (int n = 0; n < g.Nodes.Count; n++)
            {
                var N = g.Nodes[n];
                if (!N.Alive || touched[n]) continue;
                var ie = inc[n].Where(x => g.Edges[x].Alive).ToList();
                if (N.Term >= 0) continue;
                if (ie.Count == 0) { N.Alive = false; changed = true; continue; }
                if (ie.Count == 1)
                {
                    var E = g.Edges[ie[0]];
                    E.Alive = false; N.Alive = false; touched[E.A] = touched[E.B] = true; changed = true; continue;
                }
                if (ie.Count == 2)
                {
                    var e1 = g.Edges[ie[0]]; var e2 = g.Edges[ie[1]];
                    int a = e1.A == n ? e1.B : e1.A, b = e2.A == n ? e2.B : e2.A;
                    if (touched[a] || touched[b]) continue;
                    var p1 = new List<Point3d>(e1.Pts); if (e1.A == n) p1.Reverse();   // ... -> n
                    var p2 = new List<Point3d>(e2.Pts); if (e2.B == n) p2.Reverse();   // n -> ...
                    double l1 = e1.Length(), l2 = e2.Length();
                    e1.Alive = false; e2.Alive = false; N.Alive = false; changed = true;
                    touched[a] = touched[b] = touched[n] = true;
                    if (a == b) continue; // lollipop: a loop hanging off one node
                    var pts = new List<Point3d>(p1); pts.AddRange(p2.Skip(1));
                    g.AddEdge(a, b, pts, (e1.Strength * l1 + e2.Strength * l2) / Math.Max(1e-9, l1 + l2)).Bridge = e1.Bridge || e2.Bridge;
                }
            }
            if (!changed)
            {
                // merge one batch of short edges
                inc = g.Incidence();
                touched = new bool[g.Nodes.Count];
                foreach (var E in g.Edges.ToList())
                {
                    if (!E.Alive || E.A == E.B || touched[E.A] || touched[E.B]) continue;
                    if (E.Length() >= mergeLen) continue;
                    var A = g.Nodes[E.A]; var B = g.Nodes[E.B];
                    if (A.Term >= 0 && B.Term >= 0) continue;
                    int keepN = A.Term >= 0 ? E.A : (B.Term >= 0 ? E.B : E.A), dropN = keepN == E.A ? E.B : E.A;
                    var K = g.Nodes[keepN];
                    if (K.Term < 0) K.P = (A.P + B.P) * 0.5;
                    E.Alive = false;
                    foreach (int x in inc[dropN])
                    {
                        var F = g.Edges[x]; if (!F.Alive) continue;
                        if (F.A == dropN) F.A = keepN;
                        if (F.B == dropN) F.B = keepN;
                    }
                    foreach (int x in inc[dropN].Concat(inc[keepN]))
                    {
                        var F = g.Edges[x]; if (!F.Alive) continue;
                        if (F.A == keepN) F.Pts[0] = K.P;
                        if (F.B == keepN) F.Pts[F.Pts.Count - 1] = K.P;
                    }
                    g.Nodes[dropN].Alive = false;
                    touched[keepN] = touched[dropN] = true;
                    changed = true;
                }
            }
            if (!changed) return;
        }
    }

    static double ShortestPath(NetGraph g, List<int>[] inc, int src, int dst, int skipEdge, double limit)
    {
        var dist = new Dictionary<int, double> { { src, 0 } };
        var heap = new SortedSet<KeyValuePair<double, int>>(Comparer<KeyValuePair<double, int>>.Create((x, y) =>
            x.Key != y.Key ? x.Key.CompareTo(y.Key) : x.Value.CompareTo(y.Value)));
        heap.Add(new KeyValuePair<double, int>(0, src));
        while (heap.Count > 0)
        {
            var top = heap.Min; heap.Remove(top);
            if (top.Value == dst) return top.Key;
            if (top.Key > limit) return double.MaxValue;
            foreach (int ei in inc[top.Value])
            {
                if (ei == skipEdge) continue;
                var E = g.Edges[ei]; if (!E.Alive) continue;
                int o = E.A == top.Value ? E.B : E.A;
                double nd = top.Key + E.Length();
                double old;
                if (dist.TryGetValue(o, out old))
                {
                    if (nd >= old) continue;
                    heap.Remove(new KeyValuePair<double, int>(old, o));
                }
                dist[o] = nd; heap.Add(new KeyValuePair<double, int>(nd, o));
            }
        }
        return double.MaxValue;
    }

    static int RemoveSmallLoops(NetGraph g, double minLoop)
    {
        int removed = 0;
        var order = Enumerable.Range(0, g.Edges.Count).Where(i => g.Edges[i].Alive).OrderByDescending(i => g.Edges[i].Length()).ToList();
        var inc = g.Incidence();
        foreach (int ei in order)
        {
            var E = g.Edges[ei]; if (!E.Alive) continue;
            double l = E.Length();
            if (l >= minLoop) continue;
            double d = ShortestPath(g, inc, E.A, E.B, ei, minLoop - l);
            if (d + l < minLoop) { E.Alive = false; removed++; }
        }
        return removed;
    }

    static int[] Components(NetGraph g, out int count)
    {
        var parent = Enumerable.Range(0, g.Nodes.Count).ToArray();
        Func<int, int> find = null;
        find = x => { while (parent[x] != x) { parent[x] = parent[parent[x]]; x = parent[x]; } return x; };
        foreach (var E in g.Edges) if (E.Alive) parent[find(E.A)] = find(E.B);
        var id = new int[g.Nodes.Count];
        var map = new Dictionary<int, int>();
        for (int i = 0; i < g.Nodes.Count; i++)
        {
            id[i] = -1;
            if (!g.Nodes[i].Alive) continue;
            int r = find(i), c;
            if (!map.TryGetValue(r, out c)) { c = map.Count; map[r] = c; }
            id[i] = c;
        }
        count = map.Count;
        return id;
    }

    // make sure every terminal is in the graph and all pieces are joined (straight bridges, shortest first)
    static int Bridge(NetGraph g, PhysarumEngine e)
    {
        var have = new HashSet<int>(g.Nodes.Where(n => n.Alive && n.Term >= 0).Select(n => n.Term));
        for (int t = 0; t < e.TerminalsGrid.Count; t++)
            if (!have.Contains(t)) g.Nodes.Add(new GNode { P = e.TerminalsGrid[t], Term = t });
        int ncomp;
        var cid = Components(g, out ncomp);
        // drop pieces without terminals
        var hasT = new bool[ncomp];
        for (int i = 0; i < g.Nodes.Count; i++) if (cid[i] >= 0 && g.Nodes[i].Term >= 0) hasT[cid[i]] = true;
        for (int i = 0; i < g.Nodes.Count; i++) if (cid[i] >= 0 && !hasT[cid[i]]) g.Nodes[i].Alive = false;
        foreach (var E in g.Edges) if (E.Alive && (!g.Nodes[E.A].Alive || !g.Nodes[E.B].Alive)) E.Alive = false;
        cid = Components(g, out ncomp);
        int added = 0;
        while (ncomp > 1)
        {
            double best = double.MaxValue; int ba = -1, bb = -1;
            for (int i = 0; i < g.Nodes.Count; i++)
            {
                if (cid[i] != 0) continue;
                for (int j = 0; j < g.Nodes.Count; j++)
                {
                    if (cid[j] <= 0) continue;
                    double d = g.Nodes[i].P.DistanceToSquared(g.Nodes[j].P);
                    if (d < best) { best = d; ba = i; bb = j; }
                }
            }
            g.AddEdge(ba, bb, new List<Point3d> { g.Nodes[ba].P, g.Nodes[bb].P }, 0).Bridge = true;
            added++;
            cid = Components(g, out ncomp);
        }
        return added;
    }

    static void Smooth(List<Point3d> p, int iters)
    {
        if (p.Count < 3) return;
        var q = new Point3d[p.Count];
        for (int it = 0; it < iters; it++)
        {
            for (int i = 1; i < p.Count - 1; i++) q[i] = p[i] * 0.5 + (p[i - 1] + p[i + 1]) * 0.25;
            for (int i = 1; i < p.Count - 1; i++) p[i] = q[i];
        }
    }

    static List<Point3d> Simplify(List<Point3d> p, double tol)
    {
        if (p.Count < 3) return p;
        var keepFlags = new bool[p.Count];
        keepFlags[0] = keepFlags[p.Count - 1] = true;
        var st = new Stack<int[]>(); st.Push(new[] { 0, p.Count - 1 });
        while (st.Count > 0)
        {
            var r = st.Pop(); int a = r[0], b = r[1];
            double dmax = 0; int idx = -1;
            for (int i = a + 1; i < b; i++)
            {
                double d = SegDist(p[i], p[a], p[b]);
                if (d > dmax) { dmax = d; idx = i; }
            }
            if (idx >= 0 && dmax > tol) { keepFlags[idx] = true; st.Push(new[] { a, idx }); st.Push(new[] { idx, b }); }
        }
        var res = new List<Point3d>();
        for (int i = 0; i < p.Count; i++) if (keepFlags[i]) res.Add(p[i]);
        return res;
    }

    static double SegDist(Point3d q, Point3d a, Point3d b)
    {
        Vector3d ab = b - a; double l2 = ab * ab;
        if (l2 < 1e-24) return q.DistanceTo(a);
        double t = Math.Max(0, Math.Min(1, ((q - a) * ab) / l2));
        return q.DistanceTo(a + ab * t);
    }

    // Every terminal becomes the end of its own arm: a terminal with 2+ edges gets a new junction s at distance len
    // (along the mean of its edge directions) that takes over its edges, plus the arm s-n. A terminal with one edge
    // keeps it, and its neighbouring junction is pushed out to len. Relax keeps both at >= len (GNode.StubOf).
    static int MakeLeaves(NetGraph g, PhysarumEngine e, double len)
    {
        foreach (var N in g.Nodes) N.StubOf = -1;
        var inc = g.Incidence();
        int split = 0, n0 = g.Nodes.Count;
        for (int n = 0; n < n0; n++)
        {
            var T = g.Nodes[n];
            if (!T.Alive || T.Term < 0 || inc[n].Count == 0) continue;
            if (inc[n].Count == 1)
            {
                var E = g.Edges[inc[n][0]]; int m = E.A == n ? E.B : E.A;
                var M = g.Nodes[m];
                if (M.Term >= 0 || m == n) continue;
                M.StubOf = n; M.StubLen = len;
                var v = M.P - T.P; double l = v.Length;
                if (l < len && l > 1e-9) MoveNode(g, inc, m, ClampGrid(e, T.P + v * (len / l)));
                continue;
            }
            // direction: mean of the unit directions along each edge's first segment
            var dir = Vector3d.Zero; var first = Vector3d.Zero;
            foreach (int ei in inc[n])
            {
                var E = g.Edges[ei];
                var q = E.A == n ? E.Pts[1] : E.Pts[E.Pts.Count - 2];
                var d = q - T.P; double dl = d.Length; if (dl < 1e-9) continue;
                d /= dl; dir += d; if (first.Length == 0) first = d;
            }
            if (dir.Length < 0.3)
            {
                // straight pass-through: branch off sideways, preferring the horizontal
                dir = Vector3d.CrossProduct(first, Vector3d.ZAxis);
                if (dir.Length < 1e-6) dir = Vector3d.CrossProduct(first, Vector3d.XAxis);
            }
            dir /= dir.Length;
            var sp = ClampGrid(e, T.P + dir * len);
            int si = g.Nodes.Count;
            g.Nodes.Add(new GNode { P = sp, Home = sp, Leash = -1, StubOf = n, StubLen = len });
            foreach (int ei in inc[n].ToList())
            {
                var E = g.Edges[ei];
                if (E.A == n) { E.A = si; MorphEnd(E, true, sp); } else { E.B = si; MorphEnd(E, false, sp); }
            }
            g.AddEdge(si, n, new List<Point3d> { sp, T.P }, 0);
            split++;
        }
        return split;
    }

    static Point3d ClampGrid(PhysarumEngine e, Point3d p)
    {
        return new Point3d(Math.Min(e.NX - 0.5, Math.Max(0.5, p.X)), Math.Min(e.NY - 0.5, Math.Max(0.5, p.Y)), Math.Min(e.NZ - 0.5, Math.Max(0.5, p.Z)));
    }

    // move one end of a polyline edge to p, fading the displacement out along its length
    static void MorphEnd(GEdge E, bool atA, Point3d p)
    {
        var pts = E.Pts; int k = atA ? 0 : pts.Count - 1;
        var d = p - pts[k];
        double total = Math.Max(1e-12, E.Length()), run = 0;
        var moved = new List<Point3d>(pts.Count);
        for (int i = 0; i < pts.Count; i++)
        {
            if (i > 0) run += pts[i].DistanceTo(pts[i - 1]);
            double t = run / total;
            moved.Add(pts[i] + d * (atA ? 1 - t : t));
        }
        moved[k] = p;
        E.Pts = moved;
    }

    static void MoveNode(NetGraph g, List<int>[] inc, int n, Point3d p)
    {
        foreach (int ei in inc[n])
        {
            var E = g.Edges[ei]; if (!E.Alive) continue;
            if (E.A == n) MorphEnd(E, true, p);
            if (E.B == n) MorphEnd(E, false, p);
        }
        g.Nodes[n].P = p;
    }

    // Nodes touching a loop edge (an edge that is not a graph bridge) get a leash: 0.3 x their shortest edge.
    // Tree parts relax freely (exact Steiner behaviour); loops keep their size and only their junction angles relax.
    static void SetLeashes(NetGraph g)
    {
        var inc = g.Incidence();
        var onLoop = LoopEdges(g, inc);
        for (int n = 0; n < g.Nodes.Count; n++)
        {
            var N = g.Nodes[n]; N.Home = N.P; N.Leash = -1;
            if (!N.Alive) continue;
            double shortest = double.MaxValue; bool loop = false;
            foreach (int ei in inc[n]) { if (onLoop[ei]) loop = true; shortest = Math.Min(shortest, g.Edges[ei].Length()); }
            if (loop) N.Leash = 0.3 * shortest;
        }
    }

    // edges lying on a cycle = alive edges that are not bridges (Tarjan, iterative; parallel edges handled by edge id)
    static bool[] LoopEdges(NetGraph g, List<int>[] inc)
    {
        int n = g.Nodes.Count;
        var disc = new int[n]; var low = new int[n];
        var isBridge = new bool[g.Edges.Count];
        int time = 0;
        for (int root = 0; root < n; root++)
        {
            if (!g.Nodes[root].Alive || disc[root] != 0) continue;
            var stack = new Stack<int[]>(); // node, parent edge, next incidence index
            disc[root] = low[root] = ++time;
            stack.Push(new[] { root, -1, 0 });
            while (stack.Count > 0)
            {
                var f = stack.Peek(); int u = f[0];
                if (f[2] < inc[u].Count)
                {
                    int ei = inc[u][f[2]++];
                    if (ei == f[1]) continue;
                    var E = g.Edges[ei]; int v = E.A == u ? E.B : E.A;
                    if (disc[v] == 0) { disc[v] = low[v] = ++time; stack.Push(new[] { v, ei, 0 }); }
                    else low[u] = Math.Min(low[u], disc[v]);
                }
                else
                {
                    stack.Pop();
                    if (stack.Count > 0)
                    {
                        int p = stack.Peek()[0];
                        low[p] = Math.Min(low[p], low[u]);
                        if (low[u] > disc[p]) isBridge[f[1]] = true;
                    }
                }
            }
        }
        var res = new bool[g.Edges.Count];
        for (int i = 0; i < g.Edges.Count; i++) res[i] = g.Edges[i].Alive && g.Edges[i].A != g.Edges[i].B && !isBridge[i];
        return res;
    }

    // Weiszfeld: each free node moves to the geometric median of its neighbours (minimises summed edge length;
    // a degree-3 node settles at 120 deg). Edge polylines are morphed with their end nodes.
    static void Relax(NetGraph g, PhysarumEngine e, int iters)
    {
        for (int it = 0; it < iters; it++)
        {
            var inc = g.Incidence();
            var old = g.Nodes.Select(n => n.P).ToArray();
            for (int n = 0; n < g.Nodes.Count; n++)
            {
                var N = g.Nodes[n];
                if (!N.Alive || N.Term >= 0 || inc[n].Count < 2) continue;
                double wx = 0, wy = 0, wz = 0, ws = 0;
                foreach (int ei in inc[n])
                {
                    var E = g.Edges[ei]; int o = E.A == n ? E.B : E.A; if (o == n) continue;
                    var q = old[o];
                    double d = Math.Max(1e-6, q.DistanceTo(old[n]));
                    wx += q.X / d; wy += q.Y / d; wz += q.Z / d; ws += 1 / d;
                }
                if (ws <= 0) continue;
                var target = new Point3d(wx / ws, wy / ws, wz / ws);
                if (N.Leash >= 0)
                {
                    // nodes on loops stay within their leash of where the simulation put them, so loops don't collapse
                    var off = target - N.Home; double l = off.Length;
                    if (l > N.Leash) target = N.Home + off * (N.Leash / l);
                }
                if (N.StubOf >= 0)
                {
                    // the junction an arm hangs from keeps at least StubLen from its terminal
                    var c = g.Nodes[N.StubOf].P; var v = target - c; double l = v.Length;
                    if (l < N.StubLen) target = l > 1e-9 ? c + v * (N.StubLen / l) : old[n];
                }
                N.P = new Point3d(Math.Min(e.NX - 0.5, Math.Max(0.5, target.X)),
                                  Math.Min(e.NY - 0.5, Math.Max(0.5, target.Y)),
                                  Math.Min(e.NZ - 0.5, Math.Max(0.5, target.Z)));
            }
            foreach (var E in g.Edges)
            {
                if (!E.Alive) continue;
                Vector3d dA = g.Nodes[E.A].P - old[E.A], dB = g.Nodes[E.B].P - old[E.B];
                if (dA.Length < 1e-12 && dB.Length < 1e-12) continue;
                double total = Math.Max(1e-12, E.Length()), run = 0;
                var pts = E.Pts;
                var moved = new List<Point3d>(pts.Count);
                for (int i = 0; i < pts.Count; i++)
                {
                    if (i > 0) run += pts[i].DistanceTo(pts[i - 1]);
                    double t = run / total;
                    moved.Add(pts[i] + dA * (1 - t) + dB * t);
                }
                moved[0] = g.Nodes[E.A].P; moved[moved.Count - 1] = g.Nodes[E.B].P;
                E.Pts = moved;
            }
        }
    }

    // For each node, the pair of incident edges with the smallest angle (towards their far nodes) under 118 deg
    // gets a new junction s: a-n and b-n become a-s, b-s and s-n. Relax then moves s to the Fermat point.
    static void StraightenAll(NetGraph g)
    {
        foreach (var E in g.Edges) if (E.Alive && E.Pts.Count != 2) E.Pts = new List<Point3d> { g.Nodes[E.A].P, g.Nodes[E.B].P };
    }

    static int InsertSteiner(NetGraph g, bool keepArms)
    {
        var inc = g.Incidence();
        var touched = new bool[g.Nodes.Count];
        int count = 0, n0 = g.Nodes.Count;
        for (int n = 0; n < n0; n++)
        {
            var N = g.Nodes[n];
            if (!N.Alive || touched[n] || inc[n].Count < 2) continue;
            double bestAng = 118; int be1 = -1, be2 = -1;
            for (int i = 0; i < inc[n].Count; i++)
                for (int j = i + 1; j < inc[n].Count; j++)
                {
                    var E1 = g.Edges[inc[n][i]]; var E2 = g.Edges[inc[n][j]];
                    int a = E1.A == n ? E1.B : E1.A, b = E2.A == n ? E2.B : E2.A;
                    if (a == n || b == n || touched[a] || touched[b]) continue;
                    if (keepArms && (g.Nodes[a].Term >= 0 || g.Nodes[b].Term >= 0 || N.Term >= 0)) continue; // arms stay single
                    Vector3d da = g.Nodes[a].P - N.P, db = g.Nodes[b].P - N.P;
                    double la = da.Length, lb = db.Length;
                    if (la < 1e-9 || lb < 1e-9) continue;
                    double ang = Math.Acos(Math.Max(-1, Math.Min(1, (da * db) / (la * lb)))) * 180 / Math.PI;
                    if (ang < bestAng) { bestAng = ang; be1 = inc[n][i]; be2 = inc[n][j]; }
                }
            if (be1 < 0) continue;
            var F1 = g.Edges[be1]; var F2 = g.Edges[be2];
            int fa = F1.A == n ? F1.B : F1.A, fb = F2.A == n ? F2.B : F2.A;
            Vector3d ua = g.Nodes[fa].P - N.P, ub = g.Nodes[fb].P - N.P;
            double r = 0.25 * Math.Min(ua.Length, ub.Length);
            var sp = N.P + (ua / ua.Length + ub / ub.Length) * r;
            int si = g.Nodes.Count;
            g.Nodes.Add(new GNode { P = sp, Home = sp, Leash = N.Leash < 0 ? -1 : Math.Min(N.Leash, r) });
            foreach (var F in new[] { F1, F2 })
            {
                if (F.A == n) { F.A = si; F.Pts[0] = sp; } else { F.B = si; F.Pts[F.Pts.Count - 1] = sp; }
            }
            g.AddEdge(si, n, new List<Point3d> { sp, N.P }, Math.Max(F1.Strength, F2.Strength)).Bridge = F1.Bridge && F2.Bridge;
            touched[n] = touched[fa] = touched[fb] = true;
            count++;
        }
        return count;
    }

    static double TerminalMst(List<Point3d> t)
    {
        int n = t.Count; if (n < 2) return 0;
        var inTree = new bool[n]; var best = Enumerable.Repeat(double.MaxValue, n).ToArray();
        best[0] = 0; double sum = 0;
        for (int k = 0; k < n; k++)
        {
            int u = -1;
            for (int i = 0; i < n; i++) if (!inTree[i] && (u < 0 || best[i] < best[u])) u = i;
            inTree[u] = true; sum += best[u];
            for (int i = 0; i < n; i++) if (!inTree[i]) best[i] = Math.Min(best[i], t[u].DistanceTo(t[i]));
        }
        return sum;
    }

    static double JunctionAngleDev(NetGraph g, List<int>[] inc)
    {
        double sum = 0; int cnt = 0;
        for (int n = 0; n < g.Nodes.Count; n++)
        {
            if (!g.Nodes[n].Alive || g.Nodes[n].Term >= 0 || inc[n].Count != 3) continue;
            var dirs = new List<Vector3d>();
            foreach (int ei in inc[n])
            {
                var E = g.Edges[ei];
                var p = E.A == n ? E.Pts[Math.Min(1, E.Pts.Count - 1)] : E.Pts[Math.Max(0, E.Pts.Count - 2)];
                var d = p - g.Nodes[n].P; double dl = d.Length; if (dl < 1e-12) continue; dirs.Add(d / dl);
            }
            if (dirs.Count != 3) continue;
            for (int i = 0; i < 3; i++)
                for (int j = i + 1; j < 3; j++)
                {
                    double a = Math.Acos(Math.Max(-1, Math.Min(1, dirs[i] * dirs[j]))) * 180 / Math.PI;
                    sum += Math.Abs(a - 120); cnt++;
                }
        }
        return cnt > 0 ? sum / cnt : 0;
    }
}
}
