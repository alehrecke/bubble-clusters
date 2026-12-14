using System;
using System.Collections.Generic;
using System.Threading.Tasks;

// Sparse Cholesky for mesh-like symmetric positive definite matrices. Ordering: nested dissection by coordinates.
// Pure C# 7.3, no RhinoCommon.
namespace Pneuhaus.Inflatables
{
    /// <summary>Symmetric matrix being assembled: both triangles are implied by Add(i, j, v) with i != j.</summary>
    public class SymMatrix
    {
        public readonly int N;
        public readonly Dictionary<int, double>[] Off;   // Off[i][j], j < i
        public readonly double[] Diag;
        public SymMatrix(int n)
        {
            N = n; Diag = new double[n]; Off = new Dictionary<int, double>[n];
            for (int i = 0; i < n; i++) Off[i] = new Dictionary<int, double>(8);
        }
        public void Add(int i, int j, double v)
        {
            if (i == j) { Diag[i] += v; return; }
            if (j > i) { int t = i; i = j; j = t; }
            double o; Off[i].TryGetValue(j, out o); Off[i][j] = o + v;
        }
        /// <summary>w * |xi - xj|^2 (as a quadratic form x'Ax).</summary>
        public void AddSpring(int i, int j, double w) { Diag[i] += w; Diag[j] += w; Add(i, j, -w); }
    }

    public class SparseChol
    {
        readonly int n;
        readonly int[] perm;          // perm[new] = old
        readonly int[] Lp, Li; readonly double[] Lx;
        public int NonZeros { get { return Lp[n]; } }

        /// <param name="coord">coord(i, axis): position of unknown i, used only to order the elimination.</param>
        public SparseChol(SymMatrix A, Func<int, int, double> coord, int dims)
        {
            n = A.N;
            perm = Order(A, coord, dims);
            var inv = new int[n];
            for (int k = 0; k < n; k++) inv[perm[k]] = k;
            // permuted upper triangle by column (= rows of the lower triangle)
            var cnt = new int[n + 1];
            for (int i = 0; i < n; i++) foreach (var kv in A.Off[i]) cnt[Math.Max(inv[i], inv[kv.Key]) + 1]++;
            for (int i = 0; i < n; i++) cnt[i + 1] += cnt[i];
            var Ai = new int[cnt[n]]; var Ax = new double[cnt[n]]; var at = (int[])cnt.Clone();
            for (int i = 0; i < n; i++)
                foreach (var kv in A.Off[i])
                {
                    int a = inv[i], b = inv[kv.Key]; int r = Math.Min(a, b), c = Math.Max(a, b);
                    Ai[at[c]] = r; Ax[at[c]++] = kv.Value;
                }
            // elimination tree
            var parent = new int[n]; var anc = new int[n];
            for (int k = 0; k < n; k++)
            {
                parent[k] = -1; anc[k] = -1;
                for (int p = cnt[k]; p < cnt[k + 1]; p++)
                    for (int i = Ai[p]; i != -1 && i < k;) { int nx = anc[i]; anc[i] = k; if (nx == -1) parent[i] = k; i = nx; }
            }
            // column counts by walking the row patterns
            var mark = new int[n]; for (int i = 0; i < n; i++) mark[i] = -1;
            var cc = new int[n + 1];
            for (int k = 0; k < n; k++)
            {
                mark[k] = k; cc[k + 1]++;
                for (int p = cnt[k]; p < cnt[k + 1]; p++)
                    for (int i = Ai[p]; mark[i] != k; i = parent[i]) { mark[i] = k; cc[i + 1]++; }
            }
            for (int i = 0; i < n; i++) cc[i + 1] += cc[i];
            Lp = cc; Li = new int[Lp[n]]; Lx = new double[Lp[n]];
            var next = new int[n]; for (int i = 0; i < n; i++) { next[i] = Lp[i]; mark[i] = -1; }
            var x = new double[n]; var stack = new int[n]; var path = new int[n];
            for (int k = 0; k < n; k++)
            {
                int top = n; mark[k] = k;
                for (int p = cnt[k]; p < cnt[k + 1]; p++)
                {
                    int i = Ai[p], len = 0; x[i] = Ax[p];
                    for (; mark[i] != k; i = parent[i]) { path[len++] = i; mark[i] = k; }
                    while (len > 0) stack[--top] = path[--len];
                }
                double d = A.Diag[perm[k]];
                for (; top < n; top++)
                {
                    int i = stack[top]; double lki = x[i] / Lx[Lp[i]]; x[i] = 0;
                    int e = next[i];
                    for (int p = Lp[i] + 1; p < e; p++) x[Li[p]] -= Lx[p] * lki;
                    d -= lki * lki;
                    Li[e] = k; Lx[e] = lki; next[i] = e + 1;
                }
                if (!(d > 0)) throw new Exception("matrix is not positive definite");
                int q = next[k]++; Li[q] = k; Lx[q] = Math.Sqrt(d);
            }
        }

        public void Solve(double[] b, double[] result)
        {
            var y = new double[n];
            for (int i = 0; i < n; i++) y[i] = b[perm[i]];
            for (int j = 0; j < n; j++)
            {
                double v = y[j] /= Lx[Lp[j]];
                if (v != 0) for (int p = Lp[j] + 1; p < Lp[j + 1]; p++) y[Li[p]] -= Lx[p] * v;
            }
            for (int j = n - 1; j >= 0; j--)
            {
                double v = y[j];
                for (int p = Lp[j] + 1; p < Lp[j + 1]; p++) v -= Lx[p] * y[Li[p]];
                y[j] = v / Lx[Lp[j]];
            }
            for (int i = 0; i < n; i++) result[perm[i]] = y[i];
        }

        static int[] Order(SymMatrix A, Func<int, int, double> coord, int dims)
        {
            int n = A.N;
            var deg = new int[n + 1];
            for (int i = 0; i < n; i++) foreach (var j in A.Off[i].Keys) { deg[i + 1]++; deg[j + 1]++; }
            for (int i = 0; i < n; i++) deg[i + 1] += deg[i];
            var adj = new int[deg[n]]; var at = (int[])deg.Clone();
            for (int i = 0; i < n; i++) foreach (var j in A.Off[i].Keys) { adj[at[i]++] = j; adj[at[j]++] = i; }
            var outp = new int[n]; int pos = n; var side = new int[n]; int stamp = 0;
            var work = new Stack<int[]>();
            var all = new int[n]; for (int i = 0; i < n; i++) all[i] = i;
            work.Push(all);
            // Sets are numbered from the back: a separator is eliminated after both of its halves.
            while (work.Count > 0)
            {
                var s = work.Pop();
                if (s.Length <= 24) { foreach (var v in s) outp[--pos] = v; continue; }
                int ax = 0; double ext = -1;
                for (int d = 0; d < dims; d++)
                {
                    double lo = double.MaxValue, hi = double.MinValue;
                    foreach (var v in s) { double c = coord(v, d); if (c < lo) lo = c; if (c > hi) hi = c; }
                    if (hi - lo > ext) { ext = hi - lo; ax = d; }
                }
                var key = new double[s.Length];
                for (int i = 0; i < s.Length; i++) key[i] = coord(s[i], ax);
                Array.Sort(key, s);
                int h = s.Length / 2; int sa = ++stamp, sb = ++stamp;
                for (int i = 0; i < s.Length; i++) side[s[i]] = i < h ? sa : sb;
                var A1 = new List<int>(h); var sep = new List<int>();
                for (int i = 0; i < h; i++)
                {
                    bool cut = false;
                    for (int p = deg[s[i]]; p < deg[s[i] + 1]; p++) if (side[adj[p]] == sb) { cut = true; break; }
                    (cut ? sep : A1).Add(s[i]);
                }
                var B = new int[s.Length - h]; Array.Copy(s, h, B, 0, B.Length);
                foreach (var v in sep) { outp[--pos] = v; side[v] = 0; }
                if (A1.Count > 0) work.Push(A1.ToArray());
                work.Push(B);
            }
            return outp;
        }
    }

    /// <summary>L-BFGS with a fixed SPD preconditioner applied per coordinate block.</summary>
    public class Lbfgs
    {
        public delegate double Eval(double[] x, double[] g);
        readonly Eval f; readonly Action<double[], double[]> precond;
        readonly int n, m;
        readonly List<double[]> S = new List<double[]>(), Y = new List<double[]>(); readonly List<double> R = new List<double>();
        public double[] X, G; public double E; public double StepNorm; public bool Stalled; public int Iterations;
        /// <summary>No coordinate moves further than this in one iteration.</summary>
        public double MaxMove = double.MaxValue;

        public Lbfgs(double[] x0, Eval eval, Action<double[], double[]> preconditioner, int memory = 8)
        {
            n = x0.Length; m = memory; f = eval; precond = preconditioner;
            X = (double[])x0.Clone(); G = new double[n]; E = f(X, G);
        }
        static double Dot(double[] a, double[] b) { double s = 0; for (int i = 0; i < a.Length; i++) s += a[i] * b[i]; return s; }

        public bool Step()
        {
            var q = (double[])G.Clone(); var al = new double[S.Count];
            for (int k = S.Count - 1; k >= 0; k--) { al[k] = R[k] * Dot(S[k], q); var y = Y[k]; for (int i = 0; i < n; i++) q[i] -= al[k] * y[i]; }
            var d = new double[n]; precond(q, d);
            for (int k = 0; k < S.Count; k++) { double b = al[k] - R[k] * Dot(Y[k], d); var s = S[k]; for (int i = 0; i < n; i++) d[i] += b * s[i]; }
            double gd = -Dot(G, d);
            if (!(gd < 0))
            {
                if (S.Count == 0) { Stalled = true; return false; }
                S.Clear(); Y.Clear(); R.Clear(); return Step();
            }
            double mx = 0; for (int i = 0; i < n; i++) mx = Math.Max(mx, Math.Abs(d[i]));
            double t = mx > MaxMove ? MaxMove / mx : 1;
            var xn = new double[n]; var gn = new double[n]; double en = 0; bool ok = false;
            for (int ls = 0; ls < 30; ls++, t *= 0.5)
            {
                for (int i = 0; i < n; i++) xn[i] = X[i] - t * d[i];
                en = f(xn, gn);
                if (en <= E + 1e-4 * t * gd && !double.IsNaN(en)) { ok = true; break; }
            }
            if (!ok)
            {
                if (S.Count == 0) { Stalled = true; return false; }
                S.Clear(); Y.Clear(); R.Clear(); return Step();
            }
            var sv = new double[n]; var yv = new double[n];
            for (int i = 0; i < n; i++) { sv[i] = xn[i] - X[i]; yv[i] = gn[i] - G[i]; }
            double sy = Dot(sv, yv);
            if (sy > 1e-12 * Math.Sqrt(Dot(sv, sv) * Dot(yv, yv)))
            {
                if (S.Count == m) { S.RemoveAt(0); Y.RemoveAt(0); R.RemoveAt(0); }
                S.Add(sv); Y.Add(yv); R.Add(1 / sy);
            }
            StepNorm = t * mx; X = xn; G = gn; E = en; Iterations++;
            return true;
        }
    }
}
