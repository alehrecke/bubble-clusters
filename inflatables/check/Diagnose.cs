using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;

namespace Pneuhaus.Inflatables
{
    static partial class Program
    {
        // how much the inflated sheet really shrank across the tubes, weld to weld, against what the flattening asked for
        static void Shrink(InflateSim s, Vec3[] pos, string tag)
        {
            var p = s.Pattern; var loc = new FlatLocator(s.Rest, s.Tri); var f = p.Flat; var floc = new FlatLocator(f.UV, f.Target.F); var w = new double[3]; var mid = s.Middle(pos);
            Func<V2, Vec3?> at = q => { int t = loc.Find(q, w, .05); if (t < 0) return null; var g = s.Tri[t]; return mid[g[0]] * w[0] + mid[g[1]] * w[1] + mid[g[2]] * w[2]; };
            Func<V2, Vec3?> tg = q => { int t = floc.Find(q, w, .05); if (t < 0) return null; var g = f.Target.F[t]; return f.Target.V[g[0]] * w[0] + f.Target.V[g[1]] * w[1] + f.Target.V[g[2]] * w[2]; };
            var bin = new double[6, 4]; double mx = p.D.V.Max();
            foreach (var c in p.Centerlines) for (int i = 5; i < c.P.Count - 5; i += 5)
                {
                    var a = c.P[i]; int t = floc.Find(a, w, .05); if (t < 0) continue; double half = p.Spacing / 2; var d = f.Across[t]; V2 b = a; // next weld centre across
                    double best = -1e9; for (double r = .7 * p.Spacing; r < 1.3 * p.Spacing; r += .05) { var q = a + d * r; double v = p.W.Sample(q); if (v > best) { best = v; b = q; } } if (best < 0 || p.D.Sample(b) < 0) continue;
                    var A = at(a); var B = at(b); var TA = tg(a); var TB = tg(b); if (A == null || B == null || TA == null || TB == null) continue; int k = Math.Min(5, (int)(p.D.Sample(a) / 4)); bin[k, 0]++; bin[k, 1] += (A.Value - B.Value).Length / (a - b).Length; bin[k, 2] += (TA.Value - TB.Value).Length / (a - b).Length;
                }
            Console.WriteLine("    " + tag + " E " + s.Energy0.ToString("F0") + "; width ratio by distance from rim (got/wanted): " + string.Join("  ", Enumerable.Range(0, 6).Where(k => bin[k, 0] > 0).Select(k => (4 * k) + "in: " + (bin[k, 1] / bin[k, 0]).ToString("F3") + "/" + (bin[k, 2] / bin[k, 0]).ToString("F3"))));
        }
        static void Diagnose(string name, int detail)
        {
            var pat = PatternOf(name);
            foreach (bool flat in new[] { false, true })
            {
                var s = new InflateSim(pat, new InflateSettings { Detail = detail, Pressure = 1, Stiffness = 1e4, StartFlat = flat });
                foreach (int n in new[] { 50, 100, 200, 400, 800, 1600, 3200 }) { s.Step(n - s.Iterations, true); var pos = s.Positions(); var d = s.Compare(pos); Console.WriteLine("  it {0} E {1:F1} mean dev {2:F2} step {3:E1} V {4:F0}", s.Iterations, s.Energy0, d.Average(), s.LastMove, s.Volume(pos)); if (n == 50 || n == 400 || n == 3200) Shrink(s, pos, flat ? "from flat" : "from target"); }
            }
        }
    }
}
