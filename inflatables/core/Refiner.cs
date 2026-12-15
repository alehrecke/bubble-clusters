using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;

// Closes the gap between the shape the flattening aims for and the shape the sheets really take.
// Not the paper's method (which moves every weld by gradient descent through the simulation, 1-2.5 hours a shape): this is
// springback compensation, as in sheet metal. Inflate, measure how far each spot missed, aim that much further, repeat; keep the best round.
namespace Pneuhaus.Inflatables
{
    public class RefineRound { public FlatResult Flat; public double Mean, P95; public Vec3[] Skin; public bool Settled; }

    public static class Refiner
    {
        /// <param name="onRound">called after each round: number, result</param>
        public static List<RefineRound> Run(FlatResult start, PatternSettings ps, InflateSettings ins, FlattenSettings fs, int rounds, double gain, CancellationToken cancel, Action<int, RefineRound> onRound)
        {
            var all = new List<RefineRound>(); var f = start; var goal = start.Goal; int n = goal.V.Count; var nrm = goal.VertexNormals(); var near = new HashSet<int>[n]; for (int i = 0; i < n; i++) near[i] = new HashSet<int>(); foreach (var t in goal.F) for (int k = 0; k < 3; k++) { near[t[k]].Add(t[(k + 1) % 3]); near[t[k]].Add(t[(k + 2) % 3]); }
            var rim = new HashSet<int>(start.Loops.SelectMany(l => l)); fs.Cancel = cancel; ps.Cancel = cancel; var aim = new double[n]; for (int i = 0; i < n; i++) aim[i] = Vec3.Dot(start.Target.V[i] - goal.V[i], nrm[i]);
            for (int r = 0; r <= rounds; r++)
            {
                cancel.ThrowIfCancellationRequested(); var sim = new InflateSim(WeldPattern.FromFlat(f, ps), ins); while (!sim.Converged && sim.Iterations < 2500) { cancel.ThrowIfCancellationRequested(); sim.Step(25); }
                var pos = sim.Positions(); var d = sim.Compare(pos); var o = d.OrderBy(v => v).ToArray(); var round = new RefineRound { Flat = f, Mean = d.Average(), P95 = o[(int)(.95 * (o.Length - 1))], Settled = sim.Converged }; all.Add(round); if (onRound != null) onRound(r, round);
                if (r == rounds) break; if (r > 1 && all[r].Mean > 1.3 * all.Min(a => a.Mean)) break;
                var mid = sim.MiddleAt(pos, f.UV); var miss = new double[n]; for (int i = 0; i < n; i++) miss[i] = Vec3.Dot(goal.V[i] - mid[i], nrm[i]);
                for (int s = 0; s < 6; s++) { var q = new double[n]; for (int i = 0; i < n; i++) q[i] = 0.5 * miss[i] + 0.5 * near[i].Average(j => miss[j]); miss = q; } // tube ripples don't count
                for (int i = 0; i < n; i++) { aim[i] += gain * miss[i]; if (ins.HoldEdge && rim.Contains(i)) aim[i] = 0; }
                f = Flattener.Again(f, Enumerable.Range(0, n).Select(i => goal.V[i] + nrm[i] * aim[i]).ToList(), fs);
            }
            return all;
        }
    }
}
