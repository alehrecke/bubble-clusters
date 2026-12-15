using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;

namespace Pneuhaus.Inflatables
{
    static partial class Program
    {
        // check.exe sweep <out> <shape> : how layout choices change the fit
        static void Sweep(string name, int detail)
        {
            foreach (double sp in new[] { 4.0, 2.5 }) foreach (double ab in new[] { 1.0, 20.0 })
                {
                    var f = Flattener.Run(Shapes.Get(name), null, new TubeSpec { Spacing = sp, WeldWidth = sp / 8 }, new FlattenSettings { AvoidBending = ab }); var p = WeldPattern.FromFlat(f, new PatternSettings()); double diag = f.Target.Diagonal();
                    foreach (bool hold in new[] { false, true }) foreach (bool flat in new[] { false, true })
                        {
                            var sw = Stopwatch.StartNew(); var s = new InflateSim(p, new InflateSettings { Detail = detail, Pressure = 1, Stiffness = 1e4, StartFlat = flat, HoldEdge = hold }); s.Step(4000); var pos = s.Positions(); var d = s.Compare(pos); var o = d.OrderBy(v => v).ToArray();
                            Console.WriteLine("  {0} spacing {1} avoid {2,2} reach {3:P0} | edge {4} from {5}: mean {6:P2} p95 {7:P2} E {8:F1} ({9} nodes, {10} it, {11:F0} s)", name, sp, ab, f.ReachableArea, hold ? "held" : "free", flat ? "flat  " : "target", d.Average() / diag, o[(int)(.95 * o.Length)] / diag, s.Energy0, s.Nodes, s.Iterations, sw.Elapsed.TotalSeconds);
                        }
                }
        }
    }
}
