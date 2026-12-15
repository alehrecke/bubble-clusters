using System;
using System.Diagnostics;
using System.Linq;
using System.Threading;

namespace Pneuhaus.Inflatables
{
    static partial class Program
    {
        static void Refine(string name, bool hold, double spacing, int rounds, double gain)
        {
            var f = Flattener.Run(Shapes.Get(name), null, new TubeSpec { Spacing = spacing, WeldWidth = spacing / 8 }, new FlattenSettings()); double b = InflateSim.FlatBaseline(f.Goal); var sw = Stopwatch.StartNew();
            Console.WriteLine("  {0}, edge {1}, spacing {2}: a flat sheet would miss by {3:F2} on average", name, hold ? "held" : "free", spacing, b);
            Refiner.Run(f, new PatternSettings(), new InflateSettings { Detail = 4, Pressure = 1, Stiffness = 1e4, HoldEdge = hold }, new FlattenSettings(), rounds, gain, CancellationToken.None, (r, x) => { Console.WriteLine("    round {0}: mean {1:F2} ({2:P0} of flat sheet), 95% {3:F2}, reach {4:P0}  {5:F0} s", r, x.Mean, x.Mean / b, x.P95, x.Flat.ReachableArea, sw.Elapsed.TotalSeconds); Console.Out.Flush(); });
        }
    }
}
