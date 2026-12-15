using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using Grasshopper.Kernel;
using Grasshopper.Kernel.Types;
using Pneuhaus.Inflatables;

namespace BubbleClusters
{
    // Optional step between Inflatable Flatten and Weld Pattern (inflatables/core/Refiner.cs).
    public class InflatableRefineComponent : GH_Component
    {
        public InflatableRefineComponent()
            : base("Inflatable Refine", "InflRefine",
                   "Optional, between Inflatable Flatten and Weld Pattern: inflates the sheet, measures where it misses the target, aims past it and repeats. " +
                   "Keeps the best round. Works when the edge is held; a free edge can't be fixed this way.",
                   "Pneuhaus", "Inflatables")
        { }
        public override Guid ComponentGuid { get { return new Guid("2f6c8e91-b3d7-4a15-8c40-71e5d9a6b38f"); } }
        public override GH_Exposure Exposure { get { return GH_Exposure.primary; } }
        CancellationTokenSource cts; FlatResult source; string sig; List<RefineRound> rounds; string error; bool busy;

        protected override void RegisterInputParams(GH_InputParamManager p)
        {
            p.AddGenericParameter("Flat", "Flat", "From Inflatable Flatten.", GH_ParamAccess.item); p.AddBooleanParameter("Run", "Run", "Toggle. Off passes Flat straight through.", GH_ParamAccess.item, false);
            p.AddIntegerParameter("Rounds", "Rounds", "Corrections to try, 10-30 seconds each for a medium pattern. Most of the gain comes in the first two.", GH_ParamAccess.item, 3);
            p.AddNumberParameter("Gain", "Gain", "How much of each miss to correct at once. Lower it (0.5) if rounds get worse.", GH_ParamAccess.item, 0.8); p.AddIntegerParameter("Detail", "Detail", "Triangles across one tube in the test inflations.", GH_ParamAccess.item, 4);
            for (int i = 1; i < p.ParamCount; i++) p[i].Optional = true;
        }
        protected override void RegisterOutputParams(GH_OutputParamManager p)
        {
            p.AddGenericParameter("Flat", "Flat", "The corrected sheet. Wire into Weld Pattern.", GH_ParamAccess.item); p.AddNumberParameter("Miss", "Miss", "Average distance from the target after each round.", GH_ParamAccess.list); p.AddTextParameter("Info", "Info", "What each round did.", GH_ParamAccess.item);
        }
        protected override void SolveInstance(IGH_DataAccess DA)
        {
            if (DA.Iteration > 0) { AddRuntimeMessage(GH_RuntimeMessageLevel.Warning, "One sheet at a time: only the first is refined."); return; }
            var f = Infl.Unwrap<FlatResult>(DA, 0); if (f == null) { Cancel(); source = null; if (Params.Input[0].VolatileDataCount > 0) AddRuntimeMessage(GH_RuntimeMessageLevel.Error, "Flat must come from Inflatable Flatten."); return; }
            bool run = false; int n = 3, det = 4; double gain = .8; DA.GetData(1, ref run); DA.GetData(2, ref n); DA.GetData(3, ref gain); DA.GetData(4, ref det); n = Math.Max(1, Math.Min(12, n)); gain = Math.Max(.05, Math.Min(1.5, gain));
            if (!run) { Cancel(); source = null; rounds = null; Message = "off"; DA.SetData(0, new GH_ObjectWrapper(f)); DA.SetData(2, "Run is off: Flat passes through unchanged."); return; }
            string s = n + "|" + gain.ToString("R") + "|" + det; if (f != source || s != sig) Launch(f, s, n, gain, det);
            if (busy) { DA.SetData(2, "Refining..."); return; } Message = null;
            if (error != null) { AddRuntimeMessage(GH_RuntimeMessageLevel.Error, error); DA.SetData(2, error); return; }
            if (rounds == null || rounds.Count == 0) return; double inch = 1 / Infl.Inch, flat = InflateSim.FlatBaseline(f.Goal); var best = rounds.OrderBy(r => r.Mean).First();
            var info = new List<string> { "Inflatables build " + Infl.Build, string.Format("Doing nothing (a flat sheet) would miss by {0:F2} in on average", flat * inch) };
            for (int i = 0; i < rounds.Count; i++) info.Add(string.Format("Round {0}: misses by {1:F2} in ({2:P0} of a flat sheet), 95% within {3:F2} in{4}", i, rounds[i].Mean * inch, rounds[i].Mean / Math.Max(1e-12, flat), rounds[i].P95 * inch, rounds[i] == best ? "  <- used" : ""));
            info.Add("All with the edge held."); DA.SetData(0, new GH_ObjectWrapper(best.Flat)); DA.SetDataList(1, rounds.Select(r => r.Mean)); DA.SetData(2, string.Join("\n", info));
        }
        void Launch(FlatResult f, string s, int n, double gain, int det)
        {
            Cancel(); var src = cts = new CancellationTokenSource(); source = f; sig = s; rounds = null; error = null; busy = true; Message = "inflating...";
            Task.Run(() => Refiner.Run(f, new PatternSettings(), new InflateSettings { Detail = det, Pressure = 1, Stiffness = 1e9, HoldEdge = true }, new FlattenSettings(), n, gain, src.Token, (i, r) => Ui(src, () => { Message = "round " + (i + 1) + " of " + n; OnDisplayExpired(false); })))
                .ContinueWith(t => Ui(src, () => { busy = false; if (t.IsFaulted) { var e = t.Exception.Flatten().InnerExceptions[0]; error = e is UserError ? e.Message : "Refining failed: " + e.Message; } else if (!t.IsCanceled) rounds = t.Result; ExpireSolution(true); }));
        }
        void Ui(CancellationTokenSource src, Action a) { Rhino.RhinoApp.InvokeOnUiThread((Action)(() => { if (cts == src && !src.IsCancellationRequested) a(); })); }
        void Cancel() { if (cts != null) cts.Cancel(); cts = null; busy = false; }
        public override void RemovedFromDocument(GH_Document document) { Cancel(); base.RemovedFromDocument(document); }
    }
}
