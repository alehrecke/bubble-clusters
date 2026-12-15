using System;
using System.Collections.Generic;
using System.Drawing;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using Grasshopper.Kernel;
using Rhino.Geometry;
using Pneuhaus.Inflatables;

namespace BubbleClusters
{
    // Step 3 of the two-sheet inflatables tools: what the welded sheets really become under pressure (inflatables/core/InflateSim.cs).
    // The solver runs on its own thread; the component redraws the latest shape a few times a second.
    public class InflateComponent : GH_Component
    {
        public InflateComponent()
            : base("Inflate", "Inflate",
                   "Inflates a weld pattern and shows the shape it settles into, live, with its distance from the target. The sheets wrinkle but don't compress. " +
                   "Trust this over the flattening: tubes want to stay straight, so a free edge often relaxes away from the target.",
                   "Pneuhaus", "Inflatables")
        { }
        public override Guid ComponentGuid { get { return new Guid("e19b6a04-87d2-4c5f-b3a8-2f60d4c71e95"); } }
        public override GH_Exposure Exposure { get { return GH_Exposure.primary; } }

        class Run
        {
            public readonly CancellationTokenSource Stop = new CancellationTokenSource(); public volatile bool Play; public volatile Vec3[] Pos; public InflateSim Sim; public volatile string Error; public volatile bool Done; public volatile int It;
        }
        Run run; WeldPattern pat; string sig; Vec3[] shown; double[] dev; Mesh mesh;

        protected override void RegisterInputParams(GH_InputParamManager p)
        {
            p.AddGenericParameter("Pattern", "Pattern", "From Weld Pattern or Pattern From Curves.", GH_ParamAccess.item);
            p.AddBooleanParameter("Run", "Run", "Toggle: inflate. Off pauses.", GH_ParamAccess.item, false);
            p.AddBooleanParameter("Reset", "Reset", "Button: start over.", GH_ParamAccess.item, false);
            p.AddNumberParameter("Pressure", "Pressure", "psi. A fan gives roughly 0.05-0.2, a pump 1-7. (1 psi = 6.9 kPa = 28 in of water.)", GH_ParamAccess.item, 1);
            p.AddNumberParameter("Stiffness", "Stiffness", "Pull needed to stretch the sheet by 100%, in lbf per inch of width, one sheet. Thin film about 100, coated fabric 500-2000. Matters little unless the sheet is stretchy.", GH_ParamAccess.item, 500);
            p.AddNumberParameter("Weight", "Weight", "Weight of one sheet, oz per square yard. 0 = ignore gravity. With weight, hold the edge or add Anchors, or it just falls.", GH_ParamAccess.item, 0);
            p.AddBooleanParameter("HoldEdge", "HoldEdge", "True: the rim is fixed to the target's rim (a frame, a rope line, staked down). False: free. Most curved targets only work when held. Ignored for drawn patterns.", GH_ParamAccess.item, true);
            p.AddPointParameter("Anchors", "Anchors", "Optional points that stay put; each holds the nearest weld.", GH_ParamAccess.list);
            p.AddBooleanParameter("StartFlat", "StartFlat", "False: start on the target (does it stay?). True: start from the flat sheet (does it get there by itself?).", GH_ParamAccess.item, false);
            p.AddIntegerParameter("Detail", "Detail", "Triangles across one tube. 4 = quick, 6 = normal, 10 = careful.", GH_ParamAccess.item, 5);
            for (int i = 1; i < p.ParamCount; i++) p[i].Optional = true;
        }
        protected override void RegisterOutputParams(GH_OutputParamManager p)
        {
            p.AddMeshParameter("Skin", "Skin", "The inflated sheets. Colour = distance from the target: red = as far off as a plain flat sheet would be on average. No colour without a target.", GH_ParamAccess.item);
            p.AddNumberParameter("Deviation", "Deviation", "Distance of the middle surface from the target, per point.", GH_ParamAccess.list);
            p.AddTextParameter("Info", "Info", "Progress and fit.", GH_ParamAccess.item);
        }

        protected override void SolveInstance(IGH_DataAccess DA)
        {
            if (DA.Iteration > 0) { AddRuntimeMessage(GH_RuntimeMessageLevel.Warning, "One pattern at a time: only the first is inflated."); return; }
            var p = Infl.Unwrap<WeldPattern>(DA, 0); if (p == null) { Stop(); if (Params.Input[0].VolatileDataCount > 0) AddRuntimeMessage(GH_RuntimeMessageLevel.Error, "Pattern must come from Weld Pattern or Pattern From Curves."); return; }
            bool go = false, reset = false, hold = true, flat = false; double pr = 1, st = 500, we = 0; int det = 5; var anchors = new List<Point3d>();
            DA.GetData(1, ref go); DA.GetData(2, ref reset); DA.GetData(3, ref pr); DA.GetData(4, ref st); DA.GetData(5, ref we); DA.GetData(6, ref hold); DA.GetDataList(7, anchors); DA.GetData(8, ref flat); DA.GetData(9, ref det);
            if (p.Flat == null) hold = false;
            string s = string.Join("|", pr, st, we, hold, flat, det, Infl.Hash(anchors.SelectMany(a => new[] { a.X, a.Y, a.Z })));
            if (run == null || reset || p != pat || s != sig)
            {
                Stop(); shown = null; mesh = null; dev = null; pat = p; sig = s; double u = 1 / Infl.Inch; // inches per unit
                if (go && !reset) run = Launch(p, new InflateSettings { Pressure = pr * u * u, Stiffness = st * u, Weight = we / 16 / 1296 * u * u, HoldEdge = hold, StartFlat = flat, Detail = det, Anchors = anchors.Select(Infl.V3).ToList() });
            }
            if (run == null) { Message = null; DA.SetData(2, "Turn Run on to inflate."); return; }
            var r = run; r.Play = go; if (r.Error != null) { Message = null; AddRuntimeMessage(GH_RuntimeMessageLevel.Error, r.Error); DA.SetData(2, r.Error); return; }
            var pos = r.Pos; if (pos != null && pos != shown) { shown = pos; Show(r.Sim, (Vec3[])pos.Clone()); }
            if (go && !r.Done) { var doc = OnPingDocument(); if (doc != null) doc.ScheduleSolution(250, d => { if (run == r) ExpireSolution(false); }); }
            if (mesh == null) { Message = "preparing..."; DA.SetData(2, "Preparing..."); return; }
            Message = r.Done ? "settled" : go ? "inflating " + r.It : "paused"; DA.SetData(0, mesh); if (dev != null) DA.SetDataList(1, dev);
            var info = new List<string> { "Inflatables build " + Infl.Build, (r.Done ? "Settled" : "Not settled yet") + " after " + r.It + " iterations, " + r.Sim.Nodes + " points" }; double inch = 1 / Infl.Inch;
            if (dev != null)
            {
                double flatMiss = InflateSim.FlatBaseline(p.Flat.Goal), mean = dev.Average(); var o = dev.OrderBy(v => v).ToArray(); info.Add(string.Format("Distance from target: average {0:F2} in ({1:P0} of what a plain flat sheet would miss by), 95% within {2:F2} in", mean * inch, mean / Math.Max(1e-12, flatMiss), o[(int)(.95 * (o.Length - 1))] * inch));
                if (r.Done && mean / flatMiss > .4 && flatMiss > .02 * p.Spacing) { string m = "The shape settles away from the target. " + (hold ? "Try Inflatable Refine, then a finer Spacing." : "With a free edge the tubes straighten out: try HoldEdge, or see if Anchors are enough."); info.Add(m); AddRuntimeMessage(GH_RuntimeMessageLevel.Remark, m); }
            }
            if (r.Sim.Softened) info.Add("At this pressure the sheet hardly stretches; it is simulated slightly softer (0.4% strain) to solve faster. The shape is not affected.");
            if (p.AirSpaces > 1) info.Add("All " + p.AirSpaces + " air spaces are inflated here, but they aren't connected to each other.");
            if (we > 0 && r.Sim.Held == 0) AddRuntimeMessage(GH_RuntimeMessageLevel.Warning, "With Weight on and nothing held, the shape just falls. Use HoldEdge or Anchors.");
            DA.SetData(2, string.Join("\n", info));
        }

        static Run Launch(WeldPattern p, InflateSettings set)
        {
            var r = new Run { Play = true };
            Task.Factory.StartNew(() =>
            {
                try
                {
                    var s = new InflateSim(p, set); r.Sim = s; r.Pos = s.Positions();
                    while (!r.Stop.IsCancellationRequested)
                    {
                        if (!r.Play) { Thread.Sleep(50); continue; }
                        s.Step(5); r.It = s.Iterations; r.Pos = s.Positions(); if (s.Converged || s.Iterations > 6000) { r.Done = true; return; }
                    }
                }
                catch (Exception e) { r.Error = e is UserError ? e.Message : "The simulation failed: " + e.Message; }
            }, TaskCreationOptions.LongRunning);
            return r;
        }

        void Show(InflateSim s, Vec3[] pos)
        {
            dev = s.Compare(pos); Color[] col = null;
            if (dev != null) { double lim = Math.Max(InflateSim.FlatBaseline(s.Pattern.Flat.Goal), .05 * s.Pattern.Spacing); col = new Color[pos.Length]; for (int i = 0; i < dev.Length; i++) col[s.Top[i]] = col[s.Bot[i]] = Infl.Heat(dev[i] / lim); }
            mesh = Infl.ToRhino(pos, s.Skin(pos).F, col);
        }
        void Stop() { if (run != null) run.Stop.Cancel(); run = null; }
        public override void RemovedFromDocument(GH_Document document) { Stop(); base.RemovedFromDocument(document); }
    }
}
