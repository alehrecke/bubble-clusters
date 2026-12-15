using System;
using System.Collections.Generic;
using System.Drawing;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using Grasshopper.Kernel;
using Grasshopper.Kernel.Types;
using Rhino.Geometry;
using Pneuhaus.Inflatables;

namespace BubbleClusters
{
    // Step 1 of the two-sheet inflatables tools: target surface -> flat sheet + tube directions (inflatables/core/Flattener.cs).
    // Solves in the background (a few seconds) and refreshes itself when done.
    public class InflatableFlattenComponent : GH_Component
    {
        public InflatableFlattenComponent()
            : base("Inflatable Flatten", "InflFlat",
                   "Flattens a target surface into a sheet that tubes could pull back into shape: two flat sheets welded along lines shrink across " +
                   "the tubes when inflated, and keep their length along them. Colours show where the target asks for more than tubes can do.",
                   "Pneuhaus", "Inflatables")
        { }
        public override Guid ComponentGuid { get { return new Guid("7a1d5c38-2e94-4f0b-8b67-c39d1e5a4f20"); } }
        public override GH_Exposure Exposure { get { return GH_Exposure.primary; } }

        CancellationTokenSource cts; Task<FlatResult> job; string jobSig, doneSig, error; FlatResult result;

        protected override void RegisterInputParams(GH_InputParamManager p)
        {
            p.AddGenericParameter("Target", "Target", "The shape to aim for: one open surface, brep, SubD or mesh. Closed shapes need Cuts.", GH_ParamAccess.item);
            p.AddCurveParameter("Cuts", "Cuts", "Lines on the target where the sheet is cut open (and joined again later). Needed for spheres, cylinders and other closed shapes.", GH_ParamAccess.list);
            p.AddNumberParameter("Spacing", "Spacing", "Weld centre to weld centre, on the flat sheet. 0 = 4 in. Finer follows curves better; coarser is quicker to make.", GH_ParamAccess.item, 0);
            p.AddNumberParameter("WeldWidth", "WeldWidth", "Narrowest weld you can make. 0 = Spacing / 8.", GH_ParamAccess.item, 0);
            p.AddNumberParameter("MaxWeldRatio", "MaxWeldRatio", "Widest weld, as a fraction of the spacing. Higher = more range of shrinkage, so more curvature, but more welding.", GH_ParamAccess.item, 0.5);
            p.AddBooleanParameter("ConstantWeld", "ConstantWeld", "False: even spacing, weld width varies. True: every weld is WeldWidth wide and the spacing varies instead (one pass of a welder).", GH_ParamAccess.item, false);
            p.AddNumberParameter("TubeRatio", "TubeRatio", "Width of one flat tube after inflating / before. 0.637 = a perfect circle. Weld a test strip, measure, and put your number here.", GH_ParamAccess.item, 2 / Math.PI);
            p.AddCurveParameter("Guide", "Guide", "Optional curves on or near the target that the tubes should run along.", GH_ParamAccess.list);
            p.AddNumberParameter("GuideStrength", "GuideStrength", "How hard Guide pulls (1 = normal).", GH_ParamAccess.item, 1);
            p.AddNumberParameter("Smooth", "Smooth", "Evenness of tube directions and weld widths (1 = normal, higher = calmer pattern).", GH_ParamAccess.item, 1);
            p.AddNumberParameter("AvoidBending", "AvoidBending", "How hard tubes avoid running over strong curves (1 = normal). Inflated tubes want to be straight.", GH_ParamAccess.item, 1);
            p.AddNumberParameter("EdgeLength", "EdgeLength", "Triangle size for the solve. 0 = automatic (about 2000 triangles).", GH_ParamAccess.item, 0);
            p.AddTextParameter("Pattern", "Pattern", "tubes = straight tubes, welds of varying width (2021 paper). Repeating patterns with constant-width welds (2024 paper): " +
                "dashed (separate dashes; one air space, the evenest stiffness), wavy (parallel wavy lines), cosine (tubes pinched into beads). Patterns bend more evenly than tubes and can shrink both ways.", GH_ParamAccess.item, "tubes");
            p.AddGenericParameter("Calibration", "Calibration", "Optional, from Calibrate Pattern (same Pattern): the library scaled to your measured test strips.", GH_ParamAccess.item);
            for (int i = 1; i < p.ParamCount; i++) p[i].Optional = true;
        }

        protected override void RegisterOutputParams(GH_OutputParamManager p)
        {
            p.AddGenericParameter("Flat", "Flat", "The flattened target. Wire into Weld Pattern.", GH_ParamAccess.item);
            p.AddMeshParameter("FlatMesh", "FlatMesh", "The flat sheet in world XY. Green = reachable, red = out of reach (10% strain).", GH_ParamAccess.item);
            p.AddMeshParameter("TargetMesh", "TargetMesh", "The target with the same colours.", GH_ParamAccess.item);
            p.AddLineParameter("Directions", "Directions", "Tube direction at each triangle of the target.", GH_ParamAccess.list);
            p.AddNumberParameter("Misfit", "Misfit", "Per triangle: how far past the limits of the tubes (0.05 = 5%).", GH_ParamAccess.list);
            p.AddTextParameter("Info", "Info", "How much of the target is reachable, sheet size, warnings.", GH_ParamAccess.item);
        }

        protected override void SolveInstance(IGH_DataAccess DA)
        {
            if (DA.Iteration > 0) { AddRuntimeMessage(GH_RuntimeMessageLevel.Warning, "One target at a time: only the first is solved. Copy the component for more."); return; }
            IGH_Goo goo = null; var cuts = new List<Curve>(); var guide = new List<Curve>(); double sp = 0, ww = 0, mr = .5, tr = 0, gs = 1, sm = 1, ab = 1, el = 0; bool cw = false;
            if (!DA.GetData(0, ref goo)) return; DA.GetDataList(1, cuts); DA.GetData(2, ref sp); DA.GetData(3, ref ww); DA.GetData(4, ref mr); DA.GetData(5, ref cw); DA.GetData(6, ref tr); DA.GetDataList(7, guide);
            DA.GetData(8, ref gs); DA.GetData(9, ref sm); DA.GetData(10, ref ab); DA.GetData(11, ref el); string pat = "tubes"; DA.GetData(12, ref pat); pat = (pat ?? "").Trim().ToLowerInvariant(); if (pat == "" || pat == "0") pat = "tubes"; var cal = Infl.Unwrap<Calibration>(DA, 13);
            if (sp <= 0) sp = 4 * Infl.Inch; if (ww <= 0) ww = sp / 8; if (tr <= 0) tr = 2 / Math.PI;
            try
            {
                var spec = new TubeSpec { Spacing = sp, WeldWidth = ww, MaxWeldRatio = mr, ConstantWeld = cw, TubeRatio = tr }; spec.Check();
                if (pat != "tubes" && pat != "tube") { if (cal != null && cal.Family != null && cal.Family != TileFamily.Get(pat)?.Name) throw new UserError("The Calibration is for the " + cal.Family + " pattern, not " + pat + ".");
                    spec.Tiles = TileSet.For(pat, ww / sp, cal); if (spec.Tiles == null) throw new UserError("Pattern must be tubes, dashed, wavy or cosine."); }
                var tm = Infl.Target(goo, 0); var cl = cuts.Where(c => c != null).Select(c => (IList<Vec3>)Infl.Sample(c, 60)).ToList();
                var set = new FlattenSettings { Smooth = Math.Max(0, sm), AvoidBending = Math.Max(0, ab), GuideWeight = Math.Max(0, gs), EdgeLength = Math.Max(0, el) };
                var gp = new List<Vec3>(); var gd = new List<Vec3>();
                foreach (var c in guide.Where(c => c != null)) foreach (var t in c.DivideByCount(40, true)) { gp.Add(Infl.V3(c.PointAt(t))); var v = c.TangentAt(t); gd.Add(new Vec3(v.X, v.Y, v.Z)); }
                if (gp.Count > 0) set.Guide = q => { int b = 0; double d = double.MaxValue; for (int i = 0; i < gp.Count; i++) { double e = (gp[i] - q).LengthSq; if (e < d) { d = e; b = i; } } return gd[b]; };
                string sig = string.Join("|", Infl.Hash(tm), Infl.Hash(cl.SelectMany(c => c).Concat(gp).Concat(gd).SelectMany(v => new[] { v.X, v.Y, v.Z })), sp, ww, mr, cw, tr, gs, sm, ab, el, pat, cal == null ? "" : cal.Report());
                if (sig != doneSig && sig != jobSig) Launch(sig, tm, cl, spec, set);
            }
            catch (UserError e) { Cancel(); doneSig = null; result = null; AddRuntimeMessage(GH_RuntimeMessageLevel.Error, e.Message); DA.SetData(5, e.Message); return; }

            if (jobSig != null) { DA.SetData(5, "Solving..."); return; }
            Message = null;
            if (error != null) { AddRuntimeMessage(GH_RuntimeMessageLevel.Error, error); DA.SetData(5, error); return; }
            if (result == null) return; var r = result;
            var vc = new double[r.UV.Count]; var n = new int[r.UV.Count]; for (int t = 0; t < r.Target.F.Count; t++) foreach (var v in r.Target.F[t]) { vc[v] += r.Misfit[t]; n[v]++; }
            var col = vc.Select((v, i) => Infl.Heat(v / Math.Max(1, n[i]) / .1)).ToArray();
            DA.SetData(0, new GH_ObjectWrapper(r)); DA.SetData(1, Infl.ToRhino(r.UV.Select(p => new Vec3(p.X, p.Y, 0)), r.Target.F, col)); DA.SetData(2, Infl.ToRhino(r.Target.V, r.Target.F, col));
            DA.SetDataList(3, r.Target.F.Select((f, t) => { var c = (r.Target.V[f[0]] + r.Target.V[f[1]] + r.Target.V[f[2]]) / 3; var d = r.TubeDir[t] * (0.4 * r.EdgeLength); return new Line(Infl.P3(c - d), Infl.P3(c + d)); })); DA.SetDataList(4, r.Misfit);
            double u = 1 / Infl.Inch; var s = new List<string> { "Inflatables build " + Infl.Build };
            s.Add(string.Format("{0:P0} of the target is reachable (within 5%); 95% of it is within {1:P1}", r.ReachableArea, r.P95Misfit));
            if (r.Spec.Tiles == null) s.Add(string.Format("These welds can shrink the sheet {0:P0} to {1:P0} across the tubes", 1 - r.Spec.MaxRatio, 1 - r.Spec.MinRatio));
            else
            {
                var ts = r.Spec.Tiles; s.Add(string.Format("Pattern: {0} (2024 method). It can shrink the sheet {1:P0} to {2:P0} across its lines, and along them too", ts.Family.Name, 1 - 1 / ts.Lo0, 1 - 1 / ts.Hi0));
                if (ts.Note != "") { s.Add(ts.Note); AddRuntimeMessage(GH_RuntimeMessageLevel.Remark, ts.Note); }
                s.Add("MaxWeldRatio, ConstantWeld and TubeRatio don't apply to patterns.");
            }
            s.Add(string.Format("Flat size (air space): {0:F1} x {1:F1} in", r.UV.Max(p => p.X) * u, r.UV.Max(p => p.Y) * u));
            if (r.ReachableArea < .9) { string w = "Too curved in places (red): use a shallower target, add Cuts, raise MaxWeldRatio, or use a narrower WeldWidth." + (r.Loops.Count > 1 && cuts.Count == 0 ? " This shape is a ring or tube: a cut from one edge to the other may be all it needs." : ""); s.Add(w); AddRuntimeMessage(GH_RuntimeMessageLevel.Warning, w); }
            if (r.Overlaps) { s.Add("The flat sheet overlaps itself: it needs another cut."); AddRuntimeMessage(GH_RuntimeMessageLevel.Warning, "The flat sheet overlaps itself: it needs another cut."); }
            if (r.Flipped > 0) s.Add(r.Flipped + " folded triangles: the target may be too tight for this EdgeLength.");
            if (r.DroppedPieces > 0) AddRuntimeMessage(GH_RuntimeMessageLevel.Warning, "The target is in " + (r.DroppedPieces + 1) + " pieces; only the largest was used. Join them if they should be one.");
            DA.SetData(5, string.Join("\n", s));
        }

        void Launch(string sig, TriMesh tm, List<IList<Vec3>> cl, TubeSpec spec, FlattenSettings set)
        {
            Cancel(); var src = cts = new CancellationTokenSource(); set.Cancel = src.Token; jobSig = sig; error = null; result = null; doneSig = null; Message = "solving...";
            set.Progress = m => Rhino.RhinoApp.InvokeOnUiThread((Action)(() => { if (cts == src && jobSig != null) { Message = m; OnDisplayExpired(false); } }));
            job = Task.Run(() => Flattener.Run(tm, cl, spec, set), src.Token);
            job.ContinueWith(t => Rhino.RhinoApp.InvokeOnUiThread((Action)(() =>
            {
                if (cts != src || src.IsCancellationRequested) return; jobSig = null; doneSig = sig;
                if (t.IsFaulted) { var e = t.Exception.Flatten().InnerExceptions[0]; error = e is UserError ? e.Message : "The solve failed: " + e.Message; } else if (!t.IsCanceled) result = t.Result;
                ExpireSolution(true);
            })));
        }
        void Cancel() { if (cts != null) cts.Cancel(); cts = null; jobSig = null; }
        public override void RemovedFromDocument(GH_Document document) { Cancel(); base.RemovedFromDocument(document); }
    }
}
