using System;
using System.Collections.Generic;
using System.Linq;
using Grasshopper.Kernel;
using Grasshopper.Kernel.Types;
using Rhino.Geometry;
using Pneuhaus.Inflatables;

namespace BubbleClusters
{
    // Step 2 of the two-sheet inflatables tools: weld lines, air passages, outline and cut line (inflatables/core/WeldPattern.cs).
    public abstract class WeldPatternBase : GH_Component
    {
        protected WeldPatternBase(string n, string nick, string d) : base(n, nick, d, "Pneuhaus", "Inflatables") { }
        public override GH_Exposure Exposure { get { return GH_Exposure.primary; } }
        object key; string sig; WeldPattern cached;

        protected int AddShared(GH_InputParamManager p)
        {
            int i = p.AddIntegerParameter("Passages", "Passages", "Air passages at the weld ends. 0 = just enough that one inlet fills everything, 1 = both ends of every weld (fills faster), 2 = none.", GH_ParamAccess.item, 0);
            p.AddNumberParameter("PassageWidth", "PassageWidth", "Width of each passage. 0 = 0.4 x Spacing.", GH_ParamAccess.item, 0);
            p.AddNumberParameter("SeamAllowance", "SeamAllowance", "Material left outside the perimeter weld. Negative = 0.5 in.", GH_ParamAccess.item, -1);
            p.AddPointParameter("Inlet", "Inlet", "Where you'd like the inlet, on the flat sheet. The nearest tube edge is used.", GH_ParamAccess.item);
            for (int k = 1; k < p.ParamCount; k++) p[k].Optional = true; return i;
        }
        protected override void RegisterOutputParams(GH_OutputParamManager p)
        {
            p.AddGenericParameter("Pattern", "Pattern", "The weld pattern. Wire into Inflate.", GH_ParamAccess.item);
            p.AddCurveParameter("WeldLines", "WeldLines", "One line down the middle of each weld.", GH_ParamAccess.list);
            p.AddCurveParameter("WeldAreas", "WeldAreas", "Outlines of the welded areas (they run into the perimeter weld).", GH_ParamAccess.list);
            p.AddCurveParameter("Perimeter", "Perimeter", "Inner and outer edge of the weld round the rim.", GH_ParamAccess.list);
            p.AddCurveParameter("CutLine", "CutLine", "Cut both sheets here.", GH_ParamAccess.list);
            p.AddPointParameter("PassagePts", "PassagePts", "Where welds stop short to let air through.", GH_ParamAccess.list);
            p.AddPointParameter("InletPt", "InletPt", "Leave the perimeter weld open here for the inlet.", GH_ParamAccess.item);
            p.AddTextParameter("Info", "Info", "Sheet size, tube sizes, weld length, warnings.", GH_ParamAccess.item);
        }
        protected void Solve(IGH_DataAccess DA, int first, object source, string extra, Func<PatternSettings, WeldPattern> make)
        {
            int mode = 0; double pw = 0, sa = -1; var ip = Point3d.Unset; DA.GetData(first, ref mode); DA.GetData(first + 1, ref pw); DA.GetData(first + 2, ref sa); bool hasInlet = DA.GetData(first + 3, ref ip);
            var set = new PatternSettings { Passages = Math.Max(0, Math.Min(2, mode)), PassageWidth = Math.Max(0, pw), SeamAllowance = sa < 0 ? 0.5 * Infl.Inch : sa }; if (hasInlet) set.Inlet = new V2(ip.X, ip.Y);
            string s = string.Join("|", extra, mode, pw, sa, hasInlet ? ip.X + "," + ip.Y : "", Infl.Inch);
            try { if (cached == null || !Equals(source, key) || s != sig) { cached = null; cached = make(set); key = source; sig = s; } }
            catch (UserError e) { AddRuntimeMessage(GH_RuntimeMessageLevel.Error, e.Message); DA.SetData(7, e.Message); return; }
            var p = cached; foreach (var n in p.Notes) AddRuntimeMessage(GH_RuntimeMessageLevel.Warning, n);
            DA.SetData(0, new GH_ObjectWrapper(p)); DA.SetDataList(1, p.Centerlines.Where(c => c.P.Count > 1).Select(Infl.ToCurve)); DA.SetDataList(2, p.Welds.Select(Infl.ToCurve)); DA.SetDataList(3, p.Outline.Concat(p.PerimeterOuter).Select(Infl.ToCurve));
            DA.SetDataList(4, p.CutLine.Select(Infl.ToCurve)); DA.SetDataList(5, p.Passages.Select(Infl.P3)); DA.SetData(6, Infl.P3(p.Inlet)); DA.SetData(7, "Inflatables build " + Infl.Build + "\n" + Infl.PatternInfo(p));
        }
    }

    public class WeldPatternComponent : WeldPatternBase
    {
        public WeldPatternComponent() : base("Weld Pattern", "Welds", "Draws the weld lines for a flattened target: evenly spaced tubes that fork where needed, air passages between them, the perimeter weld and the cut line. Flat, in world XY, at full size.") { }
        public override Guid ComponentGuid { get { return new Guid("b84e2f17-6c05-4d9a-93e1-5f7a0c2d8e61"); } }
        protected override void RegisterInputParams(GH_InputParamManager p) { p.AddGenericParameter("Flat", "Flat", "From Inflatable Flatten.", GH_ParamAccess.item); AddShared(p); }
        protected override void SolveInstance(IGH_DataAccess DA)
        {
            var f = Infl.Unwrap<FlatResult>(DA, 0); if (f == null) { if (Params.Input[0].VolatileDataCount > 0) AddRuntimeMessage(GH_RuntimeMessageLevel.Error, "Flat must come from Inflatable Flatten."); return; }
            Solve(DA, 1, f, "", set => WeldPattern.FromFlat(f, set));
        }
    }

    public class PatternFromCurvesComponent : WeldPatternBase
    {
        public PatternFromCurvesComponent() : base("Pattern From Curves", "DrawnWelds", "Your own weld drawing -> a pattern Inflate can run: closed outline(s) plus weld lines, drawn flat in world XY. For test strips, quilting ideas, and trying things by hand.") { }
        public override Guid ComponentGuid { get { return new Guid("c5907d3b-41ea-4b28-a6f4-0d8e7b93a152"); } }
        public override GH_Exposure Exposure { get { return GH_Exposure.secondary; } }
        protected override void RegisterInputParams(GH_InputParamManager p)
        {
            p.AddCurveParameter("Outline", "Outline", "Edge of the air space: one closed curve, plus closed curves for holes.", GH_ParamAccess.list);
            p.AddCurveParameter("WeldLines", "WeldLines", "Centre lines of the welds.", GH_ParamAccess.list); p.AddNumberParameter("WeldWidth", "WeldWidth", "0 = 0.5 in.", GH_ParamAccess.item, 0); AddShared(p);
        }
        protected override void SolveInstance(IGH_DataAccess DA)
        {
            var o = new List<Curve>(); var w = new List<Curve>(); double ww = 0; if (!DA.GetDataList(0, o)) return; DA.GetDataList(1, w); DA.GetData(2, ref ww); if (ww <= 0) ww = 0.5 * Infl.Inch;
            try
            {
                if (o.Any(c => c == null || !c.IsClosed)) throw new UserError("Outline curves must be closed."); var op = o.Select(c => Infl.Flat(c, ww / 20)).ToList(); var wp = w.Where(c => c != null).Select(c => Infl.Flat(c, ww / 20)).ToList();
                int h = Infl.Hash(op.Concat(wp).SelectMany(c => c.P.SelectMany(q => new[] { q.X, q.Y }).Concat(new[] { 1e9 })));
                Solve(DA, 3, h, ww.ToString("R"), set => WeldPattern.FromCurves(op.Select(c => c.P).ToList(), wp, ww, 2 / Math.PI, set));
            }
            catch (UserError e) { AddRuntimeMessage(GH_RuntimeMessageLevel.Error, e.Message); }
        }
    }
}
