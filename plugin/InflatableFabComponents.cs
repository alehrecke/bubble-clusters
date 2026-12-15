using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using Grasshopper.Kernel;
using Grasshopper.Kernel.Types;
using Rhino.Geometry;
using Pneuhaus.Inflatables;

namespace BubbleClusters
{
    static class FabShared
    {
        public static TileFamily Family(string name, out bool tubes)
        {
            var n = (name ?? "").Trim().ToLowerInvariant(); tubes = n == "" || n == "tubes" || n == "tube" || n == "0"; if (tubes) return null;
            var f = TileFamily.Get(n); if (f == null) throw new UserError("Pattern must be tubes, dashed, wavy or cosine."); return f;
        }
        public static string Params(TileFamily f)
        {
            return f == null ? "Straight tubes have no parameters." : f.Name + " parameters: " + string.Join(", ", f.ParamNames.Select((p, i) => p + " " + f.Lo[i].ToString("0.###") + "-" + f.Hi[i].ToString("0.###") + (p == "angle" ? " (radians)" : " (tile widths)")));
        }
        public static void Sizes(ref double sp, ref double ww) { if (sp <= 0) sp = 4 * Infl.Inch; if (ww <= 0) ww = sp / 8; }
    }

    public class TestStripComponent : GH_Component
    {
        public TestStripComponent() : base("Test Strip", "Strip", "A strip of one pattern to weld, inflate and measure, for Calibrate Pattern. Measure the straight distance between the marks, flat and inflated.", "Pneuhaus", "Inflatables") { }
        public override Guid ComponentGuid { get { return new Guid("5d0a7c3e-91b4-4f6e-a2d8-3c6e1f9b0a47"); } }
        public override GH_Exposure Exposure { get { return GH_Exposure.secondary; } }
        protected override void RegisterInputParams(GH_InputParamManager p)
        {
            p.AddTextParameter("Pattern", "Pattern", "tubes, dashed, wavy or cosine.", GH_ParamAccess.item, "wavy");
            p.AddNumberParameter("Params", "Params", "Tile settings: wavy / cosine = amplitude; dashed = angle (radians), length. Fractions of a tile (one tile = 2 x Spacing).", GH_ParamAccess.list);
            p.AddNumberParameter("Spacing", "Spacing", "As in Inflatable Flatten. 0 = 4 in.", GH_ParamAccess.item, 0);
            p.AddNumberParameter("WeldWidth", "WeldWidth", "As in Inflatable Flatten. 0 = Spacing / 8.", GH_ParamAccess.item, 0);
            p.AddIntegerParameter("TilesAlong", "TilesAlong", "Strip length in tiles (min 3; 6 is a good start).", GH_ParamAccess.item, 6);
            p.AddIntegerParameter("TilesAcross", "TilesAcross", "Strip width in tiles (min 3).", GH_ParamAccess.item, 4);
            p.AddGenericParameter("Calibration", "Calibration", "Optional: show the calibrated prediction instead.", GH_ParamAccess.item);
            for (int i = 1; i < p.ParamCount; i++) p[i].Optional = true;
        }
        protected override void RegisterOutputParams(GH_OutputParamManager p)
        {
            p.AddGenericParameter("Pattern", "Pattern", "Wire into Inflate (preview) or Export Pattern.", GH_ParamAccess.item);
            p.AddCurveParameter("WeldLines", "WeldLines", "Weld centre lines.", GH_ParamAccess.list);
            p.AddCurveParameter("CutLine", "CutLine", "Cut both sheets here.", GH_ParamAccess.list);
            p.AddPointParameter("Marks", "Marks", "Mark these four points on the sheet. Along = marks 1-2 and 4-3, across = 1-4 and 2-3.", GH_ParamAccess.list);
            p.AddNumberParameter("Along", "Along", "Predicted inflated / flat between the marks, along the lines.", GH_ParamAccess.item);
            p.AddNumberParameter("Across", "Across", "Predicted inflated / flat, across the lines.", GH_ParamAccess.item);
            p.AddTextParameter("Info", "Info", "How to measure.", GH_ParamAccess.item);
        }
        protected override void SolveInstance(IGH_DataAccess DA)
        {
            string pat = "wavy"; var ps = new List<double>(); double sp = 0, ww = 0; int na = 6, nc = 4; DA.GetData(0, ref pat); DA.GetDataList(1, ps); DA.GetData(2, ref sp); DA.GetData(3, ref ww); DA.GetData(4, ref na); DA.GetData(5, ref nc);
            var cal = Infl.Unwrap<Calibration>(DA, 6); FabShared.Sizes(ref sp, ref ww);
            try
            {
                bool tubes; var fam = FabShared.Family(pat, out tubes); var st = TestStrip.Make(fam, tubes ? null : ps.ToArray(), sp, ww, na, nc, new PatternSettings { SeamAllowance = 0.5 * Infl.Inch }, cal != null && fam != null && cal.Family == fam.Name ? cal : null);
                double u = 1 / Infl.Inch;
                DA.SetData(0, new GH_ObjectWrapper(st.Pattern)); DA.SetDataList(1, st.Pattern.Centerlines.Where(c => c.P.Count > 1).Select(Infl.ToCurve)); DA.SetDataList(2, st.Pattern.CutLine.Select(Infl.ToCurve));
                DA.SetDataList(3, st.Marks.Select(Infl.P3)); DA.SetData(4, st.Along); DA.SetData(5, st.Across);
                DA.SetData(6, string.Join("\n", new[] {
                    "Inflatables build " + Infl.Build, FabShared.Params(fam),
                    string.Format("Strip {0:F1} x {1:F1} in; marks {2:F1} in apart along, {3:F1} in across", st.Pattern.CutLine.SelectMany(c => c.P).Max(q => q.X) * u - st.Pattern.CutLine.SelectMany(c => c.P).Min(q => q.X) * u, st.Pattern.CutLine.SelectMany(c => c.P).Max(q => q.Y) * u - st.Pattern.CutLine.SelectMany(c => c.P).Min(q => q.Y) * u, st.MarkLengthAlong * u, st.MarkLengthAcross * u),
                    string.Format("Predicted: along {0:F3}, across {1:F3} (inflated / flat)", st.Along, st.Across),
                    "Weld it, mark the four points, inflate to your working pressure. Measure the straight distance between marks (a ruler laid over the strip, not a tape following the bumps).",
                    "Along = average of 1-2 and 4-3, inflated / flat. Across = average of 1-4 and 2-3. Put both into Calibrate Pattern with the same Params." }));
            }
            catch (UserError e) { AddRuntimeMessage(GH_RuntimeMessageLevel.Error, e.Message); DA.SetData(6, e.Message); }
        }
    }

    public class CalibratePatternComponent : GH_Component
    {
        public CalibratePatternComponent() : base("Calibrate Pattern", "Calibrate", "Measured test strips -> a calibration for Inflatable Flatten (patterns) or a TubeRatio (straight tubes).", "Pneuhaus", "Inflatables") { }
        public override Guid ComponentGuid { get { return new Guid("e3b6f19a-2c47-4d80-9a15-7b2d0c8e4f63"); } }
        public override GH_Exposure Exposure { get { return GH_Exposure.secondary; } }
        protected override void RegisterInputParams(GH_InputParamManager p)
        {
            p.AddTextParameter("Pattern", "Pattern", "tubes, dashed, wavy or cosine (one family per calibration).", GH_ParamAccess.item, "wavy");
            p.AddNumberParameter("Spacing", "Spacing", "Spacing the strips were made with. 0 = 4 in.", GH_ParamAccess.item, 0);
            p.AddNumberParameter("WeldWidth", "WeldWidth", "Weld width of the strips. 0 = Spacing / 8.", GH_ParamAccess.item, 0);
            p.AddNumberParameter("Param1", "Param1", "First tile parameter of each strip (amplitude, or the dash angle). One per strip.", GH_ParamAccess.list);
            p.AddNumberParameter("Param2", "Param2", "Second parameter of each strip (dash length). Dashed only.", GH_ParamAccess.list);
            p.AddNumberParameter("Along", "Along", "Measured inflated / flat along the lines, one per strip.", GH_ParamAccess.list);
            p.AddNumberParameter("Across", "Across", "Measured inflated / flat across the lines, one per strip.", GH_ParamAccess.list);
            for (int i = 1; i < p.ParamCount; i++) p[i].Optional = true;
        }
        protected override void RegisterOutputParams(GH_OutputParamManager p)
        {
            p.AddGenericParameter("Calibration", "Calibration", "Wire into Inflatable Flatten's Calibration input (same Pattern).", GH_ParamAccess.item);
            p.AddNumberParameter("TubeRatio", "TubeRatio", "Straight tubes: wire into Inflatable Flatten's TubeRatio.", GH_ParamAccess.item);
            p.AddTextParameter("Info", "Info", "Measured vs predicted, per strip.", GH_ParamAccess.item);
        }
        protected override void SolveInstance(IGH_DataAccess DA)
        {
            string pat = "wavy"; double sp = 0, ww = 0; var p1 = new List<double>(); var p2 = new List<double>(); var al = new List<double>(); var ac = new List<double>();
            DA.GetData(0, ref pat); DA.GetData(1, ref sp); DA.GetData(2, ref ww); DA.GetDataList(3, p1); DA.GetDataList(4, p2); DA.GetDataList(5, al); DA.GetDataList(6, ac); FabShared.Sizes(ref sp, ref ww);
            try
            {
                bool tubes; var fam = FabShared.Family(pat, out tubes);
                if (tubes)
                {
                    if (ac.Count == 0) { DA.SetData(2, "Straight tubes: put the measured Across ratio of a parallel-weld strip in Across."); return; }
                    double r = ac.Average(), tr = Calibration.TubeRatio(r, sp, ww); DA.SetData(1, tr);
                    DA.SetData(2, string.Format("Inflatables build {0}\nAcross {1:F3} measured ({2} strip{3}) -> TubeRatio {4:F3} (a perfect circle is 0.637)", Infl.Build, r, ac.Count, ac.Count == 1 ? "" : "s", tr)); return;
                }
                int np = fam.ParamNames.Length, n = al.Count;
                if (n == 0) { DA.SetData(2, FabShared.Params(fam) + "\nOne entry per measured strip in Param1" + (np > 1 ? ", Param2" : "") + ", Along and Across."); return; }
                if (ac.Count != n || p1.Count != n || np > 1 && p2.Count != n) throw new UserError("Param1" + (np > 1 ? ", Param2" : "") + ", Along and Across need one value per strip (" + n + ").");
                var cal = new Calibration();
                for (int i = 0; i < n; i++)
                {
                    if (!(al[i] > 0.3 && al[i] <= 1.05 && ac[i] > 0.3 && ac[i] <= 1.05)) throw new UserError("Strip " + (i + 1) + ": Along and Across are inflated / flat ratios, between 0.3 and 1.");
                    cal.Measured.Add(new TileMeasurement { P = np == 1 ? new[] { p1[i] } : new[] { p1[i], p2[i] }, Along = al[i], Across = ac[i] });
                }
                TileSet.For(fam.Name, ww / sp, cal); // fills the predictions
                DA.SetData(0, new GH_ObjectWrapper(cal));
                DA.SetData(2, "Inflatables build " + Infl.Build + "\n" + fam.Name + ", " + n + " strip" + (n == 1 ? "" : "s") + ". Between strips the correction is blended; far from all of them it is their average.\n" + cal.Report());
            }
            catch (UserError e) { AddRuntimeMessage(GH_RuntimeMessageLevel.Error, e.Message); DA.SetData(2, e.Message); }
        }
    }

    public class ExportPatternComponent : GH_Component
    {
        public ExportPatternComponent() : base("Export Pattern", "Export", "Writes the weld pattern as DXF and/or SVG, one layer per job: WELD_LINES, WELD_AREAS, PERIMETER_INNER/OUTER, CUT, PASSAGES, INLET, MARKS. Never overwrites: adds _2, _3...", "Pneuhaus", "Inflatables") { }
        public override Guid ComponentGuid { get { return new Guid("8a4c2e60-d71b-4b93-8f05-1e9d6b3a7c28"); } }
        public override GH_Exposure Exposure { get { return GH_Exposure.secondary; } }
        protected override void RegisterInputParams(GH_InputParamManager p)
        {
            p.AddGenericParameter("Pattern", "Pattern", "From Weld Pattern, Pattern From Curves or Test Strip.", GH_ParamAccess.item);
            p.AddTextParameter("Folder", "Folder", "Where to write. Empty = next to the open .3dm.", GH_ParamAccess.item);
            p.AddTextParameter("Name", "Name", "File name without extension.", GH_ParamAccess.item, "weld_pattern");
            p.AddTextParameter("Format", "Format", "dxf, svg or both.", GH_ParamAccess.item, "both");
            p.AddTextParameter("Label", "Label", "Text written on the MARKS layer (project, piece, date).", GH_ParamAccess.item, "");
            p.AddBooleanParameter("Registration", "Registration", "Crosses outside the corners for lining up the two sheets.", GH_ParamAccess.item, true);
            p.AddPointParameter("Marks", "Marks", "Extra points to mark, e.g. Test Strip's Marks.", GH_ParamAccess.list);
            p.AddBooleanParameter("Write", "Write", "Button: writes the files when pressed.", GH_ParamAccess.item, false);
            for (int i = 1; i < p.ParamCount; i++) p[i].Optional = true;
        }
        protected override void RegisterOutputParams(GH_OutputParamManager p)
        {
            p.AddTextParameter("Files", "Files", "Files written.", GH_ParamAccess.list); p.AddTextParameter("Info", "Info", "Units and layers.", GH_ParamAccess.item);
        }
        protected override void SolveInstance(IGH_DataAccess DA)
        {
            var pat = Infl.Unwrap<WeldPattern>(DA, 0); if (pat == null) { if (Params.Input[0].VolatileDataCount > 0) AddRuntimeMessage(GH_RuntimeMessageLevel.Error, "Pattern must come from Weld Pattern, Pattern From Curves or Test Strip."); return; }
            string folder = "", name = "weld_pattern", fmt = "both", label = ""; bool reg = true, write = false; var marks = new List<Point3d>();
            DA.GetData(1, ref folder); DA.GetData(2, ref name); DA.GetData(3, ref fmt); DA.GetData(4, ref label); DA.GetData(5, ref reg); DA.GetDataList(6, marks); DA.GetData(7, ref write);
            var doc = Rhino.RhinoDoc.ActiveDoc; var us = doc != null ? doc.ModelUnitSystem : Rhino.UnitSystem.Inches;
            int ins = us == Rhino.UnitSystem.Inches ? 1 : us == Rhino.UnitSystem.Feet ? 2 : us == Rhino.UnitSystem.Millimeters ? 4 : us == Rhino.UnitSystem.Centimeters ? 5 : us == Rhino.UnitSystem.Meters ? 6 : 0;
            var set = new ExportSettings { MmPerUnit = Rhino.RhinoMath.UnitScale(us, Rhino.UnitSystem.Millimeters), InsUnits = ins, Label = label, Registration = reg, Marks = marks.Select(q => new V2(q.X, q.Y)).ToList() };
            string info = "Inflatables build " + Infl.Build + "\nDXF in model units (" + us + "), SVG in millimetres.\nLayers: WELD_LINES (weld centre lines), WELD_AREAS, PERIMETER_INNER, PERIMETER_OUTER, CUT, PASSAGES, INLET, MARKS.";
            if (!write) { DA.SetData(1, info + "\nPress Write to save."); return; }
            try
            {
                if (string.IsNullOrWhiteSpace(folder)) { if (doc == null || string.IsNullOrEmpty(doc.Path)) throw new UserError("Save the .3dm first, or give a Folder."); folder = Path.GetDirectoryName(doc.Path); }
                if (!Directory.Exists(folder)) throw new UserError("Folder not found: " + folder);
                foreach (var c in Path.GetInvalidFileNameChars()) name = name.Replace(c, '_'); fmt = (fmt ?? "both").Trim().ToLowerInvariant();
                var files = new List<string>();
                foreach (var ext in new[] { "dxf", "svg" })
                {
                    if (fmt != "both" && fmt != ext) continue; string f = Path.Combine(folder, name + "." + ext); for (int k = 2; File.Exists(f); k++) f = Path.Combine(folder, name + "_" + k + "." + ext);
                    File.WriteAllText(f, ext == "dxf" ? PatternExport.Dxf(pat, set) : PatternExport.Svg(pat, set)); files.Add(f);
                }
                if (files.Count == 0) throw new UserError("Format must be dxf, svg or both.");
                DA.SetDataList(0, files); DA.SetData(1, info + "\nWrote " + files.Count + " file" + (files.Count == 1 ? "" : "s") + ".");
            }
            catch (Exception e) when (e is UserError || e is IOException || e is UnauthorizedAccessException) { AddRuntimeMessage(GH_RuntimeMessageLevel.Error, e.Message); DA.SetData(1, e.Message); }
        }
    }
}
