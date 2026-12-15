using System;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Xml.Linq;

namespace Pneuhaus.Inflatables
{
    static partial class Program
    {
        static void CalibExportChecks(string outDir)
        {
            // 1. a simulated test strip, measured between its marks, agrees with the library it will calibrate
            foreach (var c in new[] { Tuple.Create("tubes", new double[0]), Tuple.Create("wavy", new[] { 0.08 }), Tuple.Create("dashed", new[] { 0.4, 0.5 }), Tuple.Create("cosine", new[] { 0.1 }) })
            {
                var sw = Stopwatch.StartNew(); var fam = c.Item1 == "tubes" ? null : TileFamily.Get(c.Item1);
                var st = TestStrip.Make(fam, c.Item1 == "tubes" ? null : c.Item2, 4, 0.5, 6, 4, new PatternSettings());
                var sim = new InflateSim(st.Pattern, new InflateSettings { Detail = 5, Pressure = 1, Stiffness = 1e4 }); while (!sim.Converged && sim.Iterations < 4000) sim.Step(25);
                var m = sim.MiddleAt(sim.Positions(), st.Marks); double al = 0.5 * ((m[1] - m[0]).Length + (m[2] - m[3]).Length) / st.MarkLengthAlong, ac = 0.5 * ((m[3] - m[0]).Length + (m[2] - m[1]).Length) / st.MarkLengthAcross;
                Check(c.Item1 + " test strip matches the library", Math.Abs(al / st.Along - 1) < 0.04 && Math.Abs(ac / st.Across - 1) < 0.04,
                    string.Format("along {0:F3} vs {1:F3}, across {2:F3} vs {3:F3}, {4} air space(s), {5:F0} s", al, st.Along, ac, st.Across, st.Pattern.AirSpaces, sw.Elapsed.TotalSeconds));
                if (c.Item1 == "tubes") Check("TubeRatio from a straight strip", Math.Abs(Calibration.TubeRatio(ac, 4, 0.5) - 2 / Math.PI) < 0.03, Calibration.TubeRatio(ac, 4, 0.5).ToString("F3") + " (round tubes 0.637)");
                var ex = new ExportSettings { Label = "test strip " + c.Item1, Marks = st.Marks.ToList() };
                File.WriteAllText(Path.Combine(outDir, "strip_" + c.Item1 + ".svg"), PatternExport.Svg(st.Pattern, ex)); File.WriteAllText(Path.Combine(outDir, "strip_" + c.Item1 + ".dxf"), PatternExport.Dxf(st.Pattern, ex));
            }
            // 2. calibration moves the library onto the measurements, and blends between them
            {
                var raw = TileSet.For("dashed", 0.125); var p1 = new[] { 0.2, 0.3 }; var p2 = new[] { 0.6, 0.6 }; var mid = new[] { 0.4, 0.45 }; var a = raw.Predict(p1); var b = raw.Predict(p2); var cm = raw.Predict(mid);
                var cal = new Calibration(); cal.Measured.Add(new TileMeasurement { P = p1, Along = a.X * 0.95, Across = a.Y * 1.04 }); cal.Measured.Add(new TileMeasurement { P = p2, Along = b.X * 0.97, Across = b.Y * 1.02 });
                var ts = TileSet.For("dashed", 0.125, cal); var a2 = ts.Predict(p1); var b2 = ts.Predict(p2); var c2 = ts.Predict(mid);
                Check("calibration hits the measured strips", Math.Abs(a2.X / (a.X * .95) - 1) < .015 && Math.Abs(a2.Y / (a.Y * 1.04) - 1) < .015 && Math.Abs(b2.X / (b.X * .97) - 1) < .015 && Math.Abs(b2.Y / (b.Y * 1.02) - 1) < .015,
                    string.Format("strip 1 along {0:F3} -> {1:F3} (wanted {2:F3}); strip 2 across {3:F3} -> {4:F3} (wanted {5:F3})", a.X, a2.X, a.X * .95, b.Y, b2.Y, b.Y * 1.02));
                double fx = c2.X / cm.X; Check("calibration blends in between", fx > 0.945 && fx < 0.975, "along factor halfway: " + fx.ToString("F3"));
                Console.WriteLine(cal.Report().Replace("\n", "\n       ").Insert(0, "       "));
            }
            // 3. export of a flattened design: files parse and carry every layer
            {
                var f = Flattener.Run(Shapes.Get("dome"), null, new TubeSpec { Tiles = TileSet.For("wavy", 0.125) }, new FlattenSettings()); var pat = WeldPattern.FromFlat(f, new PatternSettings());
                var ex = new ExportSettings { Label = "dome, wavy, build check" }; string svg = PatternExport.Svg(pat, ex), dxf = PatternExport.Dxf(pat, ex);
                File.WriteAllText(Path.Combine(outDir, "dome_wavy.svg"), svg); File.WriteAllText(Path.Combine(outDir, "dome_wavy.dxf"), dxf);
                var doc = XDocument.Parse(svg); var groups = doc.Root.Elements().Where(e => e.Name.LocalName == "g").Select(e => (string)e.Attribute("id")).ToList();
                int lines = pat.Centerlines.Count(c => c.P.Count > 1), polys = doc.Descendants().Count(e => (string)e.Parent?.Attribute("id") == "WELD_LINES" && (e.Name.LocalName == "polyline" || e.Name.LocalName == "polygon"));
                Check("SVG parses, all layers, every weld line", groups.Count == 8 && polys == lines, groups.Count + " layers, " + polys + " of " + lines + " weld lines, " + (svg.Length / 1024) + " kB");
                var codes = dxf.Split('\n'); int ents = 0, layerRefs = 0; for (int i = 0; i + 1 < codes.Length; i += 2) { if (codes[i] == "0" && (codes[i + 1] == "POLYLINE" || codes[i + 1] == "LINE")) ents++; if (codes[i] == "8" && codes[i + 1] == "WELD_LINES") layerRefs++; }
                Check("DXF pairs and entities", codes.Length % 2 == 1 && codes[codes.Length - 2] == "EOF" && ents >= lines + pat.CutLine.Count + pat.Outline.Count, ents + " lines/polylines, " + (dxf.Length / 1024) + " kB");
            }
        }
    }
}
