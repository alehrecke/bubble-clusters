using System;
using System.Collections.Generic;
using System.Linq;

// Calibrating the tile library to a real material: weld test strips (TestStrip), inflate, measure how much they shrink,
// and the library is scaled to match (smoothly between the measured tiles).
namespace Pneuhaus.Inflatables
{
    /// <summary>One measured test strip: its tile parameters, and inflated / flat distance between the marks, along and across its lines.</summary>
    public class TileMeasurement { public double[] P; public double Along, Across; }

    public class Calibration
    {
        public string Family; public List<TileMeasurement> Measured = new List<TileMeasurement>();
        /// <summary>Filled when applied: per measurement, the library's prediction before calibrating (along, across).</summary>
        public List<V2> Predicted = new List<V2>();

        /// <summary>Straight tubes (2021 method): TubeRatio from one strip of parallel welds, measured across the welds. ratio = inflated / flat.</summary>
        public static double TubeRatio(double ratio, double spacing, double weldWidth)
        {
            if (!(ratio > 0.3 && ratio < 1)) throw new UserError("The measured ratio (inflated / flat) should be between 0.3 and 1.");
            return (ratio * spacing - weldWidth) / (spacing - weldWidth);
        }

        /// <summary>Correction factors (along, across) at tile parameters p, blended from the measurements by inverse squared distance.</summary>
        internal V2 Factor(double[] p, double[][] axes)
        {
            if (Predicted.Count != Measured.Count || Measured.Count == 0) return new V2(1, 1);
            double sw = 0, fx = 0, fy = 0;
            for (int m = 0; m < Measured.Count; m++)
            {
                double d2 = 1e-6; for (int a = 0; a < p.Length && a < Measured[m].P.Length; a++) { double span = Math.Max(1e-9, axes[a].Max() - axes[a].Min()), d = (p[a] - Measured[m].P[a]) / span; d2 += d * d; }
                double w = 1 / d2; sw += w; fx += w * Measured[m].Along / Predicted[m].X; fy += w * Measured[m].Across / Predicted[m].Y;
            }
            return new V2(fx / sw, fy / sw);
        }

        public string Report()
        {
            var s = new List<string>();
            for (int m = 0; m < Measured.Count && m < Predicted.Count; m++)
                s.Add(string.Format("Strip {0} [{1}]: along {2:F3} measured vs {3:F3} predicted ({4:+0.0%;-0.0%}), across {5:F3} vs {6:F3} ({7:+0.0%;-0.0%})", m + 1, string.Join(", ", Measured[m].P.Select(v => v.ToString("0.###"))),
                    Measured[m].Along, Predicted[m].X, Measured[m].Along / Predicted[m].X - 1, Measured[m].Across, Predicted[m].Y, Measured[m].Across / Predicted[m].Y - 1));
            return string.Join("\n", s);
        }
    }

    /// <summary>A rectangle of whole tiles to weld and measure, with four marks round its middle (away from the edges).</summary>
    public class TestStrip
    {
        public WeldPattern Pattern; public V2[] Marks = new V2[4]; public double Along, Across; // predicted inflated / flat between the marks
        public double MarkLengthAlong, MarkLengthAcross;

        /// <param name="p">tile parameters (null for straight tubes)</param>
        public static TestStrip Make(TileFamily fam, double[] p, double spacing, double weldWidth, int cellsAlong, int cellsAcross, PatternSettings set, Calibration cal = null)
        {
            if (cellsAlong < 3 || cellsAcross < 3) throw new UserError("A test strip needs at least 3 x 3 tiles (the marks sit one tile in from the edge).");
            if (!(spacing > 0) || !(weldWidth > 0) || weldWidth > 0.6 * spacing) throw new UserError("Spacing and WeldWidth must be above 0, and WeldWidth under 60% of Spacing.");
            if (fam == null) { fam = new CosineTiles(); p = new[] { 0.0 }; }
            if (p == null || p.Length != fam.ParamNames.Length) throw new UserError("The " + fam.Name + " pattern needs " + fam.ParamNames.Length + " parameter(s): " + string.Join(", ", fam.ParamNames) + ".");
            for (int a = 0; a < p.Length; a++) if (p[a] < fam.Lo[a] - 1e-9 || p[a] > fam.Hi[a] + 1e-9) throw new UserError(fam.ParamNames[a] + " must be between " + fam.Lo[a].ToString("0.###") + " and " + fam.Hi[a].ToString("0.###") + ".");
            double P = 2 * spacing, W = cellsAlong * P, H = cellsAcross * P; var box = new List<V2> { new V2(0, 0), new V2(W, 0), new V2(W, H), new V2(0, H) }; var welds = new List<PolyCurve2>();
            for (int j = -1; j <= cellsAcross; j++) for (int i = -1; i <= cellsAlong; i++)
                    foreach (var l in fam.Cell(p, i, j)) foreach (var c in Homogenize.Clip(l.Select(v => v * P).ToList(), new V2(0, 0), new V2(W, H))) if (c.Length > 0.5 * weldWidth) welds.Add(c);
            var pat = WeldPattern.FromCurves(new List<List<V2>> { box }, welds, weldWidth, 2 / Math.PI, set); pat.Family = fam.Name; pat.Spacing = spacing;
            var r = new TestStrip { Pattern = pat };
            r.Marks[0] = new V2(P, P); r.Marks[1] = new V2(W - P, P); r.Marks[2] = new V2(W - P, H - P); r.Marks[3] = new V2(P, H - P); r.MarkLengthAlong = W - 2 * P; r.MarkLengthAcross = H - 2 * P;
            var ts = TileSet.For(fam.Name, weldWidth / spacing, cal); var pr = ts.Predict(p); r.Along = pr.X; r.Across = pr.Y;
            return r;
        }
    }
}
