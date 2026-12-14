using System;
using System.Collections.Generic;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Linq;

namespace Pneuhaus.Inflatables
{
    // PNG views so results can be looked at without Rhino.
    static class Draw
    {
        public static Color Heat(double t) { t = Math.Max(0, Math.Min(1, t)); return t < .5 ? Color.FromArgb((int)(60 + 370 * t), (int)(170 + 60 * t), 90) : Color.FromArgb(245, (int)(200 - 300 * (t - .5)), 60); }

        public static void Canvas(double w, double h, string file, Action<Graphics, Func<V2, PointF>> paint, double size = 900)
        {
            double k = size / Math.Max(w, h);
            using (var b = new Bitmap((int)(w * k) + 60, (int)(h * k) + 60)) using (var g = Graphics.FromImage(b))
            {
                g.Clear(Color.White); g.SmoothingMode = SmoothingMode.AntiAlias;
                paint(g, p => new PointF((float)(30 + p.X * k), (float)(30 + (h - p.Y) * k))); b.Save(file);
            }
        }

        public static void Flat(FlatResult r, string file)
        {
            Canvas(r.UV.Max(p => p.X), r.UV.Max(p => p.Y), file, (g, M) =>
            {
                for (int t = 0; t < r.Target.F.Count; t++)
                {
                    var f = r.Target.F[t]; using (var br = new SolidBrush(Heat(r.Misfit[t] / .1))) g.FillPolygon(br, f.Select(i => M(r.UV[i])).ToArray());
                    var c = (r.UV[f[0]] + r.UV[f[1]] + r.UV[f[2]]) * (1 / 3.0); var d = r.Across[t].Perp() * (r.EdgeLength * .4); g.DrawLine(Pens.Black, M(c - d), M(c + d));
                }
            });
        }
    }
}
