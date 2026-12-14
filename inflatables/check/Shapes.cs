using System;
using System.Collections.Generic;

namespace Pneuhaus.Inflatables
{
    // Test targets, in inches.
    static class Shapes
    {
        public static TriMesh Grid(int nu, int nv, Func<double, double, Vec3> f)
        {
            var m = new TriMesh();
            for (int j = 0; j <= nv; j++) for (int i = 0; i <= nu; i++) m.V.Add(f(i / (double)nu, j / (double)nv));
            for (int j = 0; j < nv; j++) for (int i = 0; i < nu; i++)
                {
                    int a = j * (nu + 1) + i, b = a + 1, c = a + nu + 1, d = c + 1;
                    if (((i + j) & 1) == 0) { m.F.Add(new[] { a, b, d }); m.F.Add(new[] { a, d, c }); } else { m.F.Add(new[] { a, b, c }); m.F.Add(new[] { b, d, c }); }
                }
            return m;
        }

        public static TriMesh Cap(double R, double halfAngleDeg, int n = 40)
        {
            double A = halfAngleDeg * Math.PI / 180;
            return Grid(n, n, (u, v) =>
            {
                double a = 2 * u - 1, b = 2 * v - 1, x = a * Math.Sqrt(1 - b * b / 2), y = b * Math.Sqrt(1 - a * a / 2), r = Math.Sqrt(x * x + y * y), th = r * A; // square -> disc
                return r < 1e-12 ? new Vec3(0, 0, R) : new Vec3(R * Math.Sin(th) * x / r, R * Math.Sin(th) * y / r, R * Math.Cos(th));
            });
        }

        public static TriMesh Get(string name)
        {
            switch (name)
            {
                case "flat": return Grid(20, 20, (u, v) => new Vec3(60 * u, 40 * v, 0));
                case "dome": return Cap(60, 35);   // 69 across, 11 high
                case "steep": return Cap(45, 55);  // 74 across, 19 high
                case "hemi": return Cap(40, 88);
                case "saddle": return Grid(40, 40, (u, v) => { double x = 80 * (u - .5), y = 80 * (v - .5); return new Vec3(x, y, (x * x - y * y) / 110); });
                case "vault": return Grid(40, 30, (u, v) => { double a = Math.PI * (u - .5) * .8; return new Vec3(40 * Math.Sin(a), 80 * v, 40 * Math.Cos(a)); });
                case "bumps": return Grid(60, 40, (u, v) => { double x = 120 * (u - .5), y = 70 * (v - .5); return new Vec3(x, y, 14 * Math.Exp(-((x - 28) * (x - 28) + y * y) / 500) + 14 * Math.Exp(-((x + 28) * (x + 28) + y * y) / 500)); });
                case "annulus": return Grid(90, 12, (u, v) => { double a = 2 * Math.PI * u, r = 18 + 30 * v; return new Vec3(r * Math.Cos(a), r * Math.Sin(a), 12 * Math.Sin(Math.PI * v * .5)); });
                case "cylinder": return Grid(60, 20, (u, v) => { double a = 2 * Math.PI * u; return new Vec3(20 * Math.Cos(a), 20 * Math.Sin(a), 60 * v); });
                case "sphere": return Grid(60, 30, (u, v) => { double a = 2 * Math.PI * u, b = Math.PI * v; return new Vec3(30 * Math.Cos(a) * Math.Sin(b), 30 * Math.Sin(a) * Math.Sin(b), -30 * Math.Cos(b)); });
            }
            throw new ArgumentException("no shape called " + name);
        }
    }
}
