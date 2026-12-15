using System;
using System.Collections.Generic;
using System.Drawing;
using System.Linq;
using Grasshopper.Kernel;
using Grasshopper.Kernel.Types;
using Rhino;
using Rhino.Geometry;
using Pneuhaus.Inflatables;

namespace BubbleClusters
{
    // Conversions shared by the Inflatables components (inflatables/core has no Rhino types).
    static class Infl
    {
        public const string Build = "2026-12-14c";   // bump with every change that will be run in Rhino

        /// <summary>One inch in document units.</summary>
        public static double Inch
        {
            get
            {
                var d = RhinoDoc.ActiveDoc; if (d == null || d.ModelUnitSystem == UnitSystem.None) return 1;
                return RhinoMath.UnitScale(UnitSystem.Inches, d.ModelUnitSystem);
            }
        }

        public static TriMesh ToCore(Mesh m)
        {
            var r = new TriMesh(); for (int i = 0; i < m.Vertices.Count; i++) { var p = m.Vertices.Point3dAt(i); r.V.Add(new Vec3(p.X, p.Y, p.Z)); }
            foreach (var f in m.Faces) { r.F.Add(new[] { f.A, f.B, f.C }); if (f.IsQuad) r.F.Add(new[] { f.A, f.C, f.D }); }
            return r;
        }
        public static Mesh ToRhino(IEnumerable<Vec3> v, IEnumerable<int[]> f, IList<Color> vertexColors)
        {
            var m = new Mesh(); foreach (var p in v) m.Vertices.Add(p.X, p.Y, p.Z); foreach (var t in f) m.Faces.AddFace(t[0], t[1], t[2]);
            if (vertexColors != null) m.VertexColors.SetColors(vertexColors.ToArray()); m.Normals.ComputeNormals(); return m;
        }
        public static Point3d P3(V2 p) { return new Point3d(p.X, p.Y, 0); }
        public static Point3d P3(Vec3 p) { return new Point3d(p.X, p.Y, p.Z); }
        public static Vec3 V3(Point3d p) { return new Vec3(p.X, p.Y, p.Z); }
        public static Curve ToCurve(PolyCurve2 c) { var pl = new Polyline(c.P.Select(P3)); if (c.Closed) pl.Add(pl[0]); return new PolylineCurve(pl); }

        /// <summary>Green = reachable, yellow = on the limit, red = out of reach.</summary>
        public static Color Heat(double t)
        {
            t = Math.Max(0, Math.Min(1, t));
            return t < .5 ? Color.FromArgb((int)(60 + 370 * t), (int)(170 + 60 * t), 90) : Color.FromArgb(245, (int)(200 - 300 * (t - .5)), 60);
        }

        /// <summary>Mesh, brep, surface, extrusion or SubD -> triangles fine enough to flatten.</summary>
        public static TriMesh Target(object goo, double tol)
        {
            object o = goo; var g = goo as IGH_Goo; if (g != null) o = g.ScriptVariable();
            Mesh mesh = o as Mesh;
            if (mesh == null)
            {
                Brep b = o as Brep; var srf = o as Surface; if (b == null && srf != null) b = srf.ToBrep(); var sub = o as SubD; if (b == null && sub != null) b = sub.ToBrep(); var ex = o as Extrusion; if (b == null && ex != null) b = ex.ToBrep();
                if (b == null) throw new UserError("Target must be a surface, brep, SubD or mesh.");
                double len = Math.Sqrt(Math.Max(1e-12, b.GetArea()) / 1200);
                var mp = new MeshingParameters { MaximumEdgeLength = len, JaggedSeams = false, RefineGrid = true, SimplePlanes = false, GridAspectRatio = 2 };
                mesh = new Mesh(); foreach (var part in Mesh.CreateFromBrep(b, mp) ?? new Mesh[0]) mesh.Append(part);
            }
            if (mesh.Faces.Count == 0) throw new UserError("Target could not be meshed.");
            return ToCore(mesh);
        }

        public static List<Vec3> Sample(Curve c, int n)
        {
            Polyline pl; if (c.TryGetPolyline(out pl)) return pl.Select(V3).ToList();
            return c.DivideByCount(n, true).Select(t => V3(c.PointAt(t))).Concat(c.IsClosed ? new[] { V3(c.PointAtStart) } : new Vec3[0]).ToList();
        }
        /// <summary>A curve in world XY as a polyline with chords within tol.</summary>
        public static PolyCurve2 Flat(Curve c, double tol)
        {
            Polyline pl; if (!c.TryGetPolyline(out pl)) { var q = c.ToPolyline(tol, 0.1, 0, 0); if (q == null || !q.TryGetPolyline(out pl)) throw new UserError("A curve could not be converted."); }
            var r = new PolyCurve2 { Closed = c.IsClosed, P = pl.Select(p => new V2(p.X, p.Y)).ToList() }; if (r.Closed) r.P.RemoveAt(r.P.Count - 1); return r;
        }

        public static int Hash(IEnumerable<double> v) { unchecked { int h = 17; foreach (var d in v) h = h * 31 + d.GetHashCode(); return h; } }
        public static int Hash(TriMesh m) { return Hash(m.V.SelectMany(p => new[] { p.X, p.Y, p.Z }).Concat(new double[] { m.F.Count })); }

        public static T Unwrap<T>(IGH_DataAccess DA, int i) where T : class
        {
            GH_ObjectWrapper w = null; if (!DA.GetData(i, ref w) || w == null) return null; return w.Value as T;
        }

        public static string PatternInfo(WeldPattern p)
        {
            double u = 1 / Inch; var cut = p.CutLine.SelectMany(c => c.P).ToList(); var s = new List<string>();
            if (cut.Count > 0) s.Add(string.Format("Sheet: {0:F1} x {1:F1} in, two layers", (cut.Max(q => q.X) - cut.Min(q => q.X)) * u, (cut.Max(q => q.Y) - cut.Min(q => q.Y)) * u));
            if (p.Family != "") s.Add(string.Format("Pattern: {0}, {1} weld lines, all {2:F2} in wide; {3} air space{4}, {5} passages", p.Family, p.Centerlines.Count, p.WeldWidth * u, p.AirSpaces, p.AirSpaces == 1 ? "" : "s", p.Passages.Count));
            else
            {
                s.Add(string.Format("{0} tubes, {1} air space{2}, {3} passages", p.Tubes, p.AirSpaces, p.AirSpaces == 1 ? "" : "s", p.Passages.Count));
                s.Add(string.Format("Tube diameter when inflated: about {0:F1}-{1:F1} in", p.MinTube * p.TubeRatio * u, p.MaxTube * p.TubeRatio * u));
            }
            s.Add(string.Format("Welds: {0:F0} ft inside + {1:F0} ft perimeter", p.Centerlines.Sum(c => c.Length) * u / 12, p.Outline.Sum(c => c.Length) * u / 12)); s.AddRange(p.Notes); return string.Join("\n", s);
        }
    }
}
