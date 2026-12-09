using System;
using System.Collections.Generic;
using System.Linq;
using Grasshopper.Kernel;
using Grasshopper.Kernel.Data;
using Grasshopper.Kernel.Types;
using Rhino.Geometry;
using Pneuhaus.Networks;

namespace BubbleClusters
{
    // Network Tubes (networks/core/TubeBuilder.cs): the compiled version of Lab/tools/physarum-network/NetworkTubes.cs.
    // BETA: passes the offline checks (networks/check: run.sh tubes) but has not been run in Grasshopper yet.
    // Membrane's Tube Segmenter can't split its polyhedral junction cores yet (see networks/README.md).
    public class NetworkTubesComponent : GH_Component
    {
        public NetworkTubesComponent()
            : base("Network Tubes", "Tubes",
                   "BETA (untested in Grasshopper). Line/curve network -> welded all-quad 12-sided tube mesh: polyhedral cores at spread-out " +
                   "junctions (tetrahedral = a triangle per arm), two-pole cores elsewhere, webbed crotches, twist-free curved struts, " +
                   "rings/seams per strut and junction Cuts. A from-scratch replacement for Fattener.",
                   "Pneuhaus", "Physarum")
        { }

        public override Guid ComponentGuid { get { return new Guid("e2a95c47-0d18-4b6f-8c3e-7a41f9b25d06"); } }
        public override GH_Exposure Exposure { get { return GH_Exposure.secondary; } }

        protected override void RegisterInputParams(GH_InputParamManager p)
        {
            p.AddCurveParameter("Curves", "Curves", "The network: Physarum Network / Steiner Finder Edges, or any lines/polylines/curves. Ends that meet (within Tolerance) are joined.", GH_ParamAccess.list);
            p.AddNumberParameter("Radius", "Radius", "Tube radius. 0 = 2% of the network size.", GH_ParamAccess.item, 0);
            p.AddPointParameter("SizePoints", "SizePoints", "Optional: set the radius at the nearest node...", GH_ParamAccess.list);
            p.AddNumberParameter("SizeRadii", "SizeRadii", "...to these values; blended smoothly along the network in between.", GH_ParamAccess.list);
            p.AddNumberParameter("Spacing", "Spacing", "Distance between rings along each tube. 0 = Radius.", GH_ParamAccess.item, 0);
            p.AddIntegerParameter("Caps", "Caps", "0 = round, 1 = flat, 2 = open (use 2 for Membrane's Tube Segmenter).", GH_ParamAccess.item, 0);
            p.AddIntegerParameter("Subdivide", "Subdivide", "Catmull-Clark levels (0-4). 2 is a good start; 0 = the cage only.", GH_ParamAccess.item, 2);
            p.AddNumberParameter("Tolerance", "Tolerance", "Joining tolerance for curve ends. 0 = 0.0001 x size.", GH_ParamAccess.item, 0);
            for (int i = 1; i < p.ParamCount; i++) p[i].Optional = true;
        }

        protected override void RegisterOutputParams(GH_OutputParamManager p)
        {
            p.AddMeshParameter("Mesh", "Mesh", "Subdivided tube mesh.", GH_ParamAccess.item);
            p.AddMeshParameter("Cage", "Cage", "Level-0 quad cage.", GH_ParamAccess.item);
            p.AddCurveParameter("Rings", "Rings", "One branch per strut: closed rings A -> B, junction sections included.", GH_ParamAccess.tree);
            p.AddCurveParameter("Seams", "Seams", "One branch per strut: the 12 longitudinal tracks.", GH_ParamAccess.tree);
            p.AddCurveParameter("Cuts", "Cuts", "Junction section loops: where to split the mesh into struts.", GH_ParamAccess.list);
            p.AddPointParameter("Junctions", "Junctions", "Nodes with 3+ arms.", GH_ParamAccess.list);
            p.AddIntegerParameter("Valence", "Valence", "Arms per junction.", GH_ParamAccess.list);
            p.AddTextParameter("Info", "Info", "Topology checks, junction clearances, counts.", GH_ParamAccess.item);
        }

        protected override void SolveInstance(IGH_DataAccess DA)
        {
            var Curves = new List<Curve>(); var SizePoints = new List<Point3d>(); var SizeRadii = new List<double>();
            double Radius = 0, Spacing = 0, Tolerance = 0; int Caps = 0, Subdivide = 2;
            DA.GetDataList(0, Curves); DA.GetData(1, ref Radius); DA.GetDataList(2, SizePoints); DA.GetDataList(3, SizeRadii);
            DA.GetData(4, ref Spacing); DA.GetData(5, ref Caps); DA.GetData(6, ref Subdivide); DA.GetData(7, ref Tolerance);

            var polys = new List<List<Point3d>>();
            foreach (var c in Curves)
            {
                if (c == null) continue;
                Polyline pl;
                if (c.TryGetPolyline(out pl)) { polys.Add(pl.ToList()); continue; }
                double len = c.GetLength();
                int n = Math.Max(2, (int)Math.Ceiling(len / Math.Max(1e-9, (Radius > 0 ? Radius : len / 20) * 0.5)));
                var ts = c.DivideByCount(n, true);
                polys.Add(ts.Select(t => c.PointAt(t)).ToList());
            }
            if (polys.Count == 0) { DA.SetData(7, "Need Curves."); return; }

            var tb = new TubeBuilder
            {
                Radius = Radius, Spacing = Spacing, CapMode = Caps == 1 ? 1 : (Caps == 2 ? 0 : 2), Tolerance = Tolerance, // input: 0 round, 1 flat, 2 open
                SizePoints = SizePoints, SizeRadii = SizeRadii,
            };
            string err = tb.Build(polys);
            if (err != null) { DA.SetData(7, "ERROR: " + err); return; }
            DA.SetData(1, ToMesh(tb.V, tb.F));
            var sub = tb.Subdivided(Math.Max(0, Math.Min(4, Subdivide)));
            DA.SetData(0, ToMesh(sub.V, sub.F));

            Func<int[], GH_Curve> loop = r => { var pl = new Polyline(r.Select(i => sub.V[i])); pl.Add(pl[0]); return new GH_Curve(new PolylineCurve(pl)); };
            var rt = new GH_Structure<GH_Curve>(); var st = new GH_Structure<GH_Curve>();
            for (int e = 0; e < sub.Rings.Count; e++)
            {
                var path = new GH_Path(e);
                rt.EnsurePath(path); st.EnsurePath(path);
                foreach (var r in sub.Rings[e]) rt.Append(loop(r), path);
                foreach (var s in sub.Seams[e]) st.Append(new GH_Curve(new PolylineCurve(s.Select(i => sub.V[i]))), path);
            }
            DA.SetDataTree(2, rt); DA.SetDataTree(3, st);
            DA.SetDataList(4, tb.CutRings(sub).Select(loop));
            DA.SetDataList(5, tb.NodeP.Where((pt, i) => tb.NodeDeg[i] >= 3));
            DA.SetDataList(6, tb.NodeDeg.Where(d => d >= 3));
            DA.SetData(7, "Network Tubes (BETA, untested in Grasshopper)\n" + tb.Report(sub));
        }

        static Mesh ToMesh(List<Point3d> V, List<int[]> F)
        {
            var m = new Mesh();
            foreach (var pt in V) m.Vertices.Add(pt);
            foreach (var f in F) m.Faces.AddFace(f[0], f[1], f[2], f[3]);
            m.Normals.ComputeNormals();
            m.Compact();
            return m;
        }
    }
}
