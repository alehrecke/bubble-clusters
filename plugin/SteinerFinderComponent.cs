using System;
using System.Collections.Generic;
using System.Text;
using Grasshopper.Kernel;
using Rhino.Geometry;
using Pneuhaus.Networks;

namespace BubbleClusters
{
    // Steiner Finder (networks/core/SteinerSolver.cs): the compiled version of Lab/tools/physarum-network/SteinerFinder.cs.
    // Port of David Reeves' SteinerFinder (SpatialSlur, MIT). Same inputs/outputs in the same order.
    public class SteinerFinderComponent : GH_Component
    {
        public SteinerFinderComponent()
            : base("Steiner Finder", "Steiner",
                   "Geometric Steiner tree, no simulation: free nodes pulled by constant tension (soap-film-like); any node whose two closest " +
                   "edges are under 120 degrees apart is zipped into a new junction. Port of David Reeves' SteinerFinder (SpatialSlur, MIT). " +
                   "Fast alternative to Physarum Network, or a clean-up of its tree-mode Edges (Seed).",
                   "Pneuhaus", "Physarum")
        { }

        public override Guid ComponentGuid { get { return new Guid("b84f16d2-7e39-4c0a-95b1-2f6d8a3e1c70"); } }
        public override GH_Exposure Exposure { get { return GH_Exposure.primary; } }

        SteinerSolver solver;
        string sig;
        bool lastAnimate;

        protected override void RegisterInputParams(GH_InputParamManager p)
        {
            p.AddPointParameter("Points", "Points", "Terminals.", GH_ParamAccess.list);
            p.AddCurveParameter("Seed", "Seed", "Optional: start from an existing network (e.g. Physarum Network's Edges, ideally tree mode). Only each curve's end points are used.", GH_ParamAccess.list);
            p.AddIntegerParameter("Start", "Start", "Without Seed: 0 = MST of the points (best in tests), 1 = star from the centre (Reeves' original).", GH_ParamAccess.item, 0);
            p.AddBooleanParameter("Animate", "Animate", "Toggle: turning it on restarts and shows one step per redraw. Off = solve instantly.", GH_ParamAccess.item, false);
            p.AddBooleanParameter("Reset", "Reset", "Button: restart.", GH_ParamAccess.item, false);
            p.AddNumberParameter("MinLength", "MinLength", "Edges shorter than this collapse. 0 = 0.001 x size.", GH_ParamAccess.item, 0);
            p.AddNumberParameter("Damping", "Damping", "Velocity damping (0 = 0.5).", GH_ParamAccess.item, 0.5);
            p.AddNumberParameter("Tolerance", "Tolerance", "Converged when no node moves faster than this. 0 = 0.00001 x size.", GH_ParamAccess.item, 0);
            for (int i = 1; i < p.ParamCount; i++) p[i].Optional = true;
        }

        protected override void RegisterOutputParams(GH_OutputParamManager p)
        {
            p.AddLineParameter("Edges", "Edges", "Tree edges.", GH_ParamAccess.list);
            p.AddPointParameter("Nodes", "Nodes", "Tree nodes.", GH_ParamAccess.list);
            p.AddIntegerParameter("Degree", "Degree", "Edges per node.", GH_ParamAccess.list);
            p.AddIntegerParameter("TerminalIndex", "TerminalIndex", "Per node: index into Points, or -1 for a Steiner point.", GH_ParamAccess.list);
            p.AddIntegerParameter("EdgeA", "EdgeA", "Start node index per edge.", GH_ParamAccess.list);
            p.AddIntegerParameter("EdgeB", "EdgeB", "End node index per edge.", GH_ParamAccess.list);
            p.AddTextParameter("Info", "Info", "Length vs MST, junction angles, convergence.", GH_ParamAccess.item);
        }

        protected override void SolveInstance(IGH_DataAccess DA)
        {
            var Points = new List<Point3d>();
            var seedCurves = new List<Curve>();
            int Start = 0; bool Animate = false, Reset = false; double MinLength = 0, Damping = 0, Tolerance = 0;
            DA.GetDataList(0, Points); DA.GetDataList(1, seedCurves); DA.GetData(2, ref Start); DA.GetData(3, ref Animate);
            DA.GetData(4, ref Reset); DA.GetData(5, ref MinLength); DA.GetData(6, ref Damping); DA.GetData(7, ref Tolerance);

            if (Points.Count < 2) { DA.SetData(6, "Need at least 2 Points."); solver = null; return; }
            var Seed = new List<Polyline>();
            foreach (var c in seedCurves)
            {
                if (c == null) continue;
                Polyline pl;
                if (!c.TryGetPolyline(out pl)) pl = new Polyline(new[] { c.PointAtStart, c.PointAtEnd });
                Seed.Add(pl);
            }

            var sb = new StringBuilder();
            foreach (var pt in Points) sb.Append(pt.ToString()).Append(';');
            sb.Append('|').Append(Start);
            foreach (var pl in Seed) if (pl.Count >= 2) sb.Append(pl[0].ToString()).Append(pl[pl.Count - 1].ToString());
            string s = sb.ToString();

            // turning Animate on restarts the solve so it can be watched from the start
            if (solver == null || Reset || s != sig || (Animate && !lastAnimate))
            {
                solver = new SteinerSolver();
                solver.Init(Points, Seed, Start);
                sig = s;
            }
            solver.MinLength = MinLength > 0 ? MinLength : 1e-3 * solver.Scale;
            solver.Damping = Damping > 0 ? Math.Min(Damping, 0.99) : 0.5;
            solver.Tolerance = Tolerance > 0 ? Tolerance : 1e-5 * solver.Scale;

            if (Animate && !Reset)
            {
                // one step per redraw (~25 ms each), so the unzipping is visible
                if (!solver.Converged) solver.Step();
                var doc = OnPingDocument();
                if (!solver.Converged && doc != null) doc.ScheduleSolution(25, d => ExpireSolution(false));
            }
            else solver.Solve(100000, 3000);
            lastAnimate = Animate;

            List<Line> el; List<Point3d> np; List<int> deg, term, ea, eb;
            solver.Output(out el, out np, out deg, out term, out ea, out eb);
            DA.SetDataList(0, el); DA.SetDataList(1, np); DA.SetDataList(2, deg); DA.SetDataList(3, term);
            DA.SetDataList(4, ea); DA.SetDataList(5, eb);
            DA.SetData(6, solver.Report());
        }
    }
}
