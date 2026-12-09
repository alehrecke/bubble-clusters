using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.Linq;
using System.Text;
using Grasshopper.Kernel;
using Rhino.Display;
using Rhino.Geometry;
using Pneuhaus.Networks;

namespace BubbleClusters
{
    // Physarum Network (networks/core/Physarum.cs): the compiled version of Lab/tools/physarum-network/PhysarumNetwork.cs.
    // Same inputs/outputs in the same order; 0 / unwired still means "default" as in the script.
    public class PhysarumNetworkComponent : GH_Component
    {
        public PhysarumNetworkComponent()
            : base("Physarum Network", "Physarum",
                   "Grows a branching line network connecting points inside a box: a 3D slime-mould (Physarum) simulation finds the " +
                   "topology, then the trail becomes a clean graph (loops optional) with junctions relaxed toward 120 degrees.",
                   "Pneuhaus", "Physarum")
        { }

        public override Guid ComponentGuid { get { return new Guid("3c7e9a14-5b2d-4f86-a1c3-9d0e8b6f2a57"); } }
        public override GH_Exposure Exposure { get { return GH_Exposure.primary; } }

        PhysarumEngine eng;
        string initSig;
        NetGraph graph;
        string graphSig;
        int graphStep = -1;
        DateTime lastExtract = DateTime.MinValue;
        string extractInfo = "";
        PointCloud agentCloud, trailCloud;

        protected override void RegisterInputParams(GH_InputParamManager p)
        {
            p.AddPointParameter("Points", "Points", "Terminals: the points the network must connect.", GH_ParamAccess.list);
            p.AddBoxParameter("Bounds", "Bounds", "The volume the network grows in (any orientation). Unwired = the points' box + 8%.", GH_ParamAccess.item);
            p.AddNumberParameter("CellSize", "CellSize", "Voxel size, model units. 0 = longest side / 120. Halving it = 8x voxels, ~8x slower.", GH_ParamAccess.item, 0);
            p.AddNumberParameter("Population", "Population", "Agents as % of voxels.", GH_ParamAccess.item, PhysarumEngine.DefaultPopulation);
            p.AddNumberParameter("SensorAngle", "SensorAngle", "Degrees (Jones's SA).", GH_ParamAccess.item, 45);
            p.AddNumberParameter("RotationAngle", "RotationAngle", "Degrees (Jones's RA). RA > SA = spontaneous branching, RA <= SA = contraction.", GH_ParamAccess.item, 45);
            p.AddNumberParameter("SensorOffset", "SensorOffset", "In voxels. Bigger = thicker paths, smoother network, later Steiner merging.", GH_ParamAccess.item, 7);
            p.AddNumberParameter("Deposit", "Deposit", "Trail laid per agent move.", GH_ParamAccess.item, 5);
            p.AddNumberParameter("Decay", "Decay", "Fraction of trail lost per step.", GH_ParamAccess.item, 0.1);
            p.AddNumberParameter("FoodWeight", "FoodWeight", "Trail projected by each terminal per step. Higher = stronger pull, more loops kept.", GH_ParamAccess.item, PhysarumEngine.DefaultFood);
            p.AddIntegerParameter("Seed", "Seed", "Random seed.", GH_ParamAccess.item, 0);
            p.AddBooleanParameter("Run", "Run", "Toggle: steps the simulation live.", GH_ParamAccess.item, false);
            p.AddBooleanParameter("Reset", "Reset", "Button: restart the simulation.", GH_ParamAccess.item, false);
            p.AddBooleanParameter("Extract", "Extract", "Toggle: build the graph outputs (every 3 s while running, immediately when paused).", GH_ParamAccess.item, false);
            p.AddNumberParameter("Threshold", "Threshold", "x the ridge level (median trail under the agents). Lower = fatter tubes, more loops survive.", GH_ParamAccess.item, ExtractSettings.DefaultThreshold);
            p.AddNumberParameter("MinLoop", "MinLoop", "Model units. Loops shorter than this lose their longest edge. 0 = keep all, huge = pure tree.", GH_ParamAccess.item, 0);
            p.AddBooleanParameter("Straighten", "Straighten", "Straight edges between nodes (needed for exact 120 degrees + Steiner insertion).", GH_ParamAccess.item, false);
            p.AddIntegerParameter("RelaxIterations", "RelaxIterations", "Weiszfeld relaxation of junctions (try 30-60). Nodes on loops are leashed so loops survive.", GH_ParamAccess.item, 0);
            p.AddBooleanParameter("ShowAgents", "ShowAgents", "Preview the agents (orange point cloud).", GH_ParamAccess.item, false);
            p.AddBooleanParameter("ShowTrail", "ShowTrail", "Preview trail voxels above Threshold.", GH_ParamAccess.item, false);
            p.AddNumberParameter("LeafLength", "LeafLength", "Model units. > 0: every terminal becomes the end of its own arm at least this long. 0 = off.", GH_ParamAccess.item, 0);
            for (int i = 1; i < p.ParamCount; i++) p[i].Optional = true;
        }

        protected override void RegisterOutputParams(GH_OutputParamManager p)
        {
            p.AddCurveParameter("Edges", "Edges", "Network edges (polylines), node to node.", GH_ParamAccess.list);
            p.AddPointParameter("Nodes", "Nodes", "Graph nodes (terminals are the exact input points).", GH_ParamAccess.list);
            p.AddIntegerParameter("Degree", "Degree", "Edges per node.", GH_ParamAccess.list);
            p.AddIntegerParameter("TerminalIndex", "TerminalIndex", "Per node: index into Points, or -1 for a junction.", GH_ParamAccess.list);
            p.AddIntegerParameter("EdgeA", "EdgeA", "Start node index per edge.", GH_ParamAccess.list);
            p.AddIntegerParameter("EdgeB", "EdgeB", "End node index per edge.", GH_ParamAccess.list);
            p.AddTextParameter("Info", "Info", "Build, simulation and network report (pieces, loops, length vs MST, junction angles).", GH_ParamAccess.item);
        }

        protected override void SolveInstance(IGH_DataAccess DA)
        {
            var Points = new List<Point3d>();
            Box Bounds = Box.Unset;
            double CellSize = 0, Population = 0, SensorAngle = 0, RotationAngle = 0, SensorOffset = 0, Deposit = 0, Decay = 0, FoodWeight = 0;
            double Threshold = 0, MinLoop = 0, LeafLength = 0;
            int Seed = 0, RelaxIterations = 0;
            bool Run = false, Reset = false, Extract = false, Straighten = false, ShowAgents = false, ShowTrail = false;
            DA.GetDataList(0, Points); DA.GetData(1, ref Bounds); DA.GetData(2, ref CellSize); DA.GetData(3, ref Population);
            DA.GetData(4, ref SensorAngle); DA.GetData(5, ref RotationAngle); DA.GetData(6, ref SensorOffset); DA.GetData(7, ref Deposit);
            DA.GetData(8, ref Decay); DA.GetData(9, ref FoodWeight); DA.GetData(10, ref Seed); DA.GetData(11, ref Run); DA.GetData(12, ref Reset);
            DA.GetData(13, ref Extract); DA.GetData(14, ref Threshold); DA.GetData(15, ref MinLoop); DA.GetData(16, ref Straighten);
            DA.GetData(17, ref RelaxIterations); DA.GetData(18, ref ShowAgents); DA.GetData(19, ref ShowTrail); DA.GetData(20, ref LeafLength);

            agentCloud = trailCloud = null;
            var info = new StringBuilder();
            info.AppendLine("PhysarumNetwork build " + PhysarumEngine.Build);
            if (Points.Count < 2) { DA.SetData(6, "Need at least 2 Points."); eng = null; return; }

            if (Population <= 0) Population = PhysarumEngine.DefaultPopulation;
            bool boxOk = PhysarumEngine.BoxOk(Bounds);
            string sig = string.Join("|", boxOk ? Bounds.X.ToString() + Bounds.Y.ToString() + Bounds.Z.ToString() + Bounds.Plane.ToString() : "auto",
                                     CellSize.ToString("R"), Population.ToString("R"), Seed.ToString(), boxOk ? "" : Points.Count.ToString());
            if (eng == null || Reset || sig != initSig)
            {
                eng = new PhysarumEngine();
                string err = eng.Init(Points, Bounds, CellSize, Population, Seed);
                if (err != null) { DA.SetData(6, "ERROR: " + err); eng = null; return; }
                initSig = sig; graph = null; graphStep = -1;
            }
            eng.SetTerminals(Points);
            eng.SensorAngleDeg = SensorAngle > 0 ? SensorAngle : 45;
            eng.RotationAngleDeg = RotationAngle > 0 ? RotationAngle : 45;
            eng.SensorOffset = SensorOffset > 0 ? SensorOffset : 7;
            eng.Deposit = Deposit > 0 ? Deposit : 5;
            eng.Decay = Decay > 0 ? Math.Min(Decay, 0.9) : 0.1;
            eng.FoodWeight = FoodWeight > 0 ? FoodWeight : PhysarumEngine.DefaultFood;

            if (Run && !Reset)
            {
                var sw = Stopwatch.StartNew();
                do { eng.Step(); } while (sw.ElapsedMilliseconds < 60);
                var doc = OnPingDocument();
                if (doc != null) doc.ScheduleSolution(5, d => ExpireSolution(false));
            }

            var xs = new ExtractSettings
            {
                Threshold = Threshold > 0 ? Threshold : ExtractSettings.DefaultThreshold,
                MinLoop = Math.Max(0, MinLoop),
                Straighten = Straighten,
                RelaxIterations = Math.Max(0, RelaxIterations),
                LeafLength = Math.Max(0, LeafLength),
            };
            string gs = xs.Signature();
            if (Extract)
            {
                bool stale = graph == null || gs != graphSig || graphStep != eng.StepCount;
                bool due = !Run || (DateTime.Now - lastExtract).TotalMilliseconds > 3000;
                if (stale && due)
                {
                    var sw = Stopwatch.StartNew();
                    graph = NetworkExtractor.Extract(eng, xs);
                    graphSig = gs; graphStep = eng.StepCount; lastExtract = DateTime.Now;
                    extractInfo = graph.Report + string.Format("extraction {0} ms (at step {1})\n", sw.ElapsedMilliseconds, graphStep);
                }
            }
            else graph = null;

            info.Append(eng.Report());
            if (graph != null) info.Append(extractInfo);
            else info.AppendLine("Extract is off: no graph output.");

            if (graph != null)
            {
                List<Polyline> pl; List<Point3d> np; List<int> deg, term, ea, eb;
                graph.ToWorld(eng, out pl, out np, out deg, out term, out ea, out eb);
                DA.SetDataList(0, pl.Select(x => new PolylineCurve(x)));
                DA.SetDataList(1, np); DA.SetDataList(2, deg); DA.SetDataList(3, term); DA.SetDataList(4, ea); DA.SetDataList(5, eb);
            }

            if (ShowAgents) agentCloud = eng.AgentCloud();
            if (ShowTrail) trailCloud = eng.TrailCloud(xs.Threshold);
            DA.SetData(6, info.ToString());
        }

        public override BoundingBox ClippingBox
        {
            get
            {
                var b = base.ClippingBox;
                if (eng != null) b.Union(eng.WorldBox().BoundingBox);
                return b;
            }
        }

        public override void DrawViewportWires(IGH_PreviewArgs args)
        {
            base.DrawViewportWires(args);
            if (eng == null || Hidden || Locked) return;
            args.Display.DrawBox(eng.WorldBox(), Color.FromArgb(120, 120, 120));
            if (trailCloud != null) args.Display.DrawPointCloud(trailCloud, 2);
            if (agentCloud != null) args.Display.DrawPointCloud(agentCloud, 1, Color.FromArgb(230, 170, 30));
            args.Display.DrawPoints(eng.TerminalsWorld, PointStyle.RoundSimple, 5, Color.FromArgb(220, 40, 40));
        }
    }
}
