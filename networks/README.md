# Networks (Pneuhaus → Physarum)

Branching line networks that connect a set of points, and tubes around them. These were three paste-in scripts in
`Pneuhaus/Lab/tools/physarum-network/` (built for `Projects/2026/LVL3_GSP`) and moved into the Pneuhaus plugin on
2026-12-08. **This folder is now the source of truth.** The Lab scripts are frozen as they were on 2026-11-12, kept as
a paste-in fallback; changes go here.

- `core/Physarum.cs`: `PhysarumEngine` (3D Jones particle model in a voxel box), `NetworkExtractor` (threshold → curve
  skeleton → graph → cleanup → straighten / Weiszfeld relax / Steiner insertion), `NetGraph`.
- `core/SteinerSolver.cs`: port of David Reeves' SteinerFinder (SpatialSlur, MIT, (c) 2014 David Reeves) + MST start + seed network.
- `core/TubeBuilder.cs`: 12-sided welded quad tube cage + Catmull-Clark, rings/seams/cuts.
- `check/`: headless checks (net48, compiled against Rhino 8's DLLs). `bash networks/check/run.sh` (Physarum, PNG views),
  `run.sh steiner`, `run.sh tubes <outDir>`. Run them after any core change.
- Components: `plugin/PhysarumNetworkComponent.cs`, `SteinerFinderComponent.cs`, `NetworkTubesComponent.cs`.

Everything in `core/` is pure managed C# 7.3 in namespace `Pneuhaus.Networks`: no RhinoCommon calls that need native Rhino
(`Box.IsValid`, `Vector3d.Unitize`, `Line.DistanceTo`...), or the offline check breaks. Bump `PhysarumEngine.Build` with every
change Augie will run (first line of Physarum Network's Info).

Design notes, the knowledge-base pages behind each step, and the full test history are in
`Pneuhaus/Lab/tools/physarum-network/CLAUDE.md` (and `Lab/log.md`, 2026-11-11/12).

## Components

Inputs and outputs are the same as the scripts', in the same order, so a script can be swapped for the component wire by
wire. A value of 0 still means "default" where the scripts treated an unwired input that way.

### Physarum Network
Grows the network with a live simulation. Wire Points (+ a Box), turn **Run** on, watch it contract (~1000–2000 steps), turn
**Extract** on. `Info` reports pieces, loops, length vs the terminals' MST, junction angles.
- Clean Steiner-style tree: Straighten on, RelaxIterations 40, MinLoop larger than the box (expect < 1.0 × MST, exact 120°).
- With loops: MinLoop 0 (or a size that removes only small loops), Straighten off; Population 5–8, FoodWeight 25, Decay 0.05, extract at ~1500–2500 steps.
- LeafLength > 0: every terminal becomes the tip of its own arm.
- Points can move while it runs (the food moves); Bounds, CellSize, Population, Seed and Reset restart it.
- `WARNING: n straight bridge edge(s)` = a terminal the trail never reached, joined by a straight edge.

### Steiner Finder
Purely geometric, solves in milliseconds. Start 0 = from the MST (best: 0.945–0.974 × MST in tests), 1 = Reeves' star.
Seed = a tree-mode Physarum Network's Edges to clean it up (only the curves' end points are used; loops get shrunk away).
Animate restarts and shows one step per redraw.

### Network Tubes (beta)
**Untested in Grasshopper**: passes the offline checks only (closed, manifold, outward, genus, poles, no folds, 12-sided rings).
Curves (any network: the two components' Edges, or lines/polylines/curves) → Mesh (subdivided), Cage, Rings and Seams
(one branch per strut), Cuts (junction sections), Junctions, Valence. Radius 0 = 2% of the network size; SizePoints/SizeRadii
set the radius per node; Caps 0 round / 1 flat / 2 open. Subdivide defaults to 2 here (the script's default was 0).
Membrane's Tube Segmenter can't split polyhedral junction cores yet. The change is designed (Lab CLAUDE.md) but on hold:
Augie said not to change Membrane yet (2026-11-12). Use Caps 2 when feeding it.
