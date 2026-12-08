using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;

// harness film <script.txt> <outDir>   (2026-12-07, geometry-primer one-shot film)
// Runs ONE continuous simulation from a timed script and records it for render/macro_anim.py.
//
// Script (one command per line, # comments; names are letters/digits, used instead of bubble ids):
//   cell 0.05                 edge length
//   frames 10                 record a frame every N steps
//   host plane                a plate at z = 0 (bubbles seeded on it become domes)
//   gravity 0.02              force toward the plate / -Z (SolverSettings.Gravity)
//   seed A x y z r            initial bubble(s), before step 0
//   at <step|+n> <event>      events: absolute step, or +n after the previous event's step
//     drop B x y z r          free bubble appears there (no rebuild) and is moved by gravity / gather / pull
//     add C x y z r           bubble added with a rebuild: inside the foam it wedges into the nearest border,
//                             in the open it appears there (use when a drop would overlap)
//     batch r N1 x y z N2 x y z ...   many bubbles of radius r in one rebuild (seeds in the open, or wedged into borders)
//     randomize sigma [seed]  every bubble's radius x exp(sigma N(0,1)) (ordered foam -> random foam)
//     leak f                  ageing: gas also escapes through outer films at f x the rate (0 = sealed)
//     pop B                   bubble bursts (outer: its air escapes; inner: merges into its biggest neighbour)
//     resize A r              inflate / deflate toward radius r (ramped, volume rate limited)
//     pull B x y z [s]        pull B's centroid toward a point (strength s, default 1); release B ends it
//     release B
//     gather s [x y z]        every bubble drifts toward a point (default: the cluster centre); 0 = off
//     gravity g
//     age k                   foam ageing on (gas diffusion, SolverSettings.Coarsening); 0 = off
//     liftoff                 mirror the foam through the plate and remove it (films meet the plate at 90 degrees,
//                             so dome cluster + reflection is the same equilibrium as the free cluster)
//     callout A[,B] on|off    recorded only: the render's highlight (hl) per frame
//     mark name               recorded only: a scene marker (for timing / captions)
//   end <step|+n>
// Output: <outDir>/cache/m*.bin + index.txt (frames, as render/macro_anim.py reads), events.json (names -> ids, events,
// callouts per frame, markers), film.log, film_end.obj.
public static partial class Program
{
    class FilmEvent { public int Step; public string Line; public string[] W; }

    static int Film(string[] args)
    {
        var CI = CultureInfo.InvariantCulture;
        string script = args[1], od = args[2];
        string cache = Path.Combine(od, "cache");
        if (Directory.Exists(cache)) Directory.Delete(cache, true);
        Directory.CreateDirectory(cache);
        double cell = 0.05, gravity = 0; int every = 10, endStep = -1; bool plate = false;
        var seeds = new List<Tuple<string, Vec3, double>>();
        var evs = new List<FilmEvent>();
        int last = 0;
        Func<string, double> D = s => double.Parse(s, CI);
        foreach (var raw in File.ReadAllLines(script))
        {
            string line = raw.Split('#')[0].Trim();
            if (line.Length == 0) continue;
            var w = line.Split(new[] { ' ', '\t' }, StringSplitOptions.RemoveEmptyEntries);
            switch (w[0])
            {
                case "cell": cell = D(w[1]); break;
                case "frames": every = int.Parse(w[1]); break;
                case "host": plate = w[1] == "plane"; break;
                case "gravity": gravity = D(w[1]); break;
                case "seed": seeds.Add(Tuple.Create(w[1], new Vec3(D(w[2]), D(w[3]), D(w[4])), D(w[5]))); break;
                case "at":
                case "end":
                    int st = w[1].StartsWith("+") ? last + int.Parse(w[1].Substring(1)) : int.Parse(w[1]);
                    last = st;
                    if (w[0] == "end") endStep = st;
                    else evs.Add(new FilmEvent { Step = st, Line = line, W = w.Skip(2).ToArray() });
                    break;
                default: Console.WriteLine("film: unknown line: " + line); return 1;
            }
        }
        if (endStep < 0) endStep = last + 500;
        evs = evs.OrderBy(e => e.Step).ToList();

        var log = new StringBuilder();
        Action<string> say = l => { Console.WriteLine(l); log.AppendLine(l); File.WriteAllText(Path.Combine(od, "film.log"), log.ToString()); };
        HostSurface host = plate ? new PlaneHost(new Vec3(0, 0, 0), new Vec3(0, 0, 1)) : null;
        string info;
        var mesh = MobiusMesher.Build(seeds.Select(s => s.Item2).ToList(), seeds.Select(s => s.Item3).ToList(), cell, out info, host);
        var set = new SolverSettings { Rearrange = true, Gravity = gravity };
        var s0 = new FoamSolver(mesh, set) { Host = host };
        s0.SetTargetRadii(seeds.Select(s => s.Item3).ToList());
        var ids = new Dictionary<string, int>();
        for (int i = 0; i < seeds.Count; i++) ids[seeds[i].Item1] = i + 1;
        var pendingNames = new Queue<string>();     // adds / drops waiting for their region id (assigned in order)
        int knownCount = s0.Mesh.BubbleCount;
        say(string.Format(CI, "film: {0} seeds, cell {1}, {2} events, end step {3}, frame every {4} steps, plate {5}", seeds.Count, cell, evs.Count, endStep, every, plate));

        var frameIdx = new StringBuilder();
        var evJson = new List<string>();
        var calloutNow = new SortedSet<int>();
        var frameCallouts = new List<string>();
        string mark = "";
        var frameMarks = new List<string>();
        var frameHost = new List<int>();
        int frame = 0, ei = 0;
        var sw = System.Diagnostics.Stopwatch.StartNew();
        Func<string, int> Id = n => ids.ContainsKey(n) ? ids[n] : -1;

        for (int step = 0; step <= endStep; step++)
        {
            // resolve names of bubbles that have appeared since the last step
            while (s0.Mesh.BubbleCount > knownCount)
            {
                knownCount++;
                if (pendingNames.Count > 0) { string n = pendingNames.Dequeue(); ids[n] = knownCount; say(string.Format(CI, "  step {0}: {1} is bubble {2}", step, n, knownCount)); }
            }
            // fire due events (an event naming a bubble that doesn't exist yet waits)
            while (ei < evs.Count && evs[ei].Step <= step)
            {
                var e = evs[ei]; var w = e.W; string kind = w[0];
                bool needs = kind == "pop" || kind == "resize" || kind == "pull" || kind == "release";
                if (needs && Id(w[1]) < 0) break;
                if (kind == "callout" && w[1].Split(',').Any(n => Id(n) < 0)) break;
                ei++;
                switch (kind)
                {
                    case "drop":
                        s0.RequestInsertFree(new Vec3(D(w[2]), D(w[3]), D(w[4])), D(w[5])); pendingNames.Enqueue(w[1]); break;
                    case "add":
                        s0.RequestAdd(D(w[5]), 1, true, new Vec3(D(w[2]), D(w[3]), D(w[4]))); pendingNames.Enqueue(w[1]); break;
                    case "batch":
                        {
                            // batch r name x y z name x y z ...: many bubbles in ONE rebuild (a shell of a lattice)
                            double br = D(w[1]); var ats = new List<Vec3>(); var rs = new List<double>();
                            for (int j = 2; j + 3 < w.Length; j += 4) { pendingNames.Enqueue(w[j]); ats.Add(new Vec3(D(w[j + 1]), D(w[j + 2]), D(w[j + 3]))); rs.Add(br); }
                            s0.RequestAddBatch(ats, rs, "film batch"); break;
                        }
                    case "randomize":
                        {
                            // randomize sigma seed: every live bubble's radius x exp(sigma N(0,1)), ramped like resize
                            var rng = new Random(w.Length > 2 ? int.Parse(w[2]) : 1); double sg = D(w[1]);
                            var rr = new List<double>();
                            for (int k = 1; k <= s0.Mesh.BubbleCount; k++)
                            {
                                double g = Math.Sqrt(-2 * Math.Log(1 - rng.NextDouble())) * Math.Cos(2 * Math.PI * rng.NextDouble());
                                rr.Add(s0.IsDead(k) ? 0 : s0.DesiredRadius(k) * Math.Exp(sg * g));
                            }
                            s0.SetDesiredRadii(rr); break;
                        }
                    case "leak": s0.S.OuterLeak = D(w[1]); break;
                    case "pop": s0.RequestPop(Id(w[1])); break;
                    case "resize":
                        {
                            var rr = new List<double>();
                            for (int k = 1; k <= s0.Mesh.BubbleCount; k++) rr.Add(k == Id(w[1]) ? D(w[2]) : s0.DesiredRadius(k));
                            s0.SetDesiredRadii(rr); break;
                        }
                    case "pull":
                        {
                            int k = Id(w[1]); s0.PullTarget[k] = new Vec3(D(w[2]), D(w[3]), D(w[4])); s0.PullOn[k] = true;
                            s0.S.Pull = w.Length > 5 ? D(w[5]) : Math.Max(s0.S.Pull, 1.0); break;
                        }
                    case "release": s0.PullOn[Id(w[1])] = false; break;
                    case "gather":
                        s0.S.Gather = D(w[1]);
                        s0.S.GatherTo = w.Length > 4 ? new Vec3(D(w[2]), D(w[3]), D(w[4])) : ClusterCentre(s0); break;
                    case "gravity": s0.S.Gravity = D(w[1]); break;
                    case "age": s0.S.Coarsening = D(w[1]); break;
                    case "liftoff":
                        s0 = LiftOff(s0, say); host = null; knownCount = s0.Mesh.BubbleCount; break;
                    case "callout":
                        foreach (var n in w[1].Split(',')) { if (w[2] == "on") calloutNow.Add(Id(n)); else calloutNow.Remove(Id(n)); }
                        break;
                    case "mark":
                        // snapshot of the stage that just ended (for checks and keyframe renders)
                        if (mark != "") { Directory.CreateDirectory(Path.Combine(od, "marks")); File.WriteAllText(Path.Combine(od, "marks", string.Format("{0:00000}_{1}.obj", frame, mark)), FoamAnalysis.ToObj(s0.Mesh)); }
                        mark = w[1]; break;
                    default: say("  unknown event: " + e.Line); break;
                }
                evJson.Add(string.Format(CI, "{{\"step\":{0},\"frame\":{1},\"event\":\"{2}\"}}", step, frame, string.Join(" ", w).Replace("\"", "'")));
                say(string.Format(CI, "  step {0} (frame {1}): {2}", step, frame, string.Join(" ", w)));
            }
            if (step % every == 0)
            {
                var m = s0.Mesh;
                string fn = string.Format("m{0:00000}.bin", frame);
                using (var bw = new BinaryWriter(File.Create(Path.Combine(cache, fn))))
                {
                    bw.Write(m.BubbleCount); bw.Write(m.V.Count); bw.Write(m.T.Count);
                    foreach (var v in m.V) { bw.Write((float)v.X); bw.Write((float)v.Y); bw.Write((float)v.Z); }
                    foreach (var t in m.T) { bw.Write(t.A); bw.Write(t.B); bw.Write(t.C); bw.Write((short)t.Neg); bw.Write((short)t.Pos); }
                }
                var mn = new Vec3(double.MaxValue, double.MaxValue, double.MaxValue); var mx = mn * -1;
                foreach (var v in m.V) { mn = Vec3.Min(mn, v); mx = Vec3.Max(mx, v); }
                frameIdx.AppendLine(string.Format(CI, "{0} {1} {2} {3} {4} {5} {6} {7}", frame, fn, mn.X, mn.Y, mn.Z, mx.X, mx.Y, mx.Z));
                File.WriteAllText(Path.Combine(cache, "index.txt"), frameIdx.ToString());
                frameCallouts.Add("[" + string.Join(",", calloutNow) + "]");
                frameMarks.Add("\"" + mark + "\"");
                frameHost.Add(host != null ? 1 : 0);
                frame++;
            }
            if (step % 500 == 0)
                say(string.Format(CI, "  step {0}: {1} bubbles ({2} dead), {3} tris, area {4:F3}, {5} rearrangements, {6:F0} s",
                    step, s0.Mesh.BubbleCount, s0.DeadBubbles.Count, s0.Mesh.T.Count, s0.Area, s0.Rearrangements, sw.Elapsed.TotalSeconds));
            if (step < endStep) { s0.Step(); foreach (var l in s0.RearrangeLog) if (l.Contains("refused") || l.Contains("pop") || l.Contains("contact") || l.Contains("land")) say("    " + l); s0.RearrangeLog.Clear(); }
        }
        if (ei < evs.Count) say("  WARNING: " + (evs.Count - ei) + " events never fired (named bubble never appeared?): " + evs[ei].Line);
        var json = new StringBuilder("{\n");
        json.Append("\"names\": {" + string.Join(", ", ids.Select(kv => "\"" + kv.Key + "\": " + kv.Value)) + "},\n");
        json.Append(string.Format(CI, "\"frame_every\": {0}, \"frames\": {1},\n", every, frame));
        json.Append("\"events\": [\n  " + string.Join(",\n  ", evJson) + "\n],\n");
        json.Append("\"callouts\": [" + string.Join(",", frameCallouts) + "],\n");
        json.Append("\"marks\": [" + string.Join(",", frameMarks) + "],\n");
        json.Append("\"plate\": [" + string.Join(",", frameHost) + "]\n}\n");
        File.WriteAllText(Path.Combine(od, "events.json"), json.ToString());
        File.WriteAllText(Path.Combine(od, "film_end.obj"), FoamAnalysis.ToObj(s0.Mesh));
        Directory.CreateDirectory(Path.Combine(od, "marks"));
        File.WriteAllText(Path.Combine(od, "marks", string.Format("{0:00000}_{1}.obj", frame, mark)), FoamAnalysis.ToObj(s0.Mesh));
        foreach (var l in FoamAnalysis.Report(s0).Split('\n').Skip(1).Take(3)) say("    " + l);
        say(string.Format(CI, "film done: {0} frames, {1:F0} s", frame, sw.Elapsed.TotalSeconds));
        return 0;
    }

    static Vec3 ClusterCentre(FoamSolver s)
    {
        var c = new Vec3(0, 0, 0); int n = 0;
        foreach (var v in s.Mesh.V) { c = c + v; n++; }
        return n > 0 ? c * (1.0 / n) : c;
    }

    // Mirror the foam through the plate z = 0 and continue without it. Footprints (film-on-plate) are dropped, every other
    // triangle gets a reflected copy (orientation swapped so its normal still points out of Neg), vertices on the plate are
    // shared. Each bubble's volume doubles; targets follow.
    static FoamSolver LiftOff(FoamSolver s, Action<string> say)
    {
        var m = s.Mesh; var nm = new FoamMesh { BubbleCount = m.BubbleCount };
        double eps = 1e-6 * Math.Max(1e-9, s.TargetEdge);
        var map = new int[m.V.Count];
        nm.V.AddRange(m.V);
        for (int i = 0; i < m.V.Count; i++)
        {
            var v = m.V[i];
            if (Math.Abs(v.Z) <= eps) { map[i] = i; nm.V[i] = new Vec3(v.X, v.Y, 0); }
            else { map[i] = nm.V.Count; nm.V.Add(new Vec3(v.X, v.Y, -v.Z)); }
        }
        int dropped = 0;
        foreach (var t in m.T)
        {
            if (FoamMesh.IsSolid(t)) { dropped++; continue; }
            nm.T.Add(t);
            nm.T.Add(new FoamTri(map[t.A], map[t.C], map[t.B], t.Neg, t.Pos));
        }
        var dead = new HashSet<int>(s.DeadBubbles);
        var vol = nm.Volumes();
        var radii = new List<double>();
        for (int k = 1; k <= nm.BubbleCount; k++) radii.Add(dead.Contains(k) || !(vol[k] > 0) ? 0 : Math.Pow(3 * vol[k] / (4 * Math.PI), 1.0 / 3));
        var set = s.S; set.Gravity = 0;
        var s2 = new FoamSolver(nm, set);
        s2.SetTargetRadii(radii);
        say(string.Format(CultureInfo.InvariantCulture, "  liftoff: mirrored {0} -> {1} triangles ({2} footprint dropped), {3} bubbles, volumes doubled", m.T.Count, nm.T.Count, dropped, nm.BubbleCount));
        return s2;
    }
}
