using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Text;

// Live viewer snapshots (2026-12-06): `--watch` makes every solve write <runDir>/watch/<seed>.json every few
// seconds while it relaxes: the Plateau border network as 3D segments (border = edge of 3+ films, or a film
// meeting a footprint), plus step / area / triangles / stage. viewer/server.py serves these to the browser
// viewer, which redraws as the file changes. Borders only, so it costs ~1-2% of the solve.
public static class Watch
{
    static readonly CultureInfo CI = CultureInfo.InvariantCulture;

    // A hook for Edition.Relax (and anything else that calls Edition.Snap): writes at most every `minSeconds`.
    public static Action<FoamSolver, string> For(string runDir, int seed, double minSeconds = 3)
    {
        string dir = Path.Combine(runDir, "watch");
        Directory.CreateDirectory(dir);
        string path = Path.Combine(dir, seed.ToString(CI) + ".json");
        var clock = Stopwatch.StartNew(); double last = -1e9;
        return (s, stage) =>
        {
            bool force = stage != "relax";
            if (!force && clock.Elapsed.TotalSeconds - last < minSeconds) return;
            last = clock.Elapsed.TotalSeconds;
            try { Write(s, path, seed, stage); } catch (IOException) { }   // the viewer may be reading it: skip one
        };
    }

    public static void Write(FoamSolver s, string path, int seed, string stage)
    {
        var m = s.Mesh;
        var sb = new StringBuilder(1 << 20);
        sb.Append("{\"seed\":").Append(seed).Append(",\"stage\":\"").Append(stage).Append('"');
        sb.Append(",\"step\":").Append(s.Steps).Append(",\"area\":").Append(s.Area.ToString("F4", CI));
        sb.Append(",\"tris\":").Append(m.T.Count).Append(",\"bubbles\":").Append(m.BubbleCount);
        sb.Append(",\"rearrangements\":").Append(s.Rearrangements);
        sb.Append(",\"time\":\"").Append(DateTime.Now.ToString("HH:mm:ss", CI)).Append('"');
        // profile: seconds per solver stage (and inside rebuilds), for the viewer's time bar
        Action<string, SolverProfile> prof = (name, pr) =>
        {
            sb.Append(",\"").Append(name).Append("\":{");
            bool f1 = true;
            foreach (var kv in pr.Seconds)
            {
                if (!f1) sb.Append(',');
                f1 = false;
                sb.Append('"').Append(kv.Key).Append("\":").Append(kv.Value.ToString("F2", CI));
            }
            sb.Append('}');
        };
        prof("prof", s.Prof);
        prof("rprof", s.RebuildProf);
        sb.Append(",\"residual\":").Append(s.Residual.ToString("E3", CI));
        sb.Append(",\"seg\":[");
        bool first = true;
        foreach (var kv in m.EdgeTris())
        {
            if (!m.IsBorder(kv.Value)) continue;
            int a = (int)(kv.Key >> 32), b = (int)(kv.Key & 0xffffffff);
            var p = m.V[a]; var q = m.V[b];
            if (!first) sb.Append(',');
            first = false;
            sb.Append(p.X.ToString("F3", CI)).Append(',').Append(p.Y.ToString("F3", CI)).Append(',').Append(p.Z.ToString("F3", CI)).Append(',')
              .Append(q.X.ToString("F3", CI)).Append(',').Append(q.Y.ToString("F3", CI)).Append(',').Append(q.Z.ToString("F3", CI));
        }
        sb.Append("]}");
        string tmp = path + ".tmp";
        File.WriteAllText(tmp, sb.ToString());
        File.Copy(tmp, path, true); File.Delete(tmp);
    }
}

public static partial class Edition
{
    // Set per solving thread (parallel solves each set their own); Relax calls it after every 200-step block.
    [ThreadStatic] public static Action<FoamSolver, string> Watcher;
    public static void Snap(FoamSolver s, string stage) { var w = Watcher; if (w != null) w(s, stage); }
}
