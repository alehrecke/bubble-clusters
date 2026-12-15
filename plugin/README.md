# Pneuhaus plugin (Pneuhaus.gha)

The studio's compiled Grasshopper plugin. Everything sits on the **Pneuhaus** tab, one sub-category per tool:

| Sub-category | Components | Source |
|---|---|---|
| **Bubbles** | Bubble Solver, Border Curves, Border Detail, Stream Bed, Bubble Dual, Ring Seed, Ring Struts, Bubble Lattice, Size Field | `core/` + `gh/BubbleEngine.cs` |
| **Inflatables** | Inflatable Flatten, Inflatable Refine, Weld Pattern, Inflate, Pattern From Curves, Test Strip, Calibrate Pattern, Export Pattern | `inflatables/core/`, see `inflatables/README.md` |
| **Physarum** | Physarum Network, Steiner Finder, Network Tubes (beta) | `networks/core/`, see `networks/README.md` |

A new form-finding method or utility gets its own sub-category (the second string after "Pneuhaus" in the component's
`base(...)` call), its pure-C# core in its own folder (added to `BubbleClusters.csproj`), and its components here.

Until 2026-12-08 this was `BubbleClusters.gha`. The plugin GUID (`BubbleClustersInfo.Id`) and every component GUID are
unchanged, so saved definitions still open; the build deletes the old `BubbleClusters.gha` from Libraries so the two
never load together.

The Bubble Solver here is the compiled version of the paste-in script (`gh/BubbleSolver.cs`): same inputs, outputs and
behaviour, built in Release from the same files.

## Build

```
dotnet build plugin -c Release
```
This writes `dist/Pneuhaus.gha` **and copies it to `%APPDATA%\Grasshopper\Libraries\`**, which is where
Grasshopper loads plugins from. Then restart Rhino. (`-p:Install=false` only compiles. Building from a worktree: add `-p:RepoRoot=<main checkout>` so recordings go there.) Needs Rhino 8 at `C:\Program Files\Rhino 8` (net48 build,
referencing RhinoCommon / Grasshopper there).

If Rhino is running, the copy into Libraries can fail because the file is in use (the build prints a warning and
keeps going). Either build with Rhino closed, or, in Rhino, run `GrasshopperDeveloperSettings` and tick "Memory load
*.GHA assemblies using COFF byte arrays" so the file isn't locked.

## Check which build is loaded

The first line of the Bubble Solver's `Info` output is `Bubble Clusters build <date+letter>` (`Settings.Build` in
`gh/BubbleEngine.cs`); Physarum Network's is `PhysarumNetwork build ...` (`PhysarumEngine.Build`). If it's older than expected, there's a stale copy somewhere. Keep exactly one copy:
the one in `%APPDATA%\Grasshopper\Libraries\`. Don't also add `dist/` as a library folder, or Grasshopper finds two.

History: on 2026-10-18 Grasshopper kept loading a copy dragged onto the canvas on 2026-10-16 (Grasshopper had copied it
into Libraries), so rebuilds in `dist/` never arrived. That's why the build now copies straight into Libraries.

## Moving from the script component

Drop the plugin component (**Pneuhaus → Bubbles → Bubble Solver**) next to the script, move the wires across (same
names, same order; `Caps` is an extra output at the end), delete the script. Every input after `Radii` is optional.
