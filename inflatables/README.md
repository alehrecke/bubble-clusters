# Inflatables (Pneuhaus → Inflatables)

Target surface → flat pattern of welds → inflated preview, for **two flat sheets welded together along lines**. An inflated tube keeps
its length but gets narrower (a flat tube of width w becomes 2w/π), so the direction and spacing of the tubes bends the flat sheet.

**Status (2026-12-14): passes the offline checks; not yet run in Grasshopper, and not yet compared with a physical sample.**

## Wiring

`Target → Inflatable Flatten → (Inflatable Refine) → Weld Pattern → Inflate`

| Component | Does | Time |
|---|---|---|
| **Inflatable Flatten** | Surface / brep / SubD / mesh → flat sheet + tube directions. Green = reachable, red = too curved for tubes. Closed shapes need `Cuts`. `Guide` curves steer the tubes. | 1–4 s |
| **Inflatable Refine** | Optional. Inflates, measures the miss, aims past it, repeats; keeps the best round. Edge held. | 10–30 s a round |
| **Weld Pattern** | Weld lines (forking where needed), air passages, perimeter weld, cut line, inlet. Flat, full size, world XY. | ~1 s |
| **Inflate** | The shape the sheets settle into, live, coloured by distance from the target. | 10–60 s |
| **Test Strip** | A strip of one pattern with four measuring marks, to weld, inflate and measure. Predicts the result. | instant |
| **Calibrate Pattern** | Measured strips -> Calibration for Inflatable Flatten (patterns), or TubeRatio (tubes). | instant |
| **Export Pattern** | DXF (model units) + SVG (mm), one layer per job, registration crosses, label. Never overwrites. | instant |
| **Pattern From Curves** | Your own drawn outline + weld lines → something Inflate can run. Good for test strips. | instant |

Every fabrication choice is an input: spacing, weld width, constant or varying welds, passages, seam allowance, pressure, sheet stiffness
and weight. 0 means the default (4 in spacing, weld = spacing / 8). Lengths are in document units; pressure psi, stiffness lbf/in, weight oz/yd².

## What to expect (measured in the checks, 4 in spacing, 70–120 in pieces)

Average miss, as a share of what a plain flat sheet would miss by:

| Target | Edge held, first try | Held + Refine | Edge free |
|---|---|---|---|
| Saddle | 3% | 2% | 89% |
| Shallow dome (69 across, 11 high) | 82% | 22% | 97% |
| Two bumps | 45% | 25% | 112% |

- **Hold the edge.** Inflated tubes want to be straight, and with a free edge that wins over the pattern. The 2021 paper also ran its
  architectural examples with a fixed boundary. The fix for free-standing pieces is wavy or dashed welds (2024 paper), not built yet.
- **Curvature limit:** with the default welds the sheet shrinks 18–32% across the tubes. A hemisphere in one piece is out of reach (67% of it is).
- Finer spacing follows curves better, at the price of more welding and slower previews.

## Repeating patterns (2024 method, branch `worktree-homogenized`, in progress)

`Pattern` input on Inflatable Flatten: `tubes` (default, 2021) or a constant-width pattern: `dashed`, `wavy` (parallel wavy lines, the
paper's "cosine"), `cosine` (tubes pinched into beads, our own variant). Weld Pattern, Refine and Inflate pick it up automatically.

How: each tile is inflated as a 4 x 4 patch and measured in its middle 2 x 2 cells (straight tubes: 0.681 vs theory 0.682). Results are in
`core/TileTables.cs`, made by `bash inflatables/check/run.sh tilelib <out> inflatables/core/TileTables.cs` (about 10 min). The flattener
aims for the nearest stretch pair the family can make (`TileSet.Project`); welds are laid out with two stripe fields as texture coordinates
(`core/TilePattern.cs`). Written from the paper. Their code was read for pattern definitions only; it has no licence, so none is copied.

Each tile also gets a bending stiffness along and across its lines: the inflated thickness squared (tension at a lever arm), with welds as
hinges (fibres in series along a direction, side by side across it; the mean of both bounds). Straight tubes come out 87:1, long dashes 4:1,
wavy 3:1, 45-degree dashes and beads 1:1. The flattener penalises curvature along each tile direction times that stiffness, so it picks
parameters that bend where the target curves (the paper's bending term, simplified). Pockets the line ends can't reach get a passage through
the thinnest weld next to them (`WeldPattern.Bridge`), so every pattern is one air space.

Measured (`run.sh tiles`), average miss as a share of a flat sheet's, edge held / free:

| Target | tubes | dashed | wavy | cosine |
|---|---|---|---|---|
| Shallow dome | 82 / 85% | 53 / 48% | **34 / 46%** | 65 / 81% |
| Steep dome | 48 / 97% | 35 / 110% | **30 / 47%** | 43 / 107% |
| Saddle | **3** / 86% | 10 / **35%** | 6 / 92% | 6 / 44% |
| Two bumps | 45 / 94% | 38 / 90% | **26 / 68%** | 41 / 69% |

Wavy is the best all-rounder; dashed or cosine for saddles with a free edge. Pattern flattening takes 15-40 s (tubes 2 s).
With Refine, edge held: dome dashed 17% (before the bending term; tubes 22%). With a free edge, Refine still diverges.
Not yet: an automatic choice of family per shape, elliptic holes, faster pattern flattening.

## Calibrate to a material

1. **Test Strip**: pick the Pattern and its Params (a few settings across the range you expect to use), same Spacing and WeldWidth as the
   design. Export it with its Marks wired into **Export Pattern**, weld, mark the four points.
2. Inflate to working pressure. Measure the straight distance between the marks (a ruler laid over the strip, not a tape over the bumps):
   Along = average of 1-2 and 4-3, Across = average of 1-4 and 2-3, each inflated / flat.
3. **Calibrate Pattern**: one entry per strip in Param1 (Param2 for dashed), Along, Across. Wire Calibration into **Inflatable Flatten**.
   The Info shows measured vs predicted per strip. Straight tubes: put Across in, take TubeRatio out.

Simulated strips (6 x 4 tiles) land within 3% of the library, so a bigger gap than that is the material talking.
See `ROADMAP.md` for what comes next.

## Code

`core/` is pure C# 7.3 with no Rhino types. Bump `Infl.Build` (`plugin/InflatablesShared.cs`) with every change that will be run in Rhino.

- `SparseChol.cs`: sparse Cholesky (nested dissection by coordinates), L-BFGS with a preconditioner.
- `Geo.cs`: triangle mesh, cutting, Delaunay, closest point.
- `Flattener.cs`: the 2021 paper's flattening energy (section 5), seven starting layouts, best kept.
- `WeldPattern.cs`: stripe pattern solved on a grid; each weld is where a signed field is positive, so passages and round ends are edits to that field.
- `InflateSim.cs`: pressure + tension-field membrane (wrinkles, never compresses) + optional weight. Very stiff sheets are softened to 0.4% strain.
- `Refiner.cs`: springback compensation. Our own shortcut, **not** the paper's optimisation, which moves every weld by gradient descent (1–2.5 h a shape).

`bash inflatables/check/run.sh [all|maths|flat|pattern|inflate] [outDir]` runs the checks without Rhino and writes PNGs to `check/out/`.
Also `refine|sweep|diagnose <outDir> <shape>`. Known answers checked: straight tubes shrink to 0.680 (theory 0.682); gradients against
finite differences; inches and millimetres agree.

## Not done

Wavy / dashed / perforated welds (2024); several pattern pieces joined after cutting; collisions between tubes; automatic cuts; weld strength
and peeling; woven fabric being stretchier on the bias.

## Sources

- Panetta, Isvoranu, Chen, Siéfert, Roman, Pauly, *Computational Inverse Design of Surface-based Inflatables*, ACM TOG 40(4), 2021. Written from
  the paper; their code (github.com/MeshFEM/Inflatables) is MIT and was not copied.
- Ren, Panetta, Suzuki, Kusupati, Isvoranu, Pauly, *Computational Homogenization for Inverse Design of Surface-based Inflatables*, ACM TOG 43(4), 2024.
  Their code has no licence: don't copy from it.
- Knöppel, Crane, Pinkall, Schröder, *Stripe Patterns on Surfaces*, ACM TOG 34(4), 2015.
- Vault: `Knowledge/wiki/concepts/meshfem-inflatables-summary.md`, `homogenized-inflatables-summary.md`.
