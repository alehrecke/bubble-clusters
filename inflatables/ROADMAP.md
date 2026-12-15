# Inflatables roadmap

Goal: one workflow from target shape to fabricated two-sheet inflatable, across scales: small RF-welded pieces of complex shape,
up to large fan-inflated double-walled pieces made flat. Status as of 2026-12-15. See `README.md` for what exists.

## 1. Ground it in real materials (highest value)
- [x] **Test strips + calibration** (2026-12-15). `Test Strip` draws a strip of one pattern with four measuring marks;
      `Calibrate Pattern` turns measured inflated / flat ratios into a correction of the tile library (blended between strips)
      or a TubeRatio for straight tubes. `Inflatable Flatten` takes the Calibration. Checked against simulated strips (within 3%).
- [ ] Material presets: a saved calibration per material + pressure (file next to the plugin or in the project), picked by name.
- [ ] Material stretch in the simulation: real sheet stiffness instead of the near-inextensible default (matters for soft TPU at RF scale).
- [ ] **Scan -> compare -> refine**: a scan of the inflated prototype as Refine's reference instead of the simulation. Closes the loop the
      simulation can't; the way from ~30% of a flat sheet's miss to single digits.

## 2. Design in the flat, see it fast
- [ ] **Pattern Field**: paint / sketch pattern strength and direction on the flat sheet (curves, attractors, images) and get a quick
      inflated preview from the tile library (coarse metric-driven shell, about a second). Full Inflate stays for checking.
- [ ] **Wavy-dash family** (amplitude x break-up): one family that contains straight tubes, wavy lines and dashes, so one sheet can blend
      between them and the flattener picks where each goes.
- [ ] Automatic family choice per shape (try each, keep the best).
- [ ] Free-edge Refine: it diverges today. Needs a proper full-scale optimisation (the paper's final step) for free-standing pieces.
- [ ] Faster pattern flattening (15-40 s now; tubes 2 s).

## 3. Small RF-welded pieces
- [ ] Die / electrode output: weld lines offset to electrode outlines, minimum radii, teardrop dash ends (less peeling).
- [ ] Multi-panel designs: cuts that are rejoined, seam allowances, panels nested on sheet stock.
- [ ] Minimum feature checks (weld width vs spacing vs tool).

## 4. Large double-walled pieces
- [ ] Roll-width piecing: seams placed along weld lines; fabric and weld-length estimate linked to the studio estimators.
- [ ] Self-weight and anchors in Refine (design the shape as it will hang); ground contact.
- [ ] Woven fabric: stretchier on the bias; orient the pattern to the warp and measure that in the library.
- [ ] Low-pressure stiffness check: flag where big soft tubes will sag or buckle (wind).

## 5. Tool polish
- [x] **Fabrication export** (2026-12-15): `Export Pattern` writes DXF (R12, model units) and SVG (mm) with layers WELD_LINES,
      WELD_AREAS, PERIMETER_INNER / OUTER, CUT, PASSAGES, INLET, MARKS (registration crosses, label, strip marks). Never overwrites.
- [ ] Presets ("RF small", "fan large") setting spacing, weld width, pressure, material in one go.
- [ ] Elliptic-hole family (perforated, lets light and air through).
- [ ] First real Grasshopper session + a welded sample of each pattern (nothing has been tested in Rhino or built yet).
