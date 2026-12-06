# Bubble viewer (2026-12-06)

Optional live view of headless `bubbleplot` solves + a sketch/notes layer that Claude can read. Standard library only.

```
python viewer/server.py                 # http://localhost:8765 ; --editions <dir> --port <n>
```

- **Live 3D**: solve with `--watch` and each seed writes `editions/<group>/<run>/watch/<seed>.json` every ~3 s
  (Plateau border segments + step / area / triangles / stage). The page polls, redraws, and plots area per snapshot
  (flat line = converged). Drag = orbit, wheel = zoom, double-click = reset. Costs the solve ~1-2%.
- **Previews + sketch**: any run's PNGs. Pen (4 colours), numbered pins with notes, erase/undo, tags (keep / reject /
  plot this / denser ...), free note. "Save feedback" writes `<run>/feedback/<stamp>.json` (strokes and pins in 0..1
  image fractions) + `_overlay.png` + `_composite.png`. Tell Claude "read my notes" and it reads that folder.

Fast exploration loop:

```
bubbleplot bed --quad --draft --watch --seeds 3401-3412 --count 120     # 3 draft pages, watch them settle
# sketch / tag the pages in the viewer, then the full solve of the picked four:
bubbleplot bed --quad --seeds 3403,3407,3408,3411 --count 120
```

`--draft`: 60k-triangle budget (`--budget N`), 300-step relax minimum, no settle pass; output in `bedquad_<a>-<b>_draft/`.
`--jobs N` caps parallel solves (default 4).
