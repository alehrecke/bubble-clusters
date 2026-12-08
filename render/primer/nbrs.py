"""For each OBJ given: bubble count, and which bubbles bubble 1 (the centre) shares a wall with. Groups are 'g r<a>_<b>'
(-1 = plate, 0 = outside air)."""
import sys, re, glob, os
for path in sorted(sum((glob.glob(a) for a in sys.argv[1:]), [])):
    pairs = set()
    for line in open(path):
        m = re.match(r"g r(-?\d+)_(-?\d+)", line)
        if m: pairs.add((int(m.group(1)), int(m.group(2))))
    ids = {x for p in pairs for x in p if x > 0}
    nb = sorted({b if a == 1 else a for a, b in pairs if 1 in (a, b) and min(a, b) > 0})
    extra = " +plate" if (-1, 1) in pairs else ""
    extra += " +air" if (0, 1) in pairs else ""
    print(f"{os.path.basename(path):28s} bubbles {len(ids):3d}  centre walls {len(nb):2d}{extra}  {nb}")
