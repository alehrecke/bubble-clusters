"""Act D of the geometry primer, appended to an act A+C script: the dodecahedron (an A15 'A' cell) grows into a
Weaire-Phelan foam. The A15 lattice sites within BALL x the cube edge are added around it in two shells (one rebuild
each), every bubble pulled toward its site (scaled by SQUEEZE so the cluster closes up), then released to settle.
Callouts: the dodecahedron C, then one fully surrounded 14-faced cell (a first-shell B site).

usage: python gen_actD.py actAC.txt out.txt [stage_steps] [ball] [pull]
"""
import math, sys

src, out = sys.argv[1], sys.argv[2]
STAGE = int(sys.argv[3]) if len(sys.argv) > 3 else 700
BALL = float(sys.argv[4]) if len(sys.argv) > 4 else 1.15
PULL = float(sys.argv[5]) if len(sys.argv) > 5 else 4.0
SQUEEZE = 0.9
R1 = 0.5 * 2 ** (1 / 3)
aw = (32 * math.pi / 3) ** (1 / 3) * R1          # A15 cube edge: 8 cells of volume 4/3 pi R1^3

lines = [l for l in open(src).read().splitlines() if l.strip()]
endl = [l for l in lines if l.startswith("end")][0]; lines.remove(endl)
t = int([l for l in lines if l.endswith("mark end_actC")][0].split()[1])
lines = [l for l in lines if not l.endswith("mark end_actC")]
L = lines[:]

# names of the 12 first-shell B sites, in gen_actC's order: read the dodecahedron stage's pulls (last pull per name)
pulls = {}
for l in lines:
    w = l.split()
    if len(w) >= 7 and w[2] == "pull" and w[3] != "C": pulls[w[3]] = tuple(float(x) for x in w[4:7])
dstart = [i for i, l in enumerate(lines) if l.endswith("mark dodecahedron")][0]
shell1 = {}
for l in lines[dstart:]:
    w = l.split()
    if len(w) >= 7 and w[2] == "pull" and w[3] != "C": shell1[w[3]] = tuple(float(x) for x in w[4:7])

A = [(0, 0, 0), (.5, .5, .5)]
Bs = [(.25, 0, .5), (.75, 0, .5), (.5, .25, 0), (.5, .75, 0), (0, .5, .25), (0, .5, .75)]
sites = set()
for base in A + Bs:
    for i in range(-2, 3):
        for j in range(-2, 3):
            for k in range(-2, 3):
                p = (base[0] + i, base[1] + j, base[2] + k)
                if math.sqrt(sum(c * c for c in p)) <= BALL + 1e-9: sites.add(tuple(round(c, 4) for c in p))
sites.discard((0, 0, 0))
first = {s for s in sites if abs(math.sqrt(sum(c * c for c in s)) - math.sqrt(.3125)) < 1e-3}
assert len(first) == 12, len(first)
rest = sorted(sites - first, key=lambda s: sum(c * c for c in s))
def X(s, f=1.0): return " ".join(f"{c * aw * f:.4f}" for c in s)
def nm_of(s): return "W" + "".join("pm"[c < 0] + str(abs(int(round(c * 100)))) for c in s)

# map existing names to their first-shell site (nearest direction)
def unit(v): n = math.sqrt(sum(c * c for c in v)); return tuple(c / n for c in v)
own = {}
for nm, p in shell1.items():
    own[nm] = max(first, key=lambda s: sum(a * b for a, b in zip(unit(s), unit(p))))
assert len(set(own.values())) == 12

cut = (math.sqrt(.3125) + BALL) / 2
shells = [rest[:len(rest) // 2], rest[len(rest) // 2:]]   # inner and outer half (distances come in gaps, so split by count)
L.append(f"at {t} mark weaire_phelan")
L.append(f"at {t} pull C 0 0 0 {PULL}")
for nm, s in own.items(): L.append(f"at {t} pull {nm} {X(s, SQUEEZE)} {PULL}")
names = list(own)
for sh in shells:
    L.append(f"at {t} batch {R1:.4f} " + " ".join(f"{nm_of(s)} {X(s)}" for s in sh))
    L += [f"at {t} pull {nm_of(s)} {X(s, SQUEEZE)} {PULL}" for s in sh]
    names += [nm_of(s) for s in sh]
    t += 2 * STAGE
L += [f"at {t} release {nm}" for nm in ["C"] + names]
t += 2 * STAGE
# a fully surrounded 14-faced cell: the first-shell B site whose own neighbours are all inside the ball
b14 = [nm for nm, s in own.items()][0]
L += [f"at {t} mark wp_cells", f"at {t} callout C on", f"at {t + STAGE} callout {b14} on", f"at {t + 3 * STAGE} callout C,{b14} off"]
t += 3 * STAGE
L += [f"at {t} mark end_actD", f"end +{STAGE // 2}"]
open(out, "w").write("\n".join(L) + "\n")
print(f"{len(L)} lines; shells {len(shells[0])} + {len(shells[1])} new sites (total bubbles {1 + 12 + len(rest)}); aw {aw:.3f}; 14-cell callout {b14}; ends {t}")
