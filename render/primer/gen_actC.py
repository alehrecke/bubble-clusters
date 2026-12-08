"""Act C of the geometry primer, appended to an act A script (gen_actA.py output):
lifted heptagonal prism -> tetrahedron -> cube -> Kelvin (truncated octahedron) -> dodecahedron (a Weaire-Phelan A cell).

usage: python gen_actC.py actA.txt out.txt [stage_steps] [pull]
Bubble radius after lift-off: the domes had the volume of a sphere of R = 0.5, mirrored -> 2x volume -> R1 = 0.5 * 2^(1/3).
Ring bubble Ni sits at angle 2 pi i / 7 (gen_actA's heptagon). Pull targets are bubble centroids; the pulls are released
for the last third of each stage so every shape settles to its own equilibrium.
"""
import math, sys, itertools

src, out = sys.argv[1], sys.argv[2]
STAGE = int(sys.argv[3]) if len(sys.argv) > 3 else 700
PULL = float(sys.argv[4]) if len(sys.argv) > 4 else 4.0
DROPIN = 0.8                           # dropped bubbles are pulled this far inside their slot, so they press into the centre
R1 = 0.5 * 2 ** (1 / 3)

lines = [l for l in open(src).read().splitlines() if l.strip()]
endl = [l for l in lines if l.startswith("end")][0]; lines.remove(endl)
lift = int([l for l in lines if l.endswith("mark liftoff")][0].split()[1])
t = lift + STAGE                      # lifted prism holds for one stage
L = lines[:]
pos = {f"N{i}": (math.cos(2 * math.pi * i / 7), math.sin(2 * math.pi * i / 7), 0.0) for i in range(7)}  # unit directions
def P(v, d): return f"{v[0] * d:.4f} {v[1] * d:.4f} {v[2] * d:.4f}"
def unit(v): n = math.sqrt(sum(c * c for c in v)); return tuple(c / n for c in v)

def stage(name, moves, drops=(), centre=None, pops=(), popgap=40):
    """moves: name -> (dir, dist); drops: (name, dir, dist, from_dist); centre: radius for C"""
    global t
    L.append(f"at {t} mark {name}")
    for i, p in enumerate(pops): L.append(f"at {t + i * popgap} pop {p}"); pos.pop(p, None)
    t0 = t + len(pops) * popgap
    for nm, (v, d) in moves.items(): L.append(f"at {t0} pull {nm} {P(v, DROPIN * d)} {PULL}"); pos[nm] = v
    for nm, v, d, d0 in drops:
        L.append(f"at {t0} drop {nm} {P(v, d0)} {R1:.4f}"); L.append(f"at {t0} pull {nm} {P(v, DROPIN * d)} {PULL}"); pos[nm] = v
    L.append(f"at {t0} pull C 0 0 0 {PULL}")               # hold the centre at the origin (it drifts toward the lower neighbours)
    if centre: L.append(f"at {t0} resize C {centre:.4f}")
    L.append(f"at {t0 + STAGE // 2} callout C on")
    L.extend([f"at {t0 + STAGE * 2 // 3} release {nm}" for nm in ["C"] + list(moves) + [d[0] for d in drops]])
    L.append(f"at {t0 + STAGE - 20} callout C off")
    t = t0 + STAGE

def hungarian(cost):
    """min-cost assignment, rows <= cols; returns col for each row"""
    n, m = len(cost), len(cost[0]); INF = float("inf")
    u = [0] * (n + 1); v = [0] * (m + 1); p = [0] * (m + 1); way = [0] * (m + 1)
    for i in range(1, n + 1):
        p[0] = i; j0 = 0; minv = [INF] * (m + 1); used = [False] * (m + 1)
        while True:
            used[j0] = True; i0 = p[j0]; delta = INF; j1 = 0
            for j in range(1, m + 1):
                if not used[j]:
                    cur = cost[i0 - 1][j - 1] - u[i0] - v[j]
                    if cur < minv[j]: minv[j] = cur; way[j] = j0
                    if minv[j] < delta: delta = minv[j]; j1 = j
            for j in range(m + 1):
                if used[j]: u[p[j]] += delta; v[j] -= delta
                else: minv[j] -= delta
            j0 = j1
            if p[j0] == 0: break
        while True:
            j1 = way[j0]; p[j0] = p[j1]; j0 = j1
            if j0 == 0: break
    res = [0] * n
    for j in range(1, m + 1):
        if p[j]: res[p[j] - 1] = j - 1
    return res

# 1. tetrahedron: keep N0, N2, N5 (roughly 120 deg apart), pop the rest, one bubble on top, centre deflates (encloses at 0.6x)
low = -1 / 3; s = math.sqrt(1 - low * low)
dT = R1 * 1.6 * 0.95
tet = {nm: (unit((s * math.cos(a), s * math.sin(a), low)), dT) for nm, a in (("N0", 0), ("N2", 2 * math.pi / 3), ("N5", 4 * math.pi / 3))}
stage("tetrahedron", tet, drops=[("T", (0, 0, 1), dT, dT + 1.4 * R1)], centre=0.5 * R1, pops=["N1", "N3", "N4", "N6"])

# 2. cube: the four go to octahedron vertices, two more bubbles, centre 0.7x
dC = R1 * 1.7 * 0.95
cube = {"T": ((0, 0, 1), dC), "N0": ((1, 0, 0), dC), "N2": ((0, 1, 0), dC), "N5": ((0, -1, 0), dC)}
stage("cube", cube, drops=[("E", (-1, 0, 0), dC, dC + 1.4 * R1), ("B", (0, 0, -1), dC, dC + 1.4 * R1)], centre=0.55 * R1)

# 3. Kelvin: BCC first shell around an equal centre (a = (8 pi / 3)^(1/3) R; 6 at a, 8 at sqrt(3)/2 a)
a = (8 * math.pi / 3) ** (1 / 3) * R1
kel = {nm: (pos[nm], a) for nm in ("T", "N0", "N2", "N5", "E", "B")}
corners = [(sx, sy, sz) for sx in (1, -1) for sy in (1, -1) for sz in (1, -1)]
stage("kelvin", kel, drops=[(f"K{i}", unit(c), math.sqrt(3) / 2 * a, a + 1.6 * R1) for i, c in enumerate(corners)], centre=R1)

# 4. dodecahedron: the 12 B sites around an A site of A15 (Weaire-Phelan), pop the 2 bubbles that fit worst
aw = (32 * math.pi / 3) ** (1 / 3) * R1          # A15 cube edge for 8 equal cells of R1
B = [(sx * .25, 0, sz * .5) for sx in (1, -1) for sz in (1, -1)] + [(sx * .5, sy * .25, 0) for sx in (1, -1) for sy in (1, -1)] \
    + [(0, sy * .5, sz * .25) for sy in (1, -1) for sz in (1, -1)]
dW = math.sqrt(.25 ** 2 + .5 ** 2) * aw
names = list(pos)
cost = [[sum((x - y) ** 2 for x, y in zip(unit(b), pos[nm])) for nm in names] for b in B]
asg = hungarian(cost)
keep = {names[j] for j in asg}
pops = [nm for nm in names if nm not in keep]
stage("dodecahedron", {names[j]: (unit(B[i]), dW) for i, j in enumerate(asg)}, pops=pops)

L.append(f"at {t} mark end_actC")
L.append(f"end +{STAGE}")
open(out, "w").write("\n".join(L) + "\n")
print(len(L), "lines; act C", lift, "->", t, "; dodeca pops", pops, f"; R1 {R1:.3f} tetra d {dT:.3f} cube d {dC:.3f} kelvin a {a:.3f} WP d {dW:.3f}")
