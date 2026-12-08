"""Act A of the geometry primer as a film script: dome -> double -> triangle ... heptagon, then lift-off."""
import math, sys
R = 0.5; rd = 2 ** (1 / 3) * R          # equal bubbles; dome radius
PULL = float(sys.argv[3]) if len(sys.argv) > 3 else 1.0
STAGE = int(sys.argv[2]) if len(sys.argv) > 2 else 700
L = ["cell 0.05", "frames 5", "host plane", "gravity 0.02", f"seed C 0 0 0 {R}"]
def ring(n): return 1.7 * rd * max(1, 1 / (2 * math.sin(math.pi / max(n, 2))))
def pt(n, i, extra=0.0, z=0.3 * rd):
    a = 2 * math.pi * i / max(n, 1); d = ring(n) + extra
    return f"{d * math.cos(a):.4f} {d * math.sin(a):.4f} {z:.4f}"
L += ["at 0 mark dome", f"at {STAGE} mark double", f"at +0 drop N0 {pt(1, 0, 0.25, rd + 0.35)} {R}", f"at +0 pull N0 {pt(1, 0)} {PULL}"]
names = ["N0"]
shapes = {3: "triangle", 4: "square", 5: "pentagon", 6: "hexagon", 7: "heptagon"}
t = STAGE
for n in range(2, 8):
    t += STAGE
    L.append(f"at {t} mark {shapes.get(n, 'two')}")
    for i, nm in enumerate(names): L.append(f"at +0 pull {nm} {pt(n, i)} {PULL}")
    new = f"N{len(names)}"
    L += [f"at +0 drop {new} {pt(n, n - 1, 0.25, rd + 0.35)} {R}", f"at +0 pull {new} {pt(n, n - 1, -0.3 * rd)} {PULL}"]
    names.append(new)
    if n >= 3:
        L.append(f"at +{STAGE // 2} callout C on")
    L += [f"at {t + STAGE * 2 // 3} release {nm}" for nm in names]
    if n >= 3:
        L.append(f"at {t + STAGE - 20} callout C off")
# a 2-ring stage (n=2) only exists to place the second ring bubble: keep it short in the real film
t += STAGE
L += [f"at {t} mark liftoff", "at +0 gravity 0", "at +0 liftoff", f"end +{3 * STAGE}"]
open(sys.argv[1], "w").write("\n".join(L) + "\n")
print(len(L), "lines")
