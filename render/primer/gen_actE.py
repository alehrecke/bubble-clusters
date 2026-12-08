"""Act E of the geometry primer, appended to an act A+C+D script: the Weaire-Phelan foam goes random (every bubble gets a
random size, the foam rearranges itself), then ages (gas diffuses from small bubbles to big ones; small ones vanish).
Marks: disorder, plateau (hold: the Plateau's-laws callouts go here), ageing, end_actE.

usage: python gen_actE.py actACD.txt out.txt [stage_steps] [sigma] [kappa] [age_steps] [leak]
"""
import sys

src, out = sys.argv[1], sys.argv[2]
STAGE = int(sys.argv[3]) if len(sys.argv) > 3 else 700
SIGMA = float(sys.argv[4]) if len(sys.argv) > 4 else 0.45
KAPPA = float(sys.argv[5]) if len(sys.argv) > 5 else 0.002
AGE = int(sys.argv[6]) if len(sys.argv) > 6 else 8000
LEAK = float(sys.argv[7]) if len(sys.argv) > 7 else 0.0

lines = [l for l in open(src).read().splitlines() if l.strip()]
endl = [l for l in lines if l.startswith("end")][0]; lines.remove(endl)
t = int([l for l in lines if l.endswith("mark end_actD")][0].split()[1])
L = [l for l in lines if not l.endswith("mark end_actD")]
L += [f"at {t} mark disorder", f"at {t} randomize {SIGMA} 7"]
t += 3 * STAGE
L += [f"at {t} mark plateau"]
t += 2 * STAGE
L += [f"at {t} mark ageing", f"at {t} leak {LEAK}", f"at {t} age {KAPPA}"]
t += AGE
L += [f"at {t} age 0", f"at {t} mark end_actE", f"end +{STAGE}"]
open(out, "w").write("\n".join(L) + "\n")
print(f"{len(L)} lines; act E ends {t + STAGE}")
