"""Contact sheet of bed runs: each run's A3 quad PNG cropped to the seed's quadrant (top-left), labelled.
usage: sheet.py <out.png> <cols> label=folder [label=folder ...]   (folders under editions/studies)"""
import sys, os, glob
from PIL import Image, ImageDraw, ImageFont
S = "D:/AUGBOT/Pneuhaus/Tools/bubble-clusters/editions/studies"
out, cols = sys.argv[1], int(sys.argv[2])
items = [a.split("=", 1) for a in sys.argv[3:]]
tiles = []
for label, folder in items:
    pngs = [p for p in glob.glob(os.path.join(S, folder, "a3_bedquad_*.png")) if "plotter" not in p]
    if not pngs:
        print("missing", folder); continue
    im = Image.open(pngs[0]).convert("RGB")
    w, h = im.size
    q = im.crop((0, 0, w // 2, h // 2))
    q.thumbnail((520, 520))
    log = os.path.join(S, folder, "run.log")
    note = ""
    if os.path.exists(log):
        L = open(log, encoding="utf8", errors="replace").read().splitlines()
        fb = [l for l in L if "foam bed" in l]
        st = [l for l in L if "  settle: " in l]
        dn = [l for l in L if "done:" in l]
        ag = [l for l in L if "aged:" in l]
        if fb: note += fb[0].split("bubbles")[0].split(":")[-1].strip() + " bubbles"
        if ag: note += ", aged to " + ag[0].split("->")[1].split("bubbles")[0].strip()
        import re
        ts = [float(m.group(1)) for l in L for m in [re.search(r"\[\s*([\d.]+) s\]", l)] if m]
        if not ts:   # run.log written by bubbleplot itself: wall clock HH:MM:SS per line
            hms = [l[:8] for l in L if re.match(r"\d\d:\d\d:\d\d ", l)]
            if len(hms) > 1:
                sec = lambda s: int(s[:2]) * 3600 + int(s[3:5]) * 60 + int(s[6:8])
                ts = [(sec(hms[-1]) - sec(hms[0])) % 86400]
        if ts: note += f", {max(ts) / 60:.0f} min"
        if st: note += ", " + ("clean" if "clean" in st[-1] else "pinched")
    t = Image.new("RGB", (q.width, q.height + 44), (241, 237, 226))
    t.paste(q, (0, 44))
    d = ImageDraw.Draw(t)
    try: f = ImageFont.truetype("arial.ttf", 17); f2 = ImageFont.truetype("arial.ttf", 13)
    except OSError: f = f2 = ImageFont.load_default()
    d.text((8, 4), label, fill=(30, 30, 30), font=f)
    d.text((8, 25), note, fill=(90, 90, 90), font=f2)
    tiles.append(t)
rows = (len(tiles) + cols - 1) // cols
tw, th = max(t.width for t in tiles), max(t.height for t in tiles)
sheet = Image.new("RGB", (cols * tw + (cols + 1) * 10, rows * th + (rows + 1) * 10), (255, 255, 255))
for i, t in enumerate(tiles):
    sheet.paste(t, (10 + (i % cols) * (tw + 10), 10 + (i // cols) * (th + 10)))
sheet.save(out); print("wrote", out, sheet.size)
