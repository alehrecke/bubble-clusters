r"""Bubble-clusters live viewer + sketch feedback (2026-12-06). Standard library only.

    python viewer/server.py [--editions <dir>] [--port 8765]      then open http://localhost:8765

 - /api/runs              runs under editions/{renders,studies,galleries,animations}: watch snapshots (from bubbleplot --watch),
                          preview PNGs, feedback count; newest first
 - /files/<rel path>      any file under editions/ (snapshots, previews)
 - POST /api/feedback     {run, image, note, tags, pins, strokes, overlay, composite} -> <run>/feedback/<stamp>.json
                          + <stamp>_overlay.png (sketch only) + <stamp>_composite.png (sketch on the preview)
 - /api/feedback?run=..   saved feedback for a run
Claude reads <run>/feedback/*_composite.png and the .json when Augie says "look at my notes".
"""
import argparse, base64, json, os, re, time
from http.server import ThreadingHTTPServer, BaseHTTPRequestHandler
from urllib.parse import urlparse, parse_qs, unquote

HERE = os.path.dirname(os.path.abspath(__file__))
ap = argparse.ArgumentParser()
ap.add_argument("--editions", default=os.path.join(HERE, "..", "editions"))
ap.add_argument("--port", type=int, default=8765)
A = ap.parse_args()
ROOT = os.path.realpath(A.editions)
GROUPS = ("renders", "studies", "galleries", "animations")
PROF = re.compile(r'"(r?prof)":(\{[^}]*\})')
RESID = re.compile(r'"residual":([-+\dE.]+)')
HEAD = re.compile(r'"seed":(\d+),"stage":"([^"]*)","step":(\d+),"area":([\d.]+),"tris":(\d+),"bubbles":(\d+),"rearrangements":(\d+),"time":"([^"]*)"')


def safe(rel):
    p = os.path.realpath(os.path.join(ROOT, rel))
    if not (p == ROOT or p.startswith(ROOT + os.sep)): raise PermissionError(rel)
    return p


def runs():
    out = []
    for g in GROUPS:
        gd = os.path.join(ROOT, g)
        if not os.path.isdir(gd): continue
        for name in os.listdir(gd):
            d = os.path.join(gd, name)
            if not os.path.isdir(d): continue
            watch = []
            wd = os.path.join(d, "watch")
            if os.path.isdir(wd):
                for f in sorted(os.listdir(wd)):
                    if not f.endswith(".json"): continue
                    fp = os.path.join(wd, f)
                    try:
                        with open(fp, encoding="utf8") as fh: head = fh.read(4000)
                        m = HEAD.search(head)
                    except OSError: m = None
                    if m:
                        w = dict(file=f"{g}/{name}/watch/{f}", seed=int(m[1]), stage=m[2], step=int(m[3]), area=float(m[4]),
                                 tris=int(m[5]), bubbles=int(m[6]), rearr=int(m[7]), time=m[8], mtime=os.path.getmtime(fp))
                        for k, js in PROF.findall(head):   # per-stage seconds (bubbleplot since 2026-12-06)
                            try: w[k] = json.loads(js)
                            except ValueError: pass
                        r = RESID.search(head)
                        if r: w["residual"] = float(r[1])
                        watch.append(w)
            pngs = sorted(f for f in os.listdir(d) if f.lower().endswith(".png"))
            fbd = os.path.join(d, "feedback")
            nfb = len([f for f in os.listdir(fbd) if f.endswith(".json")]) if os.path.isdir(fbd) else 0
            logp = os.path.join(d, "run.log")
            runlog = []
            if os.path.exists(logp):
                try:
                    with open(logp, encoding="utf8", errors="replace") as fh: runlog = fh.read().splitlines()[-60:]
                except OSError: pass
            if not watch and not pngs: continue
            mt = max([os.path.getmtime(d)] + [w["mtime"] for w in watch] + [os.path.getmtime(os.path.join(d, p)) for p in pngs])
            out.append(dict(run=f"{g}/{name}", group=g, name=name, mtime=mt, watch=watch,
                            images=[f"{g}/{name}/{p}" for p in pngs], feedback=nfb, log=runlog))
    out.sort(key=lambda r: -r["mtime"])
    return out


class H(BaseHTTPRequestHandler):
    def log_message(self, *a): pass

    def send(self, code, body, ctype="application/json"):
        if isinstance(body, (dict, list)): body = json.dumps(body).encode()
        elif isinstance(body, str): body = body.encode()
        self.send_response(code); self.send_header("Content-Type", ctype); self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body))); self.end_headers(); self.wfile.write(body)

    def do_GET(self):
        u = urlparse(self.path)
        try:
            if u.path in ("/", "/index.html"):
                return self.send(200, open(os.path.join(HERE, "index.html"), "rb").read(), "text/html; charset=utf-8")
            if u.path == "/api/runs": return self.send(200, runs())
            if u.path == "/api/feedback":
                run = parse_qs(u.query).get("run", [""])[0]; fd = os.path.join(safe(run), "feedback"); res = []
                if os.path.isdir(fd):
                    for f in sorted(os.listdir(fd)):
                        if f.endswith(".json"):
                            j = json.load(open(os.path.join(fd, f), encoding="utf8")); j.pop("strokes", None); res.append(j)
                return self.send(200, res)
            if u.path.startswith("/files/"):
                p = safe(unquote(u.path[7:]))
                if not os.path.isfile(p): return self.send(404, {"error": "not found"})
                ct = {".png": "image/png", ".jpg": "image/jpeg", ".json": "application/json", ".svg": "image/svg+xml"}.get(os.path.splitext(p)[1].lower(), "application/octet-stream")
                return self.send(200, open(p, "rb").read(), ct)
            self.send(404, {"error": "not found"})
        except PermissionError: self.send(403, {"error": "outside editions"})

    def do_POST(self):
        if urlparse(self.path).path != "/api/feedback": return self.send(404, {"error": "not found"})
        try:
            j = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0))))
            fd = os.path.join(safe(j["run"]), "feedback"); os.makedirs(fd, exist_ok=True)
            stamp = time.strftime("%Y-%m-%d_%H%M%S"); base = os.path.join(fd, stamp)
            for key in ("overlay", "composite"):
                data = j.pop(key, None)
                if data and data.startswith("data:image/png;base64,"):
                    open(f"{base}_{key}.png", "wb").write(base64.b64decode(data.split(",", 1)[1]))
            j["saved"] = stamp
            json.dump(j, open(base + ".json", "w", encoding="utf8"), indent=1)
            self.send(200, {"ok": True, "saved": os.path.relpath(base, ROOT).replace(os.sep, "/")})
        except (KeyError, ValueError, PermissionError) as e: self.send(400, {"error": str(e)})


if __name__ == "__main__":
    print(f"bubble viewer: http://localhost:{A.port}  (editions: {ROOT})", flush=True)
    ThreadingHTTPServer(("127.0.0.1", A.port), H).serve_forever()
