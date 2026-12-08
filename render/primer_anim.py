r"""Geometry-primer film renderer (2026-12-07): render/macro_anim.py plus what the one-shot film needs.

  harness film <script> <dir>          -> <dir>/cache (frames) + <dir>/events.json (callouts, marks, plate per frame)
  blender --background --factory-startup --python render/primer_anim.py -- <dir> <out dir> [key=value ...]

On top of macro_anim: per-bubble callout tint fading in and out (events.json "callouts", fade = frames of fade);
the plate (a dark glossy floor at z = 0 while "plate" is 1) that turns mirror-sharp over the mirror frames before lift-off,
so its reflection becomes the real lower half; camera angles keyed to the stage marks (CAM below, smoothed); no loop.
keys as macro_anim, plus fade, mirror, hl_alpha, hl_color, plate_rough, drift (deg of azimuth per foam frame).
"""
import bpy, sys, os, math, struct, subprocess, json, time
import numpy as np
from mathutils import Vector

argv = sys.argv[sys.argv.index("--") + 1:]
ADIR, OUT = os.path.abspath(argv[0]), os.path.abspath(argv[1])
P = dict(every=2, res=1280, samples=96, fps=24, size_mm=30.0, lens=100.0, fstop=5.6, focus=0.5, orbit_frames=0, orbit_deg=360.0, fill_cam=0.0, reuse_from="", orbit_rig=0.0, az=35.0, el=22.0,
         key=8.0, rim=40.0, light=1.0, film_min=100.0, film_max=450.0, border=0.004, seed=3.0, look="Punchy", exposure=0.0,
         bg=0.015, follow=1, loop=0, first=0, last=-1, aspect=1.333,
         fade=24, mirror=60, hl_alpha=0.3, hl_color="1.0,0.55,0.15", plate_rough=0.22, plate_spec=0.15, drift=0.03, cam_smooth=40, plateau_marks="plateau")
# camera (azimuth, elevation) per stage mark; between marks it eases (gaussian over cam_smooth foam frames)
CAM = dict(dome=(30, 25), double=(30, 30), two=(25, 45), triangle=(20, 65), square=(20, 65), pentagon=(20, 65),
           hexagon=(20, 65), heptagon=(20, 40), liftoff=(20, 12), tetrahedron=(30, 18), cube=(15, 12), kelvin=(25, 20),
           dodecahedron=(25, 20), weaire_phelan=(30, 25), wp_cells=(30, 25), end_actC=(25, 20), end_actD=(30, 25),
           disorder=(35, 25), plateau=(40, 20), ageing=(50, 25), end_actE=(60, 25))
for kv in argv[2:]:
    k, v = kv.split("=", 1)
    P[k] = type(P[k])(v) if k in P else v
CACHE = os.path.join(ADIR, "cache")
EV = json.load(open(os.path.join(ADIR, "events.json")))
os.makedirs(os.path.join(OUT, "frames"), exist_ok=True)

# ---------- frames ----------
rows = [l.split() for l in open(os.path.join(CACHE, "index.txt")) if l.strip()]
rows = [(int(r[0]), r[1], np.array([float(x) for x in r[2:5]]), np.array([float(x) for x in r[5:8]])) for r in rows]
if P["last"] >= 0: rows = [r for r in rows if r[0] <= P["last"]]
rows = [r for r in rows if r[0] >= P["first"]]
rows = rows[::P["every"]] + ([rows[-1]] if (len(rows) - 1) % P["every"] else [])


def load(fn):
    with open(os.path.join(CACHE, fn), "rb") as f:
        nb, nv, nt = struct.unpack("<iii", f.read(12))
        V = np.frombuffer(f.read(12 * nv), dtype="<f4").reshape(nv, 3).astype(np.float64)
        T = np.frombuffer(f.read(16 * nt), dtype=np.dtype([("a", "<i4"), ("b", "<i4"), ("c", "<i4"), ("n", "<i2"), ("p", "<i2")]))
    F = np.stack([T["a"], T["b"], T["c"]], 1)
    keep = (T["n"] >= 0) & (T["p"] >= 0)                       # drop footprints on a host, if any
    global LAB; LAB = np.stack([T["n"], T["p"]], 1)[keep].astype(int)
    return V, F[keep]


# one transform for the whole sequence: the finished cluster's centre and radius
Vl, Fl = load(rows[-1][1])
C = (Vl.min(0) + Vl.max(0)) / 2
S = P["size_mm"] / 1000 / np.linalg.norm(Vl - C, axis=1).max()
R = P["size_mm"] / 1000

bpy.ops.wm.read_factory_settings(use_empty=True)
sc = bpy.context.scene


def film_material():
    m = bpy.data.materials.new("film"); m.use_nodes = True; N = m.node_tree.nodes; L = m.node_tree.links
    N.clear()
    out = N.new("ShaderNodeOutputMaterial"); pr = N.new("ShaderNodeBsdfPrincipled")
    pr.inputs["Base Color"].default_value = (1, 1, 1, 1); pr.inputs["Roughness"].default_value = 0.0
    pr.inputs["IOR"].default_value = 1.0; pr.inputs["Thin Film IOR"].default_value = 1.33; pr.inputs["Transmission Weight"].default_value = 1.0
    co = N.new("ShaderNodeTexCoord"); mp = N.new("ShaderNodeMapping"); mp.inputs["Location"].default_value = (P["seed"], P["seed"] * 1.7, 0)
    no = N.new("ShaderNodeTexNoise"); no.inputs["Scale"].default_value = 6.0 / R; no.inputs["Detail"].default_value = 6; no.inputs["Distortion"].default_value = 1.5
    sep = N.new("ShaderNodeSeparateXYZ")
    zr = N.new("ShaderNodeMapRange"); zr.inputs[1].default_value = -R; zr.inputs[2].default_value = R; zr.inputs[3].default_value = 1.0; zr.inputs[4].default_value = 0.55
    mul = N.new("ShaderNodeMath"); mul.operation = "MULTIPLY"
    rng = N.new("ShaderNodeMapRange"); rng.inputs[3].default_value = P["film_min"]; rng.inputs[4].default_value = P["film_max"]
    L.new(co.outputs["Object"], mp.inputs["Vector"]); L.new(mp.outputs["Vector"], no.inputs["Vector"])
    L.new(co.outputs["Object"], sep.inputs["Vector"]); L.new(sep.outputs["Z"], zr.inputs[0])
    L.new(no.outputs["Fac"], mul.inputs[0]); L.new(zr.outputs[0], mul.inputs[1])
    L.new(mul.outputs[0], rng.inputs[0]); L.new(rng.outputs[0], pr.inputs["Thin Film Thickness"])
    L.new(pr.outputs[0], out.inputs["Surface"])
    return m


def border_material():
    m = bpy.data.materials.new("border"); m.use_nodes = True
    pr = m.node_tree.nodes["Principled BSDF"]
    pr.inputs["Base Color"].default_value = (1, 1, 1, 1); pr.inputs["Roughness"].default_value = 0.05
    pr.inputs["Transmission Weight"].default_value = 1.0; pr.inputs["IOR"].default_value = 1.33
    return m


FILM, BORD = film_material(), border_material()
# Plateau callout: during the marks in P["plateau_marks"] the borders glow amber (mix factor BGLOW) and the nodes get beads
bn = BORD.node_tree.nodes; bl = BORD.node_tree.links; bout = next(n for n in bn if n.type == "OUTPUT_MATERIAL")
bsrc = bout.inputs["Surface"].links[0].from_socket
bem = bn.new("ShaderNodeEmission"); bem.inputs["Strength"].default_value = 3.0
BGLOW = bn.new("ShaderNodeMixShader"); BGLOW.inputs[0].default_value = 0.0
bl.new(bsrc, BGLOW.inputs[1]); bl.new(bem.outputs[0], BGLOW.inputs[2]); bl.new(BGLOW.outputs[0], bout.inputs["Surface"])
HLC = tuple(float(x) for x in P["hl_color"].split(","))


def callout_material(i):
    """the film with the callout tint mixed over it; MIX[i] (0..1) is the fade, set per frame"""
    m = film_material(); m.name = "callout%d" % i; N = m.node_tree.nodes; L = m.node_tree.links
    out = next(n for n in N if n.type == "OUTPUT_MATERIAL"); src = out.inputs["Surface"].links[0].from_socket
    pr = N.new("ShaderNodeBsdfPrincipled"); pr.inputs["Base Color"].default_value = HLC + (1,); pr.inputs["Roughness"].default_value = 0.35
    if "Emission Color" in pr.inputs: pr.inputs["Emission Color"].default_value = HLC + (1,); pr.inputs["Emission Strength"].default_value = 0.25
    tr = N.new("ShaderNodeBsdfTransparent"); a = N.new("ShaderNodeMixShader"); a.inputs[0].default_value = P["hl_alpha"]
    L.new(tr.outputs[0], a.inputs[1]); L.new(pr.outputs[0], a.inputs[2])
    mx = N.new("ShaderNodeMixShader"); L.new(src, mx.inputs[1]); L.new(a.outputs[0], mx.inputs[2]); L.new(mx.outputs[0], out.inputs["Surface"])
    return m, mx


# callout fades per bubble id (foam frames), linear ramps of P["fade"] frames
nf = EV["frames"]; ids = sorted({k for c in EV["callouts"] for k in c})
FADE = {}
for k in ids:
    on = np.array([1.0 if k in EV["callouts"][f] else 0.0 for f in range(nf)])
    w = max(1, P["fade"]); ker = np.ones(w) / w
    FADE[k] = np.clip(np.convolve(np.concatenate([np.repeat(on[:1], w), on, np.repeat(on[-1:], w)]), ker, "same")[w:-w], 0, 1)
HLM = [callout_material(i) for i in range(len(ids))]
bem.inputs["Color"].default_value = HLC + (1,)
pmk = set(P["plateau_marks"].split(","))
pon = np.array([1.0 if EV["marks"][f] in pmk else 0.0 for f in range(nf)]); pw = max(1, P["fade"])
PFADE = np.clip(np.convolve(np.concatenate([np.repeat(pon[:1], pw), pon, np.repeat(pon[-1:], pw)]), np.ones(pw) / pw, "same")[pw:-pw], 0, 1)
NODEM = bpy.data.materials.new("node"); NODEM.use_nodes = True; nn = NODEM.node_tree.nodes; nl = NODEM.node_tree.links
nn.clear(); no_ = nn.new("ShaderNodeOutputMaterial"); ne = nn.new("ShaderNodeEmission"); ne.inputs["Color"].default_value = (1.0, 0.85, 0.6, 1)
ne.inputs["Strength"].default_value = 6.0; nl.new(ne.outputs[0], no_.inputs["Surface"])
nodes = bpy.data.objects.new("nodes", bpy.data.meshes.new("n0")); sc.collection.objects.link(nodes); nodes.visible_shadow = False
ngn = bpy.data.node_groups.new("beads", "GeometryNodeTree")
ngn.interface.new_socket(name="Geometry", in_out="INPUT", socket_type="NodeSocketGeometry")
ngn.interface.new_socket(name="Geometry", in_out="OUTPUT", socket_type="NodeSocketGeometry")
Nn = ngn.nodes; Ln = ngn.links; gi2, go2 = Nn.new("NodeGroupInput"), Nn.new("NodeGroupOutput")
sph = Nn.new("GeometryNodeMeshUVSphere"); sph.inputs["Radius"].default_value = 3.0 * P["border"] * R
iop = Nn.new("GeometryNodeInstanceOnPoints"); rl = Nn.new("GeometryNodeRealizeInstances"); smn = Nn.new("GeometryNodeSetMaterial")
smn.inputs["Material"].default_value = NODEM
Ln.new(gi2.outputs[0], iop.inputs["Points"]); Ln.new(sph.outputs[0], iop.inputs["Instance"]); Ln.new(iop.outputs[0], rl.inputs[0])
Ln.new(rl.outputs[0], smn.inputs["Geometry"]); Ln.new(smn.outputs[0], go2.inputs[0])
nodes.modifiers.new("beads", "NODES").node_group = ngn
films = bpy.data.objects.new("films", bpy.data.meshes.new("films0")); sc.collection.objects.link(films); films.visible_shadow = False
bord = bpy.data.objects.new("borders", bpy.data.meshes.new("b0")); sc.collection.objects.link(bord); bord.visible_shadow = False

# borders: edges -> tubes (geometry nodes, plain round wire as in test_g)
ng = bpy.data.node_groups.new("wire", "GeometryNodeTree")
ng.interface.new_socket(name="Geometry", in_out="INPUT", socket_type="NodeSocketGeometry")
ng.interface.new_socket(name="Geometry", in_out="OUTPUT", socket_type="NodeSocketGeometry")
N = ng.nodes; L = ng.links
gi, go = N.new("NodeGroupInput"), N.new("NodeGroupOutput")
m2c = N.new("GeometryNodeMeshToCurve"); circ = N.new("GeometryNodeCurvePrimitiveCircle")
circ.inputs["Resolution"].default_value = 8; circ.inputs["Radius"].default_value = P["border"] * R
c2m = N.new("GeometryNodeCurveToMesh"); ss = N.new("GeometryNodeSetShadeSmooth"); sm = N.new("GeometryNodeSetMaterial")
sm.inputs["Material"].default_value = BORD
L.new(gi.outputs[0], m2c.inputs["Mesh"]); L.new(m2c.outputs[0], c2m.inputs["Curve"]); L.new(circ.outputs["Curve"], c2m.inputs["Profile Curve"])
L.new(c2m.outputs[0], ss.inputs["Geometry"]); L.new(ss.outputs[0], sm.inputs["Geometry"]); L.new(sm.outputs[0], go.inputs[0])
bord.modifiers.new("wire", "NODES").node_group = ng


def set_frame(V, F):
    V = (V - C) * S
    me = bpy.data.meshes.new("films"); me.from_pydata(V.tolist(), [], F.tolist()); me.update()
    me.polygons.foreach_set("use_smooth", [True] * len(me.polygons)); me.materials.append(FILM)
    for m, _ in HLM: me.materials.append(m)
    if ids:
        fi = FRAME_NOW; idx = np.zeros(len(F), int); best = np.zeros(len(F))
        for j, k in enumerate(ids):
            f = FADE[k][min(fi, nf - 1)]; HLM[j][1].inputs[0].default_value = f
            if f <= 0: continue
            hit = ((LAB[:, 0] == k) | (LAB[:, 1] == k)) & (f > best)
            idx[hit] = j + 1; best[hit] = f
        me.polygons.foreach_set("material_index", idx.tolist())
    old = films.data; films.data = me; bpy.data.meshes.remove(old)
    e = np.sort(np.concatenate([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]]), axis=1)
    ue, cnt = np.unique(e, axis=0, return_counts=True)
    be = ue[cnt >= 3]
    used = np.unique(be) if len(be) else np.zeros(0, int)
    remap = -np.ones(len(V), int); remap[used] = np.arange(len(used))
    mb = bpy.data.meshes.new("b"); mb.from_pydata(V[used].tolist(), remap[be].tolist() if len(be) else [], []); mb.update()
    old = bord.data; bord.data = mb; bpy.data.meshes.remove(old)
    # nodes: vertices where 4+ border edges meet (tetrahedral junctions), shown while the Plateau callout is on
    f = PFADE[min(FRAME_NOW, nf - 1)]; BGLOW.inputs[0].default_value = 0.6 * f
    nv = np.zeros(0, int)
    if f > 0.02 and len(be):
        deg = np.bincount(be.ravel(), minlength=len(V)); nv = np.where(deg >= 4)[0]
    mn = bpy.data.meshes.new("n"); mn.from_pydata(V[nv].tolist(), [], []); mn.update()
    old = nodes.data; nodes.data = mn; bpy.data.meshes.remove(old)
    sph.inputs["Radius"].default_value = 3.0 * P["border"] * R * max(f, 0.01)
    return V


# ---------- camera, lights, world (as macro_render.py, cluster framing) ----------
az, el = math.radians(P["az"]), math.radians(P["el"])
dirv = Vector((math.cos(el) * math.sin(az), -math.cos(el) * math.cos(az), math.sin(el)))
half = math.atan(18 / P["lens"] / P["aspect"])
cd = bpy.data.cameras.new("cam"); cam = bpy.data.objects.new("cam", cd); sc.collection.objects.link(cam); sc.camera = cam
cd.lens = P["lens"]; cd.sensor_width = 36; cd.sensor_fit = "HORIZONTAL"; cd.clip_start = 0.002 * R; cd.clip_end = 1000 * R
cd.dof.use_dof = True; cd.dof.aperture_fstop = P["fstop"]
cam.rotation_euler = (-dirv).to_track_quat("-Z", "Y").to_euler()


# the plate: dark glossy floor at z = 0 (in the sequence transform) while events.json "plate" is 1; it turns mirror-sharp
# over the last P["mirror"] foam frames before lift-off
PL = np.array(EV["plate"]); lift = int(np.argmin(PL)) if PL.min() == 0 and PL.max() == 1 else -1
pm = bpy.data.materials.new("plate"); pm.use_nodes = True; ppr = pm.node_tree.nodes["Principled BSDF"]
# black base + the world's colour as emission: the plate looks exactly like the background, plus its reflections
ppr.inputs["Base Color"].default_value = (0, 0, 0, 1); ppr.inputs["Roughness"].default_value = P["plate_rough"]
ppr.inputs["Emission Color"].default_value = (P["bg"], P["bg"], P["bg"], 1); ppr.inputs["Emission Strength"].default_value = 1.0
ppr.inputs["Specular IOR Level"].default_value = P["plate_spec"]   # weak reflections (the key softbox) until the mirror moment
pme = bpy.data.meshes.new("plate"); zz = float((0 - C[2]) * S) - 1e-5
pme.from_pydata([(-50 * R, -50 * R, zz), (50 * R, -50 * R, zz), (50 * R, 50 * R, zz), (-50 * R, 50 * R, zz)], [], [(0, 1, 2, 3)]); pme.materials.append(pm)
plate = bpy.data.objects.new("plate", pme); sc.collection.objects.link(plate)


def set_plate(fi):
    on = PL[min(fi, len(PL) - 1)] == 1
    plate.hide_render = not on
    if on and lift > 0:
        u = np.clip((lift - fi) / max(1, P["mirror"]), 0, 1)        # 1 far before lift-off -> 0 at lift-off
        ppr.inputs["Roughness"].default_value = P["plate_rough"] * u
        ppr.inputs["Specular IOR Level"].default_value = P["plate_spec"] + (1 - P["plate_spec"]) * (1 - u)


LIGHTS = []   # (object, base offset, base power, base w, base h): rescaled with the cluster each frame


def area(name, power, w, h, loc):
    ld = bpy.data.lights.new(name, "AREA"); ld.energy = power; ld.shape = "RECTANGLE"; ld.size = w; ld.size_y = h
    ob = bpy.data.objects.new(name, ld); sc.collection.objects.link(ob); ob.location = loc; ob.visible_camera = False
    ob.rotation_euler = (-Vector(loc)).to_track_quat("-Z", "Y").to_euler()
    LIGHTS.append((ob, Vector(loc), power, w, h))


def place_lights(tgt, r, turn=0.0):
    k = r / R                                   # lights follow the growing cluster: same look at every size
    from mathutils import Matrix
    rot = Matrix.Rotation(turn, 3, "Z")         # orbit_rig: the light rig turns with the camera (0 = lights stay put)
    for ob, off, pw, w, h in LIGHTS:
        ob.location = tgt + (rot @ off) * k; ob.rotation_euler = (-(rot @ off)).to_track_quat("-Z", "Y").to_euler(); ob.data.energy = pw * k * k; ob.data.size = w * k; ob.data.size_y = h * k


right = Vector((math.cos(az), math.sin(az), 0)); up = Vector((0, 0, 1)); s = P["light"]
area("key", P["key"] * R * R, 1.5 * R * s, 2.5 * R * s, dirv * 3.0 * R + right * 2.5 * R + up * 2.5 * R)
area("fill", P["key"] * 0.3 * R * R, 1.2 * R * s, 3.0 * R * s, dirv * 3.0 * R - right * 3.0 * R + up * 0.5 * R)
area("rim", P["rim"] * R * R, 2.0 * R * s, 2.0 * R * s, -dirv * 3.0 * R + up * 2.0 * R)
w = bpy.data.worlds.new("w"); sc.world = w; w.use_nodes = True
w.node_tree.nodes["Background"].inputs["Color"].default_value = (P["bg"], P["bg"], P["bg"], 1)

sc.render.engine = "CYCLES"; cy = sc.cycles
cy.samples = P["samples"]; cy.use_denoising = True
cy.transparent_max_bounces = 128; cy.max_bounces = 32; cy.glossy_bounces = 8; cy.transmission_bounces = 32
try:
    prefs = bpy.context.preferences.addons["cycles"].preferences
    for kind in ("OPTIX", "CUDA"):
        try: prefs.compute_device_type = kind; prefs.get_devices()
        except TypeError: continue
        if any(dv.type == kind for dv in prefs.devices):
            for dv in prefs.devices: dv.use = dv.type == kind
            cy.device = "GPU"; break
except Exception as ex: print("gpu setup:", ex)
sc.render.resolution_x = P["res"]; sc.render.resolution_y = int(P["res"] / P["aspect"]); sc.render.resolution_percentage = 100
sc.view_settings.view_transform = "AgX"; sc.view_settings.exposure = P["exposure"]
try: sc.view_settings.look = "AgX - " + P["look"]
except TypeError: pass
sc.render.image_settings.file_format = "PNG"

# camera path: per-frame bounding-sphere fit (scaled into the sequence's transform), smoothed both ways
fits = []
for _, _, bmin, bmax in rows:
    c = ((bmin + bmax) / 2 - C) * S; r = np.linalg.norm(bmax - bmin) / 2 * S * 0.68
    fits.append((c, max(r, 0.3 * R)))
cs = np.array([f[0] for f in fits]); rs = np.array([f[1] for f in fits])
if not P["follow"]: cs[:] = 0; rs[:] = R
# camera direction per frame from the stage marks (eased), plus a slow azimuth drift
marks = EV["marks"]; aes = []
cur = (P["az"], P["el"])
for f in range(nf):
    cur = CAM.get(marks[f], cur); aes.append(cur)
aes = np.array(aes, float); kk = max(1, P["cam_smooth"])
kc = np.exp(-np.linspace(-2.5, 2.5, 2 * kk + 1) ** 2); kc /= kc.sum()
aes = np.stack([np.convolve(np.concatenate([np.repeat(aes[:1, j], kk), aes[:, j], np.repeat(aes[-1:, j], kk)]), kc, "valid") for j in range(2)], 1)
aes[:, 0] += P["drift"] * np.arange(nf)


def cam_dir(fi):
    a, e = np.radians(aes[min(fi, nf - 1)])
    return Vector((math.cos(e) * math.sin(a), -math.cos(e) * math.cos(a), math.sin(e)))
k = max(1, int(len(rows) * 0.06))
ker = np.exp(-np.linspace(-2, 2, 2 * k + 1) ** 2); ker /= ker.sum()
pad = lambda a: np.concatenate([np.repeat(a[:1], k, 0), a, np.repeat(a[-1:], k, 0)])
cs = np.stack([np.convolve(pad(cs[:, j]), ker, "valid") for j in range(3)], 1); rs = np.convolve(pad(rs), ker, "valid")

# fill_cam > 0: a soft light riding just above-left of the camera, so borders stay lit when the orbit faces the main
# lights (the back half of the orbit read dim without it)
camfill = None
if P["fill_cam"] > 0:
    ld = bpy.data.lights.new("camfill", "AREA"); ld.shape = "DISK"
    camfill = bpy.data.objects.new("camfill", ld); sc.collection.objects.link(camfill); camfill.visible_camera = False


def place_camfill(dv, tgt, d, r):
    if camfill is None: return
    side = dv.cross(Vector((0, 0, 1))).normalized()
    loc = tgt + dv * (d * 0.9) + side * (0.8 * r) + Vector((0, 0, 0.8 * r))
    camfill.location = loc; camfill.rotation_euler = (tgt - loc).to_track_quat("-Z", "Y").to_euler()
    camfill.data.size = 3.0 * r; camfill.data.energy = P["fill_cam"] * P["key"] * r * r * (d / R) ** 2 / 9


import shutil
t0 = time.time(); outs = []
for i, (fi, fn, _, _) in enumerate(rows):
    if P["reuse_from"]:
        # formation frames already rendered (e.g. the overnight run): copy them, load only the last mesh for the orbit
        fo = os.path.join(OUT, "frames", "f%04d.png" % i); shutil.copy(os.path.join(P["reuse_from"], "frames", "f%04d.png" % i), fo); outs.append(fo)
        if i == len(rows) - 1: V, F = load(fn); Vs = set_frame(V, F); place_lights(Vector(cs[i].tolist()), rs[i])
        continue
    V, F = load(fn)
    FRAME_NOW = fi; set_plate(fi)
    Vs = set_frame(V, F)
    dirv = cam_dir(fi); cam.rotation_euler = (-dirv).to_track_quat("-Z", "Y").to_euler()
    d = rs[i] / math.tan(half) / 0.85
    tgt = Vector(cs[i].tolist()); cam.location = tgt + dirv * d; place_lights(tgt, rs[i], math.radians(aes[min(fi, nf - 1)][0] - P["az"])); place_camfill(dirv, tgt, d, rs[i])
    dep = d - (Vs - cs[i]) @ np.array(dirv)
    lo, hi = np.percentile(dep, 2), np.percentile(dep, 98)
    cd.dof.focus_distance = float(lo + P["focus"] * (hi - lo))
    fo = os.path.join(OUT, "frames", "f%04d.png" % i); sc.render.filepath = fo
    bpy.ops.render.render(write_still=True); outs.append(fo)
    el_ = time.time() - t0
    print(f"frame {i + 1}/{len(rows)} (anim frame {fi}, {len(F)} tris): {el_ / (i + 1):.1f} s/frame, ~{el_ / (i + 1) * (len(rows) - i - 1) / 60:.0f} min left", flush=True)

# slow orbit round the finished cluster: camera turns, lights stay put, so reflections sweep across the films
n0 = len(outs)
for j in range(P["orbit_frames"]):
    a = az + math.radians(P["orbit_deg"]) * (j + 1) / P["orbit_frames"]
    dv = Vector((math.cos(el) * math.sin(a), -math.cos(el) * math.cos(a), math.sin(el)))
    d = rs[-1] / math.tan(half) / 0.85; tgt = Vector(cs[-1].tolist())
    cam.location = tgt + dv * d; cam.rotation_euler = (-dv).to_track_quat("-Z", "Y").to_euler(); place_camfill(dv, tgt, d, rs[-1])
    place_lights(tgt, rs[-1], P["orbit_rig"] * (a - az))   # orbit_rig 1: lights ride with the camera, 0.5: half as fast
    dep = d - (Vs - cs[-1]) @ np.array(dv); lo, hi = np.percentile(dep, 2), np.percentile(dep, 98)
    cd.dof.focus_distance = float(lo + P["focus"] * (hi - lo))
    fo = os.path.join(OUT, "frames", "f%04d.png" % (n0 + j)); sc.render.filepath = fo
    bpy.ops.render.render(write_still=True); outs.append(fo)
    el_ = time.time() - t0
    print(f"orbit {j + 1}/{P['orbit_frames']}: ~{el_ / len(outs) * (P['orbit_frames'] - j - 1) / 60:.0f} min left", flush=True)

seq = outs + (outs[-2:0:-1] if P["loop"] and not P["orbit_frames"] else [])
lst = os.path.join(OUT, "frames.txt")
with open(lst, "w") as f:
    for p in seq: f.write("file '%s'\nduration %f\n" % (p.replace("\\", "/"), 1 / P["fps"]))
mp4 = os.path.join(OUT, "primer_" + os.path.basename(ADIR.rstrip("/\\")) + ".mp4")
r = subprocess.run(["ffmpeg", "-y", "-f", "concat", "-safe", "0", "-i", lst, "-r", str(P["fps"]), "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "18", mp4],
                   capture_output=True, text=True)
json.dump(dict(P, anim=ADIR, frames=len(rows), mp4=mp4, ffmpeg=r.returncode), open(os.path.join(OUT, "primer_anim.json"), "w"), indent=1)
print("wrote", mp4, "ffmpeg exit", r.returncode, flush=True)
