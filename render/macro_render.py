r"""Macro-photo render of a solved foam (2026-12-06): dark backdrop, softbox reflections, thin-film films, shallow DoF.

blender --background --factory-startup --python render/macro_render.py -- <cluster.obj> <out.png> [key=value ...]

keys (defaults in P): res, samples, lens (mm), fstop, focus (0 = nearest film .. 1 = farthest, along the view),
az / el (deg, camera orbit), dist (x cluster radius, widened to fit), film_min / film_max (nm), border (tube radius,
x cluster radius; 0 = none), size_mm (cluster radius in mm; sets the DoF), light (softbox size), bg (backdrop grey), key / rim (light power), seed (thin-film noise), outer_only (1 = hide
interior walls), aspect, frame (cluster | bed: a bubbleplot bed OBJ seen from above, cropped inside its plot window; unit_mm,
border_mm, crop, cx / cy = window offset -1..1), film (color | clear), zoom (move the camera in; with lens=24 = close + wide), swell (border
thickening at nodes), fillet (1 = merge borders through a volume: smooth organic junctions), voxel / smooth. Writes <out.png> and <out>.json with the values used, so a liked frame can be reproduced
and stippled later.
"""
import bpy, sys, json, math, os
import numpy as np
from mathutils import Vector

argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
OBJ, OUT = argv[0], os.path.abspath(argv[1])
P = dict(res=1600, samples=256, lens=100.0, fstop=2.8, focus=0.35, az=35.0, el=22.0, dist=3.2, film_min=100.0, film_max=450.0,
         border=0.012, bg=0.015, film="color", zoom=1.0, swell=0.8, fillet=1, voxel=0.25, smooth=4, key=60.0, rim=40.0, size_mm=30.0, light=0.5, look="Punchy", exposure=0.0, seed=3.0, outer_only=0, aspect=1.333,
         frame="cluster", unit_mm=4.0, border_mm=0.0, crop=0.6, cx=0.0, cy=0.0, lights="ring", film_spec=1.0, tz=0.85, focus_on="auto",
         wet=0.0, drain=0.0, node_swell=0.7,
         hl="", hl_color="1.0,0.55,0.15", hl_alpha=0.35, hl_edges=1, hl_line=0.004, dual=0, plate=0,
         hl_film=0, hl_walls=0.0)
# hl_film = 1: the tint is layered over the real soap film (iridescence + reflections stay) instead of replacing it.
# hl_walls > 0: films between two neighbours of the highlighted cell (the walls running out from its edges, like the films
# to the wire in Plateau's frame experiment) get the same tint at this strength.
# Geometry-primer callouts (2026-12-07): hl = comma list of bubble ids whose films get a translucent tint (the "shaded callout");
# hl_edges draws that cell's borders as thin glowing lines (hl_line x cluster radius); dual = 1 draws centre-to-centre lines from
# the highlighted cell to its neighbours and between neighbours that share a film (the dual polyhedron); plate = 1 adds a dark wet
# plate under a host-plane scene (its reflection mirrors the domes).
for kv in argv[2:]:
    k, v = kv.split("=", 1)
    P[k] = type(P[k])(v) if k in P else v

# ---------- read the foam OBJ (groups rA_B = film between bubbles A and B, 0 = outside) ----------
V, F, G = [], [], []
g = (0, 0)
for line in open(OBJ):
    if line.startswith("v "):
        V.append([float(x) for x in line.split()[1:4]])
    elif line.startswith("g "):
        a, b = line.split()[1][1:].split("_"); g = (int(a), int(b))
    elif line.startswith("f "):
        F.append([int(t.split("/")[0]) - 1 for t in line.split()[1:4]]); G.append(g)
V = np.array(V); F = np.array(F); outer = np.array([a == 0 or b == 0 for a, b in G])
foot = np.array([a < 0 or b < 0 for a, b in G])                  # footprints on a host (bed floor): never drawn
BED = P["frame"] == "bed"
if BED:
    # a foam bed (bubbleplot bed): keep real proportions, unit_mm per model unit; frame the plot window from above
    win = os.path.join(os.path.dirname(OBJ), "window_" + os.path.basename(OBJ).split("_")[-1].replace(".obj", ".txt"))
    WW, WH = (map(float, open(win).read().split()) if os.path.exists(win) else (np.ptp(V[:, 0]) * 0.6, np.ptp(V[:, 1]) * 0.6))
    V[:, :2] -= (V[:, :2].min(0) + V[:, :2].max(0)) / 2
    V *= P["unit_mm"] / 1000
    WW *= P["unit_mm"] / 1000; WH *= P["unit_mm"] / 1000
    R = max(WW, WH) / 2                                          # lights and border sizes scale with the framed window
else:
    V -= (V.min(0) + V.max(0)) / 2
    V *= P["size_mm"] / 1000 / np.linalg.norm(V, axis=1).max()     # real size (metres): a macro shot's depth of field
    R = float(np.linalg.norm(V, axis=1).max())

# Plateau borders: edges shared by 3+ films, plus contact lines (a film meeting a footprint)
e = np.sort(np.concatenate([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]]), axis=1)
ef = np.concatenate([foot, foot, foot])
ue, inv, cnt = np.unique(e, axis=0, return_inverse=True, return_counts=True)
nfoot = np.bincount(inv.ravel(), weights=ef, minlength=len(ue))
borders = ue[(cnt - nfoot >= 3) | ((nfoot >= 1) & (cnt - nfoot >= 1))]

bpy.ops.wm.read_factory_settings(use_empty=True)
sc = bpy.context.scene


def mesh_obj(name, verts, faces=(), edges=()):
    me = bpy.data.meshes.new(name); me.from_pydata(verts.tolist(), [list(map(int, x)) for x in edges], [list(map(int, x)) for x in faces]); me.update()
    ob = bpy.data.objects.new(name, me); sc.collection.objects.link(ob); return ob


def clear_film_material():
    """Colourless film (the first tests): transparent + a black, specular-only water surface."""
    m = bpy.data.materials.new("film_clear"); m.use_nodes = True; N = m.node_tree.nodes; L = m.node_tree.links
    N.clear()
    out = N.new("ShaderNodeOutputMaterial"); pr = N.new("ShaderNodeBsdfPrincipled")
    pr.inputs["Base Color"].default_value = (0, 0, 0, 1); pr.inputs["Roughness"].default_value = 0.0; pr.inputs["IOR"].default_value = 1.33
    pr.inputs["Specular IOR Level"].default_value = 0.5 * P["film_spec"]   # < 1: films reflect less, borders carry the light
    tr = N.new("ShaderNodeBsdfTransparent"); add = N.new("ShaderNodeAddShader")
    L.new(tr.outputs[0], add.inputs[0]); L.new(pr.outputs[0], add.inputs[1]); L.new(add.outputs[0], out.inputs["Surface"])
    return m


def film_material():
    """Soap film: air | water film | air = Principled with IOR 1.0 (air behind), Thin Film IOR 1.33, full transmission.
    (IOR 1.33 under a 1.33 film gives no interference: that was the first try's grey.) IOR 1.0 also means no refraction,
    right for films nanometres thick."""
    m = bpy.data.materials.new("film"); m.use_nodes = True; nt = m.node_tree; N = nt.nodes; L = nt.links
    N.clear()
    out = N.new("ShaderNodeOutputMaterial")
    pr = N.new("ShaderNodeBsdfPrincipled")
    pr.inputs["Base Color"].default_value = (1, 1, 1, 1); pr.inputs["Roughness"].default_value = 0.0
    pr.inputs["IOR"].default_value = 1.0; pr.inputs["Thin Film IOR"].default_value = 1.33
    pr.inputs["Transmission Weight"].default_value = 1.0
    # thickness: swirling noise, thinner toward the top (films drain)
    co = N.new("ShaderNodeTexCoord"); mp = N.new("ShaderNodeMapping")
    mp.inputs["Location"].default_value = (P["seed"], P["seed"] * 1.7, 0)
    no = N.new("ShaderNodeTexNoise"); no.inputs["Scale"].default_value = 6.0 / R
    no.inputs["Detail"].default_value = 6; no.inputs["Distortion"].default_value = 1.5
    sep = N.new("ShaderNodeSeparateXYZ")
    zr = N.new("ShaderNodeMapRange")
    zr.inputs[1].default_value = -R; zr.inputs[2].default_value = R; zr.inputs[3].default_value = 1.0; zr.inputs[4].default_value = 0.55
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


keep = (outer if P["outer_only"] else np.ones(len(F), bool)) & ~foot
films = mesh_obj("films", V, faces=F[keep]); films.data.materials.append(clear_film_material() if P["film"] == "clear" else film_material())
HL = [int(x) for x in P["hl"].split(",") if x.strip()]
HLC = tuple(float(x) for x in P["hl_color"].split(","))


def callout_material():
    """Translucent tint over the film: the shape reads as a solid, the bubble stays visible through it."""
    m = bpy.data.materials.new("callout"); m.use_nodes = True; N = m.node_tree.nodes; L = m.node_tree.links
    N.clear(); out = N.new("ShaderNodeOutputMaterial")
    pr = N.new("ShaderNodeBsdfPrincipled"); pr.inputs["Base Color"].default_value = HLC + (1,)
    pr.inputs["Roughness"].default_value = 0.35
    if "Emission Color" in pr.inputs: pr.inputs["Emission Color"].default_value = HLC + (1,); pr.inputs["Emission Strength"].default_value = 0.25
    tr = N.new("ShaderNodeBsdfTransparent"); mix = N.new("ShaderNodeMixShader"); mix.inputs[0].default_value = P["hl_alpha"]
    L.new(tr.outputs[0], mix.inputs[1]); L.new(pr.outputs[0], mix.inputs[2]); L.new(mix.outputs[0], out.inputs["Surface"])
    return m


def tinted_film(alpha, name):
    """The soap film with a warm tint mixed over it (alpha = tint strength): still reads as a real film."""
    m = film_material() if P["film"] != "clear" else clear_film_material(); m.name = name
    N = m.node_tree.nodes; L = m.node_tree.links
    out = next(n for n in N if n.type == "OUTPUT_MATERIAL"); src = out.inputs["Surface"].links[0].from_socket
    pr = N.new("ShaderNodeBsdfPrincipled"); pr.inputs["Base Color"].default_value = HLC + (1,); pr.inputs["Roughness"].default_value = 0.4
    pr.inputs["Transmission Weight"].default_value = 0.6
    if "Emission Color" in pr.inputs: pr.inputs["Emission Color"].default_value = HLC + (1,); pr.inputs["Emission Strength"].default_value = 0.15
    mix = N.new("ShaderNodeMixShader"); mix.inputs[0].default_value = alpha
    L.new(src, mix.inputs[1]); L.new(pr.outputs[0], mix.inputs[2]); L.new(mix.outputs[0], out.inputs["Surface"])
    return m


def glow_material(name, col, strength=4.0):
    m = bpy.data.materials.new(name); m.use_nodes = True; N = m.node_tree.nodes; L = m.node_tree.links
    N.clear(); out = N.new("ShaderNodeOutputMaterial"); em = N.new("ShaderNodeEmission")
    em.inputs["Color"].default_value = col + (1,); em.inputs["Strength"].default_value = strength
    L.new(em.outputs[0], out.inputs["Surface"]); return m


def tube_object(name, verts, edges, radius, mat, dots=0.0):
    """Edges as round tubes (geometry nodes), optional spheres of radius dots at every vertex."""
    ob = mesh_obj(name, np.asarray(verts), edges=edges)
    ng = bpy.data.node_groups.new(name, "GeometryNodeTree")
    ng.interface.new_socket(name="Geometry", in_out="INPUT", socket_type="NodeSocketGeometry")
    ng.interface.new_socket(name="Geometry", in_out="OUTPUT", socket_type="NodeSocketGeometry")
    N = ng.nodes; L = ng.links; gi = N.new("NodeGroupInput"); go = N.new("NodeGroupOutput")
    m2c = N.new("GeometryNodeMeshToCurve"); circ = N.new("GeometryNodeCurvePrimitiveCircle")
    circ.inputs["Resolution"].default_value = 8; circ.inputs["Radius"].default_value = radius
    c2m = N.new("GeometryNodeCurveToMesh"); L.new(gi.outputs[0], m2c.inputs["Mesh"]); L.new(m2c.outputs[0], c2m.inputs["Curve"])
    L.new(circ.outputs["Curve"], c2m.inputs["Profile Curve"]); last = c2m.outputs[0]
    if dots > 0:
        sph = N.new("GeometryNodeMeshUVSphere"); sph.inputs["Radius"].default_value = dots
        iop = N.new("GeometryNodeInstanceOnPoints"); L.new(gi.outputs[0], iop.inputs["Points"]); L.new(sph.outputs[0], iop.inputs["Instance"])
        real = N.new("GeometryNodeRealizeInstances"); L.new(iop.outputs[0], real.inputs[0])
        join = N.new("GeometryNodeJoinGeometry"); L.new(last, join.inputs[0]); L.new(real.outputs[0], join.inputs[0]); last = join.outputs[0]
    sm = N.new("GeometryNodeSetMaterial"); sm.inputs["Material"].default_value = mat
    L.new(last, sm.inputs["Geometry"]); L.new(sm.outputs[0], go.inputs[0])
    ob.modifiers.new(name, "NODES").node_group = ng
    ob.visible_shadow = False
    return ob


if HL:
    films.data.materials.append(tinted_film(P["hl_alpha"], "callout") if P["hl_film"] else callout_material())
    kf = np.where(keep)[0]
    idx = [1 if (G[i][0] in HL or G[i][1] in HL) else 0 for i in kf]
    if P["hl_walls"] > 0:
        films.data.materials.append(tinted_film(P["hl_walls"], "walls"))
        NB = {b if a in HL else a for a, b in G if (a in HL) != (b in HL) and min(a, b) > 0}
        idx = [2 if (j == 0 and G[i][0] in NB and G[i][1] in NB) else j for i, j in zip(kf, idx)]
    films.data.polygons.foreach_set("material_index", idx)
    if P["hl_edges"]:
        # the highlighted cells' borders: border edges whose every film touches a highlighted cell
        ce = np.sort(np.concatenate([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]]), axis=1)
        hit = np.array([G[i][0] in HL or G[i][1] in HL for i in range(len(F))] * 3)
        bset = {tuple(x) for x in borders}
        hle = {tuple(x) for x in ce[hit] if tuple(x) in bset}
        if hle:
            hle = np.array(sorted(hle)); used = np.unique(hle); remap = {v: i for i, v in enumerate(used)}
            tube_object("hl_edges", V[used], [(remap[a], remap[b]) for a, b in hle], P["hl_line"] * R, glow_material("hl_line", HLC, 6.0))
    if P["dual"]:
        # region centroids (area-weighted triangle centroids of each region's surface)
        tc = V[F].mean(1); ta = 0.5 * np.linalg.norm(np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]]), axis=1)
        acc = {}
        for (a, b), cc, aa in zip(G, tc, ta):
            for k in (a, b):
                if k > 0: s_, w_ = acc.get(k, (np.zeros(3), 0.0)); acc[k] = (s_ + cc * aa, w_ + aa)
        cen = {k: s_ / w_ for k, (s_, w_) in acc.items()}
        adj = {tuple(sorted((a, b))) for a, b in G if a > 0 and b > 0}
        nb = sorted({b if a in HL else a for a, b in adj if (a in HL) != (b in HL)})
        pts = sorted(set(nb) | set(HL)); ix = {k: i for i, k in enumerate(pts)}
        de = [(ix[a], ix[b]) for a, b in adj if a in ix and b in ix]
        tube_object("dual", [cen[k] for k in pts], de, 0.6 * P["hl_line"] * R, glow_material("dual", (0.35, 0.75, 1.0), 5.0), dots=2.5 * P["hl_line"] * R)
        print(f"dual: {len(nb)} neighbours, {len(de)} edges", flush=True)

if P["plate"]:
    # a dark, wet, glossy plate at the footprint height: the domes sit on it and it mirrors them
    zz = float(V[F[foot]].reshape(-1, 3)[:, 2].mean()) if foot.any() else float(V[:, 2].min())
    S = 12 * R
    pl = mesh_obj("plate", np.array([[-S, -S, zz], [S, -S, zz], [S, S, zz], [-S, S, zz]]), faces=[(0, 1, 2, 3)])
    pm = bpy.data.materials.new("plate"); pm.use_nodes = True; pp = pm.node_tree.nodes["Principled BSDF"]
    pp.inputs["Base Color"].default_value = (0.035, 0.035, 0.04, 1); pp.inputs["Roughness"].default_value = 0.22
    pl.data.materials.append(pm)
films.data.polygons.foreach_set("use_smooth", [True] * len(films.data.polygons))
films.visible_shadow = False

# Wet foam (2026-12-07): the borders' size from physics instead of a chosen thickness. A Plateau border's cross-section is a
# concave triangle of three arcs of radius r, area C r^2 with C = sqrt(3) - pi/2. Nearly all the liquid sits in the borders,
# so liquid fraction wet = sum C r^2 len / gas volume. Drainage (hydrostatic equilibrium in the liquid): 1/r(z) = 1/r0 + drain z / lc^2,
# lc = 1.7 mm (capillary length of soapy water), drain 1 = real gravity at this scale, 0 = none: fat borders low, thin high.
# r0 is found by bisection so the total liquid matches. Drawn as tubes of radius 0.4 r (between the triangle's inscribed
# circle, 0.155 r, and its cusp circle, 0.577 r); nodes swell over ~2 r by node_swell.
WET_C, WET_LC = 3 ** 0.5 - np.pi / 2, 0.0017
WET_INFO = {}


def wet_radii(BV, BE, dist):
    tv = np.einsum("ij,ij->i", V[F[:, 0]], np.cross(V[F[:, 1]], V[F[:, 2]])) / 6
    vol = {}
    for (a, b), x in zip(G, tv):
        if a > 0: vol[a] = vol.get(a, 0) + x
        if b > 0: vol[b] = vol.get(b, 0) - x
    gas = sum(abs(v) for v in vol.values())
    seg = np.linalg.norm(BV[BE[:, 0]] - BV[BE[:, 1]], axis=1)
    zmid = (BV[BE[:, 0], 2] + BV[BE[:, 1], 2]) / 2 - BV[:, 2].min()
    k = P["drain"] / WET_LC ** 2

    def liquid(r0, z): return WET_C * np.sum((1 / (1 / r0 + k * z)) ** 2 * seg)
    lo, hi = 1e-8, 0.05
    for _ in range(80):
        mid = (lo * hi) ** 0.5
        if liquid(mid, zmid) < P["wet"] * gas: lo = mid
        else: hi = mid
    r0 = (lo * hi) ** 0.5
    zv = BV[:, 2] - BV[:, 2].min()
    r = 1 / (1 / r0 + k * zv)
    rad = 0.4 * r
    if dist is not None: rad = rad * (1 + P["node_swell"] * np.exp(-(dist / (2 * r)) ** 2))
    WET_INFO.update(r_bottom_mm=float(r.max() * 1000), r_top_mm=float(r.min() * 1000), border_len_mm=float(seg.sum() * 1000),
                    gas_mm3=float(gas * 1e9))
    print(f"wet foam: liquid {P['wet']:.1%}, border arc radius {r.max() * 1000:.3f} mm (bottom) .. {r.min() * 1000:.3f} mm (top), "
          f"tube r {rad.min() * 1000:.3f}..{rad.max() * 1000:.3f} mm", flush=True)
    return rad


def border_object():
    """Plateau borders as water tubes that swell toward their nodes (as real borders do), merged through a volume and
    smoothed so junctions read as soft fillets (fillet=0: plain swollen tubes)."""
    from mathutils.kdtree import KDTree
    r0 = P["border_mm"] / 1000 if P["border_mm"] > 0 else P["border"] * R
    used = np.unique(borders); remap = -np.ones(len(V), int); remap[used] = np.arange(len(used))
    BV = V[used]; BE = remap[borders]
    deg = np.bincount(BE.ravel(), minlength=len(BV)); nodes = np.where(deg >= 3)[0]
    rad = np.full(len(BV), r0)
    dist = None
    if len(nodes):
        kd = KDTree(len(nodes))
        for i, n in enumerate(nodes): kd.insert(BV[n], i)
        kd.balance()
        dist = np.array([kd.find(v)[2] for v in BV])
        rad = r0 * (1 + P["swell"] * np.exp(-(dist / (4 * r0)) ** 2))
    if P["wet"] > 0:
        rad = wet_radii(BV, BE, dist)
        r0 = float(np.percentile(rad, 10))   # voxel size + band follow the thinnest wet tubes
    bo = mesh_obj("borders", BV, edges=BE)
    at = bo.data.attributes.new("rad", "FLOAT", "POINT"); at.data.foreach_set("value", rad.astype(np.float32))

    ng = bpy.data.node_groups.new("plateau", "GeometryNodeTree")
    ng.interface.new_socket(name="Geometry", in_out="INPUT", socket_type="NodeSocketGeometry")
    ng.interface.new_socket(name="Geometry", in_out="OUTPUT", socket_type="NodeSocketGeometry")
    N = ng.nodes; L = ng.links
    gi = N.new("NodeGroupInput"); go = N.new("NodeGroupOutput")
    m2c = N.new("GeometryNodeMeshToCurve")
    na = N.new("GeometryNodeInputNamedAttribute"); na.data_type = "FLOAT"; na.inputs["Name"].default_value = "rad"
    scr = N.new("GeometryNodeSetCurveRadius")
    circ = N.new("GeometryNodeCurvePrimitiveCircle"); circ.inputs["Resolution"].default_value = 10; circ.inputs["Radius"].default_value = 1.0
    c2m = N.new("GeometryNodeCurveToMesh")
    L.new(gi.outputs[0], m2c.inputs["Mesh"]); L.new(m2c.outputs[0], scr.inputs["Curve"]); L.new(na.outputs["Attribute"], scr.inputs["Radius"])
    L.new(scr.outputs[0], c2m.inputs["Curve"]); L.new(circ.outputs["Curve"], c2m.inputs["Profile Curve"])
    if "Scale" in c2m.inputs:
        L.new(N.new("GeometryNodeInputRadius").outputs[0], c2m.inputs["Scale"])
    if "Fill Caps" in c2m.inputs: c2m.inputs["Fill Caps"].default_value = True
    last = c2m.outputs[0]
    if P["fillet"]:
        vs = r0 * P["voxel"]
        m2v = N.new("GeometryNodeMeshToVolume"); v2m = N.new("GeometryNodeVolumeToMesh")
        for nd in (m2v, v2m):
            if hasattr(nd, "resolution_mode"): nd.resolution_mode = "VOXEL_SIZE"
            if "Resolution Mode" in nd.inputs: nd.inputs["Resolution Mode"].default_value = "Size"
            if "Voxel Size" in nd.inputs: nd.inputs["Voxel Size"].default_value = vs
        if "Interior Band Width" in m2v.inputs: m2v.inputs["Interior Band Width"].default_value = 2 * r0
        print("volume nodes:", [s.name for s in m2v.inputs], [s.name for s in v2m.inputs], flush=True)
        L.new(last, m2v.inputs["Mesh"]); L.new(m2v.outputs[0], v2m.inputs["Volume"]); last = v2m.outputs[0]
        if P["smooth"] > 0:
            blur = N.new("GeometryNodeBlurAttribute"); blur.data_type = "FLOAT_VECTOR"; blur.inputs["Iterations"].default_value = P["smooth"]
            L.new(N.new("GeometryNodeInputPosition").outputs[0], blur.inputs["Value"])
            sp = N.new("GeometryNodeSetPosition"); L.new(last, sp.inputs["Geometry"]); L.new(blur.outputs[0], sp.inputs["Position"]); last = sp.outputs[0]
    ss = N.new("GeometryNodeSetShadeSmooth"); L.new(last, ss.inputs["Geometry"])
    sm = N.new("GeometryNodeSetMaterial"); sm.inputs["Material"].default_value = border_material()
    L.new(ss.outputs[0], sm.inputs["Geometry"]); L.new(sm.outputs[0], go.inputs[0])
    mod = bo.modifiers.new("plateau", "NODES"); mod.node_group = ng
    bo.visible_shadow = False
    return bo, int(len(nodes))


if P["border"] > 0 and len(borders):
    _, n_nodes = border_object(); print(f"borders: {len(borders)} edges, {n_nodes} nodes, tube r {(P['border_mm'] or P['border'] * R * 1000):.2f} mm", flush=True)

# ---------- camera ----------
az, el = math.radians(P["az"]), math.radians(P["el"])
dirv = Vector((math.cos(el) * math.sin(az), -math.cos(el) * math.cos(az), math.sin(el)))
half = math.atan(18 / P["lens"] / P["aspect"])            # half-angle of the short (vertical) side, 36 mm sensor
if BED:
    # look down into the pile from the top layer: the crop (fraction of the plot window's short side) fills the frame
    T = Vector((P["cx"] * WW / 2, P["cy"] * WH / 2, float(V[:, 2].max()) * P["tz"]))   # tz 0 + el < 0: from below, through the glass floor
    d = P["crop"] * min(WW, WH) / 2 / math.tan(half)
else:
    T = Vector((0, 0, 0))
    d = max(P["dist"] * R, R / math.tan(half) / 0.85)     # cluster fills ~85% of the short side
    d = max(d / P["zoom"], 1.1 * R)                        # zoom > 1: move in (with a short lens: close + wide)
cd = bpy.data.cameras.new("cam"); cam = bpy.data.objects.new("cam", cd); sc.collection.objects.link(cam); sc.camera = cam
cam.location = T + dirv * d; cam.rotation_euler = (-dirv).to_track_quat("-Z", "Y").to_euler()
cd.clip_start = 0.002 * R; cd.clip_end = 1000 * R; cd.lens = P["lens"]; cd.sensor_width = 36; cd.sensor_fit = "HORIZONTAL"
cd.dof.use_dof = True; cd.dof.aperture_fstop = P["fstop"]
depths = d - (V - np.array(T)) @ np.array(dirv)
if BED: depths = depths[depths > 0.3 * d]                    # films beside / behind the camera don't set the focus range
lo, hi = np.percentile(depths, 2), np.percentile(depths, 98)
cd.dof.focus_distance = float(lo + P["focus"] * (hi - lo))
if P["focus_on"] == "target": cd.dof.focus_distance = float(d)   # exactly on the aim point (e.g. the glass floor)

# ---------- lights: two softboxes (their reflections are the bubble-photo highlights) + a rim ----------
def area(name, power, w, h, loc):
    ld = bpy.data.lights.new(name, "AREA"); ld.energy = power; ld.shape = "RECTANGLE"; ld.size = w; ld.size_y = h
    ob = bpy.data.objects.new(name, ld); sc.collection.objects.link(ob); ob.location = T + Vector(loc)
    ob.visible_camera = False      # seen through the films it showed as a white panel; its reflections stay
    ob.rotation_euler = (-Vector(loc)).to_track_quat("-Z", "Y").to_euler(); return ob

right = Vector((math.cos(az), math.sin(az), 0)); up = Vector((0, 0, 1))
s = P["light"]   # softbox size (x cluster radius): smaller = crisper window highlights
if P["lights"] == "dark":
    # dark-field: a ring of softboxes behind the foam, ~45 deg off the view axis and out of shot: borders glow, cells stay black
    u = dirv.orthogonal().normalized(); v = dirv.cross(u)
    for k in range(6):
        a = math.radians(60 * k)
        area("dark%d" % k, P["key"] * R * R, 1.2 * R * s, 1.2 * R * s, -dirv * 2.5 * R + (u * math.cos(a) + v * math.sin(a)) * 2.5 * R)
elif BED:
    # low ring of softboxes: flat films mirror them away from the camera, round borders catch them (dark films, bright wires)
    for k in range(4):
        a = az + math.radians(45 + 90 * k); hor = Vector((math.cos(a), math.sin(a), 0))
        area("ring%d" % k, P["key"] * R * R * (1.0 if k % 2 == 0 else 0.5), 2.0 * R * s, 1.0 * R * s, hor * 3.0 * R + up * 0.4 * R)
else:
  area("key", P["key"] * R * R, 1.5 * R * s, 2.5 * R * s, dirv * 3.0 * R + right * 2.5 * R + up * 2.5 * R)
  area("fill", P["key"] * 0.3 * R * R, 1.2 * R * s, 3.0 * R * s, dirv * 3.0 * R - right * 3.0 * R + up * 0.5 * R)
  area("rim", P["rim"] * R * R, 2.0 * R * s, 2.0 * R * s, -dirv * 3.0 * R + up * 2.0 * R)

w = bpy.data.worlds.new("w"); sc.world = w; w.use_nodes = True
w.node_tree.nodes["Background"].inputs["Color"].default_value = (P["bg"], P["bg"], P["bg"], 1)

# ---------- render ----------
sc.render.engine = "CYCLES"; cy = sc.cycles
cy.samples = P["samples"]; cy.use_denoising = True
cy.transparent_max_bounces = 128; cy.max_bounces = 32; cy.glossy_bounces = 8; cy.transmission_bounces = 32
try:
    prefs = bpy.context.preferences.addons["cycles"].preferences
    for kind in ("OPTIX", "CUDA", "HIP", "ONEAPI"):
        try:
            prefs.compute_device_type = kind; prefs.get_devices()
        except TypeError:
            continue
        if any(dv.type == kind for dv in prefs.devices):
            for dv in prefs.devices: dv.use = dv.type == kind
            cy.device = "GPU"; break
except Exception as ex:
    print("gpu setup:", ex)
sc.render.resolution_x = P["res"]; sc.render.resolution_y = int(P["res"] / P["aspect"]); sc.render.resolution_percentage = 100
sc.view_settings.view_transform = "AgX"; sc.view_settings.exposure = P["exposure"]
try: sc.view_settings.look = "AgX - " + P["look"]
except TypeError: pass
sc.render.filepath = OUT; sc.render.image_settings.file_format = "PNG"
print(f"render: {len(F)} tris ({int(keep.sum())} shown), {len(borders)} border edges, R {R:.2f}, device {cy.device}, "
      f"cam dist {d:.2f}, focus {cd.dof.focus_distance:.2f} (films {lo:.2f}..{hi:.2f})", flush=True)
bpy.ops.render.render(write_still=True)
json.dump(dict(P, obj=OBJ, R=R, **WET_INFO, cam_dist=d, focus_distance=cd.dof.focus_distance, device=cy.device),
          open(os.path.splitext(OUT)[0] + ".json", "w"), indent=1)
print("wrote", OUT, flush=True)
