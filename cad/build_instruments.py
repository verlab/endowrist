"""Build the instrument family in instruments/<id>_<name>/ (MJCF + URDF) and meshes/<id>/.

Every variant starts from the root mjmodel.xml (Cadiere 471049): same body tree, joint names, actuators
and housing. Only the parts that differ are rebuilt. Sources of the geometry, per instrument, are in SPEC
and in instruments/README.md; "assumed" values there are NOT measured.

Wrist frame used here (as in build_cadiere.py): X = yaw axis, Y = pitch axis / jaw opening, Z = distal.
Usage: pip install -r requirements.txt cadquery trimesh scipy ; python cad/build_instruments.py [id ...]
"""
import copy, json, math, os, sys
import xml.etree.ElementTree as ET
import numpy as np, trimesh, mujoco, cadquery as cq
from cadquery import Workplane as W, Vector as V
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.join(HERE, "..")
sys.path.insert(0, HERE)
import build_cadiere as B
from build_cadiere import box, cylX, cylY, cylZ, union, polyYZ
TP = os.path.join(HERE, "third_party", "dvrk")
RHO = dict(carbon=1600, black_plastic=1200, steel=7900, steel_dark=7900, steel_bright=7900, ptfe=2200, cartridge_blue=1300, cartridge_grey=1300)
NEWMAT = dict(ptfe=(".90 .89 .85", .1, .2), cartridge_blue=(".16 .36 .66", .3, .4), cartridge_grey=(".55 .57 .60", .3, .4))
L0, TIP0, PY0, WL0 = B.L_PIVOT, B.TIP, B.PY, 327.7     # Cadiere: catalogue working length 32.77 cm
D = math.radians

# py: pitch->yaw axis, tip: yaw axis->tip (closed), wl: catalogue working length, open: total jaw opening (deg)
SPEC = {
 "470093": dict(name="prograsp", title="ProGrasp Forceps", label=("PROGRASP", "FORCEPS"), py=10.7, tip=28.7, wl=335.3, open=60, kind="dvrk", mesh="093", T=21.0, hinge=7.7, wrist="0107"),
 "470179": dict(name="monopolar_curved_scissors", title="Monopolar Curved Scissors (Hot Shears)", label=("CURVED", "SCISSORS"), py=9.1, tip=13.05, wl=317.5, open=58, kind="dvrk", mesh="179", T=13.05),
 "470309": dict(name="mega_suturecut", title="Mega SutureCut Needle Driver", label=("MEGA", "SUTURECUT"), py=10.0, tip=10.8, wl=317.5, open=80, kind="dvrk", mesh="309", T=10.8, s=100., wrist="0100"),
 "480422": dict(name="vessel_sealer_extend", title="Vessel Sealer Extend", label=("VESSEL", "SEALER"), py=9.1, tip=20.5, wl=321.0, open=80, wristlim=60, kind="sealer"),
 "480275": dict(name="harmonic_ace", title="Harmonic ACE Curved Shears", label=("HARMONIC", "ACE"), py=0, tip=22.0, wl=268.4, open=35, kind="harmonic"),
 "470298": dict(name="endowrist_stapler_45", title="EndoWrist Stapler 45", label=("STAPLER", "45"), staple=45, open=22, wristlim=45, kind="stapler", cart="cartridge_grey", body="steel_dark"),
 "480445": dict(name="sureform_45", title="SureForm 45", label=("SUREFORM", "45"), staple=45, open=22, wristlim=60, kind="stapler", cart="cartridge_blue", body="steel"),
 "480460": dict(name="sureform_60", title="SureForm 60", label=("SUREFORM", "60"), staple=60, open=22, wristlim=60, kind="stapler", cart="cartridge_blue", body="steel"),
}
RST = 6.0                       # stapler shaft radius: assumed from the 12 mm cannula class
KST = RST / B.R                 # the 8 mm wrist is scaled by this factor as a stand-in for the stapler wrist
for s in SPEC.values():
    if s["kind"] == "stapler": s.update(py=PY0 * KST, tip=16.0 + s["staple"] + 8.0)

# ---------- helpers ----------
PERM = dict(roll=[0, 1, 2], pitch=[2, 0, 1], yaw=[1, 2, 0], jaw=[1, 2, 0], housing=[0, 1, 2])
def tess(s, fine=.015, ang=.2):
    v = s.val() if len(s.vals()) == 1 else cq.Compound.makeCompound(s.vals())
    p, f = v.tessellate(fine, ang)
    m = trimesh.Trimesh(np.array([q.toTuple() for q in p]), np.array(f), process=True)
    return m, v.Volume()
def loft(wires): return W(cq.Solid.makeLoft(wires))
def ell(c, n, rx, ry):      # elliptic wire centred at c, normal n in the XZ plane, rx along local X
    n = V(*n).normalized(); xd = V(n.z, 0, -n.x)
    return cq.Wire.assembleEdges([cq.Edge.makeEllipse(rx, ry, V(*c), 0, 360, n, xd)]) if rx > ry + 1e-6 else cq.Wire.makeCircle(ry, V(*c), n)
def rect(c, n, w, y0, y1):  # rectangle of width w between y0 and y1 (relative to c)
    n = V(*n).normalized(); xd = V(n.z, 0, -n.x); c = V(*c); a = xd * (w / 2)
    return cq.Wire.makePolygon([c - a + V(0, y0, 0), c + a + V(0, y0, 0), c + a + V(0, y1, 0), c - a + V(0, y1, 0)], close=True)
def dvrk(fn, s, R, t):
    m = trimesh.load(os.path.join(TP, fn), force="mesh"); m.merge_vertices(merge_norm=True, merge_tex=True)
    return trimesh.Trimesh(m.vertices * s @ np.asarray(R).T + t, m.faces, process=True)
RZPI = np.diag([-1., -1., 1.])
RPY = lambda r, p, y: trimesh.transformations.euler_matrix(r, p, y)[:3, :3]

# ---------- parts: list of (name, body, material, mesh in body frame [mm], volume mm3) ----------
def P(name, body, mat, solid, **k):
    m, vol = tess(solid, **k); m.vertices = m.vertices[:, PERM["jaw" if body.startswith("jaw") else body]]
    return (name, body, mat, m, vol)

def parts_dvrk(c):
    s = c.get("s", 1.); out = []
    # dVRK jaw_1 opens towards +x; here jaw_1 opens towards -x, so the two files are swapped
    for ours, theirs in (("jaw_1", 2), ("jaw_2", 1)):
        m = dvrk(f"tip_{c['mesh']}_{theirs}.obj", s, RZPI, [0, c["T"], 0]); out.append((ours, ours, "steel", m, abs(m.volume)))
    if "wrist" in c:
        w = c["wrist"]; ox = {"0100": 21.0, "0107": 39.0}[w]
        m = dvrk(f"wrist_pitch_{w}.obj", 100., RPY(0, math.pi / 2, math.pi / 2), [ox, 0, 0]); out.append(("clevis_distal", "pitch", "steel", m, abs(m.volume)))
        t = {"0100": [-.236, -10.278, 0], "0107": [0, -20.6, -.05]}[w]
        m = dvrk(f"wrist_yaw_{w}.obj", 100., RPY(math.pi, 0, math.pi), t); out.append(("yaw_drive", "yaw", "steel_dark", m, abs(m.volume)))
    return out

def parts_sealer(c):
    T = c["tip"]; out = []
    plan = (W("XZ").moveTo(-1.95, 1.0).lineTo(-1.95, 3.0).lineTo(-2.75, 5.2).spline([(-2.6, 11), (-2.15, 16.5), (-1.3, T - .6)], includeCurrent=True)
            .threePointArc((0, T), (1.3, T - .6)).spline([(2.15, 16.5), (2.6, 11), (2.75, 5.2)], includeCurrent=True).lineTo(1.95, 3.0).lineTo(1.95, 1.0).close().extrude(6, both=True))
    for n, s in (("jaw_1", -1), ("jaw_2", 1)):
        prof = [(s * .42, 1.4), (s * .42, T + 1), (s * 1.05, T + 1), (s * 1.15, T - .8), (s * 1.75, 13), (s * 2.35, 6), (s * 2.35, 1.4)]
        body = polyYZ(prof, -4, 4).intersect(plan).intersect(cylZ(3.0, 0, T + 1))
        x0, x1 = (.03, 1.95) if s > 0 else (-1.95, -.03); m = (x0 + x1) / 2
        body = body.cut(cylX(2.52, min(-x0, -x1) - .1, max(-x0, -x1) + .03))
        hub = cylX(2.38, x0, x1).cut(cylX(3, m - .3, m + .3).cut(cylX(1.85, m - .4, m + .4)).intersect(box(-3, 3, -3, 3, -3, 1.2)))
        body = union([body, hub, box(x0, x1, min(0, s * 2.2), max(0, s * 2.2), .8, 2.9)]).cut(cylX(.7, -3, 3))
        slot = box(-.3, .3, -1, 1, 5.5, T - 2.2)
        plate = W("XZ").polyline([(-2.3, 5.6), (2.3, 5.6), (2.15, 11), (1.75, 16.5), (.95, T - .6), (-.95, T - .6), (-1.75, 16.5), (-2.15, 11)]).close().extrude(1, both=True)
        plate = plate.intersect(box(-4, 4, min(s * .06, s * .55), max(s * .06, s * .55), 0, T)).cut(slot)
        for k in range(14): plate = plate.cut(cylX(.09, -4, 4, s * .06, 6.4 + k * .95))       # texture, visual
        body = body.cut(slot)
        out += [P(n, n, "black_plastic", body), P(n + "_electrode", n, "steel_bright", plate)]
    return out

def parts_harmonic(c):
    # rigid (non-wristed) shears: the roll body ends at Z = 0, where the jaws start
    T = c["tip"]; cx = lambda z: 3.2 * (max(z, 0) / T) ** 2; nx = lambda z: (6.4 * max(z, 0) / T ** 2, 0, 1)
    zs = [-2, 1.5, 6, 11, 16, 20, T - .25]; r = lambda z: 1.75 - .75 * max(z, 0) / T; yb = .75
    blade = loft([cq.Wire.makeCircle(r(z), V(cx(z), yb, z), V(*nx(z))) for z in zs])
    tube = cylZ(4.15, -14, -1.5).union(W(cq.Solid.makeCone(4.15, 3.5, 2.5, V(0, 0, -1.5), V(0, 0, 1)))).cut(cylZ(2.6, -13, 2))
    tube = tube.cut(box(-2.3, 2.3, -6, -.6, -3.2, 3)); seal = cylZ(2.58, -2.6, -2.2).cut(cylZ(1.7, -4, 0))
    zz = [.2, 4, 8, 12, 16, 20, T]; h = lambda z: 1.35 - .55 * z / T; w = lambda z: 4.0 - 1.4 * z / T
    bot = lambda z: yb - r(z) - .02
    oy, oz = -2.4, -1.4                                                                  # clamp-arm hinge
    arm = loft([rect((cx(z), 0, z), nx(z), w(z), bot(z) - .75 - h(z), bot(z) - .55) for z in zz])
    pad = loft([rect((cx(z), 0, z), nx(z), w(z) - 1.1, bot(z) - .56, bot(z)) for z in zz[1:]])
    root = box(-2.05, 2.05, -3.3, -1.55, -2.2, 1.2).union(cylX(.95, -2.05, 2.05, oy, oz)); arm = arm.union(root).cut(cylX(.45, -3, 3, oy, oz))
    c["hinge_roll"] = (0, oy, oz)
    mv = lambda s: s.translate((0, -oy, -oz))
    f = lambda n, m, s: (lambda q: (n, "jaw_1", m, q[0], q[1]))(tess(mv(s)))           # jaw_1 keeps the roll axes here
    return [P("tube", "roll", "steel", tube), P("seal", "roll", "dark", seal), P("blade", "roll", "steel_bright", blade, fine=.003, ang=.06),
            P("pin_clamp", "roll", "steel_dark", cylX(.44, -2.9, 2.9, oy, oz)), f("clamp_arm", "steel", arm), f("clamp_pad", "ptfe", pad)]

def parts_stapler(c):
    R, T, Ls = 5.95, c["tip"], c["staple"]; hy, hz = -2.4, 9.0; deck = -.45
    hub = cylX(3.5, -2.75, 2.75).union(box(-2.75, 2.75, -3.2, 3.2, 0, 4.2)).cut(cylX(.97, -4, 4))
    block = cylZ(R, 3.7, 11.5).cut(cylZ(R + 1, 3.7, 4.2).cut(cylZ(5.2, 3, 5))).cut(box(-7, 7, -7, deck - .1, 7.2, 13).intersect(box(-4.6, 4.6, -7, 0, 0, 13))).cut(box(-7, 7, -7, deck, 11, 13))
    chan = cylZ(R, 11.4, T - 9).intersect(box(-7, 7, deck + 1.0, 7, 0, T)).cut(box(-4.45, 4.45, -1, 3.9, 11, T))
    low = union([hub, block, chan])
    cart = box(-4.4, 4.4, deck, 3.85, 11.6, T - 9).union(cylZ(4.9, T - 9.4, T).intersect(box(-7, 7, deck, 7, 0, T)))
    cart = cart.cut(polyYZ([(deck - .01, T - 2.2), (deck - .01, T + 1), (8, T + 1), (8, T - 8.8), (3.2, T - 5.2)], -7, 7)).cut(box(-.4, .4, deck - 1, deck + 2.4, 13, T - 9))
    pock = [box(x - .22, x + .22, deck - .03, deck + .02, z, z + 2.9) for i, x in enumerate((1.25, 2.3, 3.35)) for z in np.arange(16 + (2 if i == 1 else 0), 16 + Ls - 2.9, 4.0)]
    pock += [p.mirror("YZ") for p in pock]
    marks = [box(R * .955 * s - .08, R * .955 * s + .08, 1.35, 2.5 if k % 2 else 3.4, 16 + 5 * k - .12, 16 + 5 * k + .12) for k in range(int(Ls / 5) + 1) if 16 + 5 * k < T - 9.5 for s in (1, -1)]
    # anvil: slim upper jaw hinged at (hy, hz), slightly bent at the tip
    y0, y1 = deck - .75, -4.75
    anv = cylZ(R - .1, hz - 1.6, T - .5).intersect(polyYZ([(y0, 12), (y0, T - 9), (y0 - .9, T - .5), (y0 - 2.0, T - .5), (y1, T - 10), (y1, hz + 1), (y1 + .9, hz - 1.6), (y0 - .2, hz - 1.6)], -4.3, 4.3))
    anv = anv.cut(box(-.4, .4, y0 - 1.3, y0 + 1, 13, T - 10)).cut(W("XZ").polyline([(4.4, T - 9), (4.4, T + 1), (1.6, T + 1)]).close().extrude(9, both=True)).cut(W("XZ").polyline([(-4.4, T - 9), (-4.4, T + 1), (-1.6, T + 1)]).close().extrude(9, both=True))
    anv = anv.cut(cylX(.7, -6, 6, hy, hz)); c["hinge_yaw"] = (hy, hz)
    comp = lambda l: cq.Workplane(obj=cq.Compound.makeCompound([s for q in l for s in q.solids().vals()]))
    return [P("channel", "yaw", c["body"], low), P("cartridge", "yaw", c["cart"], cart), P("staple_pockets", "yaw", "dark", comp(pock)), P("marks", "yaw", "dark", comp(marks)),
            P("pin_anvil", "yaw", "steel_dark", cylX(.68, -5.2, 5.2, hy, hz)), P("anvil", "jaw_1", c["body"], anv.translate((0, -hy, -hz)))]
BUILD = dict(dvrk=parts_dvrk, sealer=parts_sealer, harmonic=parts_harmonic, stapler=parts_stapler)

# ---------- MJCF ----------
F = lambda v: " ".join("%.6g" % (0 if abs(x) < 1e-12 else x) for x in v)
def boxes(m, axis, n, skip=0.):
    """collision: axis-aligned boxes over n slices of the mesh along `axis` (mm)"""
    lo, hi = m.bounds[:, axis]; lo = max(lo, skip); out = []; e = np.linspace(lo, hi, n + 1)
    for a, b in zip(e, e[1:]):
        s = trimesh.intersections.slice_mesh_plane(trimesh.intersections.slice_mesh_plane(m, np.eye(3)[axis], np.eye(3)[axis] * a), -np.eye(3)[axis], np.eye(3)[axis] * b)
        if len(s.vertices): out.append(s.bounds)
    return out
def mjcf(pid, c, parts):
    tree = ET.parse(os.path.join(ROOT, "mjmodel.xml")); r = tree.getroot(); r.set("model", f"{c['name']}_{pid}")
    r.find("compiler").set("meshdir", "../../meshes"); asset = r.find("asset")
    body = {b.get("name"): b for b in r.iter("body")}; J = {j.get("name"): j for j in r.iter("joint") if j.get("name")}
    parent = {ch: p for p in r.iter() for ch in p}
    bn = dict(housing="housing_link", roll="PSM1_roll_link", pitch="PSM1_wrist_pitch_link", yaw="PSM1_wrist_yaw_link", jaw_1="PSM1_jaw_1_link", jaw_2="PSM1_jaw_2_link")
    def rmgeom(name):
        for b in body.values():
            for g in list(b.findall("geom")):
                if g.get("name") == name: b.remove(g)
    kind = c["kind"]; L = L0 + TIP0 + PY0 + (c["wl"] - WL0 if "wl" in c else 0) - c["py"] - c["tip"] if "wl" in c else L0
    c["L"] = L; base = np.array([-.025, 0, .467])
    body["housing_link"].set("pos", F(base - [0, 0, L / 1000]))
    drop = {"v_jaw_1", "v_jaw_2", "v_label_text", "v_shaft"} | {g.get("name") for b in ("jaw_1", "jaw_2") for g in body[bn[b]].findall("geom") if g.get("name").startswith("c_")}
    if "wrist" in c: drop |= {"v_clevis_distal", "v_pin_yaw", "v_pulleys", "v_idler_screws", "v_cables_pitch"}
    if kind == "harmonic": drop |= {"v_clevis_proximal", "v_cuff_bore", "v_pin_pitch", "v_cables_roll"}
    for n in drop: rmgeom(n)
    # sleeve sits on the housing face; wrist meshes are scaled for the 12 mm staplers
    k = KST if kind == "stapler" else 1.
    for b in body.values():
        for g in b.findall("geom"):
            if g.get("name") == "v_sleeve": g.set("pos", F([0, 0, -(L - L0 * (1.2 if k > 1 else 1.)) / 1000]) if k > 1 else F([0, 0, -(L - L0) / 1000]))
            if g.get("name") == "c_shaft": g.set("size", "%.5g" % (B.R * k / 1000)); g.set("fromto", F([0, 0, -(L - 4) / 1000, 0, 0, -.0045]))
            if g.get("name") == "c_wrist" and kind != "harmonic": g.set("fromto", F([.001, 0, 0, max(c["py"] - 1.6, 2) / 1000, 0, 0])); g.set("size", "%.5g" % (.0032 * k))
    if k > 1:
        for me in asset.findall("mesh"):
            if me.get("name") in ("clevis_proximal", "cuff_bore", "pin_pitch", "cables_roll", "clevis_distal", "pin_yaw", "pulleys", "idler_screws", "cables_pitch"): me.set("scale", F([k / 1000] * 3))
            if me.get("name") == "sleeve": me.set("scale", F([1.2 / 1000] * 3))
        for b in body.values():
            for g in b.findall("geom"):
                if g.get("name") in ("v_clevis_proximal", "v_clevis_distal"): g.set("material", "steel_dark")
    yaw = body[bn["yaw"]]; roll = body[bn["roll"]]; pitch = body[bn["pitch"]]
    yaw.set("pos", F([c["py"] / 1000, 0, 0]))
    site = yaw.find("site"); site.set("pos", F([0, c["tip"] / 1000, 0])); body["PSM1_tool_tip_link"].set("pos", F([0, c["tip"] / 1000, 0]))
    if "wristlim" in c:
        for j in ("wrist_pitch", "wrist_yaw"): J[j].set("range", F([-D(c["wristlim"]), D(c["wristlim"])]))
    J["jaw"].set("range", F([0, D(c["open"])]))
    eq = r.find("equality"); act = r.find("actuator")
    if kind == "dvrk" and "hinge" in c:      # ProGrasp: the jaw hinge slides 7.7 -> 5.5 mm over 60 deg (dvrk_model)
        ax = ET.Element("body", name="PSM1_jaw_axis_link", pos=F([0, c["hinge"] / 1000, 0])); yaw.insert(list(yaw).index(body["PSM1_jaw_link"]), ax)
        ET.SubElement(ax, "inertial", pos="0 0 0", mass="1e-4", diaginertia="1e-9 1e-9 1e-9"); ET.SubElement(ax, "joint", name="jaw_axis", type="slide", axis="0 1 0", range="-0.0025 0.0002")
        for b in ("PSM1_jaw_1_link", "PSM1_jaw_2_link"): yaw.remove(body[b]); ax.append(body[b])
        ET.SubElement(eq, "joint", joint1="jaw_axis", joint2="jaw", polycoef="0 -0.002100845 0 0 0")
    if kind in ("stapler", "harmonic"):      # single moving jaw
        yaw.remove(body["PSM1_jaw_2_link"]); [eq.remove(e) for e in list(eq) if e.get("joint1") == "jaw_2"]
        [e.set("polycoef", "0 1 0 0 0") for e in eq if e.get("joint1") == "jaw_1"]
        [act.remove(a) for a in list(act) if a.get("joint") == "jaw_2"]
    if kind == "stapler": body["PSM1_jaw_1_link"].set("pos", F([c["hinge_yaw"][0] / 1000, c["hinge_yaw"][1] / 1000, 0]))
    if kind == "harmonic":                   # no wrist: jaw bodies hang from the roll body
        for b in ("PSM1_jaw_link", "PSM1_jaw_1_link", "PSM1_tool_tip_link"): yaw.remove(body[b]); roll.append(body[b])
        yaw.remove(site); roll.insert(0, site); tx = 3.2 / 1000; site.set("pos", F([tx, 0, c["tip"] / 1000]))
        body["PSM1_tool_tip_link"].set("pos", F([tx, 0, c["tip"] / 1000])); body["PSM1_tool_tip_link"].set("quat", "1 0 0 0")
        body["PSM1_jaw_1_link"].set("pos", F(np.array(c["hinge_roll"]) / 1000)); roll.remove(pitch)
        for j in ("jaw", "jaw_1"): J[j].set("axis", "1 0 0")
        [act.remove(a) for a in list(act) if a.get("joint") in ("wrist_pitch", "wrist_yaw")]
    # new meshes
    out = os.path.join(ROOT, "meshes", pid); os.makedirs(out, exist_ok=True)
    for f in os.listdir(out): os.remove(os.path.join(out, f))
    for n, cc in NEWMAT.items():
        if any(p[2] == n for p in parts): asset.insert(1, ET.Element("material", name=n, rgba=cc[0] + " 1", specular=str(cc[1]), shininess=str(cc[2])))
    for n, b, mat, m, vol in parts:
        B.write_obj(os.path.join(out, n + ".obj"), m.vertices, m.faces)
        for old in asset.findall("mesh"):
            if old.get("name") == n: asset.remove(old)
        ET.SubElement(asset, "mesh", name=n, file=f"{pid}/{n}.obj", scale=".001 .001 .001", inertia="exact" if m.is_watertight else "convex")
        g = ET.Element("geom", {"class": "visual", "name": "v_" + n, "mesh": n, "material": mat}); rho = 0 if b == "housing" else RHO.get(mat, 0)
        g.set("mass", "%.4g" % (vol * rho * 1e-9)); p = body[bn[b]]; i = max([list(p).index(x) for x in p if x.tag in ("joint", "geom", "inertial")] + [-1]); p.insert(i + 1, g)
        if b in ("jaw_1", "jaw_2") and mat not in ("steel_bright", "ptfe") or n in ("channel", "cartridge", "blade", "tube"):
            ax_ = 2 if b in ("roll",) or kind == "harmonic" else 1
            for q, bb in enumerate(boxes(m, ax_, 1 if n in ("channel", "cartridge", "tube") else 5, 2.6 if kind in ("sealer",) else -99)):
                p.append(ET.Element("geom", {"class": "collision", "name": f"c_{n}_{q}", "type": "box", "size": F((bb[1] - bb[0]) / 2000), "pos": F(bb.mean(0) / 1000)}))
    used = {g.get("mesh") for g in r.iter("geom") if g.get("mesh")}
    [asset.remove(me) for me in asset.findall("mesh") if me.get("name") not in used]
    d = os.path.join(ROOT, "instruments", f"{pid}_{c['name']}"); os.makedirs(d, exist_ok=True)
    ET.indent(tree, "  "); r.insert(0, ET.Comment(f" {c['title']}, REF {pid}. Generated by cad/build_instruments.py; see instruments/README.md for sources and assumptions. "))
    p = os.path.join(d, "mjmodel.xml"); tree.write(p); return d

# ---------- URDF (generic) ----------
def rpy(q):
    R = np.zeros(9); mujoco.mju_quat2Mat(R, np.asarray(q, float)); R = R.reshape(3, 3); p = np.arcsin(np.clip(-R[2, 0], -1, 1))
    return (np.arctan2(R[2, 1], R[2, 2]), p, np.arctan2(R[1, 0], R[0, 0])) if abs(np.cos(p)) > 1e-6 else (np.arctan2(-R[1, 2], R[1, 1]), p, 0.)
def urdf(d, pid, c):
    m = mujoco.MjModel.from_xml_path(os.path.join(d, "mjmodel.xml")); nm = lambda b: m.body(b).name.replace("PSM1_", "")
    files = {me.get("name"): (me.get("file"), me.get("scale")) for me in ET.parse(os.path.join(d, "mjmodel.xml")).getroot().iter("mesh")}
    rt = m.body("PSM1_roll_link").id; sub = [b for b in range(m.nbody) if b == rt or (b > rt and any(a == rt for a in anc(m, b)))]
    o = ['<?xml version="1.0"?>', f'<!-- {c["title"]}, REF {pid}. Generated by cad/build_instruments.py from mjmodel.xml. Units: m, kg, rad.', '     Base frame: shaft axis, in the plane of the disc face; +z distal. -->',
         f'<robot name="{c["name"]}_{pid}">', '  <mujoco><compiler strippath="false" discardvisual="false" fusestatic="false" boundmass="1e-6" boundinertia="1e-10"/></mujoco>']
    for i in range(m.nmat): o.append(f'  <material name="{m.mat(i).name}"><color rgba="{F(m.mat_rgba[i])}"/></material>')
    for b in [m.body("housing_link").id] + sub:
        o.append(f'  <link name="{nm(b)}">')
        if b != m.body("housing_link").id and m.body_mass[b] > 0:
            I = m.body_inertia[b]; o.append(f'    <inertial><origin xyz="{F(m.body_ipos[b])}" rpy="{F(rpy(m.body_iquat[b]))}"/><mass value="{m.body_mass[b]:.6g}"/><inertia ixx="{I[0]:.4g}" iyy="{I[1]:.4g}" izz="{I[2]:.4g}" ixy="0" ixz="0" iyz="0"/></inertial>')
        for g in np.flatnonzero(m.geom_bodyid == b):
            n = m.geom(g).name; R = np.zeros(9)
            if n.startswith("v_"):
                f, sc = files[n[2:]]; mid = m.geom_dataid[g]       # undo MuJoCo's mesh recentring
                q = np.zeros(4); mujoco.mju_negQuat(q, m.mesh_quat[mid]); Q = np.zeros(4); mujoco.mju_mulQuat(Q, m.geom_quat[g], q); mujoco.mju_quat2Mat(R, Q)
                t = m.geom_pos[g] - R.reshape(3, 3) @ m.mesh_pos[mid]; t[np.abs(t) < 1e-7] = 0
                o.append(f'    <visual name="{n[2:]}"><origin xyz="{F(t)}" rpy="0 0 0"/><geometry><mesh filename="../../meshes/{f}" scale="{sc}"/></geometry><material name="{m.mat(m.geom_matid[g]).name}"/></visual>')
            else:
                s = m.geom_size[g]; geo = f'<box size="{F(2 * s)}"/>' if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX else f'<cylinder radius="{s[0]:.6g}" length="{2 * s[1]:.6g}"/>'
                o.append(f'    <collision name="{n[2:]}_col"><origin xyz="{F(m.geom_pos[g])}" rpy="{F(rpy(m.geom_quat[g]))}"/><geometry>{geo}</geometry></collision>')
        o.append("  </link>")
    mim = {m.joint(m.eq_obj1id[e]).name: m.eq_data[e][:2] for e in range(m.neq)}; jr = m.joint("jaw").range
    for b in sub:
        p = "housing_link" if b == rt else nm(m.body_parentid[b]); pos = m.body_pos[b] - (m.body("housing_link").pos if b == rt else 0)
        og = f'<parent link="{p}"/><child link="{nm(b)}"/><origin xyz="{F(pos)}" rpy="{F(rpy(m.body_quat[b]))}"/>'
        if m.body_jntnum[b] == 0: o.append(f'  <joint name="{nm(b).replace("_link", "")}" type="fixed">{og}</joint>'); continue
        j = m.body_jntadr[b]; n = m.joint(j).name; lo, hi = m.jnt_range[j]; x = ""
        if n in mim: k = mim[n][1]; lo, hi = sorted(mim[n][0] + k * jr); x = f'<mimic joint="jaw" multiplier="{k:.7g}" offset="{mim[n][0]:.6g}"/>'
        ty = "prismatic" if m.jnt_type[j] == mujoco.mjtJoint.mjJNT_SLIDE else "revolute"
        o.append(f'  <joint name="{n}" type="{ty}">{og}<axis xyz="{F(m.jnt_axis[j])}"/><limit lower="{lo:.6g}" upper="{hi:.6g}" effort="5" velocity="10"/><dynamics damping="0.1" friction="0"/>{x}</joint>')
    o.append("</robot>"); open(os.path.join(d, "instrument.urdf"), "w").write("\n".join(o) + "\n")
def anc(m, b):
    while b: b = m.body_parentid[b]; yield b

def labels(c):
    txt = []; a, b = c["label"]; sz = min(4.0, 4.0 * 8.2 / max(len(a), len(b), 8.2))
    for sd in (1, -1):
        for t, x, z in [(a, 15.7, -24), (b, 10.7, -24), ("12 mm" if c["kind"] == "stapler" else "8 mm", -6.4, -19.8)]: txt += B.label(t, sz, x, z, sd).Solids()
    return ("label_text", "housing", "ink", tess(cq.Workplane(obj=cq.Compound.makeCompound(txt)), .03)[0], 0)

if __name__ == "__main__":
    for pid in sys.argv[1:] or SPEC:
        c = SPEC[pid]; parts = BUILD[c["kind"]](c)
        L = L0 + TIP0 + PY0 + c["wl"] - WL0 - c["py"] - c["tip"] if "wl" in c else L0
        R = RST if c["kind"] == "stapler" else B.R; z1 = -B.CUFF * (KST if R == RST else 1) if c["kind"] != "harmonic" else -13.5
        parts += [P("shaft", "roll", "carbon", cylZ(R, -L + 3, z1).cut(cylZ(R - .8, -L + 2, z1 + 1))), labels(c)]
        d = mjcf(pid, c, parts); urdf(d, pid, c)
        print(pid, c["title"], "| L = %.1f mm, yaw = %.1f, tip = %.2f |" % (L, c["py"], c["tip"]), "; ".join(f"{p[0]} {'ok' if p[3].is_watertight else 'open'}" for p in parts))
