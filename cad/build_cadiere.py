"""Modelo CAD parametrico da pinca da Vinci Xi Cadiere Forceps (REF 471049).

Medidas em mm, estimadas por fotogrametria a partir de 15 fotos. Escala: diametro da haste D_SHAFT.
Referencial do punho (configuracao zero): origem no eixo de pitch, X = eixo de yaw,
Y = eixo de pitch / direcao de abertura das mandibulas, Z = distal.
Referencial da carcaca: origem na haste, no plano da face dos discos, X = lado dos discos, Z = distal.
Uso: pip install cadquery trimesh ; python build_cadiere.py
"""
import math, os
import cadquery as cq
from cadquery import Workplane as W, Vector as V

# ---------- parametros ----------
D_SHAFT = 8.46      # HIPOTESE DE ESCALA: conferir com paquimetro (todo o resto escala junto)
L_PIVOT = 532.0     # face da carcaca -> eixo de pitch (+-9 mm)
CUFF    = 9.4       # fim da haste preta -> eixo de pitch
PY      = 9.1       # eixo de pitch -> eixo de yaw
TIP     = 19.3      # eixo de yaw -> ponta
TOOTH   = 0.72      # passo dos dentes
R = D_SHAFT / 2
HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..", "meshes")
parts = {}          # nome -> (solido, corpo, material)

def add(name, s, body, mat): parts[name] = (s, body, mat)
def cylY(r, y0, y1, x=0, z=0):
    return W(cq.Solid.makeCylinder(r, y1 - y0, V(x, y0, z), V(0, 1, 0)))
def cylX(r, x0, x1, y=0, z=0):
    return W(cq.Solid.makeCylinder(r, x1 - x0, V(x0, y, z), V(1, 0, 0)))
def cylZ(r, z0, z1, x=0, y=0):
    return W(cq.Solid.makeCylinder(r, z1 - z0, V(x, y, z0), V(0, 0, 1)))
def box(x0, x1, y0, y1, z0, z1):
    return W(cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0)))
def polyYZ(pts, x0, x1):   # poligono (y,z) extrudado em X
    return W("YZ").polyline(pts).close().extrude(x1 - x0).translate((x0, 0, 0))
def polyXZ(pts, y0, y1):   # poligono (x,z) extrudado em Y (normal de XZ e -Y)
    return W("XZ").polyline(pts).close().extrude(-(y1 - y0)).translate((0, y0, 0))
def union(l):
    a = l[0]
    for b in l[1:]: a = a.union(b)
    return a
def rot(s): return s.rotate((0, 0, 0), (0, 0, 1), 180)
def cable(pts, r=0.23):
    vs = [V(*p) for p in pts]
    sol = []
    for a, b in zip(vs, vs[1:]):
        sol.append(W(cq.Solid.makeCylinder(r, (b - a).Length, a, b - a)))
    for p in vs[1:-1]: sol.append(W("XY").sphere(r).translate(p.toTuple()))
    return union(sol)
def ring_pulley(r, y0, y1, x=0, z=0, bore=0.55):
    """polia de eixo Y com canal em V"""
    h = y1 - y0; m = h / 2; g = 0.34
    prof = [(bore, 0), (r, 0), (r, m - g), (r - .42, m - .12), (r - .42, m + .12), (r, m + g), (r, h), (bore, h)]
    p = W("XY").polyline(prof).close().revolve(360, (0, 0), (0, 1))
    return p.translate((x, y0, z))
def ring_cable(r, y, x=0, z=0, c=0.23):
    return W(cq.Solid.makeTorus(r, c, V(x, y, z), V(0, 1, 0)))

# ---------- haste, luva e garfo proximal (corpo roll) ----------
z_cuff = -CUFF
add("shaft", cylZ(R, -L_PIVOT + 3, z_cuff).cut(cylZ(R - .8, -L_PIVOT + 2, z_cuff + 1)), "roll", "carbon")
sleeve = (W("XZ").polyline([(R - .1, -4), (6.7, -4), (6.7, 1.6), (6.2, 2.2), (5.7, 4.6), (5.1, 5.2), (R - .1, 5.2)]).close()
          .revolve(360, (0, 0), (0, 1))).cut(box(-.8, .8, -7, -5.2, 1.8, 6)).translate((0, 0, -L_PIVOT))
add("sleeve", sleeve, "roll", "black_plastic")

arms = W("XZ").moveTo(-2.42, -3.6).lineTo(-2.42, 0).threePointArc((0, 2.42), (2.42, 0)).lineTo(2.42, -3.6).close().extrude(5, both=True)
arms = arms.intersect(cylZ(R, -4, 3)).cut(box(-5, 5, -3.35, 3.35, -5, 4))
cuff = cylZ(R, z_cuff, -3.3).edges(">Z").fillet(.35).cut(cylZ(3.45, -8.2, 0))
clevis = cuff.union(arms)
clevis = clevis.cut(cylY(.62, -5, 5))
add("clevis_proximal", clevis, "roll", "steel")
add("cuff_bore", cylZ(3.44, -4.3, -4.0), "roll", "dark")
add("pin_pitch", cylY(.6, -3.85, 3.85), "roll", "steel_dark")

RP = 1.95; ys = [1.85, 2.78]
cr = []
for s in (1, -1):
    for y in ys:
        for sx in (1, -1): cr.append(cable([(sx * (RP - .2), s * y, -8), (sx * (RP - .2), s * y, 0)]))
for sx in (1, -1): cr.append(cable([(sx * 2.5, 0, -8), (sx * 2.5, 0, -.2)], .28))
add("cables_roll", cq.Workplane(obj=cq.Compound.makeCompound([c.val() for c in cr])), "roll", "cable")

# ---------- garfo distal (corpo wrist_pitch) ----------
tongue = cylY(2.75, -1.3, 1.3).cut(cylY(4, -.42, .42).cut(cylY(2.25, -.5, .5)))
web = box(-2.35, 2.35, -1.3, 1.3, 0, 5.9).cut(box(-5, 5, -.42, .42, 1.2, 4.2).cut(box(-1.2, 1.2, -1, 1, 0, 5)))
ear_yz = [(-.6, .7), (-3.3, 2.9), (-3.4, 5.4), (-2.75, 8.0), (-1.5, 10.1), (0, PY + 1.68), (1.5, 10.2), (2.65, 8.7), (3.2, 6.5), (3.1, 5.2), (1.05, 4.3), (.6, .7)]
prof = W("YZ").moveTo(-.9, .9).lineTo(-3.2, 2.9).spline([(-3.42, 5.2), (-2.85, 8.0), (-1.6, 10.05), (0, PY + 1.68), (1.6, 10.1), (2.7, 8.7), (3.2, 6.6), (3.05, 5.2)], includeCurrent=True).lineTo(1.1, 4.3).lineTo(.9, .9).close()
dome = (W("XZ").moveTo(0, .3).lineTo(3.0, .8).spline([(3.62, 2.8), (3.85, 5.0), (3.6, 7.4), (3.0, 9.5), (2.3, 11)], includeCurrent=True).lineTo(0, 11).close().revolve(360, (0, 0), (0, 1)))
ear = prof.extrude(4.5).intersect(dome).cut(box(-5, 2.02, -5, 5, 5.7, 12))
ear = ear.cut(box(-5, 2.02, 1.32, 5, 0, 12)).cut(box(-5, 2.02, -5, -1.32, 0, 12))
ear = ear.cut(cylX(.70, 0, 5, 0, PY).union(cylX(.9, 3.0, 5, 0, PY)))
slot = box(2.9, 5, -.35, .35, .2, 3.6).union(cylX(.35, 2.9, 5, 0, 3.6))      # rasgo do cabo visto na foto
ear = ear.cut(slot)
dist = union([tongue, web, ear, rot(ear)])
idz, idx_, idr = 4.1, -1.5, 1.85
clr = cylY(idr + .15, 1.3, 3.4, idx_, idz)
dist = dist.cut(clr).cut(rot(clr)).cut(cylY(.62, -5, 5))
add("clevis_distal", dist, "pitch", "steel")
add("pin_yaw", cylX(.68, -2.95, 2.95, 0, PY), "pitch", "steel_dark")
pul = [ring_pulley(RP, y - .43, y + .43) for y in ys + [-y for y in ys]]
idl = ring_pulley(idr, 1.36, 2.2, idx_, idz).union(ring_pulley(idr, 2.24, 3.08, idx_, idz)).union(
      cylY(.55, 1.36, 2.9, idx_, idz)).cut(cylY(1.15, 2.72, 3.4, idx_, idz))
pul += [idl, rot(idl)]
cap_ = cylY(.95, 2.70, 2.95, idx_, idz).cut(cylY(.45, 2.8, 3.4, idx_, idz))
add("idler_screws", cap_.union(rot(cap_)), "pitch", "steel_dark")
add("pulleys", cq.Workplane(obj=cq.Compound.makeCompound([s for p in pul for s in p.solids().vals()])), "pitch", "steel_bright")
cb = [ring_cable(RP - .2, s * y) for s in (1, -1) for y in ys]
cb += [ring_cable(2.5, 0, c=.28)]
for s in (1, -1):
    cb.append(cable([(-s * 1.7, s * 1.85, 0), (-s * 2.15, s * 1.85, 2.2), (-s * 1.0, s * 2.05, PY)]))
    cb.append(cable([(s * 1.7, s * 2.4, 0), (s * 1.25, s * 2.3, 4.0), (s * 1.0, s * 2.05, PY)]))
add("cables_pitch", cq.Workplane(obj=cq.Compound.makeCompound([s for c in cb for s in c.solids().vals()])), "pitch", "cable")

# ---------- mandibulas (corpos jaw_1 / jaw_2; origem no eixo de yaw) ----------
def jaw(sgn):
    """sgn=+1: mandibula do lado +Y, cubo em +X"""
    n0, n1 = 5.0, TIP - .55
    N = int((n1 - n0) / TOOTH)
    amp = .29
    wave = [(0.0, n0 - .02)]
    for k in range(N):
        z = n0 + k * TOOTH
        wave += [(amp * 1, z + TOOTH * .25), (-amp, z + TOOTH * .75)]
    wave += [(0, n0 + N * TOOTH), (0, TIP + 1)]
    gap = .02
    if sgn > 0:
        inner = [(y + gap, z) for y, z in wave]
        outer = [(.45, TIP + 1), (.45, TIP - .02), (.8, TIP - .15), (1.05, TIP - .45), (1.17, TIP - .95), (1.55, 13), (2.05, 6.5), (2.3, 3.6), (2.3, 1.6)]
    else:
        inner = [(y - gap, z) for y, z in wave]
        outer = [(-.45, TIP + 1), (-.45, TIP - .02), (-.8, TIP - .15), (-1.05, TIP - .45), (-1.17, TIP - .95), (-1.55, 13), (-2.05, 6.5), (-2.3, 3.6), (-2.3, 1.6)]
    s = sgn
    start = [(s * .35, 1.6), (s * .35, 2.75), (s * .95, 3.3), (s * .95, 4.3), (s * .45, 4.85)]
    body = polyYZ(start + inner + outer, -4, 4)
    # contorno em planta (x,z): pescoco -> pa oval com janela
    w = 2.68; zc = TIP - w
    plan = (W("XZ").moveTo(-1.95, 1.0).lineTo(-1.95, 3.2).spline([(-2.15, 4.3), (-2.62, 5.6)], includeCurrent=True)
            .lineTo(-w, 6.2).lineTo(-w, zc).threePointArc((0, TIP), (w, zc)).lineTo(w, 6.2).lineTo(2.62, 5.6)
            .spline([(2.15, 4.3), (1.95, 3.2)], includeCurrent=True).lineTo(1.95, 1.0).close().extrude(5, both=True))
    ww = 1.6; wa, wb = 6.1 + ww, 17.2 - ww
    win = box(-ww, ww, -5, 5, wa, wb).union(cylY(ww, -5, 5, 0, wa)).union(cylY(ww, -5, 5, 0, wb))
    body = body.intersect(plan)
    # rebaixo externo arredondado
    tool = cylZ(3.05, 0, TIP + 1).intersect(box(-5, 5, -5, 5, 0, TIP + 1))
    body = body.intersect(tool)
    body = body.cut(cylX(2.52, -2.05 if s > 0 else 0, 0 if s > 0 else 2.05))   # folga p/ o cubo oposto
    x0, x1 = (.03, 1.95) if s > 0 else (-1.95, -.03)
    m = (x0 + x1) / 2
    hub = cylX(2.38, x0, x1)
    groove = cylX(3, m - .3, m + .3).cut(cylX(1.85, m - .4, m + .4))
    groove = groove.intersect(box(-3, 3, -3, 3, -3, 1.3))
    link = box(x0, x1, .0 if s > 0 else -2.2, 2.2 if s > 0 else 0, 1.0, 2.9)
    body = union([body, hub, link]).cut(groove).cut(win).cut(cylX(.7, -3, 3))
    return body
add("jaw_2", jaw(+1), "jaw_2", "steel")     # lado +Y = +x do corpo yaw
add("jaw_1", jaw(-1), "jaw_1", "steel")

# ---------- carcaca (corpo housing) ----------
YH = 23.2; ZB = -7.4
plan = (W("XY").moveTo(-15.2, -YH).lineTo(60, -YH).lineTo(60, YH).lineTo(-15.2, YH).threePointArc((-19.0, 0), (-15.2, -YH)).close())
def plan_solid(z0, z1, off=0, r=4.5):
    q = (W("XY").workplane(offset=z0).moveTo(-15.2 + off, -YH + off).lineTo(60 - off, -YH + off).lineTo(60 - off, YH - off).lineTo(-15.2 + off, YH - off)
         .threePointArc((-19.0 + off, 0), (-15.2 + off, -YH + off)).close().extrude(z1 - z0))
    return q.edges("|Z").fillet(r)
# topo: arco unico ajustado ao perfil medido nas fotos (erro <= 0.2 mm)
AX, AZ, AR = 40.185, 69.459, 126.629
ztop = lambda x: AZ - math.sqrt(AR ** 2 - (x - AX) ** 2)
side = (W("XZ").moveTo(-27, 20).lineTo(-27, ztop(-27)).threePointArc((25, ztop(25)), (66, ztop(66))).lineTo(66, 20).close().extrude(40, both=True))
shell = plan_solid(-70, ZB - .15).intersect(side).clean()
shell = shell.faces("<Z").edges().fillet(3.0)
scoop = W(cq.Solid.makeCone(30, 24, 45, V(60 + 27.2, 0, -62), V(0, 0, 1)))   # concavidade do lado da alavanca
shell = shell.cut(scoop)
# janela/botao lateral dos dois lados
btn = []
for s in (1, -1):
    y0, y1 = (YH - 2.2, YH + 3) if s > 0 else (-YH - 3, -YH + 2.2)
    rec = box(22.9, 41.7, y0, y1, -36.3, -12.0).edges("|Y").fillet(2.6)
    shell = shell.cut(rec)
    b0, b1 = (YH - 4, YH - .35) if s > 0 else (-YH + .35, -YH + 4)
    b = box(24, 40.6, b0, b1, -35.2, -13.1).edges("|Y").fillet(1.9)
    b = b.faces(">Y" if s > 0 else "<Y").edges().fillet(.7)
    btn.append(b)
# insercao escura do topo
ins_plan = lambda o: (W("XY").workplane(offset=-70).moveTo(-30, -15.5 - o).lineTo(20, -15.5 - o).threePointArc((38 + o, 0), (20, 15.5 + o)).lineTo(-30, 15.5 + o).close().extrude(40))
inner = shell.translate((.0, 0, 1.6))
cap = shell.cut(inner)
insert = cap.intersect(ins_plan(0))
shell = shell.cut(cap.intersect(ins_plan(.35)))
insert = insert.translate((0, 0, .15))
shell = shell.cut(cylZ(1.7, -60, -50, 47, 0))
# extremidade +X: porta oval de lavagem e trilho
port = box(52, 63, -3.4, 3.4, -49.4, -40.4).union(cylX(4.5, 52, 63, 3.4, -44.9)).union(cylX(4.5, 52, 63, -3.4, -44.9))
shell = shell.cut(port)
portp = box(50, 56.6, -3.0, 3.0, -49, -40.8).union(cylX(4.1, 50, 56.6, 3.0, -44.9)).union(cylX(4.1, 50, 56.6, -3.0, -44.9)).cut(cylX(1.9, 52, 60, 3, -44.9)).cut(cylX(1.9, 52, 60, -3, -44.9))
rail = box(53, 63, -5.9, 5.9, -36.9, -5).edges("|X").fillet(2)
shell = shell.cut(rail)
railp = box(50, 58.6, -5.6, 5.6, -36.6, ZB).edges("|X").fillet(1.8).cut(box(54.5, 62, -4.3, 4.3, -35, ZB + 2))
# oco (deixa casca de 2 mm, massa realista)
shell = shell.cut(plan_solid(-50, 0, 2.5, 3).intersect(side.translate((3, 0, 5))).cut(box(48, 70, -30, 30, -60, 0)).cut(box(20, 44, 17.5, 30, -60, 0)).cut(box(20, 44, -30, -17.5, -60, 0)))
shell = shell.union(plan_solid(-46, -44, 2, 3).intersect(side.translate((3, 0, 3))).cut(box(48, 70, -30, 30, -60, 0)).cut(box(20,44,17.5,30,-60,0)).cut(box(20,44,-30,-17.5,-60,0)))
dim = [cylY(2.9, YH - 2, YH + 3, 15.2, -6.3), cylY(2.9, -YH - 3, -YH + 2, 15.2, -6.3)]
for d in dim: shell = shell.cut(d.translate((0, 0, -.6)))

# base escura
base = plan_solid(ZB, 0, 0, 4.0).faces(">Z").edges().fillet(.5)
D = {"d1": (14.1, 10.85), "d2": (14.1, -10.85), "d3": (32.1, 0), "d4": (49.8, 10.85), "d5": (49.8, -10.85)}
RD = 9.35
for n, (x, y) in D.items(): base = base.cut(cylZ(RD + .28, -5, 1, x, y))
# cintura entre os discos dentados, na extremidade +X
base = base.cut(W("XY").workplane(offset=-5.2).polyline([(62, -9.5), (57.6, -4.2), (55.8, 0), (57.6, 4.2), (62, 9.5)]).close().extrude(8))
for s in (1, -1):
    b = lambda x0, x1, y0, y1, z0: box(x0, x1, min(s * y0, s * y1), max(s * y0, s * y1), z0, 2)
    base = base.cut(b(39.4, 45.0, 21.5, 25, -5.0))            # degrau lateral
    base = base.cut(b(24.5, 38.3, 14.8, 20.9, -5.6))          # bolso
    base = base.cut(b(1.0, 7.4, 19.4, 22.0, -5))              # rasgo
    base = base.cut(b(46.5, 52, 20.3, 22.2, -4))
    for x, y, r in [(27, 12.2, .95), (-15.8, 9, .75), (-10.6, 5.7, .75)]:
        base = base.cut(cylZ(r, -5, 1, x, s * y))
    base = base.cut(cylY(1.7, min(s * 19, s * 26), max(s * 19, s * 26), 15.2, -5.0))
base = base.cut(cylZ(1.75, -5, 1, 1.7, 12.1)).cut(box(-17.9, -14.7, -3, 3, -4, 1))
for x in (-.9, -5.5):
    for y in (-18.9, -14.2): base = base.cut(cylZ(.85, -5, 1, x, y))
base = base.cut(cylZ(.55, -4, 1, -11.2, -12.6)).cut(cylZ(7.05, -6, 1)).cut(cylZ(1.4, -.5, 1, -11.4, -16.9))
add("base_plate", base, "housing", "base_grey")
add("coin", cylZ(1.3, -.6, -.2, -11.4, -16.9), "housing", "brass")
add("shell", shell, "housing", "white_gloss")
add("buttons", cq.Workplane(obj=cq.Compound.makeCompound([s for b in btn + [portp, railp] for s in b.solids().vals()])), "housing", "button_grey")
add("top_insert", insert, "housing", "button_grey")

# discos de acoplamento
def disc(kind, ang):
    d = cylZ(RD, -4.6, -.25)
    d = d.faces(">Z").edges().fillet(.25)
    if kind == "gear":
        d = cylZ(RD, -4.6, -.05)
        nt = 48
        t = union([cylZ(.27, -5, 1, (RD + .03) * math.cos(2 * math.pi * k / nt), (RD + .03) * math.sin(2 * math.pi * k / nt)) for k in range(1)])
        teeth = cq.Compound.makeCompound([t.rotate((0, 0, 0), (0, 0, 1), 360 / nt * k).val() for k in range(nt)])
        d = d.cut(W(obj=teeth))
    if kind in ("gear", "star"):
        cone = W("XZ").polyline([(0, -1.9), (1.2, -1.9), (5.3, -.7), (5.3, 1), (0, 1)]).close().revolve(360, (0, 0), (0, 1))
        ribs = union([box(1.0, 5.4, -.28, .28, -3, -.75).rotate((0, 0, 0), (0, 0, 1), 60 * k) for k in range(6)])
        d = d.cut(cone.cut(ribs))
        d = d.cut(cylZ(1.05, -6, 1))
    else:
        d = d.cut(cylZ(1.25, -6, 1))
        if kind == "ring": d = d.cut(cylZ(2.0, -1.4, 1))
    d = d.cut(box(5.9, 8.2, -1.35, 1.35, -3, 1).edges("|Z").fillet(.4)).cut(box(-12, -6.3, -1.35, 1.35, -3, 1))   # encaixe fechado + aberto
    return d.rotate((0, 0, 0), (0, 0, 1), ang)
kinds = {"d1": ("ring", 8), "d2": ("plain", 130), "d3": ("star", 90), "d4": ("gear", -58), "d5": ("gear", 117)}
white, blue = [], []
for n, (k, a) in kinds.items():
    (blue if k == "gear" else white).append(disc(k, a).translate((*D[n], 0)))
cmp_ = lambda l: cq.Workplane(obj=cq.Compound.makeCompound([s for d in l for s in d.solids().vals()]))
add("discs", cmp_(white), "housing", "disc_white"); add("discs_gear", cmp_(blue), "housing", "disc_blue")

# textos do rotulo (os dois lados)
txt = []
def label(t, size, x, z, side):
    s = W("XY").text(t, size, .12, font="Liberation Sans", kind="bold")      # leitura +x, topo +y, normal +z
    if side < 0:   # leitura -> -z ; topo -> +x ; normal -> -y
        pl = cq.Plane(origin=(x, -YH - .02, z), xDir=(0, 0, -1), normal=(0, -1, 0))
    else:          # leitura -> +z ; topo -> +x ; normal -> +y
        pl = cq.Plane(origin=(x, YH + .02, z), xDir=(0, 0, 1), normal=(0, 1, 0))
    return cq.Workplane(obj=s.val().transformShape(pl.rG)) if False else s.val().moved(pl.location)
for sd in (1, -1):
    for t, sz, x, z in [("CADIERE", 4.0, 15.7, -23.8), ("FORCEPS", 4.0, 10.7, -24.4), ("8 mm", 4.0, -6.4, -19.8)]:
        txt += label(t, sz, x, z, sd).Solids()
add("label_text", cq.Workplane(obj=cq.Compound.makeCompound(txt)), "housing", "ink")

# ---------- exportacao ----------
OFF = {"roll": (0, 0, 0), "pitch": (0, 0, 0), "jaw_1": (0, 0, PY), "jaw_2": (0, 0, PY), "housing": (0, 0, -L_PIVOT)}
RGB = {"carbon": (.07, .07, .08), "black_plastic": (.05, .05, .055), "steel": (.66, .65, .63), "steel_dark": (.34, .32, .31), "steel_bright": (.78, .77, .74),
       "cable": (.33, .33, .34), "dark": (.02, .02, .02), "base_grey": (.15, .15, .16), "brass": (.55, .47, .33), "white_gloss": (.93, .93, .92),
       "button_grey": (.20, .20, .22), "disc_white": (.84, .83, .85), "disc_blue": (.76, .81, .86), "ink": (.22, .22, .23)}
def write_obj(path, v, f, crease=32):
    """OBJ com normais suaves so onde o angulo entre faces e menor que `crease` (chapas planas ficam planas)"""
    import numpy as np
    t = v[f]; fn = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]); ar = np.linalg.norm(fn, axis=1)
    un = fn / np.maximum(ar, 1e-12)[:, None]; c = math.cos(math.radians(crease))
    inc = [[] for _ in v]
    for k, tri in enumerate(f):
        for a in tri: inc[a].append(k)
    N = []; idx = {}; fi = []
    for k, tri in enumerate(f):
        row = []
        for a in tri:
            nb = [j for j in inc[a] if un[j] @ un[k] > c]
            n = fn[nb].sum(0) if nb else un[k]; n = n / max(np.linalg.norm(n), 1e-12)
            key = tuple(n.round(4))
            if key not in idx: idx[key] = len(N) + 1; N.append(key)
            row.append((a + 1, idx[key]))
        fi.append(row)
    with open(path, "w") as h:
        h.writelines("v %.5f %.5f %.5f\n" % tuple(p) for p in v)
        h.writelines("vn %.4f %.4f %.4f\n" % n for n in N)
        h.writelines("f " + " ".join("%d//%d" % p for p in r) + "\n" for r in fi)

if __name__ == "__main__":
    import trimesh, numpy as np, json
    asm = cq.Assembly(name="cadiere_471049"); scene = trimesh.Scene(); info = {}
    for n, (s, body, mat) in parts.items():
        shp = s.val() if len(s.vals()) == 1 else cq.Compound.makeCompound(s.vals())
        fine = body != "housing"
        vs, fs = shp.tessellate(.03, .5) if mat == "cable" else shp.tessellate(.01 if fine else .03, .18)
        v = np.array([p.toTuple() for p in vs]); m = trimesh.Trimesh(v, np.array(fs), process=True)
        # permutacao para o referencial de cada corpo do MJCF
        q = m.vertices.copy()
        if body == "pitch": q = q[:, [2, 0, 1]]            # x=Z, y=X, z=Y
        if body.startswith("jaw"): q = q[:, [1, 2, 0]]      # x=Y, y=Z, z=X
        write_obj(os.path.join(OUT, n + ".obj"), q, m.faces)
        g = m.copy(); g.apply_translation(OFF[body]); g.apply_scale(.001)
        g.visual = trimesh.visual.TextureVisuals(material=trimesh.visual.material.PBRMaterial(name=mat, baseColorFactor=[*RGB[mat], 1.], metallicFactor=.9 if mat.startswith("steel") or mat == "cable" else 0., roughnessFactor=.35 if mat in("steel_bright","white_gloss") else .5))
        scene.add_geometry(g, node_name=n, geom_name=n)
        asm.add(shp, name=n, loc=cq.Location(V(*OFF[body])), color=cq.Color(*RGB[mat]))
        info[n] = dict(body=body, mat=mat, vol=shp.Volume(), valid=shp.isValid(), faces=len(m.faces), wt=bool(m.is_watertight), bounds=m.bounds.round(2).tolist())
        print(n, body, "V=%.1f" % shp.Volume(), "faces", len(m.faces), "valid", shp.isValid(), "wt", m.is_watertight, m.bounds.round(1).tolist())
    asm.save(os.path.join(HERE, "cadiere_471049.step")) if hasattr(asm, "save") else asm.export(os.path.join(HERE, "cadiere_471049.step"))
    scene.export(os.path.join(HERE, "cadiere_471049.glb"))
    json.dump(info, open("/tmp/info.json", "w"))
