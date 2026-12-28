"""Gera urdf/endowrist_471049.urdf a partir do mjmodel.xml (mesmas malhas, juntas, limites e inercias)."""
import os, numpy as np, mujoco
os.chdir(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
m = mujoco.MjModel.from_xml_path("mjmodel.xml")
F = lambda v: " ".join("%.6g" % (0 if abs(x) < 1e-12 else x) for x in v)
def rpy(q):
    R = np.zeros(9); mujoco.mju_quat2Mat(R, np.asarray(q, float)); R = R.reshape(3, 3)
    p = np.arcsin(np.clip(-R[2, 0], -1, 1))
    return (np.arctan2(R[2, 1], R[2, 2]), p, np.arctan2(R[1, 0], R[0, 0])) if abs(np.cos(p)) > 1e-6 else (np.arctan2(-R[1, 2], R[1, 1]), p, 0.)
L = {"housing_link": "housing_link", "PSM1_roll_link": "roll_link", "PSM1_wrist_pitch_link": "wrist_pitch_link", "PSM1_wrist_yaw_link": "wrist_yaw_link",
     "PSM1_jaw_link": "jaw_link", "PSM1_jaw_1_link": "jaw_1_link", "PSM1_jaw_2_link": "jaw_2_link"}
o = ['<?xml version="1.0"?>', '<!-- Gerado por cad/gerar_urdf.py a partir de mjmodel.xml. Unidades: m, kg, rad.',
     '     Referencial base: eixo da haste, no plano da face dos discos; +z distal. -->', '<robot name="endowrist_471049">',
     '  <mujoco><compiler meshdir="../meshes" discardvisual="false" fusestatic="false" boundmass="1e-6" boundinertia="1e-10"/></mujoco>']
for i in range(m.nmat): o.append(f'  <material name="{m.mat(i).name}"><color rgba="{F(m.mat_rgba[i])}"/></material>')
for bn, ln in L.items():
    b = m.body(bn).id; o.append(f'  <link name="{ln}">')
    if bn != "housing_link":
        o.append(f'    <inertial><origin xyz="{F(m.body_ipos[b])}" rpy="{F(rpy(m.body_iquat[b]))}"/><mass value="{m.body_mass[b]:.6g}"/>'
                 f'<inertia ixx="{m.body_inertia[b][0]:.4g}" iyy="{m.body_inertia[b][1]:.4g}" izz="{m.body_inertia[b][2]:.4g}" ixy="0" ixz="0" iyz="0"/></inertial>')
    for g in range(m.ngeom):
        if m.geom_bodyid[g] != b: continue
        n = m.geom(g).name
        if n.startswith("v_"):
            o.append(f'    <visual name="{n[2:]}"><geometry><mesh filename="../meshes/{n[2:]}.obj" scale="0.001 0.001 0.001"/></geometry><material name="{m.mat(m.geom_matid[g]).name}"/></visual>')
        else:
            s = m.geom_size[g]; t = m.geom_type[g]
            geo = f'<box size="{F(2 * s)}"/>' if t == mujoco.mjtGeom.mjGEOM_BOX else f'<cylinder radius="{s[0]:.6g}" length="{2 * s[1]:.6g}"/>'
            o.append(f'    <collision name="{n[2:]}_col"><origin xyz="{F(m.geom_pos[g])}" rpy="{F(rpy(m.geom_quat[g]))}"/><geometry>{geo}</geometry></collision>')
    o.append("  </link>")
o.append('  <link name="tool_tip_link"/>')
hz = m.body("PSM1_roll_link").pos - m.body("housing_link").pos
J = [("roll", "housing_link", "PSM1_roll_link", hz), ("wrist_pitch", "roll_link", "PSM1_wrist_pitch_link", None), ("wrist_yaw", "wrist_pitch_link", "PSM1_wrist_yaw_link", None),
     ("jaw", "wrist_yaw_link", "PSM1_jaw_link", None), ("jaw_1", "wrist_yaw_link", "PSM1_jaw_1_link", None), ("jaw_2", "wrist_yaw_link", "PSM1_jaw_2_link", None)]
for n, par, bn, pos in J:
    b = m.body(bn); lo, hi = m.joint(n).range; mim = ""
    if n in ("jaw_1", "jaw_2"):
        k = .5 if n == "jaw_1" else -.5; lo, hi = sorted((k * m.joint("jaw").range[0], k * m.joint("jaw").range[1])); mim = f'<mimic joint="jaw" multiplier="{k}" offset="0"/>'
    o.append(f'  <joint name="{n}" type="revolute"><parent link="{par}"/><child link="{L[bn]}"/><origin xyz="{F(pos if pos is not None else b.pos)}" rpy="{F(rpy(b.quat))}"/><axis xyz="0 0 1"/>'
             f'<limit lower="{lo:.6g}" upper="{hi:.6g}" effort="5" velocity="10"/><dynamics damping="0.1" friction="0"/>{mim}</joint>')
b = m.body("PSM1_tool_tip_link")
o.append(f'  <joint name="tool_tip" type="fixed"><parent link="wrist_yaw_link"/><child link="tool_tip_link"/><origin xyz="{F(b.pos)}" rpy="{F(rpy(b.quat))}"/></joint>'); o.append("</robot>")
open("urdf/endowrist_471049.urdf", "w").write("\n".join(o) + "\n")
