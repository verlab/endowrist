"""Headless model check: analytic FK (DH) vs MuJoCo, stability, self-contacts and jaw coupling.

Usage: python check_model.py
"""
import numpy as np, mujoco, re, os
os.chdir(os.path.dirname(os.path.abspath(__file__)))
m = mujoco.MjModel.from_xml_path("mjmodel.xml"); d = mujoco.MjData(m)
adr = {m.joint(i).name: m.jnt_qposadr[i] for i in range(m.njnt)}
dof = {m.joint(i).name: m.jnt_dofadr[i] for i in range(m.njnt)}
# reuse kinematic_model() from kine_control.py, without the viewer
src = open("kine_control.py").read()
f = src[src.index("def kinematic_model"):src.index("with mujoco.viewer")].replace("return print(T_BE[:3, 3].copy())", "return T_BE[:3, 3].copy()")
ns = {"np": np}; exec(f, ns)
rng = np.random.default_rng(0); err = []
for _ in range(1000):
    v = {"roll": rng.uniform(-4.5, 4.5), "wrist_pitch": rng.uniform(-1.39, 1.39), "wrist_yaw": rng.uniform(-1.39, 1.39),
         "pos_x": rng.uniform(-.1, .1), "pos_y": rng.uniform(-.1, .1), "pos_z": rng.uniform(-.1, .1)}
    d.qpos[:] = 0
    for k, x in v.items(): d.qpos[adr[k]] = x
    mujoco.mj_kinematics(m, d)
    p = ns["kinematic_model"](v["roll"], v["wrist_pitch"], v["wrist_yaw"], v["pos_x"], v["pos_y"], v["pos_z"])
    err.append(np.linalg.norm(p - d.site("gripper_tip").xpos))
print(f"FK vs MuJoCo, 1000 poses: max error {max(err)*1e6:.4f} um")
mujoco.mj_resetData(m, d)
pr = ["pos_x", "pos_y", "pos_z"]; sp = {"roll_vel": .1, "wrist_pitch_vel": .1, "wrist_yaw_vel": .1, "jaw_vel": .5}
e = 0
for _ in range(5000):
    for n in pr: d.qpos[adr[n]] = 0; d.qvel[dof[n]] = 0
    d.ctrl[:] = 0
    for n, u in sp.items(): d.actuator(n).ctrl = u
    mujoco.mj_step(m, d); e = max(e, abs(d.qpos[adr["jaw_1"]] - .5 * d.qpos[adr["jaw"]]), abs(d.qpos[adr["jaw_2"]] + .5 * d.qpos[adr["jaw"]]))
print("5 s of simulation: finite =", bool(np.isfinite(d.qpos).all()), "| warnings =", int(sum(w.number for w in d.warning)), "| self-contacts =", d.ncon, "| jaw coupling error = %.2e rad" % e)
print("masses (g):", {m.body(i).name.replace("PSM1_", ""): round(m.body_mass[i] * 1e3, 2) for i in range(m.nbody) if any(k in m.body(i).name for k in ("roll", "wrist", "jaw"))})
