"""Headless checks for every model in instruments/: MJCF vs URDF kinematics, tip distance, stability, contacts.

Usage: python check_instruments.py
"""
import glob, os
import numpy as np, mujoco
os.chdir(os.path.dirname(os.path.abspath(__file__)))
ok_all = True
for d in sorted(glob.glob("instruments/*/")):
    m = mujoco.MjModel.from_xml_path(d + "mjmodel.xml"); D = mujoco.MjData(m)
    u = mujoco.MjModel.from_xml_path(d + "instrument.urdf"); U = mujoco.MjData(u)
    adr = {m.joint(i).name: m.jnt_qposadr[i] for i in range(m.njnt)}; uad = {u.joint(i).name: u.jnt_qposadr[i] for i in range(u.njnt)}
    dep = {m.joint(m.eq_obj1id[e]).name: m.eq_data[e][:2] for e in range(m.neq)}      # joints coupled to `jaw`
    free = [n for n in uad if n not in dep]; rng = np.random.default_rng(0); err = 0.
    links = [b for b in range(1, u.nbody)]
    for _ in range(300):
        v = {n: rng.uniform(*m.joint(n).range) for n in free}
        v.update({n: a + b * v["jaw"] for n, (a, b) in dep.items()})
        for n, x in v.items(): D.qpos[adr[n]] = x; U.qpos[uad[n]] = x
        mujoco.mj_kinematics(m, D); mujoco.mj_kinematics(u, U)
        H = D.body("housing_link"); R = H.xmat.reshape(3, 3); base = U.body("housing_link") if "housing_link" in [u.body(i).name for i in range(u.nbody)] else None
        for b in links:
            n = u.body(b).name
            if n == "housing_link": continue
            p = D.body("PSM1_" + n); q = U.xpos[b] if base is None else base.xmat.reshape(3, 3).T @ (U.xpos[b] - base.xpos)
            err = max(err, np.abs(R.T @ (p.xpos - H.xpos) - q).max())
    mujoco.mj_resetData(m, D); mujoco.mj_forward(m, D); nc = D.ncon
    root = "PSM1_wrist_yaw_link" if "wrist_yaw" in adr else "PSM1_roll_link"
    tip = np.linalg.norm(D.site("gripper_tip").xpos - D.body(root).xpos) * 1e3
    act = {m.actuator(i).name for i in range(m.nu)}; cpl = 0.
    for _ in range(3000):
        for n in ("pos_x", "pos_y", "pos_z"): D.qpos[adr[n]] = 0; D.qvel[m.joint(n).dofadr[0]] = 0
        for n in ("roll", "wrist_pitch", "wrist_yaw"):
            if n + "_vel" in act: D.actuator(n + "_vel").ctrl = .1
        D.actuator("jaw_vel").ctrl = .5
        mujoco.mj_step(m, D); nc = max(nc, D.ncon)
        cpl = max([cpl] + [abs(D.qpos[adr[n]] - a - b * D.qpos[adr["jaw"]]) for n, (a, b) in dep.items()])
    warn = sum(w.number for w in D.warning); good = err < 1e-5 and np.isfinite(D.qpos).all() and warn == 0 and nc == 0 and cpl < 2e-3; ok_all &= bool(good)
    print(f"{'OK  ' if good else 'FAIL'} {d[12:-1]:38s} MJCF/URDF {err*1e6:5.2f} um | tip {tip:5.2f} mm | jaw 0-{np.degrees(m.joint('jaw').range[1]):.0f} deg | contacts {nc} | coupling {cpl:.1e} | moving mass {sum(m.body_mass[m.body(b).id] for b in ['PSM1_jaw_1_link'])*1e3:.2f} g")
raise SystemExit(0 if ok_all else 1)
