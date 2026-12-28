"""Palpation of deformable tissue with a stiff inclusion.

The instrument taps nine points across three MuJoCo flex blocks (soft / stiff / soft).
The tissue uses reduced-order `quadratic` flex DOFs (27 control nodes per block), which
keeps a 1 ms physics step well inside haptic-rate budgets.

Usage:
    mjpython examples/palpation.py                    # interactive viewer, real time (use `python` on Linux)
    python examples/palpation.py --record out.mp4     # offscreen MP4 with force overlay (needs ffmpeg, pillow)
    python examples/palpation.py --csv forces.csv     # headless run, force log only

Forces are not calibrated against real tissue: contact softness (solref) matters as much as
Young's modulus. See README.md, "Tissue simulation".
"""
import argparse, os, subprocess, time
import numpy as np
import mujoco

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
E_SOFT, E_STIFF = 15e3, 150e3        # Pa
XS = np.linspace(-0.040, 0.040, 9)   # tap positions along world x (m)
DEPTH, UP, TAP = 0.0045, -0.003, 1.15  # commanded travel (m) and tap period (s)
Z_TOP = -0.0141                      # tissue top surface (m), ~1.3 mm below the closed jaw tip


def block(name, x, E, rgba, dof):
    pin = "0 0 0 1 1 0" if dof == "trilinear" else "0 0 0 2 2 0"
    return f"""
      <flexcomp name="{name}" type="grid" count="5 6 4" spacing=".0074 .008 .006" pos="{x} 0.025 {Z_TOP - 0.009}"
                dim="3" radius=".0005" mass="0.02" dof="{dof}" rgba="{rgba}">
        <elasticity young="{E}" poisson="0.45" damping="0.001"/>
        <contact condim="3" friction="0.05" solref="0.002 1" selfcollide="none"/>
        <edge equality="false"/>
        <pin gridrange="{pin}"/>
      </flexcomp>"""


def build(dof="quadratic"):
    xml = open(os.path.join(ROOT, "mjmodel.xml")).read()
    tissue = f"""
    <geom name="table" type="box" size="0.09 0.05 0.002" pos="0 0.025 {Z_TOP - 0.0201}" contype="0" conaffinity="0" rgba=".22 .24 .28 1"/>
    <body name="tissue" childclass="tissue">
      {block("soft_a", -0.0312, E_SOFT, ".86 .42 .40 1", dof)}
      {block("nodule", 0.0, E_STIFF, ".62 .18 .22 1", dof)}
      {block("soft_b", 0.0312, E_SOFT, ".86 .42 .40 1", dof)}
    </body>
  </worldbody>"""
    xml = xml.replace("</worldbody>", tissue, 1)
    # Flex elasticity is integrated explicitly in MuJoCo >= 4; flex nodes must not inherit joint damping.
    xml = xml.replace('integrator="implicitfast"', 'integrator="discrete"')
    xml = xml.replace("</default>", '<default class="tissue"><joint damping="0" armature="0"/></default></default>', 1)
    acts = "".join(f'<position name="p_{j}" joint="{j}" kp="{kp}" kv="{kv}"/>\n' for j, kp, kv in
                   [("pos_x", 400, 8), ("pos_y", 400, 8), ("pos_z", 400, 8),
                    ("roll", 2, .05), ("wrist_pitch", 1, .02), ("wrist_yaw", 1, .02), ("jaw", 1, .02)])
    xml = xml.replace("</actuator>", acts + "</actuator>")
    cwd = os.getcwd(); os.chdir(ROOT)
    try:
        return mujoco.MjModel.from_xml_string(xml)
    finally:
        os.chdir(cwd)


def plan(t):
    """Tip target (x, z) and tap index at time t: move, press, release."""
    i = min(int(t // TAP), len(XS) - 1); u = t - i * TAP
    ease = lambda s: 0.5 - 0.5 * np.cos(np.pi * min(max(s, 0), 1))
    xp, x = XS[max(i - 1, 0)], XS[i]
    if u < 0.25: return xp + (x - xp) * ease(u / 0.25), UP, i
    if u < 0.70: return x, UP + (DEPTH - UP) * ease((u - 0.25) / 0.45), i
    return x, DEPTH - (DEPTH - UP) * ease((u - 0.70) / 0.45), i


class Sim:
    def __init__(self, dof):
        self.m = m = build(dof); self.d = mujoco.MjData(m)
        self.tool = {m.body(n).id for n in ["PSM1_roll_link", "PSM1_wrist_pitch_link", "PSM1_wrist_yaw_link",
                                             "PSM1_jaw_1_link", "PSM1_jaw_2_link"]}
        self.flex = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_FLEX, i) for i in range(m.nflex)]
        self.ay, self.az = m.actuator("p_pos_y").id, m.actuator("p_pos_z").id
        self.f6 = np.zeros(6); self.log = []

    def force(self):
        """Normal contact force between the instrument and each tissue block (N)."""
        m, d, per = self.m, self.d, dict.fromkeys(self.flex, 0.0)
        for i in range(d.ncon):
            c = d.contact[i]
            fl = c.flex[0] if c.flex[0] >= 0 else c.flex[1]
            g = c.geom[0] if c.geom[0] >= 0 else c.geom[1]
            if fl >= 0 and g >= 0 and m.geom_bodyid[g] in self.tool:
                mujoco.mj_contactForce(m, d, i, self.f6); per[self.flex[fl]] += self.f6[0]
        return per

    def step(self):
        x, z, tap = plan(self.d.time)
        self.d.ctrl[self.ay] = -x   # pos_y moves the tip along -x in world
        self.d.ctrl[self.az] = z    # pos_z moves the tip along -z in world
        mujoco.mj_step(self.m, self.d)
        if self.d.time % 0.01 < self.m.opt.timestep:
            self.log.append((self.d.time, tap, x, sum(self.force().values())))

    @property
    def done(self):
        return self.d.time >= TAP * len(XS)


def _font(size):
    from PIL import ImageFont
    for name in ("DejaVuSans.ttf", "/System/Library/Fonts/Helvetica.ttc", "Arial.ttf"):
        try: return ImageFont.truetype(name, size)
        except OSError: pass
    return ImageFont.load_default(size=size)


def overlay(img, log, step_us):
    from PIL import Image, ImageDraw, ImageFont
    im = Image.fromarray(img); g = ImageDraw.Draw(im, "RGBA"); W, H = im.size
    font = _font
    g.rounded_rectangle((16, 12, 900, 86), 10, fill=(10, 12, 16, 200))
    g.text((28, 22), "Palpation: soft tissue 15 kPa, stiff inclusion 150 kPa (MuJoCo flex, quadratic)", font=font(24), fill=(235, 235, 240))
    g.text((28, 56), f"physics step {step_us:.0f} us at 1 ms  |  video 0.5x real time", font=font(17), fill=(170, 175, 190))
    x0, y0, w, h, fmax, tmax = 28, H - 200, 620, 160, 1.6, TAP * len(XS)
    g.rounded_rectangle((x0 - 10, y0 - 32, x0 + w + 10, y0 + h + 12), 10, fill=(10, 12, 16, 200))
    g.text((x0, y0 - 26), "normal force on the instrument (N)", font=font(15), fill=(190, 195, 205))
    pts = [(x0 + w * t / tmax, y0 + h - h * min(f, fmax) / fmax) for t, _, _, f in log]
    if len(pts) > 1: g.line(pts, fill=(255, 140, 70), width=3)
    for v in (0.5, 1.0, 1.5):
        yy = y0 + h - h * v / fmax; g.line((x0, yy, x0 + w, yy), fill=(255, 255, 255, 40))
        g.text((x0 + w - 26, yy - 17), f"{v:.1f}", font=font(13), fill=(140, 145, 160))
    bx, bw = W - 460, 420
    g.rounded_rectangle((bx - 10, y0 - 32, bx + bw + 10, y0 + h + 12), 10, fill=(10, 12, 16, 200))
    g.text((bx, y0 - 26), "peak force per tap (stiffness map)", font=font(15), fill=(190, 195, 205))
    for i in range(len(XS)):
        fs = [f for _, k, _, f in log if k == i]
        if not fs or (log[-1][1] == i and log[-1][0] - i * TAP < 0.7): continue
        cx = bx + (i + 0.5) * bw / len(XS); bh = (h - 24) * min(max(fs), fmax) / fmax
        col = (200, 60, 75) if abs(XS[i]) <= 0.0101 else (240, 140, 130)
        g.rectangle((cx - 15, y0 + h - 20 - bh, cx + 15, y0 + h - 20), fill=col)
        g.text((cx - 13, y0 + h - 16), f"{XS[i]*1000:+.0f}", font=font(12), fill=(140, 145, 160))
    return np.asarray(im)


def camera():
    cam = mujoco.MjvCamera()
    cam.lookat[:] = [0, 0.025, Z_TOP - 0.012]; cam.distance, cam.azimuth, cam.elevation = 0.17, 90, -20
    return cam


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--record", help="write an MP4 with force overlay")
    ap.add_argument("--csv", help="write the force log (t, tap, x, force) to CSV")
    ap.add_argument("--dof", default="quadratic", choices=["trilinear", "quadratic"])
    ap.add_argument("--size", default="1280x720")
    a = ap.parse_args()
    s = Sim(a.dof)
    if a.record:
        w, h = map(int, a.size.split("x")); r = mujoco.Renderer(s.m, h, w); cam = camera()
        fps, slow = 30, 0.5; every = int(round(slow / fps / s.m.opt.timestep))
        ff = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
                               "-s", f"{w}x{h}", "-r", str(fps), "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p",
                               "-crf", "22", "-movflags", "+faststart", a.record], stdin=subprocess.PIPE)
        k, tphys = 0, 0.0
        while not s.done:
            t0 = time.perf_counter(); s.step(); tphys += time.perf_counter() - t0
            if k % every == 0:
                r.update_scene(s.d, cam)
                ff.stdin.write(overlay(r.render(), s.log, tphys / (k + 1) * 1e6).tobytes())
            k += 1
        ff.stdin.close(); ff.wait(); print("wrote", a.record)
    elif a.csv:
        t0 = time.perf_counter()
        while not s.done: s.step()
        print(f"physics step {(time.perf_counter() - t0) / (s.d.time / s.m.opt.timestep) * 1e6:.0f} us")
    else:
        from mujoco import viewer as mjviewer
        with mjviewer.launch_passive(s.m, s.d) as v:
            c = camera(); v.cam.lookat[:], v.cam.distance, v.cam.azimuth, v.cam.elevation = c.lookat, c.distance, c.azimuth, c.elevation
            while v.is_running() and not s.done:
                t0 = time.time()
                with v.lock():
                    for _ in range(16): s.step()
                v.sync(); time.sleep(max(0, 0.016 - (time.time() - t0)))
    if a.csv:
        np.savetxt(a.csv, np.array(s.log), delimiter=",", header="t,tap,x,force_N", comments="", fmt="%.5f")
    for i, x in enumerate(XS):
        fs = [f for _, k, _, f in s.log if k == i]
        if fs: print(f"x = {x*1000:+5.0f} mm  peak force {max(fs):.2f} N")


if __name__ == "__main__":
    main()
