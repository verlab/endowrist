"""Kinematic playback of the instrument's wrist: roll, pitch, yaw and jaw sweeps.

Usage:
    mjpython examples/wrist_motion.py                 # interactive viewer (use `python` on Linux)
    python examples/wrist_motion.py --record out.mp4  # offscreen render to MP4 (needs ffmpeg)
"""
import argparse, os, subprocess, time
import numpy as np
import mujoco

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DURATION = 12.0  # seconds per loop


def pose(t):
    """Joint targets (rad) for time t: one DOF at a time, then all together."""
    s = lambda a, f=0.5: a * np.sin(2 * np.pi * f * t)
    q = dict(roll=0.0, wrist_pitch=0.0, wrist_yaw=0.0, jaw=0.35)
    seg = (t % DURATION) // 2.4
    if seg == 0: q["jaw"] = 0.6 + 0.6 * np.sin(2 * np.pi * 0.42 * t)
    elif seg == 1: q["wrist_pitch"] = s(1.2, 0.42)
    elif seg == 2: q["wrist_yaw"] = s(1.2, 0.42)
    elif seg == 3: q["roll"] = s(2.5, 0.42)
    else: q.update(roll=s(1.5, .3), wrist_pitch=s(.9, .42), wrist_yaw=s(.9, .21), jaw=0.6 + 0.5 * np.sin(2 * np.pi * .84 * t))
    return q


def apply(m, d, t):
    q = pose(t)
    d.qpos[:] = 0
    for name, v in q.items():
        d.qpos[m.joint(name).qposadr[0]] = v
    d.qpos[m.joint("jaw_1").qposadr[0]] = 0.5 * q["jaw"]
    d.qpos[m.joint("jaw_2").qposadr[0]] = -0.5 * q["jaw"]
    mujoco.mj_forward(m, d)


def camera(m, d):
    cam = mujoco.MjvCamera()
    cam.lookat[:] = d.site("gripper_tip").xpos + np.array([0, 0, 0.008])
    cam.distance, cam.azimuth, cam.elevation = 0.085, 135, -15
    return cam


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--record", help="write an MP4 instead of opening the viewer")
    ap.add_argument("--size", default="1280x720")
    a = ap.parse_args()
    m = mujoco.MjModel.from_xml_path(os.path.join(ROOT, "mjmodel.xml"))
    d = mujoco.MjData(m)
    apply(m, d, 0.0)
    if not a.record:
        from mujoco import viewer as mjviewer
        with mjviewer.launch_passive(m, d) as v:
            c = camera(m, d); v.cam.lookat[:], v.cam.distance, v.cam.azimuth, v.cam.elevation = c.lookat, c.distance, c.azimuth, c.elevation
            t0 = time.time()
            while v.is_running():
                with v.lock():
                    apply(m, d, time.time() - t0)
                v.sync(); time.sleep(1 / 60)
        return
    w, h = map(int, a.size.split("x"))
    m.vis.global_.offwidth, m.vis.global_.offheight = max(w, 640), max(h, 480)
    r = mujoco.Renderer(m, h, w); cam = camera(m, d)
    fps = 30
    ff = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{w}x{h}",
                           "-r", str(fps), "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "22",
                           "-movflags", "+faststart", a.record], stdin=subprocess.PIPE)
    for k in range(int(DURATION * fps)):
        apply(m, d, k / fps); r.update_scene(d, cam); ff.stdin.write(r.render().tobytes())
    ff.stdin.close(); ff.wait(); print("wrote", a.record)


if __name__ == "__main__":
    main()
