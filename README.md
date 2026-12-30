# endowrist

MuJoCo and URDF models of da Vinci EndoWrist instruments, with forward kinematics, inverse dynamics and a deformable-tissue palpation example. Maintained by [VeRLab/UFMG](https://github.com/verlab), building on the work of Yuri Nunes in [yuri-nunes0/endowrist](https://github.com/yuri-nunes0/endowrist).

<p align="center">
  <img src="docs/media/wrist_motion.gif" width="49%" alt="Wrist roll, pitch, yaw and jaw motion of the Cadiere Forceps model">
  <img src="docs/media/palpation.gif" width="49%" alt="Instrument tapping soft tissue with a stiff inclusion; force trace and stiffness map overlaid">
</p>

| Instrument | Files | Geometry |
|---|---|---|
| **Cadiere Forceps 471049** (da Vinci Xi), main model | `mjmodel.xml`, `urdf/`, `meshes/`, `cad/` | Parametric CAD reconstructed from photos |
| **8 more instruments** (graspers, scissors, needle driver, energy, staplers) | [`instruments/`](instruments/README.md) | dVRK jaw meshes or approximations; accuracy varies per instrument |
| Large Needle Driver 420006 (da Vinci S/Si) | `models/420006/` | Primitive shapes; original model of the upstream repository |

## Contents

- [Quick start](#quick-start)
- [Repository layout](#repository-layout)
- [Joints](#joints)
- [Controllers](#controllers)
- [Tissue simulation](#tissue-simulation)
- [How the geometry was obtained](#how-the-geometry-was-obtained)
- [Limitations](#limitations)
- [Regenerating meshes and URDF](#regenerating-meshes-and-urdf)
- [Credits and license](#credits-and-license)

## Quick start

Requires Python 3.10+ (tested with MuJoCo 4.2.0).

```bash
git clone https://github.com/verlab/endowrist.git && cd endowrist
python3 -m venv env && source env/bin/activate
pip install -r requirements.txt

python check_model.py                        # headless checks (FK, stability, contacts)
python -m mujoco.viewer --mjcf=mjmodel.xml   # interactive viewer
python examples/wrist_motion.py              # wrist and jaw motion in the viewer
python examples/palpation.py                 # tissue palpation in the viewer
```

On macOS, launch scripts that open a viewer with `mjpython` instead of `python`.

Expected output of `check_model.py`:

```
FK vs MuJoCo, 1000 poses: max error 0.0000 um
5 s of simulation: finite = True | warnings = 0 | self-contacts = 0 | jaw coupling error = 7.38e-05 rad
```

Both examples also render offscreen with `--record out.mp4` (needs `ffmpeg`); `palpation.py --csv forces.csv` runs headless and writes the force log.

## Repository layout

```
mjmodel.xml            Cadiere Forceps 471049 (MJCF)
urdf/                  URDF export of the same model
meshes/                OBJ visual meshes
cad/                   CAD generator (CadQuery), STEP and GLB exports, URDF generator
kine_control.py        forward kinematics (DH) vs MuJoCo
dyna_control.py        inverse dynamics (joint torques)
check_model.py         headless model checks
examples/              wrist motion and tissue palpation demos
instruments/           8 more instruments (MJCF + URDF each), see instruments/README.md
check_instruments.py   headless checks for instruments/
models/420006/         Large Needle Driver 420006 model and controllers
docs/                  figures and demo videos
```

## Joints

| Joint | Range | Notes |
|---|---|---|
| `roll` | ±260° | Shaft rotation |
| `wrist_pitch` | ±80° | |
| `wrist_yaw` | ±80° | 9.1 mm distal to the pitch axis |
| `jaw` | −20° to 80° | Total opening; `jaw_1` = +0.5 `jaw`, `jaw_2` = −0.5 `jaw` (equality constraints) |

The MJCF also has `pos_x`, `pos_y` and `pos_z` slide joints that place the base; the scripts hold them fixed. The `gripper_tip` site marks the tip, 19.3 mm from the yaw axis. In the viewer, geom group 2 is the visual mesh and group 3 the collision geometry. Instrument geoms use `contype="2" conaffinity="1"`, so they touch external objects but never each other.

## Controllers

- **`kine_control.py`**: tip position from homogeneous transforms and Denavit–Hartenberg parameters, compared with the `gripper_tip` site in MuJoCo.
- **`dyna_control.py`**: joint torques from position, velocity and acceleration, using MuJoCo's mass matrix, bias and passive forces, projected onto the independent joints.

## Tissue simulation

<p align="center"><img src="docs/media/palpation.jpg" width="80%" alt="Palpation frame with force trace and stiffness map"></p>

`examples/palpation.py` taps nine points across three tissue blocks: soft (15 kPa), a stiff inclusion (150 kPa) and soft again. Each block is a MuJoCo `flexcomp` with reduced-order `quadratic` DOFs: 27 control nodes drive the 120-vertex block, and the bottom face is pinned. The instrument presses 4.5 mm per tap, and the normal contact force between the instrument and each block gives a stiffness map.

| Tap position (mm) | −40 | −30 | −20 | −10 | 0 | +10 | +20 | +30 | +40 |
|---|---|---|---|---|---|---|---|---|---|
| Peak force (N) | 0.76 | 1.01 | 0.65 | 1.25 | 1.32 | 1.26 | 0.65 | 1.00 | 0.79 |

One physics step (1 ms) takes about 100 µs on an Apple M-series laptop, so the simulation runs about 10× faster than real time and fits a 1 kHz haptic loop. For a single 252-vertex block, the cost of each flex mode was:

| Flex DOFs | Control nodes | Step time |
|---|---|---|
| `trilinear` | 8 | ~80 µs |
| `quadratic` | 27 | ~150 µs |
| `full` | 252 | ~1.1 ms |

Notes:

- MuJoCo 4.x integrates flex elasticity explicitly, so the example switches the model to `integrator="discrete"` and gives the tissue nodes a default class without joint damping.
- Forces are not calibrated against real tissue. Contact softness (`solref`) influences the force as much as Young's modulus does, so these parameters must be fitted to force–depth measurements before the numbers mean anything physical.
- `trilinear` blocks shear as a whole instead of denting under the tip; `quadratic` gives local deformation but sags under its own weight below about 5 kPa.
- The blocks are separate bodies. Dragging the tip across them catches on the edge of the inclusion, which is why the example taps vertically.

## How the geometry was obtained

![Photo and model side by side](docs/photo_vs_model.jpg)

Fifteen photos of the instrument served as reference. The housing dimensions and disc positions come from a bundle adjustment with 25 points in 8 photos, using the shaft edges as a cylinder. The mean reprojection error per photo was 1.0–2.7 px on 2000 px images. The wrist and jaws were measured in close-up photos. Below, the model outlines over two photos:

![Model outlines over the photos](docs/overlay.jpg)

| Quantity | Value | Uncertainty or source |
|---|---|---|
| Shaft diameter | 8.46 mm | **Scale assumption, not yet measured.** All other dimensions scale with it |
| Pitch to yaw | 9.1 mm | 9.0–9.2 mm in the photos |
| Yaw to tip | 19.3 mm | 19.0 and 19.4 mm in the photos |
| Housing face to pitch axis | 532 mm | Standard deviation of about 9 mm |
| Housing | 79 × 46.4 × 57 mm | |

## Limitations

- Wrist and jaw masses come from CAD volumes and assumed densities (steel 7900 kg/m³, shaft 1600 kg/m³). The housing has no mass.
- Joint limits, damping and armature are inherited from the 420006 model, not identified on the instrument.
- Cables, pulleys and discs are visual only: the cable transmission is not simulated.
- Instrument parts do not collide with each other, only with external objects.

### Differences from the 420006 model

- The 420006 model has 12 internal contacts at the zero pose, between the wrist and the jaws, which add about 140 N of spurious contact force and change the computed torques.
- In it, `boundmass="0.01"` forces at least 10 g per body. In the 471049 model each jaw weighs 0.88 g.

## Regenerating meshes and URDF

```bash
pip install cadquery trimesh scipy
python cad/build_cadiere.py    # OBJ meshes, STEP and GLB
python cad/generate_urdf.py    # URDF from mjmodel.xml
python cad/build_instruments.py    # everything in instruments/ (also needs shapely)
```

The parameters are at the top of `cad/build_cadiere.py`. If you change `L_PIVOT`, `PY` or `TIP`, also update the positions in `mjmodel.xml` and `kine_control.py`.

The URDF uses relative mesh paths (`../meshes`). For ROS, replace them with `package://<package>/meshes`.

## Credits and license

The kinematic structure is derived from [jhu-dvrk/dvrk_model](https://github.com/jhu-dvrk/dvrk_model) (MIT, see `LICENSE-dvrk_model`). The jaws of the ProGrasp, Monopolar Curved Scissors and Mega SutureCut models, and two wrist clevises, are meshes from the same project (`cad/third_party/dvrk`). The original 420006 model and controllers are by Yuri Nunes ([yuri-nunes0/endowrist](https://github.com/yuri-nunes0/endowrist)). This repository is released under the MIT license (`LICENSE`).

This is an academic project with no affiliation with Intuitive Surgical. EndoWrist and da Vinci are trademarks of Intuitive Surgical.
