# Instrument family

![Instruments](../docs/instruments.jpg)

Each folder holds `mjmodel.xml` (MuJoCo) and `instrument.urdf`. Body, joint and actuator names match the root Cadiere model.

```bash
python check_instruments.py                                                   # checks every model
python -m mujoco.viewer --mjcf=instruments/470093_prograsp/mjmodel.xml        # opens one
```

## Accuracy

**These models are not equally accurate.** Check the level before using a dimension in a paper.

| Level | Meaning |
|---|---|
| A | Reconstructed from photos of the real instrument |
| B | Jaw meshes from [dvrk_model](https://github.com/jhu-dvrk/dvrk_model) (S/Si part of the same instrument) on the Xi shaft and housing of model A |
| C | Shape approximated from catalogue pictures; only the dimensions marked "catalogue" are published values |

| Instrument | REF | Level | Pitch to yaw | Yaw to tip | Total opening | Wrist range |
|---|---|---|---|---|---|---|
| Cadiere Forceps (root model) | 471049 | A | 9.1 mm | 19.3 mm | 80° | ±80° |
| ProGrasp Forceps | 470093 | B | 10.7 mm (dVRK) | 28.7 mm (dVRK) | 60° (dVRK) | ±80° |
| Monopolar Curved Scissors (Hot Shears) | 470179 | B | 9.1 mm (dVRK) | 13.05 mm (dVRK) | 58° (catalogue) | ±80° |
| Mega SutureCut Needle Driver | 470309 | B | 10.0 mm (dVRK) | 10.8 mm (dVRK) | 80° (catalogue) | ±80° |
| Vessel Sealer Extend | 480422 | C | 9.1 mm (assumed) | 20.5 mm (catalogue jaw length) | 80° (catalogue) | ±60° (brochure) |
| Harmonic ACE Curved Shears | 480275 | C | no wrist | 22 mm from the shaft end (catalogue jaw length) | 35° (assumed) | none |
| EndoWrist Stapler 45 | 470298 | C | 12.9 mm (assumed) | 69 mm (45 mm staple line + assumed ends) | 22° (assumed) | ±45° (assumed) |
| SureForm 45 | 480445 | C | 12.9 mm (assumed) | 69 mm (45 mm staple line + assumed ends) | 22° (assumed) | ±60° (brochure, 120° cone) |
| SureForm 60 | 480460 | C | 12.9 mm (assumed) | 84 mm (60 mm staple line + assumed ends) | 22° (assumed) | ±60° (brochure, 120° cone) |

Catalogue: *da Vinci X/Xi Instrument & Accessory Catalog*, January 2019 ([PDF hosted by JHU](https://dvrk.lcsr.jhu.edu/downloads/manuals/davinci-x-xi-instrument-accessory-catalog.pdf)), and the Intuitive energy and SureForm brochures. The catalogue lists the opening angle per jaw, measured from the centreline (stated in the 2022 European edition), so the total here is twice that value. The ProGrasp keeps the 60° over which dvrk_model measured its hinge; the catalogue lists 55° per jaw.

## Known simplifications

- **Housing and shaft.** All models reuse the Xi housing reconstructed for the Cadiere. The energy instruments and staplers have different housings. Shaft lengths follow the catalogue working lengths relative to the Cadiere; the stapler shaft length is assumed.
- **Stapler wrist and shaft.** The wrist is the 8 mm wrist scaled to an assumed 12 mm shaft. The real joint is different.
- **Vessel Sealer wrist.** Uses the Cadiere wrist.
- **ProGrasp hinge.** The hinge slides from 7.7 to 5.5 mm as the jaws open (`jaw_axis`, coupled to `jaw`), as in dvrk_model.
- **Staplers and Harmonic ACE.** Only one jaw moves: `jaw_1` = `jaw`, and there is no `jaw_2`.
- **Function.** Cutting, sealing, ultrasonic vibration and stapling are not simulated.
- **Tip site.** `gripper_tip` marks the tip with the jaws closed.
- **Controllers.** `kine_control.py` and `dyna_control.py` use the Cadiere dimensions. For other instruments change the 9.1 mm wrist offset and the tip vector; they do not apply to the Harmonic ACE.
- **Masses.** Jaw masses are mesh volume times an assumed density. Some dVRK meshes are not watertight, so theirs are approximate.

The dimensions are in `SPEC`, at the top of `cad/build_instruments.py`.
