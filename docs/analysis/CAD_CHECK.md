# Reading `cad_check.py`

`cad_check.py` checks the robot as drawn in `../../models/cad/jordan.FCStd`: size, weight and balance, walking
and how reliably the jump lands. Run it after every CAD change, from this folder:

```bash
FreeCADCmd scripts/export_meshes.py  # CAD -> models/ + layout JSON (run from simulation/)
python scripts/cad_check.py          # ~1 min on 8 cores -> ../docs/analysis/simulation_results/cad_results.json
```

Example output (2 Nov CAD):

```
{'total_g': 869.2, 'moving_g': 72.0, 'com_mm': [24.1, 0.4, 73.1], 'com_off_thrust_mm': 6.9, 'battery_shift_mm': [0.0, 0.0],
 'foot_x_mm': -16.7, 'tilt_deg': 25.0, 'foot_sole_mm': 2.0, 'leg_feet_below_skids_mm': {'l': 3.2, 'r': 3.1},
 'chassis_len_wid_mm': [132.07, 140.06]}
mass by group (g): launcher frame 232, winch motor + pulley 100, latch (SG90, hook, bracket) 19, moving part (...) 72,
 plate 54, wedge 89, skids 26, battery 150, electronics + wiring + screws 75, legs (side plates, links, N20s) 52
size still    x 151.3  y 184.0  z 221.9 mm   (x [-66.0, 85.3], y [-92.0, 92.0], z [0.0, 221.9])
size walking  x 151.3  y 184.0  z 226.2 mm   (x [-66.0, 85.3], y [-92.0, 92.0], z [-4.2, 221.9])
start pose in a 250 mm box: FITS, room left x 98.7  y 66.0  z 28.1 mm
legs 0.0 mm lower:  35.7 mm/s, slip 0.33, heading -12.6 deg
legs 1.0 mm lower:  ...
gap sweep [(60, 'fail'), (90, 'messy'), (120, 'clean'), (150, 'clean'), (180, 'clean'), (210, 'clean'), (240, 'messy'), ...]
{'gap': 150, 'clean': 32, 'wall': 26, 'messy': 23, 'fail': 19}
{'gap': 180, 'clean': 38, 'wall': 23, 'messy': 27, 'fail': 12}
{'gap': 210, 'clean': 27, 'wall': 24, 'messy': 37, 'fail': 12}
```

Coordinates are the robot frame: **x forward** (jump direction), **y left**, **z up**, origin on the floor
under the plate centre. All lengths in mm.

## 1. Weight and balance (first line)

| Field | Meaning | What to look for |
|---|---|---|
| `total_g` | Whole robot | Each +100 g costs ~0.5 J of jump. Estimates until the parts are weighed (`MASS` in `simulation/mujoco/config/params.py`). |
| `moving_g` | What the bands shoot down: carriage, struts, foot, LM8SUUs, ⅓ of the latex | |
| `com_off_thrust_mm` | Distance from the centre of mass to the thrust line (through the foot sole, along the rods). + = forward | **Within ±10 mm**. Further out and the robot pitches in flight. |
| `com_mm` | Centre of mass (x, y, z) | y should stay near 0. |
| `tilt_deg` | Launcher axis from vertical (set by the wedge) | 25° → thrust at 65° from the floor. |
| `foot_sole_mm` | Jump foot above the floor, robot on its skids | ≤ 6 mm, otherwise the bands lose energy before it touches. |
| `leg_feet_below_skids_mm` | How far the leg feet reach below the skids at their lowest, per side | **~3 mm.** Below ~2 mm the skids drag and walking slows down a lot. |
| `mass by group` | Grams per part group, the same table as `../mechanical/BUDGET.md` | Weigh the real parts and update `MASS` in `simulation/mujoco/config/params.py`. |
| `foot_x_mm`, `battery_shift_mm`, `chassis_len_wid_mm` | Foot position, battery shift used for the `COM_OFFSET` tests (0 = where the CAD has it), plate size | Reference only. |

## 2. Size

- **`size still`** is the start pose: bands latched, legs parked feet-up. **This is what has to fit in the
  25 cm box.** z is measured from the skid bottoms.
- **`size walking`** is the outline over a full crank turn. z goes below 0 because the feet reach below
  the skids while walking.
- **`room left`** is 250 mm minus the start-pose size, per axis. Height is the tight one: the mast top
  sets it.

## 3. Walking (`legs N mm lower`)

Each row moves the leg pivots N mm lower than in the CAD and walks straight for 6 s, both cranks half a
turn apart and kept in sync by the encoders. **The `0.0` row is the design as drawn.**

- **speed**: forward speed. ~35 mm/s is the target at 100 rpm.
- **slip**: fraction of the ideal stride lost. Lower is better.
- **heading**: how far it turned in those 6 s. A drift of 10–20° is expected; the firmware has to steer
  (IMU / encoders).

If a lower row is much faster than the `0.0` row, the legs are too high in the CAD.

## 4. Jump: `gap sweep`

One jump with no errors at each **gap = chassis front → riser** at the moment of firing (75 mm bands, pin 3).

| Outcome | Meaning |
|---|---|
| `clean` | On the step, upright, no hard hits |
| `wall` | On the step and upright, but hits the next riser faster than 0.6 m/s |
| `messy` | On the step, but scraped the edge or ended tilted more than 35° |
| `fail` | Falls back to the floor |

The run of `clean` gaps is the firing window.

## 5. Jump: robustness lines

100 jumps per firing gap, each with random errors: aim ±15 mm, latex stiffness ±20 %, band hysteresis,
−40…+120 g of mass, ±6 mm of balance, foot grip μ 0.5–0.95. The counts are out of 100, so they read as %.

- **On the step = clean + wall + messy.** That number matters most; `fail` is the share that falls back.
- Pick the gap with the most on-step and the fewest `fail`. With the 2 Nov CAD, **180–210 mm** are about
  equal: 88 % on the step, 12 % fall back. A single run in the gap sweep can land `wall` or `clean`
  by chance; trust the 100-run lines.

All results are also written to `simulation_results/cad_results.json`.
