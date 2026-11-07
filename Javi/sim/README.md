# Saltarín simulation (MuJoCo)

Physics model of the robot exactly as drawn in `../jordan.FCStd`: launcher, wedge, plate, battery,
electronics, skids, side plates, N20s and four-bar legs, on the Lab III step. Use it to check a CAD change
(size, weight, balance, walking, jump) before printing.

## Setup

```bash
pip install -r requirements.txt        # mujoco, numpy, imageio  (Python >= 3.10)
```

FreeCAD 1.x (`FreeCADCmd`) is needed only to re-export the CAD, and ffmpeg only for the videos.
The exported meshes are committed, so the sim runs without FreeCAD.

## Run it

```bash
python build_model.py          # mass / CoM / size report, writes saltarin.xml
python cad_check.py            # size vs the 25 cm box, mass, walking, jump robustness (~1 min, 8 cores)
python play.py                 # 3D window: W/S walk, A/D spin, X stop, P park legs, F fire, L rewind, R reset
python play.py --gap 210 --loop 70 --pin 2     # other start gap / band setup;  --flat = no step
python jump_sim.py             # band setup x start gap, robustness, sensitivities (~5 min)
python walk_sim.py --video     # walking studies + full mission (walk, ToF, park, fire, rewind)
python make_videos.py          # results/jump_slowmo.mp4 and walk.mp4
python render_still.py out.png # two still views
python compare_legs.py         # four-bar vs hexapod legs, N20 vs TT motor (~1 min, 8 cores)
python play.py --legs hexapod --motor tt       # any design / motor in the viewer
```

How to read the `cad_check.py` output: [CAD_CHECK.md](CAD_CHECK.md).

In `play.py` the overlay shows the state, ToF reading, stroke and band force. Double-click a body and
Ctrl + right-drag to push it; the right panel has sliders for the actuators and every joint.

## After changing the CAD

```bash
FreeCADCmd export_meshes.py    # run from this folder: ../jordan.FCStd -> meshes/*.stl + meshes/cad_layout.json
python cad_check.py
JORDAN=/other/copy.FCStd FreeCADCmd export_meshes.py      # export a different file
```

The export reads the top `Assembly` and its two sub-assemblies:
- `LauncherAssembly` parts go out in launcher coordinates. The carriage group is moved to its latched
  position and the hook upright, so the CAD can be saved at any stroke or hook angle.
- `BaseAssembly` parts go out in the robot frame: x forward (CAD +Y), y left (CAD −X), z up from the
  skid bottoms, origin under the plate centre.
- `meshes/cad_layout.json` stores where the launcher sits on the base, the plate size, the leg joint
  positions, the ToFs and every part's volume.

Parts are found by name (`launcherBase`, `carriage`, `Cylinder` ×2 = rods, `strut`, `jumpFoot`, `hook`,
`wedge`, `battery`, `LaserSensor` ×2, `crank`, `Coupler`, `rocker`, `sidePlate`, `skid`, `Motor_N20`, …).
If you rename a part in the CAD, update `export_meshes.py`. The leg joints are read from the assembly's
Revolute / Cylindrical joints.

## Leg designs and motors

`LEGS` in `params.py` (or `build(LEGS=...)`) picks the legs; the rest of the robot stays as in `jordan.FCStd`:

- `"fourbar"`: one crank-rocker leg per side + the skids, as drawn in `jordan.FCStd`.
- `"hexapod"`: three legs per side from `../../design/CAD/andar/` (`movimiento_derecho.FCStd` = right,
  `movimiento_izquierdo.FCStd` = its mirror, left). They replace the four-bar legs and side plates. Re-export with
  `FreeCADCmd export_hexapod.py` after changing those files. `HEXA` places the plates (crank axle x, z; plate inner face |y|).

`LEG_MOTOR` is `"n20"` or `"tt"` (`MOTORS`: no-load rpm, stall torque, mass). The N20 uses its CAD mesh; the TT is a
70 × 18 × 22.5 box behind the shaft. `compare_legs.py` runs every combination → `results/legs_compare.json`.
In `walk_sim.py` the parked cranks are held by an encoder P loop, so a motor that can't hold the leg gets back-driven.

### Results (7 Nov, `compare_legs.py`)

Same robot otherwise. Hexapod mounted with the crank axle at x 0, z 46 (front/rear feet reach the skid bottoms).

| | four-bar + N20 | four-bar + TT | hexapod + N20 | hexapod + TT |
|---|---|---|---|---|
| Mass, g (legs + motors) | 869 (52) | 910 (93) | 931 (114) | 972 (155) |
| Start size, mm | 151 × 184 × 222 | 151 × 184 × 222 | 184 × 194 × 223 | 184 × 194 × 223 |
| Walking speed, mm/s | 35 | 31 | **83** | 46 |
| Crank rpm under load | 84 | 78 | 78 | 42 |
| Speed with +150 g, mm/s | 27 | 16 | **83** | 41 |
| Spin in place, °/s | 8 | 2 | **32** | 17 |
| Turn after 8 s straight | −14° | −16° | −8° | −2° |
| Bob / roll while walking | 2.0 mm / 2.7° | 1.9 mm / 2.7° | 5.4 mm / 6.3° | 5.3 mm / 6.8° |
| Jump at 180 mm, 50 random runs: clean / wall / messy / fail | **23/10/10/7** | 15/14/11/10 | 16/10/18/6 | 16/6/17/11 |
| Full run (walk, park, fire) | OK | lands tipped over (85°) | OK | OK |
| TT fits inside the leg plate | – | no (overlaps the side plate) | – | yes |

### Can the TT motors we have move the robot?

Yes at their datasheet rating, with little margin. Speeds below are with +100 g and lower foot grip (rubber μ 0.5)
in addition to the default robot, cranks phase-locked:

| TT at the crank | four-bar | hexapod |
|---|---|---|
| 6 V sheet: 200 rpm, 0.078 N·m (0.8 kg·cm) | 25 mm/s | 50 mm/s |
| 5 V (NiMH sag + TB6612 drop): 167 rpm, 0.065 N·m | 12 mm/s | 31 mm/s |
| Weak unit (−25 %): 0.049 N·m | 6 mm/s | **stalls** (2 mm/s) |

- **Minimum: about 0.06 N·m (0.6 kg·cm) stall at the crank** for either design (+100 g). Below that the hexapod
  stalls where the middle legs lift the body, and the four-bar crawls. That is 75–90 % of the TT's rating, so a
  worn or weak unit, or a low battery, can stop it. Measure the ones you have: an arm on the shaft pressing on a
  kitchen scale, at 6 V through the TB6612. 0.07 N·m or more → usable.
- **No encoder on the TT.** The firmware needs the crank angle to keep the two sides half a turn apart and to park
  the legs before firing. With the TT add a slotted disc + optical sensor or a magnet + hall switch per crank.
  Without phase lock (8 % speed mismatch, 5 V) the hexapod still walks (54 mm/s, 10° drift in 8 s); the four-bar
  manages 14 mm/s.
- A 1:2–1:3 printed gear stage on the TT (67–100 rpm, 0.16–0.23 N·m) would give the N20's margin.

### Firing on the move (no parking)

`run_jump(approach=dict(fire_gap=180, lock=True))` walks from `STEP_GAP` and fires as soon as the ToF reads the
gap, with the legs wherever they are (motors brake at the shot). 50 runs each with the same random errors as above,
start 230–330 mm from the riser (random crank angle at the shot). On the step = clean + wall + messy.

| | parked (needs crank angle) | on the move, cranks synced | on the move, no encoder (8 % mismatch) |
|---|---|---|---|
| four-bar + N20 | 43 on step (23 clean) | 48 (9 clean) | – |
| four-bar + TT | 40 (15) | 46 (12) | 45 (4) |
| hexapod + N20 | 44 (16) | 47 (10) | – |
| hexapod + TT | 39 (16) | 44 (17) | 39 (11) |

It reaches the step as often or more, but lands worse: the legs are down in random places, so the robot ends tilted
27–34° instead of 20–23°, and the hexapod (one side lifted by its middle leg) yaws 20–30° in the air.

## What you can change without the CAD (`params.py`)

- **Masses** (`MASS`, `INFILL`, `CAD_SOLID`): weigh the parts and update. Lines marked `# MEASURE` are guesses.
- **Bands**: `BAND_L0` (rest length of one strand, pin to pin), `PIN` (base pin 1–3), `BAND_G` (latex stiffness).
- **What-ifs**: `EXTRA_MASS` (added at the plate centre), `COM_OFFSET` (moves the battery so the CoM shifts),
  `FOOT_SOLE_GAP` (slides the launcher along its axis).
- **Legs**: `LEG` holds the four-bar dimensions; the pivot positions come from the CAD.
  `build_model.py` prints a warning if the two disagree.
- **Friction** (`MU`), **stairs** (`STEP`), **firing gap** (`STEP_GAP`).

Any of them can also be passed to `build()`: `build(BAND_L0=70, PIN=2, EXTRA_MASS=50)`.

## Files

| File | What it is |
|---|---|
| `params.py` | Every number that does not come from the CAD. |
| `build_model.py` | Builds the MuJoCo model from `meshes/` + `params.py`; mass, size and CoM reports. |
| `sim_common.py` | Band force, latch, run loop, jump outcome metrics, video. |
| `cad_check.py` | Quick check after a CAD change → `results/cad_results.json`. |
| `jump_sim.py` | Full jump study: band setups × start gaps, robustness, sensitivities. |
| `walk_sim.py` | Walking (speed, phase, motor mismatch, spin) and the full mission. |
| `compare_legs.py` | Leg design × leg motor comparison → `results/legs_compare.json`. |
| `hexapod.py` | Kinematics of the three-leg linkage. |
| `export_hexapod.py` | FreeCAD script: `design/CAD/andar/movimiento_*.FCStd` → `meshes/hx_*.stl` + `hexapod_layout.json`. |
| `play.py` | Interactive viewer with keyboard control. |
| `make_videos.py`, `render_still.py` | Videos and still images. |
| `export_meshes.py` | FreeCAD script: CAD → `meshes/`. |
| `meshes/` | STL export + `cad_layout.json`. Re-export after CAD changes. |
| `results/` | JSON results and videos. |

## How the model works

- **Chassis**: plate, wedge, skids, side plates, battery, ESP32, LM2596, MPU6050, two ToFs and N20s are the
  CAD meshes. Drivers, switch, wiring and screws are a point mass at the plate centre. Two rangefinders,
  `tof` (left) and `tof_r`, look straight ahead.
- **Launcher**: frame meshes (base, bridge, mast, rods, JGA25 motor, pulley, latch) welded to the chassis
  where the CAD puts them. The carriage + struts + foot is one body on a slide joint along the rods (81 mm stroke).
- **Bands**: not geometry. A neo-Hookean force `F = n·G·A·(λ − 1/λ²)` on the slide joint: 4 strands of
  6×9 mm latex, G ≈ 0.45 MPa, 85 % of the force returned on release (hysteresis).
- **Latch**: an equality constraint that holds the stroke at 0 until it is switched off.
- **Legs**: crank / coupler / rocker per side closed with a connect constraint, built at the CAD crank
  angles with the real link meshes. A rounded tip (r = 4 mm) at the coupler foot touches the floor.
  Hexapod: per side a crank, the middle leg + its rocker and the front/rear legs + their links (three connect
  constraints), r = 4 mm feet. Each leg motor is a velocity servo on the crank (linear torque-speed line from
  `MOTORS`).
- **Collisions**: robot parts only touch the floor and the stairs, not each other (convex hulls of the meshes).
- **Friction**: rubber 0.8, PLA 0.3, skids 0.25 on the terrazzo (MuJoCo takes the max of a pair, so the floor is 0.1).
- **Not modelled**: cord drag on the foot (the firmware lets out slack first), latex mass beyond ⅓ of the
  bands on the carriage, part flex, cable routing.
