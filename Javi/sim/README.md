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
  angles with the real link meshes. A rounded tip (r = 4 mm) at the coupler foot touches the floor. Each N20
  is a velocity servo (100 rpm no-load, 0.3 N·m stall at the crank).
- **Collisions**: robot parts only touch the floor and the stairs, not each other (convex hulls of the meshes).
- **Friction**: rubber 0.8, PLA 0.3, skids 0.25 on the terrazzo (MuJoCo takes the max of a pair, so the floor is 0.1).
- **Not modelled**: cord drag on the foot (the firmware lets out slack first), latex mass beyond ⅓ of the
  bands on the carriage, part flex, cable routing.
