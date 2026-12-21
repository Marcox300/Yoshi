# Saltarín: stair-climbing jumper

Robot for URJC Mecatrónica: it walks to the Lab III stairs on six legs, then climbs one step
(181 mm riser) with a single band-powered jump. No wheels; it starts inside a 25 cm box and runs on a battery.

- **Walk:** one N20 gear motor (with encoder) per side turns a crank that drives three legs (middle leg on the
  crank pin, held by a rocker; front and rear legs through links). Silicone sleeves on the feet. Parked, the robot
  sits on front and rear skids, and fires from them. It steers like a tank.
- **Jump:** a winch (JGA25-370 + spool) pulls a carriage up two Ø8 rods, stretching 4 strands of latex tubing.
  An SG90 holds it with a dead-centre hook. When the latch trips, the bands drive two carbon struts and a
  rubber foot into the floor. The thrust is at 65°, through the centre of mass.
- **Sense / control:** ESP32, two VL53L0X ToF sensors at the front (distance to the riser), GY-85 IMU,
  2× TB6612FNG motor drivers, KW12-3 latch switch, LM2596 buck converter, 6 V NiMH pack (5 × AA) with a fuse and
  a KCD11 power switch.

Mission: walk → the ToF finds the riser → stop ~180–210 mm from it → park the legs → fire → land → rewind.

## Files

| Path | What it is |
|---|---|
| [`../../models/cad/jordan.FCStd`](../../models/cad/jordan.FCStd) | **The CAD** (FreeCAD 1.1). Top `Assembly` = `LauncherAssembly` + `BaseAssembly`. |
| `BOM.md` | What to print, buy and already have. |
| `CARRIAGE_ASSEMBLY.md` | Bench note: fitting the latex bands and the winch cord, with tests. |
| `BUDGET.md` | Weight and size: per-group masses, outline vs the 25 cm box, limits to respect. |
| [`planos/planos_yoshi.pdf`](planos/planos_yoshi.pdf) | Drawings (planos): general, sub-assemblies and leg mechanism on A3, one A4 per printed part. |
| [`../../models/scripts/freecad/make_drawings.py`](../../models/scripts/freecad/make_drawings.py) | FreeCAD macro: TechDraw drawings of `models/cad/jordanv2.FCStd` (general, sub-assemblies and leg mechanism on A3, one A4 per printed part with hole sizes and positions; sections and details for the sheets in `EXTRA`) as pages under `Planos`, PDF in `planos/planos_yoshi.pdf`. |
| [`../../simulation/`](../../simulation/) | MuJoCo simulation built from the CAD: jump, walking, the full mission, size and mass checks. |
| [`../../models/stl/`](../../models/stl/) | Print-ready STL files, organized by robot, gripper, components and assemblies. |
| [`../../models/cad/archive/modelo1.FCStd`](../../models/cad/archive/modelo1.FCStd) | First concept model (15 Oct), not used. |

## Quick start

```bash
cd simulation/mujoco
pip install -r config/requirements.txt      # mujoco, numpy, imageio
python scripts/build_model.py              # mass / CoM / size report
python scripts/cad_check.py                # size vs box, mass, walking, jump robustness (~1 min)
python scripts/play.py                     # drive and fire it yourself (W/A/S/D, P, F, L)
```

After editing the CAD, run `FreeCADCmd simulation/mujoco/scripts/export_meshes.py`, then `python simulation/mujoco/scripts/cad_check.py`.
For printing, run `FreeCADCmd models/scripts/freecad/export_stl.py` from the repository root.
How to read the output: [`../analysis/CAD_CHECK.md`](../analysis/CAD_CHECK.md).

## Current status (14 Nov)

The CAD is complete for the mechanics: hexapod legs + N20 (chosen 13 Nov), leg hardware, foot sleeves, battery
pack, driver holders, latch switch and power switch. From `simulation/mujoco/scripts/cad_check.py` on the current CAD:

- **998 g** total (estimate), 72 g moving. Centre of mass 4.6 mm in front of the thrust line (limit ±10).
- **Fits the box:** 186 × 244 × 223 mm at the start (x forward × y wide × z high). Width is the tight one:
  6 mm spare.
- **Walking:** ~82 mm/s; drifts ~3–8° in 8 s, so the firmware still steers with the IMU.
- **Jump** (4 strands, 75 mm rest length, bottom pin), fired 180 mm from the riser: 77 of 100 randomised runs
  end on the step. Parked on its skids.
- **Still estimates:** the part weights, latex stiffness and foot grip. The launcher tests and weighing the
  printed parts replace them.

## Next steps

Tick the boxes as things get done; put your name after a task when you take it.

### 1. Electronics design (next)
- [ ] Schematic in KiCad: battery → fuse → KCD11 → 2× TB6612 (board 1: the two N20s; board 2: both channels in
  parallel for the winch) + LM2596 → ESP32, SG90, sensors
- [ ] ESP32 pin map: 3 motors (2 pins + PWM each, driver STBY), 3 encoders (2 pins each), SG90, KW12-3, I2C bus
  (2 ToF + IMU), the two ToF XSHUT pins (they share an I2C address)
- [ ] Wire gauges and connectors (battery plug, motor and encoder leads)

### 2. Buy
- [ ] Check what we already have: GY-85 IMU, the two VL53L0X, and the launcher mechanics (BOM §3)
- [ ] Order the motors first, plus latex tubing and PE line: the band test and winch tests need them
  (JGA25-370 with encoder; 2× N20 with encoder, shaft ≤ 8 mm from the gearbox face if the listing lets you choose)
- [ ] Order the rest from `BOM.md` §2–§4 (drivers, switches, fuse, silicone tube, rods, bearings, screws)

### 3. Print and assemble
- [ ] Print the launcher first (`launcherBase`, `carriage`, `TopBridge`, `topMast`, `motorSpool`, `hook`,
  `servoBracket`, `jumpFoot`) so the band test can start; settings in `BOM.md` §1
- [ ] Test-fit before the full prints: LM8SUU bores, rod bosses, spool D-bore, hook pivot, crank D-hole on the
  N20 shaft, a TB6612 in its holder, the KCD11 in its panel, the KW12-3 in the bridge notch
- [ ] Print the base and the legs (in `models/stl/`, quantities in `BOM.md` §1)
- [ ] N20 shaft: measure it; longer than 8 mm → 2 mm spacer or trim (see BOM §6)
- [ ] Weigh every printed and bought part; update `MASS` in `simulation/mujoco/config/params.py`, re-run `simulation/mujoco/scripts/cad_check.py`
- [ ] Measure the assembled robot against the 25 cm box (width has only 6 mm spare)

### 4. Launcher tests (on the bench, before the chassis)
- [ ] Band force: luggage scale at the latched and the fired length → band stiffness (`BAND_G` in `simulation/mujoco/config/params.py`)
- [ ] Latch: holds the full band load, releases cleanly with the SG90, re-catches when the winch pulls back
- [ ] Latch switch: clicks after the hook has caught and before the carriage reaches the bridge (`contactAbove`)
- [ ] Winch: time to load, current at full stretch, stops on the latch switch (it must never stall)
- [ ] Foot grip on the real floor (terrazzo): μ ≥ 0.4 needed
- [ ] Jump the launcher with ballast up to the robot mass (~1000 g): measure height and distance on video,
  compare with the sim

### 5. Electronics check
- [ ] Power: buck output under servo load, fuse, current with all motors running from the 6 V pack
- [ ] Each part on its own: motors and encoders both directions, servo, ToFs (range on the riser), IMU, switches

### 6. ESP32 firmware
- [ ] Low level: motor drivers, encoder counting, SG90, latch switch, ToF, IMU
- [ ] Walking: both cranks held half a turn apart with the encoders; steer straight with the IMU heading; tank turns
- [ ] Find the step: distance and angle to the riser from the two ToFs; square up and stop ~180 mm away
- [ ] Jump: park the legs (robot on its skids), fire, detect landing, rewind (slack the cord before firing, stop on
  the switch). Fallback if the crank angle is lost: fire on the move (`../../simulation/mujoco/README.md` → "Firing on the move")
- [ ] Mission state machine (walk → find riser → align → park → fire → land → rewind) with a stop button

### 7. Simulation
- [ ] Calibrate with the measured masses, band force, foot grip and walking speed
- [ ] Put the measured N20 stall torque and loaded rpm in `MOTORS` (`simulation/mujoco/config/params.py`); foot grip with the sleeves
- [ ] Jumps with the robot not square to the riser (`yaw0_deg`)
- [ ] Run the firmware's control logic (stopping distance, alignment, heading control) in the sim
- [ ] Add what is not modelled yet: cord drag on the foot, sensor noise, part flex
- [ ] Re-run after every CAD change (`../analysis/CAD_CHECK.md`)

### 8. CAD (polish)
- [ ] Cable routing: N20 motor + encoder leads clear of the moving links, zip-tie anchors
- [ ] Wedge: cut-outs to save weight (heaviest print, 89 g), keeping the pilot holes on its back
- [ ] Lighten the leg plates (20 g each)
- [ ] Bumpers on the chassis front and mast top (it hits the next riser after landing)
- [ ] Screws for the launcher and base in the model (only the legs and electronics mounts have them)

### 9. Full robot
- [ ] Walk on the lab floor: speed, straightness
- [ ] Jumps onto the real step: success rate over 20+ tries vs the sim (~77 % on the step)
- [ ] Full mission from the box to the top of the step
