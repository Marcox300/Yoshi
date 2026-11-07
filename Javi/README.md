# Saltarín: stair-climbing jumper

Robot for URJC Mecatrónica: it walks to the Lab III stairs on two four-bar legs, then climbs one step
(181 mm riser) with a single band-powered jump. No wheels; it starts inside a 25 cm box and runs on a battery.

- **Walk:** one N20 gear motor per side drives a crank / coupler / rocker leg; front and rear skids carry the
  rest of the weight. It steers like a tank.
- **Jump:** a winch (JGA25-370 + spool) pulls a carriage up two Ø8 rods, stretching 4 strands of latex tubing.
  An SG90 holds it with a dead-centre hook. When the latch trips, the bands drive two carbon struts and a
  rubber foot into the floor. The thrust is at 65°, through the centre of mass.
- **Sense / control:** ESP32, two VL53L0X ToF sensors at the front (distance to the riser), MPU6050 IMU,
  2× TB6612FNG motor drivers, LM2596 buck converter, 6 V NiMH pack.

Mission: walk → the ToF finds the riser → stop ~180–210 mm from it → park the legs → fire → land → rewind.

## Files

| Path | What it is |
|---|---|
| `jordan.FCStd` | **The CAD** (FreeCAD 1.1). Top `Assembly` = `LauncherAssembly` + `BaseAssembly`. |
| `docs/BOM.md` | What to print, buy and already have. |
| `docs/BUDGET.md` | Weight and size: per-group masses, outline vs the 25 cm box, limits to respect. |
| `sim/` | MuJoCo simulation built from the CAD: jump, walking, the full mission, size and mass checks. See `sim/README.md`. |
| `stl/` | Print files, one per printed part (mm). Quantities and print settings in `docs/BOM.md`. |
| `modelo1.FCStd` | First concept model (15 Oct), not used. |

## Quick start

```bash
cd sim
pip install -r requirements.txt            # mujoco, numpy, imageio
python build_model.py                      # mass / CoM / size report
python cad_check.py                        # size vs box, mass, walking, jump robustness (~1 min)
python play.py                             # drive and fire it yourself (W/A/S/D, P, F, L)
```

After editing the CAD: `cd sim && FreeCADCmd export_meshes.py`, then `python cad_check.py`; for printing,
`cd stl && FreeCADCmd export_stl.py`.
How to read the output: `sim/CAD_CHECK.md`.

## Current status (2 Nov)

From `sim/cad_check.py` on the current `jordan.FCStd`:

- **869 g** total (estimate), 72 g moving. Centre of mass 6.9 mm in front of the thrust line (limit ±10).
- **Fits the box:** 151 × 184 × 222 mm at the start (x forward × y wide × z high). Height is the tight one:
  28 mm spare.
- **Walking:** ~35 mm/s at 100 rpm. It veers ~12° right in 6 s, so the firmware has to steer.
- **Jump** (4 strands, 75 mm rest length, bottom pin): fired 180–210 mm from the riser, ~88 % of
  randomised runs end on the step and ~12 % fall back.
- **Still estimates:** the part weights, latex stiffness and foot grip. The launcher tests and weighing the
  printed parts replace them.

## Next steps

Tick the boxes as things get done; put your name after a task when you take it.

### 0. Decide the legs and the leg motor (blocks the items marked *if*)
Options compared in `sim/README.md` → "Leg designs and motors": four-bar (`jordan.FCStd`) or three legs per side
(`design/CAD/andar/movimiento_*.FCStd`, "hexapod"), N20 or the TT motors we already have.
- [ ] Measure the TTs' stall torque: arm on the shaft pressing on a kitchen scale, 6 V through a TB6612.
  ≥ 0.07 N·m (0.7 kg·cm) → usable; below ~0.06 the hexapod stalls and the four-bar crawls
- [ ] Pick the legs and the motor; then rewrite the *if* items below as definite ones

### 1. Buy
- [ ] Check what we already have: MPU6050, the two VL53L0X, and the launcher mechanics (BOM §3)
- [ ] Order the motors first, plus latex tubing and PE line: the band test and winch tests need them
  (JGA25-370 with encoder; *if N20:* 2× N20 with encoder)
- [ ] *If TT:* 2 magnets + 2 hall switches (one pulse per crank turn) for crank sync and parking; TT has no encoder
- [ ] Order the rest: 2× TB6612FNG, LM2596, micro switch, power switch + fuse, Ø8 rods, 2× LM8SUU
  (**short**, Ø15 × 17), 625ZZ, 623ZZ, Ø4 carbon rod, M3 kit + heat-set inserts

### 2. Print and assemble
- [ ] Print the launcher first (`launcherBase`, `carriage`, `TopBridge`, `topMast`, `motorSpool`, `hook`,
  `servoBracket`, `jumpFoot`) so the band test can start; settings in `docs/BOM.md` §1
- [ ] Test-fit before the full prints: LM8SUU bores, rod bosses, spool D-bore on the motor shaft, hook pivot
- [ ] Print the base: `base`, `wedge`, 2× `skid`, and the legs:
  *if four-bar:* side plates + links; *if hexapod:* both `movimiento` sets (2 `soporte`, +62 g in total)
- [ ] *If hexapod:* rubber tips on the 6 feet (the sim assumes rubber; bare PLA will slip more)
- [ ] Weigh every printed and bought part; update `MASS` in `sim/params.py`, re-run `sim/cad_check.py`
- [ ] Measure the assembled robot against the 25 cm box (height has only 28 mm spare)

### 3. Launcher tests (on the bench, before the chassis)
- [ ] Band force: luggage scale at the latched and the fired length → band stiffness (`BAND_G` in `params.py`)
- [ ] Latch: holds the full band load, releases cleanly with the SG90, re-catches when the winch pulls back
- [ ] Winch: time to load, current at full stretch, stops on the latch switch (it must never stall)
- [ ] Foot grip on the real floor (terrazzo): μ ≥ 0.4 needed
- [ ] Jump the launcher with ballast up to the robot mass (~870 g): measure height and distance on video,
  compare with the sim

### 4. Electronics / hardware check
- [ ] Wiring diagram and ESP32 pin map (2 drivers, SG90, latch switch, I2C bus; *if N20:* 3 encoders,
  *if TT:* winch encoder + 2 crank hall switches)
- [ ] The two VL53L0X share an I2C address: wire their XSHUT pins to the ESP32 to set different addresses
- [ ] Power: buck output under servo load, fuse, current with all motors running from the 6 V pack
- [ ] Each part on its own: motors and encoders both directions, servo, ToFs (range on the riser), IMU

### 5. ESP32 firmware
- [ ] Low level: motor drivers, encoder counting, SG90, latch switch, ToF, IMU
- [ ] Walking: both cranks held half a turn apart (*if N20:* encoders, *if TT:* the once-per-turn hall pulse);
  steer straight with the IMU heading (drift in 8 s: four-bar ~14°, hexapod ~8°); tank turns
- [ ] Find the step: distance and angle to the riser from the two ToFs; square up and stop 180–210 mm away
- [ ] Jump: park the legs feet-up (*if TT:* from the hall pulse), fire, detect landing, rewind (slack the cord
  before firing, stop on the switch). Fallback if the crank angle is lost: fire on the move, which reaches the step
  as often but lands messier (`sim/README.md` → "Firing on the move")
- [ ] Mission state machine (walk → find riser → align → park → fire → land → rewind) with a stop button

### 6. Simulation
- [ ] Calibrate with the measured masses, band force, foot grip and walking speed
- [ ] Put the measured leg motor stall torque and loaded rpm in `MOTORS` (`sim/params.py`); foot grip PLA vs rubber
- [ ] Jumps with the robot not square to the riser (`yaw0_deg`): walking drifts 2–16° before the shot
- [ ] Run the firmware's control logic (stopping distance, alignment, heading control) in the sim
- [ ] Add what is not modelled yet: cord drag on the foot, sensor noise, part flex
- [ ] Re-run after every CAD change (`sim/CAD_CHECK.md`)

### 7. CAD
- [ ] Wedge: cut-outs to save weight (heaviest print, 89 g)
- [ ] *If hexapod:* add the `movimiento` plates to `jordan.FCStd` with real mounts (the sim assumes the crank axle at
  x 0, 46 mm up, plates outboard of |y| 75); lighten the 20 g `soporte` plates
- [ ] *If four-bar + TT:* redesign the side plate, the TT gearbox doesn't fit inside it
- [ ] Mounts for the drivers, switch and fuse (in the sim they are only a mass at the plate centre); cable routing
- [ ] Bumpers on the chassis front and mast top (it hits the next riser after landing)
- [ ] Check the screw holes against the hardware list (BOM §4)

### 8. Full robot
- [ ] Walk on the lab floor: speed, straightness
- [ ] Jumps onto the real step: success rate over 20+ tries vs the sim (~88 % on the step for four-bar + N20;
  re-run `sim/compare_legs.py` for the chosen legs and motor)
- [ ] Full mission from the box to the top of the step
