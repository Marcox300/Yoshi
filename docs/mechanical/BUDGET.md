# Weight and size budget

Numbers from `simulation/mujoco/scripts/cad_check.py` on `models/cad/jordan.FCStd` (14 Nov, hexapod legs + N20). Re-run it after every CAD change or after
weighing parts (`MASS` in `simulation/mujoco/config/params.py`).

## Weight: 998 g (estimate)

| Group | g | Source |
|---|---|---|
| Launcher frame (base, bridge, mast, spool, 2 steel rods, screws) | 232 | Rods 2 × 58 g are the big part |
| Winch motor + pulley (JGA25-370 with encoder, 625ZZ) | 100 | MEASURE |
| Latch (SG90, hook, bracket) | 19 | |
| Moving part (carriage, 2 LM8SUU, struts, foot, ⅓ of the bands) | 72 | Shot down by the bands |
| Chassis plate | 54 | Printed estimate |
| Wedge | 89 | Printed estimate. **Biggest saving available** |
| Skids | 26 | |
| Battery (6 V 2400 mAh NiMH) | 150 | MEASURE |
| Electronics + wiring + chassis screws | 75 | ESP32, buck, IMU, 2 ToF, 2 drivers, switch, wires |
| Legs (hexapod: side plates, links, 2 N20, screws/nuts ~31 g per side) | 181 | Was 52 with the four-bar legs |
| **Total** | **998** | |

Printed parts are estimated as CAD volume × 1.24 g/cm³ × 0.6, which is about what 20 % infill with 3–5 walls
gives on these parts: walls and skins are solid and make up half the volume or more (the plate, side plates
and legs are thin enough to print almost solid). Going to 40 % infill would add ~60 g.

**Limits** (from the jump studies):
- **Every +100 g costs ~0.5 J** of jump. This limit was set at 869 g (four-bar legs): the jump still worked up to
  about +100 g over that, and the robot is now 129 g over it (on the step: 88 % then, 77 % now). To get it
  back, use more band (pin 3 is already the strongest; go to shorter loops or 6 strands).
- **Centre of mass within ±10 mm of the thrust line.** Now **+4.6 mm** (forward). The battery is the
  counterweight: moving it back 10 mm moves the CoM back ~2 mm. Keep heavy add-ons near the middle.
- Sideways: 0.4 mm off centre now; keep it near 0 (the battery sits right of centre to balance the winch
  motor). Off-centre mass makes the jump yaw.

## Size: 186 × 244 × 223 mm at the start (box 250 × 250 × 250)

Robot frame: x forward (jump direction), y left, z up from the floor.

| Axis | Size | Room in the box | Set by |
|---|---|---|---|
| x (front–back) | 186 mm | 64 mm | −94 … +93 mm |
| y (width) | 244 mm | **6 mm** | Hexapod legs, ±122 mm (the M4 nylocs stick out) |
| z (height) | 223 mm | 27 mm | Top of the mast |

- Start pose = bands latched, legs parked feet-up. Firing doesn't matter for the box.
- While walking, the middle feet go 10 mm below the skids (214 × 244 × 233 mm envelope); that is not counted in the box.
- **Width is the tight one** (6 mm left): nothing may stick out past the leg nuts. In height, anything added on
  top of the mast or bridge (bumper, switch, wires) comes out of the 27 mm.

## Ground clearances (keep these when changing the CAD)

| Check | Now | Keep |
|---|---|---|
| Jump foot sole above the floor (on the skids) | 2.0 mm | 1–6 mm. Touching = drags while walking; > 6 mm loses band energy |
| Leg feet below the skids, lowest point | middle 9.9 mm, front/rear 0.0 mm | As drawn it walks at 82 mm/s. Up to 2 mm lower still walks (79 mm/s); from 2.5 mm lower it bobs 17–33 mm |
| Parked feet (lowest) | 0.3 mm above the skid bottoms | Above the skids, so it sits on the skids to fire |
| Wedge tilt | 25.0° | 25° (thrust at 65°) |

## Jump window

4 strands, 75 mm rest length, bottom pin, fired with the chassis front **180–210 mm** from the riser:
77 % (180 mm) and 74 % (210 mm) of 100 randomised runs end on the step; 62 % at 150 mm. It was 88 % at 869 g. Below ~120 mm it scrapes the riser;
above ~240 mm it lands short or tilted.
