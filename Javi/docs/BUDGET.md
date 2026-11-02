# Weight and size budget

Numbers from `sim/cad_check.py` on `jordan.FCStd` (2 Nov). Re-run it after every CAD change or after
weighing parts (`MASS` in `sim/params.py`).

## Weight: 869 g (estimate)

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
| Legs (side plates, links, 2 N20) | 52 | |
| **Total** | **869** | |

Printed parts are estimated as CAD volume × 1.24 g/cm³ × 0.6, which is about what 20 % infill with 3–5 walls
gives on these parts: walls and skins are solid and make up half the volume or more (the plate, side plates
and legs are thin enough to print almost solid). Going to 40 % infill would add ~60 g.

**Limits** (from the jump studies):
- **Every +100 g costs ~0.5 J** of jump. The jump still works up to about +100 g over this estimate. Past
  that, use more band (pin 3 is already the strongest; go to shorter loops or 6 strands).
- **Centre of mass within ±10 mm of the thrust line.** Now **+6.9 mm** (forward). The battery is the
  counterweight: moving it back 10 mm moves the CoM back ~2 mm. Keep heavy add-ons near the middle.
- Sideways: 0.4 mm off centre now; keep it near 0 (the battery sits right of centre to balance the winch
  motor). Off-centre mass makes the jump yaw.

## Size: 151 × 184 × 222 mm at the start (box 250 × 250 × 250)

Robot frame: x forward (jump direction), y left, z up from the floor.

| Axis | Size | Room in the box | Set by |
|---|---|---|---|
| x (front–back) | 151 mm | 99 mm | Plate rear edge → SG90 at the top front (the launcher leans forward) |
| y (width) | 184 mm | 66 mm | Leg rockers, ±92 mm |
| z (height) | 222 mm | **28 mm** | Top of the mast |

- Start pose = bands latched, legs parked feet-up. Firing doesn't matter for the box.
- While walking, the feet go 4 mm below the skids (226 mm envelope); that is not counted in the box.
- **Height is the tight one.** Anything added on top of the mast or bridge (bumper, switch, wires) comes out
  of the 28 mm.

## Ground clearances (keep these when changing the CAD)

| Check | Now | Keep |
|---|---|---|
| Jump foot sole above the floor (on the skids) | 2.0 mm | 1–6 mm. Touching = drags while walking; > 6 mm loses band energy |
| Leg feet below the skids, lowest point | 3.1–3.2 mm | ≥ 2.5 mm. Less and the skids drag (at 0.6 mm it walked at 13 mm/s); up to ~5 mm still walks fine |
| Wedge tilt | 25.0° | 25° (thrust at 65°) |

## Jump window

4 strands, 75 mm rest length, bottom pin, fired with the chassis front **180–210 mm** from the riser:
88 % of randomised runs end on the step, 12 % fall back. Below ~120 mm it scrapes the riser;
above ~240 mm it lands short or tilted.
