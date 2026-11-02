# Bill of materials

Everything the robot in `jordan.FCStd` needs. Masses are estimates (see `BUDGET.md`); weigh the real parts
and update `sim/params.py`.

Status: **have** = already owned, **buy** = to order, **check** = not sure we have it.

## 1. Printed parts

Material to use: PLA. **20 % gyroid / honeycomb, 3 walls** unless noted. Strength comes from the walls
and top/bottom skins, not the infill: where screws, pins or bearings go in, add walls (4–5) so the plastic
around the hole is solid, rather than raising the infill. Thin parts (plate, side plates, legs, hook,
bracket) print almost solid whatever the setting.
Print files: `stl/<part>.stl` (mm, orient in the slicer). `cd stl && FreeCADCmd export_stl.py` regenerates them from the CAD.

| Part (body in the CAD) | Qty | Volume cm³ | Est. mass g | Notes |
|---|---|---|---|---|
| `launcherBase` | 1 | 83.0 | 62 | **5 walls**. Motor mount, spool, band pins, rod bosses (grub screws) |
| `carriage` | 1 | 27.8 | 24 | **5 walls**. 2× LM8SUU, band pins, latch roller, strut sockets |
| `TopBridge` | 1 | 34.2 | 26 | **5 walls**, print lying flat. Rod bosses, hook pivot, mast screws |
| `topMast` | 1 | 14.2 | 11 | Pulley fork |
| `motorSpool` | 1 | 1.8 | 2 | D-bore Ø4.2 / 3.7 across the flat (test 4.1–4.3) |
| `servoBracket` | 1 | 4.4 | 3 | |
| `hook` | 1 | 3.3 | 4 | **Print flat** so the band pull runs along the layers, not across them. Prints solid anyway |
| `jumpFoot` | 1 | 16.3 | 13 | **5 walls** (solid strut sockets). Keep it light: it is shot with the bands. Rubber sole glued on |
| `base` (chassis plate) | 1 | 72.0 | 54 | Plate + battery holder + ToF lips |
| `wedge` | 1 | 119.8 | 89 | 25° seat for the launcher. Heaviest print; only pressed, 20 % is plenty. Cut-outs save more |
| `skid` | 2 | 17.0 | 13 each | Front and rear runners |
| `sidePlate` + `sidePlateMirrored` | 1 + 1 | 10.1 | 8 each | Mirror prints |
| `crank` | 2 | 2.6 | 2 each | On the N20 D-shaft |
| `Coupler` + `CouplerMirror` | 1 + 1 | 3.7 | 3 each | Rubber on the foot tip |
| `rocker` | 2 | 0.9 | 1 each | |
| **Total** | 19 | | **~340** | 552 g if printed solid |

## 2. Motors and electronics

Prices are rough (AliExpress low end, Amazon.es high end, Nov 2026), per line, in €.

| Item | Qty | Status | ≈ € | Notes |
|---|---|---|---|---|
| ESP32 30-pin dev board | 1 | have | | |
| VL53L0X ToF sensor | 2 | have 2 (need check) | | Front edge, ~80 mm apart: distance and angle to the riser |
| MPU6050 (GY-521) IMU | 1 | check | 2–4 | Heading while walking (it veers ~12° per 6 s), tilt after landing |
| JGA25-370 gear motor **with encoder**, 6 V, 1:150–1:226 | 1 | **buy** | 12–18 | Winch. Never stall it: stop on the latch switch |
| N20 gear motor **with encoder**, 6 V, ~100 rpm | 2 | **buy** | 16–24 | Legs. Encoders keep the cranks half a turn apart |
| TB6612FNG motor driver | 2 | **buy** | 6–10 | 2 leg motors + winch (1 channel spare) |
| LM2596 buck converter (≥ 2 A) | 1 | **buy** | 2–4 | 5–6 V for the SG90 and logic |
| SG90 micro servo | 1 | have | | Latch trigger |
| Battery 6 V 2400 mAh NiMH | 1 | have | | 71 × 15 × 51 mm space in the holder |
| Micro switch (KW10 / KW12) | 1 | **buy** | 1–3 | LATCHED switch under the bridge |
| Power switch + 5 A fuse and holder | 1 | **buy** | 3–5 | Battery line |
| Wire, JST / Dupont connectors, heat shrink | – | have | | |
| **To buy** | | | **40–68** | |

## 3. Launcher mechanics

| Item | Qty | Status | ≈ € | Notes |
|---|---|---|---|---|
| Ø8 steel rod (silver steel / linear shaft) | 2 × 148 mm (one 300 mm) | check | 5–8 | Fixed in base and bridge with grub screws |
| LM8SUU linear bearing, short (Ø15 × 17) | 2 | check | 3–6 | In the carriage (a standard LM8UU is 24 long and does not fit) |
| 625ZZ bearing (5 × 16 × 5) | 1 | check | 1–2 | Top pulley |
| 623ZZ bearing (3 × 10 × 4) | 1 | check | 1–2 | Latch roller on the carriage |
| Carbon rod Ø4, solid | 2 × 167 mm (buy 500 mm) | check | 3–6 | Struts: glued 10 mm into the carriage, 8 mm into the foot |
| Latex tubing 6 × 9 mm | ~1.5 m (buy 2 m) | check | 5–10 | 4 strands = 2 loops of ~210 mm (75 mm relaxed pin to pin), plus spares |
| Braided PE fishing line 0.4–0.6 mm, ≥ 20 kg | 1 spool | check | 8–15 | Winch cord (not nylon monofilament) |
| Rubber sheet or bike inner tube, 1.5–2 mm | small piece | check | 0–5 | Foot sole (needs μ ≥ 0.4 on terrazzo) and leg feet |
| Small extension spring or rubber band | 1 | check | 0–2 | Closes the hook |
| Epoxy or thick CA | 1 | check | 5–8 | Struts, band loop ends |
| Zip ties | some | check | 0–2 | Band loop ends |
| Rubber bumpers / foam | – | check | 2–5 | Chassis front and mast top (hits on the second riser) |
| **If all bought** | | | **33–71** | |

## 4. Hardware (M3 screws unless noted)

| Use | Fastener | Qty |
|---|---|---|
| Mast to bridge | M3×30 + nut | 4 |
| Servo bracket to bridge | M3×20 + nut | 2 |
| Hook pivot (bridge 20 + spacer 2.5 + hook 6) | M3×35 + nyloc + 2.5 mm spacer | 1 |
| Latch roller through the carriage | M3×40 + 2 washers + nyloc | 1 |
| Band pins (2 carriage + 2 base at the chosen height) | M3×30 + nut | 4 |
| Rod grub screws (2 base + 2 bridge) | M3×4 grub | 4 |
| Pulley axle | M5×25 + nut | 1 |
| Pulley keeper | M3×20 + nut | 1 |
| Launcher base to wedge (side lips) | M3 + heat-set insert Ø4 × 5 | 4 |
| Wedge to plate | M3 + nut (slots in the wedge) | 4 |
| Leg pivots (crank–coupler, coupler–rocker, rocker–plate) | M3 shoulder screw or M3 bolt + nyloc + washers | 6 |
| Side plates, skids, electronics to the plate | M3 / M2.5 short + nuts | ~16 |

Hole positions for the wedge and leg hardware: check them against the CAD.

≈ € for all of section 4: an M3 assortment with nuts and nylocs (10–15), Ø4 × 5 heat-set inserts (3–5),
M3×4 grub screws and one M5×25 (2–4): **15–24**.

## 5. Cost summary

| | ≈ € |
|---|---|
| Motors and electronics still to buy (§2) | 40–68 |
| Launcher mechanics, if none of it is owned (§3) | 33–71 |
| Screws, inserts (§4) | 15–24 |
| PLA, ~0.5 kg with reprints | 8–12 |
| **Total** | **~100–175** |

Lower end = AliExpress (2–4 weeks shipping), higher end = Amazon (days). Order the motors and the latex
first: the band test and the winch need them before anything else can be tested.
