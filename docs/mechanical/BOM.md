# Bill of materials

Everything the robot in `jordan.FCStd` needs. Masses are estimates (see `BUDGET.md`); weigh the real parts
and update `simulation/mujoco/config/params.py`. The leg hardware counts come from the parts list in the CAD's `hexMounts` sheet; hole and
screw sizes come from the `fasteners` sheet.

Status: **have** = already owned, **buy** = to order, **check** = not sure we have it.

## 1. Printed parts

Material to use: PLA. **20 % gyroid / honeycomb, 3 walls** unless noted. Strength comes from the walls
and top/bottom skins, not the infill: where screws, pins or bearings go in, add walls (4–5) so the plastic
around the hole is solid, rather than raising the infill. Thin parts (leg plates, legs, links, anillas, hook,
clamps) print almost solid whatever the setting.
Print files: `models/stl/<category>/<part>.stl` (mm, orient in the slicer). Run `FreeCADCmd models/scripts/freecad/export_stl.py` from the repository root to regenerate them
from the saved CAD.

| Part (body in the CAD) | Qty | Volume cm³ | Est. mass g (each) | Notes |
|---|---|---|---|---|
| **Launcher** | | | | |
| `launcherBase` | 1 | 83.0 | 62 | **5 walls**. Motor mount, spool, band pins, rod bosses (grub screws) |
| `carriage` | 1 | 27.8 | 24 | **5 walls**. 2× LM8SUU, band pins, latch roller, strut sockets |
| `TopBridge` | 1 | 32.2 | 26 | **5 walls**, print lying flat. Rod bosses, hook pivot, mast screws, notch for the latch switch |
| `topMast` | 1 | 14.2 | 11 | Pulley fork |
| `motorSpool` | 1 | 1.8 | 2 | D-bore Ø4.2 / 3.7 across the flat (test 4.1–4.3) |
| `bandPlug` | 2 | 1.0 | 1 | 100 % infill, upright. Joins the ends of each latex loop (+ spares) |
| `servoBracket` | 1 | 4.4 | 3 | |
| `hook` | 1 | 3.3 | 4 | **Print flat** so the band pull runs along the layers, not across them. Prints solid anyway |
| `jumpFoot` | 1 | 16.3 | 13 | **5 walls** (solid strut sockets). Keep it light: it is shot with the bands. Rubber sole glued on |
| **Chassis** | | | | |
| `base` (chassis plate) | 1 | 72.1 | 54 | Plate + battery holder + ToF lips |
| `wedge` | 1 | 119.6 | 89 | 25° seat for the launcher; pilots on its back for the driver holders and the power switch box |
| `skid` | 2 | 17.0 | 13 | Front and rear runners |
| **Hexapod legs** | | | | |
| `legPlate` + `legPlateL` | 1 + 1 | 17.2 | 20 | Right / left (counterbores on the outer face of each). **4 walls** round the pivots |
| `legMount` + `legMountL` | 1 + 1 | 6.7 | 7 | Right / left L-brackets to the base |
| `legCrank` | 2 | 1.9 | 2 | **Solid**. N20 D-hole, radial M2 grub hole, M3 pilot in the pin end |
| `pierna1` | 4 | 3.2 | 4 | Front + rear legs |
| `pierna2` | 2 | 3.1 | 4 | Middle legs |
| `uniones` | 4 | 3.8 | 4 | Crank → front / rear leg links |
| `conector` | 2 | 1.3 | 1 | Middle-leg rockers |
| `anilla` | 20 | 0.3 | 0.4 | Spacers: 3 under each front / rear leg, 2 under each rocker, 1 on each front link pin, 1 as crank-pin cap washer |
| **Electronics mounts** | | | | |
| `driverHolder` | 2 | 3.1 | 3 | Print on its back plate (pocket up). TB6612 pressed in, 2 clamps |
| `driverClamp` | 4 | 0.06 | 0.1 | Print flat |
| `latchSwitchCap` | 1 | 1.0 | 1 | Holds the KW12-3 upside down in the bridge notch |
| `powerSwitchBox` | 1 | 3.2 | 3 | KCD11 snaps into its 1.5 mm panel |
| **Total** | 58 | | **~430** | ~640 g if printed solid |

## 2. Motors and electronics

Prices are rough (AliExpress low end, Amazon.es high end, Nov 2026), per line, in €.

| Item | Qty | Status | ≈ € | Notes |
|---|---|---|---|---|
| ESP32 30-pin dev board | 1 | have | | |
| VL53L0X ToF sensor | 2 | have 2 (need check) | | Front edge, ~80 mm apart: distance and angle to the riser |
| GY-85 IMU (ADXL345 + ITG-3205 + magnetometer) | 1 | check | 2–4 | Heading while walking, tilt after landing |
| JGA25-370 gear motor **with encoder**, 6 V, 1:150–1:226 | 1 | **buy** | 12–18 | Winch. Never stall it: stop on the latch switch |
| N20 gear motor **with encoder**, 6 V, ~100 rpm | 2 | **buy** | 16–24 | Legs. **Shaft ≤ 8 mm from the gearbox face** if the listing lets you choose; longer → the 2 mm spacer (see §4) |
| TB6612FNG motor driver (20.5 × 20.1 board) | 2 | **buy** | 6–10 | Board 1: the two N20s. Board 2: both channels in parallel for the winch |
| LM2596 buck converter (≥ 2 A) | 1 | **buy** | 2–4 | 5–6 V for the SG90 and logic |
| SG90 micro servo | 1 | have | | Latch trigger. Use the **single-arm horn from its bag**, stock length (14–17 mm shaft → tip), on its screw; it pushes the pin on the hook (`make_hook_pin.py`) |
| Battery: Gecoty 6 V 2400 mAh NiMH, 5 × AA in a row | 1 | have | | ~73 × 15 × 51 mm; holder slot 75 × 16. Check its plug (SM-2P / JST-SM) |
| Matching battery plug pigtail (SM-2P / JST-SM) | 1 | **buy** | 1–3 | So the pack comes off for charging |
| Micro switch **KW12-3** (roller lever) | 1 | **buy** | 1–3 | LATCHED switch in the bridge notch |
| Rocker switch **KCD11** (15 × 10.5 bezel) | 1 | **buy** | 1–3 | Main power, in the box on the back of the wedge |
| Inline **mini blade (ATM) fuse holder** + 5 A mini blade fuses | 1 + 2 | **buy** | 3–5 | In the battery lead, no mount needed |
| Wire 20–22 AWG, JST / Dupont connectors, heat shrink | – | have | | Battery → fuse → switch → drivers + LM2596 |
| **To buy** | | | **45–75** | |

## 3. Launcher mechanics and other materials

| Item | Qty | Status | ≈ € | Notes |
|---|---|---|---|---|
| Ø8 steel rod (silver steel / linear shaft) | 2 × 148 mm (150 mm is fine; one 300 mm) | check | 5–8 | Fixed in base and bridge with grub screws. **Length sets the stroke:** 100 mm rods leave ~33 mm instead of 81 mm and the bands store ~0.6 J instead of ~4 J |
| LM8SUU linear bearing, short (Ø15 × 17) | 2 | check | 3–6 | In the carriage (a standard LM8UU is 24 long and does not fit) |
| 625ZZ bearing (5 × 16 × 5) | 1 | check | 1–2 | Top pulley |
| 623ZZ bearing (3 × 10 × 4) | 1 | check | 1–2 | Latch roller on the carriage |
| Carbon rod Ø4, solid | 2 × 167 mm (buy 500 mm) | check | 3–6 | Struts: glued 10 mm into the carriage, 8 mm into the foot |
| Latex tubing 6 × 9 mm | ~1.5 m (buy 2 m) | check | 5–10 | 4 strands = 2 loops of ~210 mm (75 mm relaxed pin to pin), plus spares |
| Braided PE fishing line 0.4–0.6 mm, ≥ 20 kg | 1 spool | check | 8–15 | Winch cord (not nylon monofilament) |
| **Silicone tube 4 × 6 mm** (ID × OD) | ≥ 100 mm | **buy** | 2–5 | Leg feet: 6 pieces of ~15 mm, slit lengthwise, pushed onto the rounded foot edge, a drop of CA |
| Rubber sheet or bike inner tube, 1.5–2 mm | small piece | check | 0–5 | Jump foot sole (needs μ ≥ 0.4 on terrazzo) |
| Small extension spring or rubber band | 1 | check | 0–2 | Closes the hook |
| Epoxy or thick CA | 1 | check | 5–8 | Struts, band loop ends, foot sleeves |
| Medium threadlocker | 1 | check | 2–4 | Crank grub screws |
| Zip ties | some | check | 0–2 | Band loop ends, cables |
| Rubber bumpers / foam | – | check | 2–5 | Chassis front and mast top (hits on the second riser) |
| **If all bought** | | | **37–80** | |

## 4. Hardware

Button head ISO 7380 for M3–M5, pan head ISO 7045 for M1.6–M2 (sizes in the `fasteners` sheet).

| Use | Fastener | Qty |
|---|---|---|
| **Legs** (parts list in `hexMounts`) | | |
| Leg pivots on the plate (A, B: plate + 3 anillas + leg) | M4×25 + nyloc | 4 |
| Rocker pivot on the plate (plate + 2 anillas + rocker) | M4×25 + nyloc | 2 |
| Rear leg ↔ link, middle leg ↔ rocker | M4×16 + nyloc | 4 |
| Front leg ↔ link (+ 1 anilla) | M4×20 + nyloc | 2 |
| Bracket leaf ↔ plate (heads counterbored in the plate) | M3×10 + nut | 4 |
| Bracket flange ↔ base (nuts under the base) | M3×12 + nut | 4 |
| Crank-pin cap (into the pin, anilla as washer) | M3×12 (self-tapping into Ø2.5) | 2 |
| N20 to the plate (≤ 2.5 mm into the gearbox) | M1.6×5 pan head | 4 |
| Crank onto the N20 shaft flat | M2×8 grub (set) screw | 2 |
| N20 spacer, only if the shaft is longer than 8 mm | 2 mm printed spacer + M1.6×8 instead of ×5 | (2 + 4) |
| **Electronics mounts** | | |
| Driver holders to the wedge (into Ø2.5 pilots) | M3×10 | 4 |
| Driver clamps (into Ø1.8 pilots in the rails) | M2×6 pan head | 4 |
| Latch switch through the cap and switch | M2×12 + nut | 2 |
| Latch switch cap to the bridge (into Ø2.5 pilots) | M3×12 | 2 |
| Power switch box to the wedge (into Ø2.5 pilots; ~4.4 mm of wall there, nut behind optional) | M3×12 | 2 |
| **Launcher** | | |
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
| Skids, electronics to the plate | M3 / M2.5 short + nuts | ~12 |

Totals to order: **M4** — 6 × 25, 4 × 16, 2 × 20, 12 nylocs. **M3** — 8 × 10, 10 × 12, plus the launcher
lengths above, ~25 nuts. **M2** — 4 × 6, 2 × 12, 2 nuts, 2 × 8 grub. **M1.6** — 4 × 5 (+ 4 × 8 if the spacer is
needed). Ø4 × 5 heat-set inserts ×4.

≈ € for section 4: an M3 assortment with nuts and nylocs (10–15), M4 button heads + nylocs (6–10), M2 / M1.6
screws, M2 grubs and nuts (4–7), heat-set inserts (3–5), one M5×25 (1): **24–38**.

## 5. Cost summary

| | ≈ € |
|---|---|
| Motors and electronics still to buy (§2) | 45–75 |
| Launcher mechanics and materials, if none of it is owned (§3) | 37–80 |
| Screws, inserts (§4) | 24–38 |
| PLA, ~0.6 kg with reprints | 10–15 |
| **Total** | **~115–210** |

Lower end = AliExpress (2–4 weeks shipping), higher end = Amazon (days). Order the motors and the latex
first: the band test and the winch need them before anything else can be tested.

## 6. Assembly notes (CAD vs real robot)

- **N20 shaft:** measure it from the gearbox face. Up to 8 mm: nothing to do. Longer: a 2 mm spacer between
  gearbox and plate, or trim it; otherwise it touches the front link.
- **Crank:** turn the D-hole flat to face the grub screw, threadlocker, snug only (thread in ~1.2 mm of plastic).
- **Parked feet:** the crank axle is 47 mm up (`axleHeight`) so that, with the 1 mm silicone sleeves, the robot
  parks on its skids (lowest foot 0.3 mm above them, `cad_check.py`) and fires from them.
- **Latch switch:** `contactAbove` (1.5 mm, `latchSwitch` sheet) sets where it clicks; tune it with the real switch
  so it clicks after the hook has caught and before the carriage reaches the bridge.
- **Driver boards:** if the press fit is tight or loose, `fitW` in `driverSlot`; parts behind the board taller
  than ~2.5 mm → raise `compClear`.
- **Wiring:** battery → fuse → KCD11 → drivers + LM2596.
