# Carriage, bands and cord: assembly note

Everything needed at the bench to fit the latex bands and the winch cord. Reasons and history are in
[DESIGN_NOTES.md](DESIGN_NOTES.md) (latch §4, carriage §5, winch §6, bands §7).

**Top** = bridge and pulley. **Bottom** = base and foot. **Front** = the spool / motor side.
**Outer** = towards the nearest steel rod.

> **Safety.** Loaded, the bands pull ~110 N and the foot shoots out 81 mm.
> - Wear eye protection. Keep hands and face away from the foot, the carriage path and the stretched latex.
> - Never trip the hook with your fingers.
> - **The winch starts by itself:** once the sensors answer after power-up, the firmware winds until the latch
>   switch clicks (12 s maximum). Disconnect the winch motor while working on the cord.

## 1. Key numbers

| | |
|---|---|
| Steel rods | 2 × 148–150 mm. The carriage must travel **81 mm** from fully down to the hook |
| Latex tube | 6 mm inside / 9 mm outside |
| Loops | 2, one per side (4 strands in total) |
| **Cut length, per loop** | **19 cm**, ends joined over a plug (section 2) |
| Finished loop | 75 mm between screw centres: straight, not stretched |
| Band screws | M3×30 + nut: 2 in the carriage, 2 in the base |
| **Base hole** | **3rd, the furthest from the carriage**, same on both sides |
| Carriage screw to base screw | 65 mm with the carriage down, 146 mm latched |
| Pull of **one** loop at 146 mm | ~5.4 kg |
| Cord | braided PE, 0.6 mm / 135 lb (0.45 mm / 85 lb also fits). Not elastic, not nylon |
| Spool | Ø14 core, 4 mm between flanges: ~46 mm of cord per turn |
| Cord let out before firing | ~88 mm = ~1.9 turns |

## 2. Make the two loops

The two ends meet over a plug inside the tube. Do not overlap them side by side: that joint is too thick. It does not
fit the 20 × 12 mm slots, and on the outer strand it hits the foot strut, which is only 3 mm away.

1. Print 2 plugs, plus spares: `models/stl/gripper/bandPlug.stl` (Ø7 × 24, two grooves), 100 % infill. Smooth the edges.
2. Cut **19 cm** of tube, with square ends.
3. Push each end 12 mm onto the plug, until the two ends touch. A little soapy water helps. Let it dry.
4. Put one narrow zip tie (2.5 mm) over each groove, 6 mm each side of where the ends meet. Pull tight and trim flush.
   Strong thread wound tightly in the groove also works, and is slimmer.
5. Pull hard by hand. If an end slips, redo it.
6. Check the size: pulled just straight over two M3 screws, their centres are **75 mm** apart.

**Scale test.** Stretch the loop a few times first. Then hook it over a fixed screw and pull with a luggage scale until
the screw centres are 146 mm apart:

| Reading | Do |
|---|---|
| 5 to 6 kg | Good |
| Over 6 kg | Make the loop longer (+5 mm of tube) |
| Under 5 kg | Make the loop shorter (−5 mm of tube) |

Make both loops the same length and within ~0.3 kg of each other, or the carriage will tilt and bind on the rods.

## 3. Fit the bands

Do the **cord tests (section 5) before this**. They are done without bands.

```
  carriage screw     ( o )       fold goes OVER the carriage screw
                     |   |
                     |   |
                     |   #   <-  plug joint: outer strand, just above the base screw
  base screw         ( o )       fold goes UNDER the base screw
```

1. Put the carriage fully down. Lay the robot on its side, or lift it: when it stands, the foot pushes the carriage up.
2. Cover the part of each screw that touches latex with heat-shrink or smooth tape. Bare threads cut it.
3. Flatten the loop with the joint near one end.
4. Push the **plain** end up from below, through the base slot and into the carriage slot.
5. Put the carriage screw through the inside of the loop, then the nut.
6. Put the base screw through the inside of the loop, in the 3rd hole, then the nut.
7. Slide the joint to the outer strand, just above the base screw. Turn the zip tie heads diagonally, so they point
   neither at the strut nor at the slot walls.
8. Repeat on the other side.

Check:
- [ ] One strand on each side of every screw, and nothing sticks out above the carriage
- [ ] About 1 cm of slack with the carriage down
- [ ] Lifting the carriage by hand, it starts to pull back after ~1 cm, the same on both sides
- [ ] The joint does not touch the strut, the base slot or the foot

## 4. Fit the cord

Path: **spool (carriage side) → straight up in front of the carriage → front hole in the bridge → over the pulley →
centre hole in the bridge → Ø2 hole in the centre of the carriage → knot underneath.**

1. Remove all the old cord. Smooth the edges of both bridge holes.
2. **Spool:** pass the end from the groove out through the small hole in the flange **away from the motor**. Tie a
   figure-eight with 2–3 extra wraps on the outside. It must not fit through the 1.5 mm hole.
3. Put the carriage fully **down**. Wind **3 flat turns**, side by side. These never come off.
4. Follow the path above. Fit the pulley keeper (M3×20), or slack cord will jump off the pulley.
5. **Carriage:** tie the cord around a metal pin (~Ø2 × 5 mm, e.g. a piece of M2 screw with smooth ends), with a
   Palomar knot. Leave about **5 mm of slack**. The pin sits flat in the pocket under the carriage. A washer is no good:
   an M2 washer has a hole bigger than the cord hole.
6. Pull both knots hard, add a drop of superglue and trim the tails to 5 mm.
7. Tie every cable away from the cord and the spool.

## 5. Test without bands

1. Short test of the winch direction: the carriage must go **up**, with the cord winding on the carriage side of the
   spool. If not, change `WINCH_INVERT` in the firmware, or swap the two motor wires.
2. Wind up. The switch clicks and the hook snaps under the roller. Stop there: the winch must never stall.
3. Reverse the spool **~1.9 turns** (mark the flange to count). The carriage drops ~3 mm and rests on the hook.
4. Trip the hook with the servo, or with a stick. The carriage must drop all the way **without the cord going tight**.
5. Repeat **10 times**:
   - [ ] The turns stay flat in one layer, and 3 turns always stay on the spool
   - [ ] The cord stays in the pulley groove
   - [ ] The hook catches every time
   - [ ] Nothing rubs, and the knots have not moved

If the turns spring loose on the spool, add a close cover around it, with a gap for the cord.

## 6. First loads with bands

> **Do not fire with bands until the firmware lets out ~88 mm of cord.** It now reverses for only 0.6 s
> (`WINCH_SLACK_MS`), about 5 mm, so the cord would stop the jump with a hard jerk.

1. Base screws in the **1st** hole (least force, ~79 N). Load and let it rest on the hook. Look for bending, cracks and
   slipping knots or joints.
2. Same with the 2nd hole (~94 N), then the **3rd** (~107 N).
3. First shots: robot held down or outdoors on a soft surface, nobody in front of or above it.
4. Don't leave it loaded for more than a minute or two: latex loses force.

**To unload without firing:** wind a little until the roller lifts off the hook, hold the hook open with a stick, and
let the cord out slowly until the carriage is down.

## 7. If something goes wrong

| Symptom | Likely cause |
|---|---|
| Loop does not reach the carriage screw | Carriage not fully down, or the tube was cut too short |
| Loop very loose | Base screw in the 1st or 2nd hole |
| Carriage tilts or sticks | Loops of different length, or base screws in different holes |
| Carriage does not latch | Servo not at rest, hook pivot too tight, or the switch clicks too early |
| Weak jump | Cord not let out enough, joint slipping, or old / over-stretched latex |
| Bands barely stretch when latched | Carriage travel short of 81 mm: rods shorter than 148 mm (100 mm rods give ~33 mm) |
| Winch stalls | Loops too short: do the scale test |

## 8. Measured values (fill in)

| | Left | Right |
|---|---|---|
| Tube cut length (mm) | | |
| Pull at 146 mm (kg) | | |
| Winch encoder ticks for 1 spool turn | | – |
| Date the bands were fitted | | |
