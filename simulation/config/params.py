"""
Saltarín simulation parameters: every number the model uses that does not come from the CAD.

Geometry comes from ../../models/cad/jordan.FCStd through scripts/export_meshes.py (models/*.stl + layout JSON):
launcher placement and tilt, plate, wedge, battery, electronics, ToFs, skids, side plates and leg pivots.

Units: mm, g, N, s, deg (converted to SI inside build_model.py).
Robot frame: x forward (jump direction), y left, z up, origin on the floor under the plate centre.
Launcher frame: LauncherAssembly coordinates (z along the rods, x along the rod pair).

Lines marked  # MEASURE  are estimates: weigh / measure the real part and update.
"""

# ---------------------------------------------------------------- launcher (LauncherAssembly)
STROKE = 81.0               # carriage travel, loaded (q=0) -> fired; slider -28..53 in jordan.FCStd
CARRIAGE_Z_LOADED = 102.0   # carriage centre, launcher z, when latched (export_meshes.py prints it)
CARRIAGE_PIN_Z = 102.0      # band pins go through the carriage centre
BASE_PIN_Z = {1: -20.0, 2: -32.0, 3: -44.0}   # the 3 band pin heights in the base bracket
FOOT_SOLE_GAP = None        # foot sole above the floor; None = as drawn, a number slides the launcher along its axis

# ---------------------------------------------------------------- bands (latex tubing 6x9 mm)
BAND_STRANDS = 4            # 2 loops x 2 strands
BAND_L0 = 75.0              # rest length of one strand, pin to pin (~210 mm of tubing per loop)  # MEASURE
BAND_G = 0.45               # shear modulus, MPa (neo-Hookean)                           # MEASURE
BAND_AREA = 35.3            # mm^2, 9 mm OD / 6 mm ID
BAND_RETURN = 0.85          # fraction of the loading force given back on release (hysteresis)
BAND_MASS = 19.0            # g, all 4 strands; ~1/3 of it moves with the carriage
PIN = 3                     # which base pin height is used (1 = least energy, 3 = most)

# ---------------------------------------------------------------- masses (g)
# printed parts: solid CAD mass (volume x 1.24 g/cm^3) x INFILL. 0.6 ~ 20 % gyroid + 3-4 walls: the walls and
# skins are solid, and on these parts they are half the volume or more (thin parts print almost solid)
INFILL = 0.6                                                                            # MEASURE
CAD_SOLID = dict(base=103, bridge=43, mast=18, spool=2, carriage=35)   # launcher parts, solid PLA
MASS = dict(
    rod=58.4,               # each: steel 8 x 148 mm
    motor=95.0,             # JGA25-370 + encoder                                       # MEASURE
    pulley=5.0,             # 625ZZ
    latch=19.0,             # SG90 + printed hook/bracket, under the bridge
    latch_roller=4.0,       # 623ZZ + M3x40, nyloc, washers on the carriage (moves with it)
    launcher_screws=15.0,
    lm8suu=10.0,            # each
    strut=3.1,              # each: carbon 4 mm x 167
    foot=15.0,              # jumpFoot 16.3 cm^3 at 20 % infill, 4-5 walls (13 g) + rubber sole
    chassis_plate=54.0,     # CAD `base` 72 cm^3 x 1.24 x INFILL (plate + battery holder + ToF lips)
    wedge=89.0,             # CAD `wedge` 120 cm^3 x 1.24 x INFILL                      # MEASURE
    leg_set=15.0,           # each side: side plate + crank + coupler + rocker + pins
    skid=13.0,              # each: CAD 17 cm^3 x 1.24 x INFILL
    electronics=50.0,       # ESP32 10, buck 12, IMU 3, 2 ToF 4 (placed as in the CAD) + drivers, switch, wiring
    battery=150.0,          # 6 V 2400 mAh NiMH pack                                    # MEASURE
    chassis_screws=25.0,
)
EXTRA_MASS = 0.0            # add-on for "what if it ends up heavier" sweeps (at the plate centre)
COM_OFFSET = 0.0            # mm: move the battery so the CoM shifts this much along x, perpendicular
                            # to the thrust line (+ = forward), on top of where the CAD puts it

# ---------------------------------------------------------------- legs
# four-bar leg kinematics (leg frame: x backward, y up, origin at the crank axle). The pivot positions
# come from the CAD; build_model.py warns if the CAD and these numbers disagree.
LEG = dict(r=10.0, o4x=19.0, o4y=15.0, c=19.0, b=20.0, s=22.5, q=-44.0)
LEG_FOOT_R = 4.0            # rounded foot tip on the coupler
LEG_DROP = 0.0              # mm: move the whole leg mechanism this much lower than drawn / than HEXA["z"]

# which legs: "hexapod" = three legs per side + N20 on the crank, as in jordan.FCStd (chosen 13 Nov,
#                         exported by export_meshes.py)
#             "fourbar" = the earlier one crank-rocker leg per side + skids (kept for comparison)
LEGS = "hexapod"
# where the hexapod plates go (robot frame, mm): crank axle at x, z; plate inner face at |y| = y_in.
# None = as drawn in jordan.FCStd (models/hexapod_layout.json "mount"); a dict overrides it for what-ifs.
HEXA = None
HEXA_FILL = 0.8             # printed fraction of the CAD volume: 4 mm parts print almost solid  # MEASURE
HEXA_PINS = 4.0             # g per side: pins, screws (only for CAD builds without modelled hardware) # MEASURE

# leg motor, one per side, directly on the crank. Linear torque-speed line from these two numbers.
LEG_MOTOR = "n20"
MOTORS = dict(
    n20=dict(rpm=100.0, stall=0.30, g=10.0),       # N20 ~1:298 at 6 V, ~3 kg.cm                  # MEASURE
    tt=dict(rpm=200.0, stall=0.078, g=30.6),       # TT 1:48 at 6 V: 200 rpm, 0.8 kg.cm stall (SunFounder sheet)
)
LEG_RPM = None              # override the motor's no-load speed (None = MOTORS value)
TT_BOX = (70.0, 18.0, 22.5)  # TT gearbox, mm: length (along x, body behind the shaft), along the shaft, height
TT_SHAFT_FROM_END = 11.0     # output shaft centre from the gearbox front end, mm

# ---------------------------------------------------------------- friction (MuJoCo uses the max of the pair)
MU = dict(floor=0.1, rubber=0.8, pla=0.3, skid=0.25)                                    # MEASURE

# ---------------------------------------------------------------- stairs (Lab III, tramo 1)
STEP = dict(riser=181.0, tread=298.0, width=1950.0)
STEP_GAP = 180.0            # chassis front -> riser at the moment of firing

BOX_MM = 250.0              # start box, each side
