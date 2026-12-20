"""
Builds the MuJoCo model of Saltarín from the CAD export (models/) and config/params.py.

    from build_model import build
    model, info = build(STEP_GAP=150, PIN=2)      # any params.py name can be overridden

    python scripts/build_model.py        # mass / CoM / size report, writes saltarin.xml (open it in the MuJoCo viewer)

Bodies:
    chassis   free joint: plate, wedge, skids, side plates, battery, electronics, N20s, ToFs,
              and the launcher frame (welded where the CAD puts it)
    mover     slide joint "stroke" along the launcher axis: carriage + LM8SUUs + struts + foot
    legs      LEGS="fourbar": crank / coupler / rocker per side, closed with a connect equality
              LEGS="hexapod": crank, middle leg + rocker, front and rear legs + links per side (3 loops)
              either way the crank is on a velocity motor (LEG_MOTOR: N20 or TT)
The bands are not geometry: band_force(q) is applied to the stroke joint every step (see sim_common.py).
The latch is real: the carriage roller rests on a hinged hook (spring + stop); a position servo swings the SG90 horn
into the hook's pin to fire. See LATCH and _latch().
"""
import json
import math
import struct
from pathlib import Path
import sys

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
SIM_ROOT = HERE.parent
sys.path.insert(0, str(SIM_ROOT / "config"))

import hexapod as HX
import params as P

MESH_DIR = SIM_ROOT / "models"

LAUNCHER_MESHES = ("base", "bridge", "mast", "spool", "rod_l", "rod_r", "carriage", "jumpfoot", "struts",
                   "hook", "bracket", "servo", "motor", "pulley")                 # launcher coordinates
CHASSIS_MESHES = ("plate", "wedge", "battery", "esp32", "buck", "imu", "tof_l", "tof_r", "skid_f", "skid_r")
FOURBAR_MESHES = ("side_l", "side_r", "n20_l", "n20_r", "crank_l", "crank_r", "coupler_l", "coupler_r",
                  "rocker_l", "rocker_r")                                         # robot frame
HEXA_GROUPS = ("frame", "crank", "mid", "conn", "rear", "front", "link_rear", "link_front")   # side frame
HEXA_PARENT = dict(mid="crank", link_rear="crank", link_front="crank")         # the rest hang off the chassis
ELEC_SHARE = dict(esp32=10.0, buck=12.0, imu=3.0, tof_l=2.0, tof_r=2.0)   # g, out of MASS["electronics"]
LATCH_SHARE = dict(hook=4.0, bracket=6.0, servo=9.0)                       # g, out of MASS["latch"]

# Latch mechanism, launcher coordinates (mm), from jordanv2.FCStd. Hook sketch (Sketch053) points (sx, sy) sit at
# launcher (PIVOT.x - sx, PIVOT.z + sy). The hook opens when its jaw moves +x (tail -x); the SG90 horn pushes a pin on
# the tail. Closed, the roller's load holds it shut (catch face tilted 2 deg, ~0.1 N*m); ~3 deg open, it pulls it open.
LATCH = dict(
    pivot=(30.0, -15.5, 124.0),            # hook pivot (M3 into the bridge); hook plate y -18.5..-12.5
    jaw=((-4, -22.5), (6, -22.85), (16, -22.85), (16, -30), (-4, -25)),   # catch face + ramp, (x, z) from the pivot
    pin=(1.5, 15.5, 1.5, -18.5, -21.0),    # pusher pin on the tail: x, z from pivot, radius, y from -> to
    roller=(30.0, -14.5, 4.5, 5.0, 2.0),   # 623ZZ on the carriage: x, y, z from the carriage centre, radius, half width
    horn=(34.7, -19.75, 149.0),            # SG90 output shaft; horn arm plate y -20.45..-19.05
    horn_len=13.9, horn_r=2.1,             # single-arm horn, tip centre / half width (stock arm, untrimmed)
    horn_rest_deg=3.5,                     # rest: arm hanging down, tilted toward +x, touching the pin (make_hook_pin.py)
    fire_deg=35.0,                         # servo swing to trip (hook opens ~20 deg; ~3 deg is enough)
    servo_speed=10.5,                      # rad/s (SG90: 0.1 s / 60 deg)
    servo_torque=0.18,                     # N*m (SG90 stall, 4.8 V)
    hold_s=0.3,                            # servo returns to rest this long after firing (so the hook can re-catch)
    spring=(0.03, -0.3),                   # hook return spring: N*m/rad, rest angle (rad, past the stop -> preload)
    open_max=0.6,                          # rad, hook free-swing limit
    overtravel=4.0,                        # mm the winch can pull the carriage above latched (re-catch)
)


# ---------------------------------------------------------------- helpers
def cfg(**over):
    c = {k: getattr(P, k) for k in dir(P) if k.isupper()}
    for k, v in over.items():
        if k not in c:
            raise KeyError(f"unknown parameter {k}")
        c[k] = v
    if c["LEGS"] not in ("fourbar", "hexapod"):
        raise ValueError(f"LEGS must be 'fourbar' or 'hexapod', not {c['LEGS']!r}")
    return c


def leg_motor(c):
    """(no-load rpm, stall torque N*m, mass g) of the leg motor in use."""
    mo = c["MOTORS"][c["LEG_MOTOR"]]
    return (c["LEG_RPM"] or mo["rpm"]), mo["stall"], mo["g"]


def mm(*v):
    return " ".join(f"{x / 1000:.6g}" for x in v)


def quat_str(q):
    return " ".join(f"{x:.8g}" for x in q)


def mat2quat(R):
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.asarray(R, float).reshape(9))
    return q


def read_stl(path):
    data = Path(path).read_bytes()
    n = struct.unpack("<I", data[80:84])[0]
    arr = np.frombuffer(data, dtype=np.dtype([("n", "<3f4"), ("v", "<3f4", (3,)), ("a", "<u2")]), count=n, offset=84)
    return arr["v"].reshape(-1, 3).astype(float) * 1000.0   # back to mm


_LAYOUT = {}


def cad_layout():
    """models/cad_layout.json: launcher placement, plate size, leg pivots, ToFs, part volumes (robot frame, mm)."""
    if "d" not in _LAYOUT:
        f = MESH_DIR / "cad_layout.json"
        if not f.exists():
            raise FileNotFoundError(f"{f} missing: run  FreeCADCmd scripts/export_meshes.py  first")
        _LAYOUT["d"] = json.loads(f.read_text())
    return _LAYOUT["d"]


# ---------------------------------------------------------------- band model
def band_force(q_mm, c):
    """Total band force (N) pulling the carriage down, at stroke q (0 = loaded)."""
    d = c["CARRIAGE_PIN_Z"] - c["BASE_PIN_Z"][c["PIN"]] - q_mm
    lam = d / c["BAND_L0"]
    if lam <= 1.0:
        return 0.0
    return c["BAND_STRANDS"] * c["BAND_G"] * c["BAND_AREA"] * (lam - 1.0 / lam**2)


def band_energy(c, q0=0.0, q1=None):
    q1 = c["STROKE"] if q1 is None else q1
    qs = np.linspace(q0, q1, 400)
    f = np.array([band_force(q, c) for q in qs])
    return np.trapezoid(f, qs) / 1000.0   # J


# ---------------------------------------------------------------- leg kinematics (same as leg_viewer.html)
def leg_solve(t, L):
    """Crank angle t -> A (crank pin), B (coupler-rocker pin), F (foot centre), u (coupler direction), leg frame."""
    A = np.array([L["r"] * math.cos(t), L["r"] * math.sin(t)])
    dx, dy = L["o4x"] - A[0], L["o4y"] - A[1]
    d = math.hypot(dx, dy)
    x = (L["c"] ** 2 - L["b"] ** 2 + d * d) / (2 * d)
    h = math.sqrt(max(L["c"] ** 2 - x * x, 0.0))
    e = np.array([dx / d, dy / d])
    n = np.array([-e[1], e[0]])
    B = A + x * e - h * n
    u = (B - A) / L["c"]
    v = np.array([-u[1], u[0]])
    F = A + L["s"] * u + L["q"] * v
    return A, B, F, u


def leg_stats(L):
    ts = np.linspace(0, 2 * math.pi, 1440, endpoint=False)
    F = np.array([leg_solve(t, L)[2] for t in ts])
    return dict(ymin=F[:, 1].min(), ymax=F[:, 1].max(), xmin=F[:, 0].min(), xmax=F[:, 0].max(),
                t_up=float(ts[np.argmax(F[:, 1])]), t_down=float(ts[np.argmin(F[:, 1])]))


def leg_qpos(t, L):
    """Joint angles (crank, coupler-rel-crank, rocker) for crank angle t. The joints' `ref` is this at the
    CAD pose, so qpos is always the absolute crank angle."""
    A0, B0, _, u0 = leg_solve(0.0, L)
    A, B, _, u = leg_solve(t, L)
    phc0, phc = math.atan2(u0[1], u0[0]), math.atan2(u[1], u[0])
    o4 = np.array([L["o4x"], L["o4y"]])
    phr0 = math.atan2(*(B0 - o4)[::-1])
    phr = math.atan2(*(B - o4)[::-1])
    wrap = lambda a: (a + math.pi) % (2 * math.pi) - math.pi
    return t, wrap((phc - phc0) - t), wrap(phr - phr0)


def leg_layout(c):
    """Per side: CAD crank angle t0 and pivots O2 / A / O4 / B, foot centre F, robot frame (mm)."""
    L = c["LEG"]
    out = {}
    for sd, p in cad_layout()["legs"].items():
        p = {k: np.array(v, float) - [0.0, 0.0, c["LEG_DROP"]] for k, v in p.items()}
        O2 = p["O2"]
        t0 = math.atan2(p["A"][2] - O2[2], -(p["A"][0] - O2[0]))
        _, B, F, _ = leg_solve(t0, L)
        to_r = lambda q, y: np.array([O2[0] - q[0], y, O2[2] + q[1]])
        o4 = np.array([-(p["O4"][0] - O2[0]), p["O4"][2] - O2[2]])
        b_err = np.linalg.norm(to_r(B, p["B"][1]) - p["B"])
        if np.hypot(*(o4 - [L["o4x"], L["o4y"]])) > 0.5 or b_err > 0.5:
            print(f"warning: CAD leg {sd} does not match LEG in config/params.py (O4 {o4.round(2)}, B off {b_err:.2f} mm)")
        cv = read_stl(MESH_DIR / f"coupler_{sd}.stl")
        fy = cv[cv[:, 2] < cv[:, 2].min() + 1.0][:, 1].mean()    # foot plane = coupler tip
        out[sd] = dict(t0=t0, O2=O2, A=p["A"], O4=p["O4"], B=to_r(B, p["B"][1]), F=to_r(F, fy))
    return out


# ---------------------------------------------------------------- placement
def placement(c):
    """Launcher rotation R (columns = launcher axes in the robot frame), origin OL, thrust axis u and
    foot sole centre (robot frame, mm), with the carriage latched."""
    T = np.array(cad_layout()["launcher_to_robot"])
    R, OL = T[:, :3], T[:, 3].copy()
    u = R[:, 2]
    foot = read_stl(MESH_DIR / "jumpfoot.stl") + [0.0, 0.0, c["CARRIAGE_Z_LOADED"]]
    fz = foot @ R.T + OL
    low = fz[fz[:, 2] < fz[:, 2].min() + 0.3]
    sole = np.array([low[:, 0].mean(), low[:, 1].mean(), fz[:, 2].min()])
    if c["FOOT_SOLE_GAP"] is not None:                   # slide the launcher along its axis
        sh = u * (c["FOOT_SOLE_GAP"] - sole[2]) / u[2]
        OL, sole = OL + sh, sole + sh
    return R, u, OL, sole


# ---------------------------------------------------------------- model
def build(with_step=True, **over):
    """Resolve the config, compile. Returns (model, info).
    Everything sits where the CAD has it; only COM_OFFSET (battery shift) and FOOT_SOLE_GAP act on top."""
    c = cfg(**over)
    lay = cad_layout()
    R, u, OL, sole = placement(c)
    c["TILT_DEG"] = math.degrees(math.atan2(u[0], u[2]))
    c["FOOT_X"] = float(sole[0])
    pl = lay["plate"]
    c["CHASSIS"] = dict(len=pl["len"], wid=pl["wid"], z=pl["z_bottom"])
    t = lay["tof"]["tof_l"]
    c["TOF"] = dict(x=t["x"], y=t["y"], z=t["z"], pitch_up=0.0)
    model, info = _compile(c, (0.0, 0.0), with_step)
    if c["COM_OFFSET"]:
        M = model.body_subtreemass[model.body("chassis").id] * 1000
        dx = c["COM_OFFSET"] / math.cos(math.radians(c["TILT_DEG"])) * M / c["MASS"]["battery"]
        model, info = _compile(c, (dx, 0.0), with_step)
    return model, info


def _chassis(w, c, bat):
    """Chassis parts as drawn in BaseAssembly (meshes in the robot frame)."""
    m, lay = c["MASS"], cad_layout()
    w(f'<geom name="plate" type="mesh" mesh="plate" material="pla" mass="{m["chassis_plate"] / 1000}"/>')
    w(f'<geom name="wedge" type="mesh" mesh="wedge" rgba=".55 .55 .6 1" mass="{m["wedge"] / 1000}"/>')
    for n in ("skid_f", "skid_r"):
        w(f'<geom name="{n}" type="mesh" mesh="{n}" material="pla2" friction="{c["MU"]["skid"]} 0.005 0.0001" '
          f'mass="{m["skid"] / 1000}"/>')
    w(f'<geom name="battery" type="mesh" mesh="battery" material="batt" pos="{mm(bat[0], bat[1], 0)}" '
      f'mass="{m["battery"] / 1000}"/>')
    for n, g in ELEC_SHARE.items():
        w(f'<geom name="{n}" class="vis" type="mesh" mesh="{n}" material="pcb" mass="{g / 1000}"/>')
    misc = m["electronics"] - sum(ELEC_SHARE.values()) + m["chassis_screws"] + c["EXTRA_MASS"]
    pt = c["CHASSIS"]["z"] + 4.0
    w(f'<geom name="electronics" class="vis" type="sphere" pos="{mm(0, 0, pt + 5)}" size="0.004" rgba="0 0 0 0" '
      f'mass="{max(misc, 1e-3) / 1000:.6g}"/>')     # drivers, switch, wiring, screws, EXTRA_MASS: plate centre
    if c["LEGS"] == "fourbar":
        for n in ("side_l", "side_r"):
            w(f'<geom name="legplate_{n[-1]}" type="mesh" mesh="{n}" material="pla" mass="{m["leg_set"] * 0.3 / 1000}"/>')
    _leg_motors(w, c)
    for n, sname in (("tof_l", "tof"), ("tof_r", "tof_r")):     # rangefinders look along +x
        t = lay["tof"][n]
        w(f'<site name="{sname}" pos="{mm(t["x"], t["y"], t["z"])}" euler="0 {math.pi / 2} 0" size="0.003"/>')


def hexa_mount(c):
    """Where the hexapod plates sit: HEXA in config/params.py, or (None) as drawn in jordan.FCStd."""
    return c["HEXA"] or HX.geom()["lay"]["mount"]


def leg_axles(c):
    """Crank axle (robot frame, mm) and the |y| of the plate face the motor bolts to, per side."""
    if c["LEGS"] == "fourbar":
        return {sd: (np.array(g["O2"]), 70.0) for sd, g in leg_layout(c).items()}
    h = hexa_mount(c)
    return {sd: (np.array([h["x"], (1 if sd == "l" else -1) * h["y_in"], h["z"] - c["LEG_DROP"]]), h["y_in"])
            for sd in "lr"}


def _leg_motors(w, c):
    """N20: the CAD mesh, moved to the crank axle in use. TT: a box (TT_BOX) inside the plate, body behind
    the shaft. Visual only, but they carry the motor mass."""
    _, _, g = leg_motor(c)
    lay = cad_layout()
    for sd, (ax, y_in) in leg_axles(c).items():
        if c["LEG_MOTOR"] == "n20":
            # move the exported N20 so its gearbox face sits on this design's plate face, shaft on the axle
            face = np.array(lay["n20_face"][sd]) if "n20_face" in lay else np.array(lay["legs"][sd]["O2"])
            sh = np.array([ax[0], (1 if sd == "l" else -1) * y_in, ax[2]]) - face
            if "n20_face" not in lay:
                sh[1] = 0.0
            w(f'<geom name="legmotor_{sd}" class="vis" type="mesh" mesh="n20_{sd}" pos="{mm(*sh)}" material="steel" '
              f'mass="{g / 1000}"/>')
        else:
            L, t, hgt = c["TT_BOX"]
            sy = 1 if sd == "l" else -1
            cen = [ax[0] - (L / 2 - c["TT_SHAFT_FROM_END"]), sy * (y_in - t / 2), ax[2]]
            w(f'<geom name="legmotor_{sd}" class="vis" type="box" pos="{mm(*cen)}" size="{mm(L / 2, t / 2, hgt / 2)}" '
              f'rgba=".95 .8 .2 1" mass="{g / 1000}"/>')


def _launcher(w, c, R, OL):
    m, inf, cad = c["MASS"], c["INFILL"], c["CAD_SOLID"]
    w(f'<body name="launcher" pos="{mm(*OL)}" quat="{quat_str(mat2quat(R))}">')
    w(f'<geom name="base" type="mesh" mesh="base" material="pla" mass="{cad["base"] * inf / 1000}"/>')
    w(f'<geom name="bridge" type="mesh" mesh="bridge" material="pla" mass="{cad["bridge"] * inf / 1000}"/>')
    w(f'<geom name="mast" type="mesh" mesh="mast" material="pla2" mass="{cad["mast"] * inf / 1000}"/>')
    w(f'<geom name="spool" class="vis" type="mesh" mesh="spool" material="pla2" mass="{cad["spool"] / 1000}"/>')
    w(f'<geom name="rod_l" type="mesh" mesh="rod_l" material="steel" mass="{m["rod"] / 1000}"/>')
    w(f'<geom name="rod_r" type="mesh" mesh="rod_r" material="steel" mass="{m["rod"] / 1000}"/>')
    w(f'<geom name="motor" type="mesh" mesh="motor" material="steel" mass="{m["motor"] / 1000}"/>')
    w(f'<geom name="pulley" class="vis" type="mesh" mesh="pulley" material="steel" mass="{m["pulley"] / 1000}"/>')
    rgba = {"hook": ".85 .55 .25 1", "bracket": ".34 .52 .72 1", "servo": ".2 .25 .7 1"}
    latch_g = {n: m["latch"] * g / sum(LATCH_SHARE.values()) / 1000 for n, g in LATCH_SHARE.items()}
    for n in ("bracket", "servo"):
        w(f'<geom name="{n}" class="vis" type="mesh" mesh="{n}" rgba="{rgba[n]}" mass="{latch_g[n]:.6g}"/>')
    _latch(w, latch_g["hook"], rgba["hook"])
    w(f'<geom name="lscrews" class="vis" type="sphere" pos="{mm(0, 0, 50)}" size="0.002" rgba="0 0 0 0" mass="{m["launcher_screws"] / 1000}"/>')
    for sx in (-14, 14):
        w(f'<site name="bpin{"lr"[sx > 0]}" pos="{mm(sx, 0, c["BASE_PIN_Z"][c["PIN"]])}" size="0.002"/>')

    # moving part: carriage + LM8SUUs + struts + foot (meshes relative to the latched carriage centre)
    zc = c["CARRIAGE_Z_LOADED"]
    w(f'<body name="mover" pos="{mm(0, 0, zc)}">')
    w(f'<joint name="stroke" type="slide" axis="0 0 -1" range="{-LATCH["overtravel"] / 1000} {c["STROKE"] / 1000}" '
      f'limited="true" solreflimit="0.002 1" damping="0.5" frictionloss="1.0" armature="0.001"/>')
    w(f'<geom name="carriage" type="mesh" mesh="carriage" material="pla2" mass="{cad["carriage"] * 0.7 / 1000}"/>')
    rx, ry, rz, rr, rh = LATCH["roller"]       # 623ZZ + M3x40 on the carriage's back face: what the hook holds
    w(f'<geom name="roller" type="cylinder" fromto="{mm(rx, ry - rh, rz, rx, ry + rh, rz)}" size="{rr / 1000}" '
      f'contype="0" conaffinity="0" material="steel" mass="{m["latch_roller"] / 1000}"/>')
    for sx in (-42, 42):
        w(f'<geom class="vis" type="cylinder" fromto="{mm(sx, 0, -8.5, sx, 0, 8.5)}" size="0.0077" material="steel" mass="{m["lm8suu"] / 1000}"/>')
    w(f'<geom class="vis" type="mesh" mesh="struts" rgba=".1 .1 .1 1" mass="{2 * m["strut"] / 1000}"/>')
    w(f'<geom name="foot" type="mesh" mesh="jumpfoot" material="rubber" '
      f'friction="{c["MU"]["rubber"]} 0.005 0.0001" mass="{m["foot"] / 1000}"/>')
    w(f'<geom class="vis" type="sphere" pos="0 0 0" size="0.001" mass="{c["BAND_MASS"] / 3 / 1000}"/>')
    for sx in (-14, 14):
        w(f'<site name="cpin{"lr"[sx > 0]}" pos="{mm(sx, 0, c["CARRIAGE_PIN_Z"] - zc)}" size="0.002"/>')
    w('</body>')   # mover
    w('</body>')   # launcher


def _latch(w, hook_mass, rgba):
    """Hook on a hinge (spring-closed against its stop) and the SG90 horn on a position servo, both inside the
    launcher body. They touch only each other and the carriage roller (explicit contact pairs in _compile)."""
    L = LATCH
    px, py, pz = L["pivot"]
    k, ref = L["spring"]
    w(f'<body name="hook" pos="{mm(px, py, pz)}">')
    w(f'<joint name="hook" type="hinge" axis="0 -1 0" range="0 {L["open_max"]}" limited="true" stiffness="{k}" '
      f'springref="{ref}" damping="0.0005" armature="2e-6" solreflimit="0.002 1"/>')
    w(f'<geom name="hook" class="vis" type="mesh" mesh="hook" pos="{mm(-px, -py, -pz)}" rgba="{rgba}" mass="{hook_mass:.6g}"/>')
    w(f'<geom name="jaw" type="mesh" mesh="jaw" contype="0" conaffinity="0" rgba="{rgba}" mass="1e-6"/>')
    x, z, r, y0, y1 = L["pin"]
    w(f'<geom name="pin" type="cylinder" fromto="{mm(x, y0 - py, z, x, y1 - py, z)}" size="{r / 1000}" '
      f'contype="0" conaffinity="0" rgba="{rgba}" mass="1e-6"/>')
    w('</body>')
    hx, hy, hz = L["horn"]
    a = math.radians(L["horn_rest_deg"])
    w(f'<body name="horn" pos="{mm(hx, hy, hz)}">')
    w(f'<joint name="horn" type="hinge" axis="0 1 0" range="-0.3 1.2" limited="true" damping="0.002" armature="1e-5"/>')
    w(f'<geom name="horn" type="capsule" fromto="{mm(0, 0, 0, L["horn_len"] * math.sin(a), 0, -L["horn_len"] * math.cos(a))}" '
      f'size="{L["horn_r"] / 1000}" contype="0" conaffinity="0" rgba=".95 .95 .95 1" mass="0.0005"/>')
    w(f'<geom class="vis" type="cylinder" fromto="{mm(0, -0.7, 0, 0, 0.7, 0)}" size="0.0035" rgba=".95 .95 .95 1" mass="1e-6"/>')
    w('</body>')


def jaw_mesh_vertices():
    """Convex jaw (catch face + ramp + spine foot) in the hook body frame, metres, for <mesh vertex=...>."""
    hw = 3.0     # half the 6 mm plate
    pts = [(x, y, z) for x, z in LATCH["jaw"] for y in (-hw, hw)]
    return " ".join(f"{v / 1000:.6g}" for p in pts for v in p)


def _legs(w, c, legs):
    if c["LEGS"] == "hexapod":
        return _legs_hexapod(w, c)
    _legs_fourbar(w, c, legs)


def hexa_mass(c):
    """g per group per side: printed CAD volume x 1.24 x HEXA_FILL + the modelled screws / nuts (steel). Older CAD
    builds without hardware: HEXA_PINS on the frame instead."""
    lay = HX.geom()["lay"]["r"]
    vol, hw = lay["volume_cm3"], lay.get("hardware_g")
    extra = lambda k: hw.get(k, 0.0) if hw else (c["HEXA_PINS"] if k == "frame" else 0.0)
    return {k: v * 1.24 * c["HEXA_FILL"] + extra(k) for k, v in vol.items()}


def _legs_hexapod(w, c):
    """Built at the CAD pose (all qpos 0). Bodies sit at their pivot; meshes are in the side frame."""
    g = HX.geom()
    p = g["pts"]
    s0 = HX.solve(0.0)
    if not HEXA_FOOT_Y:
        HEXA_FOOT_Y.update(_hexa_foot_y())
    org = dict(crank=p["C"], mid=s0["P"], link_rear=s0["P"], link_front=s0["P"], conn=p["D"], rear=p["A"], front=p["B"])
    ms = hexa_mass(c)
    col = dict(crank=".85 .38 .17 1", mid=".91 .69 .29 1", conn=".35 .64 .43 1", rear=".91 .69 .29 1",
               front=".91 .69 .29 1", link_rear=".55 .35 .6 1", link_front=".55 .35 .6 1")
    feet = dict(mid="F_mid", rear="F_rear", front="F_front")
    for sd, (ax, y_in) in leg_axles(c).items():
        sy = 1 if sd == "l" else -1
        base = np.array([ax[0], sy * y_in, ax[2]])          # side frame origin in the robot frame
        x3 = lambda q, y=0.0: np.array([q[0], y, q[1]])
        w(f'<geom name="hx_frame_{sd}" type="mesh" mesh="hx_frame_{sd}" pos="{mm(*base)}" material="pla" '
          f'mass="{ms["frame"] / 1000:.6g}"/>')

        def body(name, parent_org):
            o = org[name]
            pos = base + x3(o) if parent_org is None else x3(o - parent_org)
            w(f'<body name="{name}_{sd}" pos="{mm(*pos)}">')
            w(f'<joint name="{name}_{sd}" type="hinge" axis="0 1 0" damping="{0.002 if name == "crank" else 0.0005}"'
              + (' frictionloss="0.01" armature="0.0005"' if name == "crank" else "") + '/>')
            w(f'<geom name="hx_{name}_{sd}" class="vis" type="mesh" mesh="hx_{name}_{sd}" pos="{mm(*-x3(o))}" '
              f'rgba="{col[name]}" mass="{ms[name] / 1000:.6g}"/>')
            if name in feet:
                yf = HEXA_FOOT_Y[sd][name]
                w(f'<geom name="legfoot_{name}_{sd}" type="sphere" pos="{mm(*x3(s0[feet[name]] - o, yf))}" '
                  f'size="{g["foot_r"] / 1000}" material="rubber" friction="{c["MU"]["rubber"]} 0.005 0.0001" mass="0.001"/>')

        body("crank", None)
        for ch in ("mid", "link_rear", "link_front"):
            body(ch, org["crank"])
            w('</body>')
        w('</body>')
        for nm in ("conn", "rear", "front"):
            body(nm, None)
            w('</body>')


def _hexa_foot_y():
    """y of each leg's mid-plane in the side frame (from its mesh)."""
    out = {}
    for sd in "lr":
        out[sd] = {}
        for nm in ("mid", "rear", "front"):
            f = MESH_DIR / f"hx_{nm}_{sd}.stl"
            out[sd][nm] = float(read_stl(f)[:, 1].mean()) if f.exists() else 0.0
    return out


HEXA_FOOT_Y = {}


def _legs_fourbar(w, c, legs):
    """Built at each side's CAD crank angle; the joint `ref` makes that pose qpos = leg_qpos(t0)."""
    m, L = c["MASS"], c["LEG"]
    for side in "lr":
        g = legs[side]
        O2, A, O4, B, F = g["O2"], g["A"], g["O4"], g["B"], g["F"]
        _, ref_c, ref_r = leg_qpos(g["t0"], L)
        w(f'<body name="crank_{side}" pos="{mm(*O2)}">')
        w(f'<joint name="crank_{side}" type="hinge" axis="0 1 0" ref="{g["t0"]:.8g}" damping="0.002" frictionloss="0.01" armature="0.0005"/>')
        w(f'<geom class="vis" type="mesh" mesh="crank_{side}" pos="{mm(*-O2)}" rgba=".85 .38 .17 1" mass="{m["leg_set"] * 0.2 / 1000}"/>')
        w(f'<body name="coupler_{side}" pos="{mm(*(A - O2))}">')
        w(f'<joint name="coupler_{side}" type="hinge" axis="0 1 0" ref="{ref_c:.8g}" damping="0.0005"/>')
        w(f'<geom class="vis" type="mesh" mesh="coupler_{side}" pos="{mm(*-A)}" rgba=".91 .69 .29 1" mass="{m["leg_set"] * 0.3 / 1000}"/>')
        w(f'<geom name="legfoot_{side}" type="sphere" pos="{mm(*(F - A))}" size="{c["LEG_FOOT_R"] / 1000}" '
          f'material="rubber" friction="{c["MU"]["rubber"]} 0.005 0.0001" mass="0.001"/>')
        w('</body></body>')
        w(f'<body name="rocker_{side}" pos="{mm(*O4)}">')
        w(f'<joint name="rocker_{side}" type="hinge" axis="0 1 0" ref="{ref_r:.8g}" damping="0.0005"/>')
        w(f'<geom class="vis" type="mesh" mesh="rocker_{side}" pos="{mm(*-O4)}" rgba=".35 .64 .43 1" mass="{m["leg_set"] * 0.2 / 1000}"/>')
        w('</body>')


def _compile(c, bat, with_step):
    R, u, OL, sole = placement(c)
    ch = c["CHASSIS"]
    hexa = c["LEGS"] == "hexapod"
    if hexa:
        hs = HX.stats()
        ls = dict(t_up=hs["park"], stride=hs["stride"], hexa=hs)
        legs = {}
    else:
        ls = leg_stats(c["LEG"])
        ls["stride"] = 32.0
        legs = leg_layout(c)

    X = []
    w = X.append
    w('<mujoco model="saltarin">')
    w('<compiler angle="radian" meshdir="%s" inertiafromgeom="true" boundmass="1e-5" boundinertia="1e-9"/>' % MESH_DIR)
    w('<option timestep="0.0002" integrator="implicitfast" cone="elliptic" impratio="5"/>')
    w('<size memory="64M"/>')
    w('<visual><global offwidth="1280" offheight="720" azimuth="200" elevation="-12"/><quality shadowsize="4096"/>'
      '<map znear="0.005"/><headlight ambient=".35 .35 .35" diffuse=".45 .45 .45" specular=".1 .1 .1"/></visual>')
    # robot geoms (contype 1) only touch the environment (contype 2): no self-collision
    w('<default>'
      '<geom contype="1" conaffinity="2" solref="0.003 1" solimp="0.95 0.99 0.001" friction="%g 0.005 0.0001"/>'
      '<default class="vis"><geom contype="0" conaffinity="0" group="1"/></default>'
      '<default class="env"><geom contype="2" conaffinity="1" friction="%g 0.005 0.0001" rgba=".78 .76 .72 1"/></default>'
      '</default>' % (c["MU"]["pla"], c["MU"]["floor"]))
    w('<asset>')
    w('<texture name="grid" type="2d" builtin="checker" rgb1=".86 .85 .82" rgb2=".80 .79 .76" width="300" height="300"/>')
    w('<material name="grid" texture="grid" texrepeat="8 8" reflectance="0.05"/>')
    w('<material name="pla" rgba=".34 .52 .72 1"/><material name="pla2" rgba=".85 .55 .25 1"/>')
    w('<material name="steel" rgba=".75 .77 .80 1" specular=".8"/><material name="rubber" rgba=".12 .12 .12 1"/>')
    w('<material name="pcb" rgba=".15 .45 .25 1"/><material name="batt" rgba=".85 .75 .2 1"/>')
    extra = tuple(f"hx_{g}_{sd}" for g in HEXA_GROUPS for sd in "lr") if hexa else FOURBAR_MESHES
    if hexa and c["LEG_MOTOR"] == "n20":
        extra += ("n20_l", "n20_r")
    if not hexa and c["LEG_MOTOR"] != "n20":
        extra = tuple(n for n in extra if not n.startswith("n20"))
    for nm in LAUNCHER_MESHES + CHASSIS_MESHES + extra:
        w(f'<mesh name="{nm}" file="{nm}.stl"/>')
    w(f'<mesh name="jaw" vertex="{jaw_mesh_vertices()}"/>')
    w('</asset>')

    w('<worldbody>')
    w('<light pos="0.3 -0.6 1.2" dir="-0.2 0.5 -1" diffuse=".8 .8 .8" castshadow="true"/>')
    w('<light pos="-0.5 0.5 1" dir="0.4 -0.4 -1" diffuse=".35 .35 .35" castshadow="false"/>')
    w('<geom name="floor" class="env" type="plane" size="3 3 0.01" material="grid"/>')
    x_riser = ch["len"] / 2 + c["STEP_GAP"]
    if with_step:
        st = c["STEP"]
        hy = st["width"] / 2
        w(f'<geom name="step1" class="env" type="box" pos="{mm(x_riser + st["tread"] / 2, 0, st["riser"] / 2)}" '
          f'size="{mm(st["tread"] / 2, hy, st["riser"] / 2)}"/>')
        w(f'<geom name="step2" class="env" type="box" pos="{mm(x_riser + 1.5 * st["tread"], 0, st["riser"])}" '
          f'size="{mm(st["tread"] / 2, hy, st["riser"])}"/>')

    w('<body name="chassis" pos="0 0 0.0015">')
    w('<freejoint name="root"/>')
    w('<site name="origin" pos="0 0 0" size="0.003"/>')
    _chassis(w, c, bat)
    _launcher(w, c, R, OL)
    _legs(w, c, legs)
    w('</body>')   # chassis
    w('</worldbody>')

    w('<tendon>')   # visual only: the band force is applied in sim_common.Sim.apply_bands
    for sd in "lr":
        w(f'<spatial name="band_{sd}" width="0.0045" rgba=".80 .45 .30 1"><site site="bpin{sd}"/><site site="cpin{sd}"/></spatial>')
    w('</tendon>')

    w('<equality>')
    if hexa:
        s0 = HX.solve(0.0)
        for side in "lr":      # anchor in body1's frame (its origin is the crank pin P)
            for b1, b2, pt in (("mid", "conn", "Q"), ("link_rear", "rear", "T_rear"), ("link_front", "front", "T_front")):
                a = s0[pt] - s0["P"]
                w(f'<connect name="loop_{b1}_{side}" body1="{b1}_{side}" body2="{b2}_{side}" anchor="{mm(a[0], 0, a[1])}" solref="0.002 1"/>')
    else:
        for side in "lr":
            anchor = legs[side]["B"] - legs[side]["A"]
            w(f'<connect name="loop_{side}" body1="coupler_{side}" body2="rocker_{side}" anchor="{mm(*anchor)}" solref="0.002 1"/>')
    w('</equality>')

    # the latch: roller on the hook's jaw (low friction, it is a bearing), horn on the hook's pin
    w('<contact>'
      '<pair geom1="roller" geom2="jaw" condim="3" friction="0.05 0.05 0.005 0.0001 0.0001" solref="0.001 1" solimp="0.95 0.99 0.0005"/>'
      '<pair geom1="horn" geom2="pin" condim="3" friction="0.3 0.3 0.005 0.0001 0.0001" solref="0.001 1" solimp="0.95 0.99 0.0005"/>'
      '</contact>')

    rpm, stall, _ = leg_motor(c)
    w0 = rpm * 2 * math.pi / 60
    w('<actuator>')
    for side in "lr":
        w(f'<velocity name="m_{side}" joint="crank_{side}" kv="{stall / w0:.6g}" ctrlrange="{-w0:.4f} {w0:.4f}" '
          f'forcerange="{-stall} {stall}" forcelimited="true"/>')
    tq = LATCH["servo_torque"]
    w(f'<position name="servo" joint="horn" kp="{tq / math.radians(5):.4g}" ctrlrange="-0.3 1.2" '
      f'forcerange="{-tq} {tq}" forcelimited="true"/>')       # full torque past 5 deg of error; speed: Sim ramps ctrl
    w('</actuator>')

    w('<sensor><rangefinder name="tof" site="tof"/><rangefinder name="tof_r" site="tof_r"/></sensor>')
    w('</mujoco>')
    xml = "\n".join(X)
    model = mujoco.MjModel.from_xml_string(xml)
    info = dict(c=c, xml=xml, R=R, OL=OL, sole=sole, x_riser=x_riser, leg_stats=ls, bat=bat, u=u, legs=legs)
    return model, info


def set_initial(model, d, info, t_left=None, t_right=None):
    """Reset, put each crank at the given angle (default: feet up) and settle the linkage."""
    L = info["c"]["LEG"]
    ls = info["leg_stats"]
    t_left = ls["t_up"] if t_left is None else t_left
    t_right = ls["t_up"] if t_right is None else t_right
    mujoco.mj_resetData(model, d)
    if info["c"]["LEGS"] == "hexapod":
        for side, t in (("l", t_left), ("r", t_right)):
            for nm, q in HX.body_angles(t).items():
                d.qpos[model.joint(f"{nm}_{side}").qposadr[0]] = q
        mujoco.mj_forward(model, d)
        return
    for side, t in (("l", t_left), ("r", t_right)):
        a, b, r = leg_qpos(t, L)
        d.qpos[model.joint(f"crank_{side}").qposadr[0]] = a
        d.qpos[model.joint(f"coupler_{side}").qposadr[0]] = b
        d.qpos[model.joint(f"rocker_{side}").qposadr[0]] = r
    mujoco.mj_forward(model, d)


# ---------------------------------------------------------------- reports
def mass_report(model, info):
    d = mujoco.MjData(model)
    set_initial(model, d, info)
    root = model.body("chassis").id
    com = (d.subtree_com[root] - d.qpos[:3]) * 1000
    c = info["c"]
    tilt = math.radians(c["TILT_DEG"])
    sole = info["sole"]
    x_line = sole[0] + (com[2] - sole[2]) * math.tan(tilt)      # thrust line: through the sole centre along u
    if c["LEGS"] == "hexapod":
        hs = info["leg_stats"]["hexa"]
        z0 = hexa_mount(c)["z"] - c["LEG_DROP"]
        below = lambda zc: round(float(-(z0 + zc - HX.geom()["foot_r"])), 1)
        feet = dict(middle=below(hs["mid_z_min"]), front_rear=below(hs["outer_z_min"]),
                    parked_lowest=below(hs["park_low"]))
    else:
        lowest = min(leg_solve(t, c["LEG"])[2][1] for t in np.linspace(0, 2 * math.pi, 720))
        feet = {sd: round(float(-(g["O2"][2] + lowest - c["LEG_FOOT_R"])), 1) for sd, g in info["legs"].items()}
    return dict(total_g=round(float(model.body_subtreemass[root] * 1000), 1),
                moving_g=round(float(model.body_subtreemass[model.body("mover").id] * 1000), 1),
                com_mm=np.round(com, 1).tolist(),
                com_off_thrust_mm=round(float((com[0] - x_line) * math.cos(tilt)), 1),
                battery_shift_mm=[round(float(v), 1) for v in info["bat"]],
                foot_x_mm=round(c["FOOT_X"], 1), tilt_deg=round(c["TILT_DEG"], 2), foot_sole_mm=round(float(sole[2]), 1),
                legs=f'{c["LEGS"]} + {c["LEG_MOTOR"]}', leg_feet_below_skids_mm=feet,
                chassis_len_wid_mm=[c["CHASSIS"]["len"], c["CHASSIS"]["wid"]])


MASS_GROUPS = {
    "launcher frame": ("base", "bridge", "mast", "spool", "rod_l", "rod_r", "lscrews"),
    "winch motor + pulley": ("motor", "pulley"),
    "latch (SG90, hook, bracket)": ("hook", "bracket", "servo", "horn", "jaw", "pin"),
    "moving part (carriage, LM8SUU, struts, foot, 1/3 bands, roller)": ("carriage", "lm8suu", "struts", "foot", "bands", "roller"),
    "plate": ("plate",), "wedge": ("wedge",), "skids": ("skid_f", "skid_r"), "battery": ("battery",),
    "electronics + wiring + screws": ("esp32", "buck", "imu", "tof_l", "tof_r", "electronics"),
    "legs (side plates, links, motors)": ("legplate_l", "legplate_r", "legmotor_l", "legmotor_r", "crank_l", "crank_r",
                                          "coupler_l", "coupler_r", "rocker_l", "rocker_r", "legfoot_l", "legfoot_r")
    + tuple(f"hx_{g}_{sd}" for g in HEXA_GROUPS for sd in "lr")
    + tuple(f"legfoot_{n}_{sd}" for n in ("mid", "rear", "front") for sd in "lr"),
}


def mass_table(info):
    """Grams per group (MASS_GROUPS), read back from the generated XML."""
    import re
    per = {}
    for tag in re.findall(r"<geom [^>]*>", info["xml"]):
        mass = re.search(r'mass="([^"]+)"', tag)
        if not mass:
            continue
        name = (re.search(r' name="([^"]+)"', tag) or re.search(r'mesh="([^"]+)"', tag))
        name = name.group(1) if name else ("lm8suu" if 'type="cylinder"' in tag else "bands")
        per[name] = per.get(name, 0.0) + float(mass.group(1)) * 1000
    out = {g: round(sum(per.pop(n, 0.0) for n in names), 1) for g, names in MASS_GROUPS.items()}
    if per:
        out["other"] = round(sum(per.values()), 1)
    return out


def size_report(model, info, n_crank=36):
    """Robot outline, robot frame, mm: x forward, y left, z up from the skid bottoms (= floor at the start).
    'still' = the start pose: latched, legs parked feet-up. This is what has to fit in the box.
    'walking' = envelope over a full crank turn (z < 0: the feet go below the skids)."""
    d = mujoco.MjData(model)
    skip = {model.geom("electronics").id} | {g for g in range(model.ngeom) if model.geom_bodyid[g] == 0}

    def outline():
        pts = []
        root = d.xpos[model.body("chassis").id].copy()
        for g in range(model.ngeom):
            if g in skip:
                continue
            Rg, pg = d.geom_xmat[g].reshape(3, 3), d.geom_xpos[g]
            if model.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH:
                mid = model.geom_dataid[g]
                v = model.mesh_vert[model.mesh_vertadr[mid]:model.mesh_vertadr[mid] + model.mesh_vertnum[mid]]
            else:   # primitive: corners of its local bounding box
                cen, h = model.geom_aabb[g][:3], model.geom_aabb[g][3:]
                v = cen + h * np.array([[i, j, k] for i in (-1, 1) for j in (-1, 1) for k in (-1, 1)])
            pts.append(v @ Rg.T + pg - root)
        p = np.vstack(pts) * 1000
        return p.min(0), p.max(0)

    set_initial(model, d, info)
    still = outline()
    lo, hi = still[0].copy(), still[1].copy()
    for t in np.linspace(0, 2 * math.pi, n_crank, endpoint=False):
        set_initial(model, d, info, t, t + math.pi)
        a, b = outline()
        lo, hi = np.minimum(lo, a), np.maximum(hi, b)
    fmt = lambda lo, hi: dict(x=[round(float(lo[0]), 1), round(float(hi[0]), 1)], y=[round(float(lo[1]), 1), round(float(hi[1]), 1)],
                              z=[round(float(lo[2]), 1), round(float(hi[2]), 1)], size=np.round(hi - lo, 1).tolist())
    box = info["c"]["BOX_MM"]
    size0 = still[1] - still[0]
    return dict(still=fmt(*still), walking=fmt(lo, hi), box_mm=box,
                margin_mm=np.round(box - size0, 1).tolist(),      # x, y, z room left in the box at the start
                fits=bool(np.all(size0 <= box)))


if __name__ == "__main__":
    model, info = build()
    print(mass_report(model, info))
    print("mass by group (g)", mass_table(info))
    print("size", size_report(model, info))
    (HERE / "saltarin.xml").write_text(info["xml"])
    print("wrote saltarin.xml")
