"""
Kinematics of the three-leg-per-side linkage (design/CAD/andar/movimiento_*.FCStd), side frame (x along the
plate = robot forward, z up, crank axle C at the origin). Points come from meshes/hexapod_layout.json.

    crank   C -> P (crank pin, on the motor)
    middle  leg pinned at P, held by the `conector` rocker D -> Q; foot F_mid on the far side of P
    rear    leg pivoted at A, top T_rear pulled by a link from P; foot F_rear opposite T_rear
    front   leg pivoted at B, top T_front pulled by a link from P; foot F_front opposite T_front

Crank coordinate th (the MuJoCo joint, axis +y robot): th = 0 at the CAD pose, positive = clockwise seen
from the right side (top of the crank moving forward), which walks the robot forward.
"""
import json
import math
from pathlib import Path

import numpy as np

LAYOUT = Path(__file__).resolve().parent / "meshes" / "hexapod_layout.json"
_G = {}


def _circ(p1, r1, p2, r2, s):
    d = p2 - p1
    L = np.linalg.norm(d)
    x = (r1 * r1 - r2 * r2 + L * L) / (2 * L)
    h = math.sqrt(max(r1 * r1 - x * x, 0.0))
    e = d / L
    return p1 + x * e + s * h * np.array([-e[1], e[0]])


def _ang(v):
    return math.atan2(v[1], v[0])


def _local(o, x, p):
    """p in the frame with origin o and x-axis towards x."""
    a = _ang(x - o)
    c, s = math.cos(a), math.sin(a)
    d = p - o
    return np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1]])


def _world(o, x, q):
    a = _ang(x - o)
    c, s = math.cos(a), math.sin(a)
    return o + np.array([c * q[0] - s * q[1], s * q[0] + c * q[1]])


def geom():
    if "g" in _G:
        return _G["g"]
    if not LAYOUT.exists():
        raise FileNotFoundError(f"{LAYOUT} missing: run  FreeCADCmd export_hexapod.py  first")
    lay = json.loads(LAYOUT.read_text())
    p = {k: np.array(v, float) for k, v in lay["r"]["points"].items()}
    P, Q, D, A, B, Tr, Tf = p["P"], p["Q"], p["D"], p["A"], p["B"], p["T_rear"], p["T_front"]
    n = lambda a, b: float(np.linalg.norm(a - b))
    g = dict(pts=p, lay=lay, r=n(P, p["C"]), phi0=_ang(P - p["C"]), foot_r=lay["r"]["foot_r"],
             PQ=n(P, Q), DQ=n(D, Q), PTr=n(P, Tr), ATr=n(A, Tr), PTf=n(P, Tf), BTf=n(B, Tf),
             f_mid=_local(P, Q, p["F_mid"]), f_rear=_local(A, Tr, p["F_rear"]), f_front=_local(B, Tf, p["F_front"]))
    # pick the assembly branch of each loop that matches the CAD pose
    for key, (c1, r1, c2, r2, ref) in dict(sQ=(P, g["PQ"], D, g["DQ"], Q), sR=(A, g["ATr"], P, g["PTr"], Tr),
                                           sF=(B, g["BTf"], P, g["PTf"], Tf)).items():
        g[key] = min((1, -1), key=lambda s: np.linalg.norm(_circ(c1, r1, c2, r2, s) - ref))
    _G["g"] = g
    return g


def solve(th):
    """Crank coordinate -> dict of 2D points (side frame, mm)."""
    g = geom()
    p = g["pts"]
    phi = g["phi0"] - th
    P = p["C"] + g["r"] * np.array([math.cos(phi), math.sin(phi)])
    Q = _circ(P, g["PQ"], p["D"], g["DQ"], g["sQ"])
    Tr = _circ(p["A"], g["ATr"], P, g["PTr"], g["sR"])
    Tf = _circ(p["B"], g["BTf"], P, g["PTf"], g["sF"])
    return dict(P=P, Q=Q, T_rear=Tr, T_front=Tf, F_mid=_world(P, Q, g["f_mid"]),
                F_rear=_world(p["A"], Tr, g["f_rear"]), F_front=_world(p["B"], Tf, g["f_front"]))


def body_angles(th):
    """Joint qpos for every body at crank th. Rotations are about +y (negative of the 2D angle change).
    Bodies on the crank (mid, link_rear, link_front) are relative to the crank."""
    g, p = geom(), geom()["pts"]
    s0, s = solve(0.0), solve(th)
    rot = lambda o0, x0, o, x: -((_ang(x - o) - _ang(x0 - o0) + math.pi) % (2 * math.pi) - math.pi)
    wrap = lambda a: (a + math.pi) % (2 * math.pi) - math.pi
    q = dict(crank=th)
    q["mid"] = wrap(rot(s0["P"], s0["Q"], s["P"], s["Q"]) - th)
    q["link_rear"] = wrap(rot(s0["P"], s0["T_rear"], s["P"], s["T_rear"]) - th)
    q["link_front"] = wrap(rot(s0["P"], s0["T_front"], s["P"], s["T_front"]) - th)
    q["conn"] = rot(p["D"], s0["Q"], p["D"], s["Q"])
    q["rear"] = rot(p["A"], s0["T_rear"], p["A"], s["T_rear"])
    q["front"] = rot(p["B"], s0["T_front"], p["B"], s["T_front"])
    return q


FEET = ("F_rear", "F_mid", "F_front")


def stats(n=720):
    """Foot paths over a crank turn. park = crank angle where the lowest of the three feet is highest
    (the robot sits on its skids there, if the mount is right)."""
    ths = np.linspace(0, 2 * math.pi, n, endpoint=False)
    F = np.array([[solve(t)[k] for k in FEET] for t in ths])         # n x 3 x 2
    low = F[:, :, 1].min(1)
    mid = F[:, 1, :]
    stance = mid[:, 1] < F[:, [0, 2], 1].min(1)                      # middle foot below both outer feet
    return dict(park=float(ths[np.argmax(low)]), park_low=float(low.max()), z_min=float(F[:, :, 1].min()),
                outer_z_min=float(F[:, [0, 2], 1].min()), mid_z_min=float(mid[:, 1].min()),
                mid_x=[float(mid[:, 0].min()), float(mid[:, 0].max())],
                stride=float(np.ptp(mid[stance, 0])) if stance.any() else 0.0,
                x_min=float(F[:, :, 0].min()), x_max=float(F[:, :, 0].max()))
