"""
Drive and fire Saltarín yourself in the MuJoCo viewer.

    python play.py                    # recommended setup, riser 300 mm in front
    python play.py --gap 180 --pin 2 --loop 70
    python play.py --flat             # no step

Keys (click the 3D window first):
    W / S      walk forward / backward          A / D   spin left / right
    X          stop the legs                    P       park the legs feet-up
    F          fire (trip the latch)            L       rewind the winch and re-latch
    R          reset to the start               Space   pause (viewer default)
The overlay on the left shows the state, ToF distance, stroke and band force.
Double-click a body and Ctrl+right-drag to push it around.
"""
import argparse
import math
import time

import mujoco
import mujoco.viewer

from build_model import band_energy, band_force, set_initial
from sim_common import Sim
from walk_sim import Walker

ap = argparse.ArgumentParser()
ap.add_argument("--gap", type=float, default=300, help="chassis front to riser at start, mm")
ap.add_argument("--loop", type=float, default=75, help="band strand rest length, mm")
ap.add_argument("--pin", type=int, default=3, help="base pin height 1 (top) .. 3 (bottom)")
ap.add_argument("--flat", action="store_true", help="no step")
ap.add_argument("--rpm", type=float, default=None, help="leg motor no-load rpm (default: the motor's)")
ap.add_argument("--legs", default="fourbar", choices=("fourbar", "hexapod"))
ap.add_argument("--motor", default="n20", choices=("n20", "tt"))
args = ap.parse_args()

over = dict(STEP_GAP=args.gap, BAND_L0=args.loop, PIN=args.pin, LEG_RPM=args.rpm, LEGS=args.legs, LEG_MOTOR=args.motor)


def new():
    s = Sim(with_step=not args.flat, **over)
    w = Walker(s, lock=True, mismatch=0.05)
    return s, w


s, w = new()
state = dict(cmd=(0, 0), mode="stand", reset=False, q_target=None)
print(__doc__)
print("total mass %.0f g, band energy %.2f J" % (s.M * 1000, band_energy(s.c)))


def key(k):
    c = chr(k) if k < 256 else ""
    if c == "W": state.update(cmd=(1, 1), mode="walk")
    elif c == "S": state.update(cmd=(-1, -1), mode="walk")
    elif c == "A": state.update(cmd=(-1, 1), mode="walk")
    elif c == "D": state.update(cmd=(1, -1), mode="walk")
    elif c == "X": state.update(cmd=(0, 0), mode="stand")
    elif c == "P": state.update(mode="park")
    elif c == "F":
        if s.d.eq_active[s.latch]:
            s.fire(); state.update(mode="fired")
    elif c == "L": state.update(mode="rewind", q_target=s.d.qpos[s.stroke_q] * 1000)
    elif c == "R": state["reset"] = True


with mujoco.viewer.launch_passive(s.model, s.d, key_callback=key) as v:
    v.cam.azimuth, v.cam.elevation, v.cam.distance = 60, -18, 1.2
    v.cam.lookat[:] = [s.info["x_riser"] / 1000 * 0.6, 0, 0.12]
    dt = s.model.opt.timestep
    while v.is_running():
        t0 = time.time()
        if state["reset"]:
            with v.lock():
                set_initial(s.model, s.d, s.info, w.t_up, w.t_up + math.pi)
                s.d.eq_active[s.latch] = 1
            state.update(cmd=(0, 0), mode="stand", reset=False)
        for _ in range(int(1 / 60 / dt)):          # ~real time at 60 fps
            m, d = s.model, s.d
            if state["mode"] == "walk":
                w.drive(*state["cmd"])
            elif state["mode"] in ("park", "fired", "rewind"):
                w.park()
            else:
                w.drive(0, 0)
            s.apply_bands()
            if state["mode"] == "rewind":
                q = d.qpos[s.stroke_q] * 1000
                state["q_target"] = max(0.0, state["q_target"] - 16.0 * dt)
                f = -band_force(q, s.c) - 400.0 * (q - state["q_target"]) - 2000.0 * d.qvel[s.stroke_v]
                d.qfrc_applied[s.stroke_v] += min(f, 0.0)
                if q < 0.5 and state["q_target"] <= 0:
                    d.eq_active[s.latch] = 1
                    state["mode"] = "stand"
            mujoco.mj_step(m, d)
        q = s.d.qpos[s.stroke_q] * 1000
        v.set_texts((mujoco.mjtFontScale.mjFONTSCALE_150, mujoco.mjtGridPos.mjGRID_TOPLEFT,
                     "state\nToF\nstroke\nbands\nCoM z\npitch",
                     "%s%s\n%.0f mm\n%.1f mm\n%.0f N\n%.0f mm\n%.1f deg" % (
                         state["mode"], "" if not s.d.eq_active[s.latch] else " (latched)",
                         s.tof_mm(), q, band_force(q, s.c), s.com()[2] * 1000, s.pitch_deg())))
        v.sync()
        time.sleep(max(0.0, 1 / 60 - (time.time() - t0)))
