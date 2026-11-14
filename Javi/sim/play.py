"""
Drive and fire Saltarín yourself in the MuJoCo viewer.

    python play.py                    # recommended setup, riser 300 mm in front
    python play.py --gap 180 --pin 2 --loop 70
    python play.py --flat             # no step

Keys (click the 3D window first; none of them is a viewer shortcut):
    Up / Down      walk forward / backward      Left / Right   spin left / right
    F8             stop the legs                F9             park the legs feet-up
    Enter          fire (trip the latch)        F10            rewind the winch and re-latch
    F12            reset to the start           Space          pause / resume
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
ap.add_argument("--legs", default=None, choices=("fourbar", "hexapod"), help="default: LEGS in params.py")
ap.add_argument("--motor", default=None, choices=("n20", "tt"), help="default: LEG_MOTOR in params.py")
args = ap.parse_args()

over = dict(STEP_GAP=args.gap, BAND_L0=args.loop, PIN=args.pin, LEG_RPM=args.rpm, LEGS=args.legs, LEG_MOTOR=args.motor)
over = {k: v for k, v in over.items() if v is not None}      # unset options fall back to params.py


def new():
    s = Sim(with_step=not args.flat, **over)
    w = Walker(s, lock=True, mismatch=0.05)
    return s, w


s, w = new()
state = dict(cmd=(0, 0), mode="stand", reset=False, q_target=None, paused=False)
print(__doc__)
print("%s legs + %s, total mass %.0f g, band energy %.2f J" % (s.c["LEGS"], s.c["LEG_MOTOR"], s.M * 1000, band_energy(s.c)))


# GLFW key codes. Letters and digits are left alone: the viewer uses them for its rendering toggles.
K_SPACE, K_ENTER, K_RIGHT, K_LEFT, K_DOWN, K_UP = 32, 257, 262, 263, 264, 265
K_F8, K_F9, K_F10, K_F12 = 297, 298, 299, 301
DRIVE = {K_UP: (1, 1), K_DOWN: (-1, -1), K_LEFT: (-1, 1), K_RIGHT: (1, -1)}


def key(k):
    if k in DRIVE: state.update(cmd=DRIVE[k], mode="walk")
    elif k == K_F8: state.update(cmd=(0, 0), mode="stand")
    elif k == K_F9: state.update(mode="park")
    elif k == K_ENTER:
        if s.d.eq_active[s.latch]:
            s.fire(); state.update(mode="fired")
    elif k == K_F10: state.update(mode="rewind", q_target=s.d.qpos[s.stroke_q] * 1000)
    elif k == K_F12: state["reset"] = True
    elif k == K_SPACE: state["paused"] = not state["paused"]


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
        for _ in range(0 if state["paused"] else int(1 / 60 / dt)):          # ~real time at 60 fps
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
