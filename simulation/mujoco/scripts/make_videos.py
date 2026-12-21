"""Renders the report videos into ../../docs/analysis/simulation_results/:  jump_slowmo.mp4, walk.mp4  (mission.mp4 comes from walk_sim.py --video)."""
import json
import math
from pathlib import Path

import mujoco

from sim_common import Sim, Video, run_jump
from walk_sim import Walker

OUT = Path(__file__).resolve().parents[3] / "docs" / "analysis" / "simulation_results"
_jr = OUT / "jump_results.json"      # from jump_sim.py; falls back to the chosen setup
best = json.loads(_jr.read_text())["best"] if _jr.exists() else dict(L0=75, pin=3, gap_aim=180)


def jump_video():
    holder = {}

    def cb(s):
        if "v" not in holder:
            cam = mujoco.MjvCamera()
            cam.azimuth, cam.elevation, cam.distance = 70, -12, 1.25
            cam.lookat[:] = [s.info["x_riser"] / 1000 - 0.02, 0, 0.18]
            holder["v"] = Video(s, str(OUT / "jump_slowmo.mp4"), fps=50, slow=0.25, cam=cam)
        holder["v"].grab(s)
    # one frame every 1/(50*0.25) s of sim time = 5 ms
    run_jump(gap=best["gap_aim"], BAND_L0=best["L0"], PIN=best["pin"], t_settle=0.35, t_end=1.6,
             frames=dict(every=int(0.005 / 0.0002), cb=cb))
    holder["v"].close()


def walk_video():
    s = Sim(with_step=False)
    w = Walker(s, lock=True, mismatch=0.05)
    cam = mujoco.MjvCamera()
    cam.azimuth, cam.elevation, cam.distance = 150, -18, 0.75
    v = Video(s, str(OUT / "walk.mp4"), fps=40, slow=1.0, cam=cam)
    v.follow = lambda cam, s: cam.lookat.__setitem__(slice(None), [s.com()[0], s.com()[1], 0.08])
    dt = s.model.opt.timestep
    for i in range(int(9 / dt)):
        t = s.d.time
        if t < 6:
            w.drive(1, 1)
        else:
            w.drive(-1, 1)        # spin on the spot
        s.step()
        if i % v.every == 0:
            v.grab()
    v.close()


if __name__ == "__main__":
    jump_video()
    walk_video()
    print("videos in", OUT)
