"""
Walking study + full mission demo.

    python scripts/walk_sim.py            # ../../docs/analysis/simulation_results/walk_results.json
    python scripts/walk_sim.py --video    # also renders ../../docs/analysis/simulation_results/*.mp4

Walking: LEGS="fourbar" (one four-bar leg per side + skids) or "hexapod" (three legs per side), one motor
per side on the crank (LEG_MOTOR), tank steering.
Mission: start with the chassis front 200 mm from the riser (Prueba spec), walk until the ToF reads the
firing gap, park the legs feet-up, fire, land, rewind the winch so the foot retracts.
"""
import json
import math
import sys
from pathlib import Path

import mujoco
import numpy as np

from build_model import band_force, leg_motor, set_initial
from sim_common import Sim, Video

OUT = Path(__file__).resolve().parents[3] / "docs" / "analysis" / "simulation_results"
VIDEO = "--video" in sys.argv


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Walker:
    """Leg control on top of Sim: speed commands, optional crank phase lock (needs encoders), park feet-up.

    mismatch: the right N20 runs this fraction slower than the left (real motors differ by ~5-10 %).
    lock:     keep the two cranks half a turn apart by trimming the leading motor (encoder feedback)."""

    def __init__(self, s, phase=math.pi, mismatch=0.0, lock=False, reset=True):
        self.s, self.m, self.d = s, s.model, s.d
        self.w0 = leg_motor(s.c)[0] * 2 * math.pi / 60
        self.t_up = s.info["leg_stats"]["t_up"]
        self.a = {sd: self.m.actuator(f"m_{sd}").id for sd in "lr"}
        self.q = {sd: self.m.joint(f"crank_{sd}").qposadr[0] for sd in "lr"}
        self.phase, self.mismatch, self.lock = phase, mismatch, lock
        if reset:
            set_initial(self.m, self.d, s.info, self.t_up, self.t_up + phase)

    def drive(self, left, right):
        """left/right in [-1, 1] of no-load speed."""
        if self.lock and left == right and left != 0:
            e = wrap(self.d.qpos[self.q["l"]] - self.d.qpos[self.q["r"]] + self.phase) * (1 if left > 0 else -1)
            k = float(np.clip(1.5 * e, -0.6, 0.6))      # e > 0: left crank ahead -> slow it
            left, right = left * (1 - max(k, 0)), right * (1 + min(k, 0))
        self.d.ctrl[self.a["l"]] = left * self.w0
        self.d.ctrl[self.a["r"]] = right * self.w0 * (1 - self.mismatch)

    def park(self):
        """Turn each crank to the feet-up angle and hold. Returns True when both are there."""
        done = True
        for sd in "lr":
            e = wrap(self.t_up - self.d.qpos[self.q[sd]])
            if abs(e) > 0.05:
                done = False
            if abs(e) < 0.25:
                # near the target: hold it (encoder P loop, full torque at 0.1 rad). Without this the robot's
                # weight back-drives the crank past the park angle; a motor too weak to hold still slips.
                self.d.ctrl[self.a[sd]] = float(np.clip(e / 0.1, -1, 1)) * self.w0
            else:   # far away: only turn forward, full command (a lower command also caps the torque)
                self.d.ctrl[self.a[sd]] = self.w0
        return done


def straight(seconds=10.0, rpm=None, phase=math.pi, mismatch=0.0, lock=False, **over):
    if rpm:
        over["LEG_RPM"] = rpm
    s = Sim(with_step=False, **over)
    w = Walker(s, phase=phase, mismatch=mismatch, lock=lock)
    s.step(int(0.3 / s.model.opt.timestep))
    p0 = s.com()
    yaws = []
    zs, pitch, roll = [], [], []
    path = []
    stall = leg_motor(s.c)[1]
    cv = [s.model.joint(f"crank_{sd}").dofadr[0] for sd in "lr"]
    acts = list(w.a.values())
    spd, sat, torque = [], 0, []
    n_steps = int(seconds / s.model.opt.timestep)
    for i in range(n_steps):
        w.drive(1, 1)
        s.step()
        tq = np.abs(s.d.actuator_force[acts])
        sat += int(np.any(tq > 0.95 * stall))
        if i % 25 == 0:
            spd.append(np.mean(np.abs(s.d.qvel[cv])))
            torque.append(tq.max())
        if i % 250 == 0:
            R = s.d.xmat[s.root].reshape(3, 3)
            zs.append(s.com()[2])
            pitch.append(s.pitch_deg())
            roll.append(math.degrees(math.asin(np.clip(R[2, 1], -1, 1))))
            path.append((s.com() - p0)[:2] * 1000)
            yaws.append(s.yaw_deg())
    p1 = s.com()
    dist = (p1 - p0)[:2] * 1000
    rpm = leg_motor(s.c)[0]
    ideal = s.info["leg_stats"]["stride"] * rpm / 60 * seconds
    n_cyc = max(1, int(len(yaws) / 10))
    return dict(rpm=rpm, phase_deg=math.degrees(phase), mismatch=mismatch, lock=lock,
                heading_end_deg=float(np.mean(yaws[-n_cyc:])), waddle_pp_deg=float(np.ptp(yaws[len(yaws) // 2:]) if len(yaws) > 4 else 0),
                speed_mm_s=float(np.linalg.norm(dist) / seconds), forward_mm=float(dist[0]), side_mm=float(dist[1]),
                slip=float(1 - np.linalg.norm(dist) / ideal),
                bob_mm=float((max(zs) - min(zs)) * 1000), pitch_pp=float(max(pitch) - min(pitch)),
                roll_pp=float(max(roll) - min(roll)), crank_rpm=float(np.mean(spd) * 60 / (2 * math.pi)),
                torque_sat=sat / n_steps, torque_p95_Nm=float(np.percentile(torque, 95)),
                path=np.array(path)[::4].round(1).tolist())


def spin(seconds=6.0, **over):
    s = Sim(with_step=False, **over)
    w = Walker(s)
    s.step(int(0.3 / s.model.opt.timestep))
    y0 = s.yaw_deg()
    acc, last = 0.0, y0
    p0 = s.com()
    for _ in range(int(seconds / s.model.opt.timestep)):
        w.drive(-1, 1)
        s.step()
        y = s.yaw_deg()
        acc += (y - last + 180) % 360 - 180
        last = y
    return dict(yaw_rate_deg_s=acc / seconds, centre_drift_mm=float(np.linalg.norm((s.com() - p0)[:2]) * 1000))


def mission(start_front_mm=200.0, fire_gap=None, lock=True, mismatch=0.05, video=None, **over):
    """Full Prueba-2 style run. fire_gap = chassis front -> riser when it stops (from jump_sim)."""
    s = Sim(with_step=True, STEP_GAP=start_front_mm, **over)
    m, d, c = s.model, s.d, s.c
    w = Walker(s, mismatch=mismatch, lock=lock)
    dt = m.opt.timestep
    tof_x = c["TOF"]["x"] - c["CHASSIS"]["len"] / 2
    cos_p = math.cos(math.radians(c["TOF"]["pitch_up"]))
    vid = None
    if video:
        cam = mujoco.MjvCamera()
        cam.azimuth, cam.elevation, cam.distance = 60, -18, 1.3

        def follow(cam, s):
            p = s.com()
            cam.lookat[:] = [0.5 * p[0] + 0.5 * (s.info["x_riser"] / 1000), 0.0, 0.15]
        vid = Video(s, video, fps=50, slow=1.0, cam=cam)
        vid.follow = follow
    events, log = [], []
    state, t_state = "settle", 0.0
    q_s = m.joint("stroke").qposadr[0]
    v_s = m.joint("stroke").dofadr[0]
    winch_v = 16.0       # mm/s, JGA25 on the spool
    q_target = None
    step_i = 0
    while d.time < 22.0:
        gap_meas = s.tof_mm() * cos_p + tof_x if s.tof_mm() > 0 else float("nan")
        if state == "settle" and d.time > 0.3:
            state, t_state = "walk", d.time
            events.append(("walk", d.time, gap_meas))
        elif state == "walk":
            w.drive(1, 1)
            if gap_meas <= fire_gap:
                state, t_state = "park", d.time
                events.append(("riser detected", d.time, gap_meas))
        elif state == "park":
            if w.park() and d.time - t_state > 0.3:
                state, t_state = "aim", d.time
                events.append(("parked", d.time, gap_meas))
        elif state == "aim":
            w.park()
            if d.time - t_state > 0.4:
                s.fire()
                state, t_state = "flight", d.time
                events.append(("fire", d.time, gap_meas))
        elif state == "flight":
            w.park()
            if d.time - t_state > 1.6:
                state, t_state = "rewind", d.time
                q_target = d.qpos[q_s] * 1000
                events.append(("landed, rewinding", d.time, None))
        elif state == "rewind":
            w.park()
            q_target = max(-3.0, q_target - winch_v * dt)     # 3 mm past the catch: the hook snaps under the roller
        elif state == "slack":
            w.park()
        # winch force: overrides the bands while rewinding (cord pulls the carriage up)
        s.apply_bands()
        if state == "rewind":
            s.winch(q_target)
            if q_target <= -3.0 and d.qpos[q_s] * 1000 < -2.5:
                state, t_state = "slack", d.time               # let the cord out: the carriage drops onto the hook
                events.append(("past the hook, slacking", d.time, None))
        elif state == "slack" and d.time - t_state > 0.3 and s.latched():
            state = "done"
            events.append(("re-latched, done", d.time, None))
        mujoco.mj_step(m, d)
        if vid and step_i % vid.every == 0:
            vid.grab()
        if step_i % 50 == 0:
            p = s.com() * 1000
            log.append((round(d.time, 3), round(p[0] - s.info["x_riser"], 1), round(p[1], 1), round(p[2], 1),
                        round(s.pitch_deg(), 1), round(d.qpos[q_s] * 1000, 1), state))
        step_i += 1
        if state == "done" and d.time - t_state > 0.5:
            pass
        if state == "done" and len(events) and d.time - events[-1][1] > 0.8:
            break
    if vid:
        vid.close()
    p = s.com() * 1000
    ok = p[2] > c["STEP"]["riser"] + 20 and 0 < p[0] - s.info["x_riser"] < c["STEP"]["tread"] + 40
    return dict(events=events, success=bool(ok), end_tilt=s.tilt_deg(), end_com_rel=[p[0] - s.info["x_riser"], p[1], p[2]],
                log=log[::4])


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    jr = json.loads((OUT / "jump_results.json").read_text()) if (OUT / "jump_results.json").exists() else None
    best = jr["best"] if jr else dict(L0=75, pin=3, gap_aim=180)
    res = dict(best_jump=best)
    res["straight"] = [straight(rpm=r) for r in (60, 80, 100, 130)]
    res["phase"] = [straight(phase=0.0), straight(phase=math.pi)]
    res["mismatch"] = [straight(seconds=20, mismatch=0.08, lock=False), straight(seconds=20, mismatch=0.08, lock=True),
                       straight(seconds=20)]
    res["spin"] = spin()
    print({k: v for k, v in res.items() if k != "straight"})
    over = dict(BAND_L0=best["L0"], PIN=best["pin"])
    res["mission"] = mission(fire_gap=best["gap_aim"], video=str(OUT / "mission.mp4") if VIDEO else None, **over)
    res["mission_no_lock"] = mission(fire_gap=best["gap_aim"], lock=False, **over)
    print("mission", res["mission"]["events"], res["mission"]["success"])
    print("mission (no phase lock)", res["mission_no_lock"]["events"], res["mission_no_lock"]["success"])
    (OUT / "walk_results.json").write_text(json.dumps(res, indent=1, default=float))
    print("wrote", OUT / "walk_results.json")


if __name__ == "__main__":
    main()
