"""Shared simulation loop: bands, latch, recording, metrics, video."""
import math
import subprocess

import mujoco
import numpy as np

from build_model import LATCH, band_energy, band_force, build, set_initial

G = 9.81


class Sim:
    def __init__(self, with_step=True, **over):
        self.model, self.info = build(with_step=with_step, **over)
        self.c = self.info["c"]
        m = self.model
        self.d = mujoco.MjData(m)
        set_initial(m, self.d, self.info)
        self.stroke_q = m.joint("stroke").qposadr[0]
        self.stroke_v = m.joint("stroke").dofadr[0]
        self.hook_q = m.joint("hook").qposadr[0]
        self.servo = m.actuator("servo").id
        self.servo_target = 0.0       # rad from the rest pose; the ctrl follows it at SG90 speed
        self.root = m.body("chassis").id
        self.M = m.body_subtreemass[self.root]
        self.robot_geoms = set(np.where(np.isin(m.geom_bodyid, self._robot_bodies()))[0])
        self.floor = m.geom("floor").id
        self.step_geoms = {m.geom(n).id for n in ("step1", "step2")} if with_step else set()
        self.foot = m.geom("foot").id
        self.fired_at = None

    def _robot_bodies(self):
        m = self.model
        return [b for b in range(m.nbody) if b != 0]

    # ---------------------------------------------------------- control
    def apply_bands(self):
        d = self.d
        q = d.qpos[self.stroke_q] * 1000
        qd = d.qvel[self.stroke_v]
        f = band_force(q, self.c)
        if qd > 0:
            f *= self.c["BAND_RETURN"]
        d.qfrc_applied[self.stroke_v] = f
        self.drive_servo()

    def drive_servo(self):
        """SG90: swing to fire_deg on fire(), back to rest hold_s later, never faster than servo_speed."""
        d = self.d
        if self.fired_at is not None and d.time - self.fired_at > LATCH["hold_s"]:
            self.servo_target = 0.0
        dmax = LATCH["servo_speed"] * self.model.opt.timestep
        u = d.ctrl[self.servo]
        d.ctrl[self.servo] = u + np.clip(self.servo_target - u, -dmax, dmax)

    def fire(self):
        """Command the servo to trip the hook. The carriage goes when the hook has opened (~20-30 ms later)."""
        self.servo_target = math.radians(LATCH["fire_deg"])
        self.fired_at = self.d.time

    def hook_deg(self):
        return math.degrees(self.d.qpos[self.hook_q])

    def latched(self):
        """Roller sitting on a closed hook."""
        return self.hook_deg() < 3.0 and self.d.qpos[self.stroke_q] * 1000 < 2.0

    def winch(self, q_target_mm):
        """Cord pull while rewinding: holds the carriage at q_target (mm, negative = over-travel), only pulls."""
        d = self.d
        q = d.qpos[self.stroke_q] * 1000
        f = -band_force(q, self.c) - 400.0 * (q - q_target_mm) - 2000.0 * d.qvel[self.stroke_v]
        d.qfrc_applied[self.stroke_v] += max(min(f, 0.0), -250.0)

    def step(self, n=1):
        for _ in range(n):
            self.apply_bands()
            mujoco.mj_step(self.model, self.d)

    # ---------------------------------------------------------- state
    def com(self):
        return self.d.subtree_com[self.root].copy()

    def com_vel(self):
        mujoco.mj_subtreeVel(self.model, self.d)
        return self.d.subtree_linvel[self.root].copy()

    def pitch_deg(self):
        """Nose-up positive rotation of the chassis about the robot's lateral axis."""
        R = self.d.xmat[self.root].reshape(3, 3)
        return math.degrees(math.asin(np.clip(R[2, 0], -1, 1)))

    def tilt_deg(self):
        R = self.d.xmat[self.root].reshape(3, 3)
        return math.degrees(math.acos(np.clip(R[2, 2], -1, 1)))

    def yaw_deg(self):
        R = self.d.xmat[self.root].reshape(3, 3)
        return math.degrees(math.atan2(R[1, 0], R[0, 0]))

    def contacts(self):
        """List of (robot_geom, env_geom, pos) for current contacts."""
        out = []
        d = self.d
        for i in range(d.ncon):
            con = d.contact[i]
            g1, g2 = con.geom1, con.geom2
            if g1 in self.robot_geoms and g2 not in self.robot_geoms:
                out.append((g1, g2, con.pos.copy()))
            elif g2 in self.robot_geoms and g1 not in self.robot_geoms:
                out.append((g2, g1, con.pos.copy()))
        return out

    def tof_mm(self):
        return self.d.sensor("tof").data[0] * 1000


# -------------------------------------------------------------- jump run
def run_jump(gap=None, with_step=True, t_settle=0.4, t_end=2.5, record_every=0.002, frames=None, yaw0_deg=0.0,
             approach=None, **over):
    """Fire from standing. yaw0_deg: robot not square to the riser (rotated about its foot).
    approach=dict(fire_gap=180, lock=True, mismatch=0.0): instead, walk from STEP_GAP and fire on the move as soon
    as the ToF reads fire_gap (legs wherever they are, no parking); the leg motors brake at the shot."""
    if gap is not None:
        over["STEP_GAP"] = gap
    s = Sim(with_step=with_step, **over)
    m, d, c = s.model, s.d, s.c
    if yaw0_deg:
        a = math.radians(yaw0_deg)
        d.qpos[3:7] = [math.cos(a / 2), 0, 0, math.sin(a / 2)]
        mujoco.mj_forward(m, d)
    dt = m.opt.timestep
    s.step(int(t_settle / dt))
    walker = None
    if approach:
        from walk_sim import Walker
        walker = Walker(s, lock=approach.get("lock", True), mismatch=approach.get("mismatch", 0.0), reset=False)
        tof_x = c["TOF"]["x"] - c["CHASSIS"]["len"] / 2
        t_max = d.time + 30.0
        while d.time < t_max:
            walker.drive(1, 1)
            s.step()
            if 0 < s.tof_mm() and s.tof_mm() + tof_x <= approach["fire_gap"]:
                break
        walker.drive(0, 0)
        mujoco.mj_forward(m, d)
    com0 = s.com()
    gap_fired = s.tof_mm() + c["TOF"]["x"] - c["CHASSIS"]["len"] / 2
    s.fire()
    t_fire = d.time
    rec = []
    takeoff = None
    v_take = None
    com_take = None
    apex = com0.copy()
    nosing_hit = False
    wall_hit_speed = None
    landed = None
    max_pitch_flight = 0.0
    k_rec = max(1, int(record_every / dt))
    n = int((t_end - t_settle) / dt)
    x_r = s.info["x_riser"]
    st = c["STEP"]
    foot_touched = False
    for i in range(n):
        s.step()
        con = s.contacts()
        on_ground = len(con) > 0
        foot_on = any(g == s.foot for g, e, p in con)
        foot_touched |= foot_on
        if takeoff is None and foot_touched and not on_ground:
            takeoff = d.time - t_fire
            v_take = s.com_vel()
            com_take = s.com()
        com = s.com()
        if com[2] > apex[2]:
            apex = com
        if takeoff is not None and landed is None:
            max_pitch_flight = max(max_pitch_flight, abs(s.pitch_deg()))
            if on_ground:
                landed = d.time - t_fire
        for g, e, p in con:
            if e in s.step_geoms and p[0] * 1000 < x_r + 3 and p[2] * 1000 < st["riser"] - 3:
                nosing_hit = True
            if (wall_hit_speed is None and e in s.step_geoms and p[0] * 1000 > x_r + st["tread"] - 3
                    and p[2] * 1000 < 2 * st["riser"] - 3):
                wall_hit_speed = float(np.linalg.norm(s.com_vel()))
        if frames is not None and i % frames["every"] == 0:
            frames["cb"](s)
        if i % k_rec == 0:
            rec.append((d.time - t_fire, *(com * 1000), s.pitch_deg(), d.qpos[s.stroke_q] * 1000,
                        int(on_ground)))
    rec = np.array(rec)
    com_end = s.com() * 1000
    E = band_energy(c)
    res = dict(gap=c["STEP_GAP"] if not approach else gap_fired, pin=c["PIN"], mass_g=s.M * 1000, band_J=E,
               takeoff_ms=None if takeoff is None else takeoff * 1000)
    if takeoff is not None:
        v = np.linalg.norm(v_take)
        ke = 0.5 * s.M * v**2
        pe = s.M * G * (com_take[2] - com0[2])
        res.update(v_takeoff=v, angle_deg=math.degrees(math.atan2(v_take[2], v_take[0])),
                   efficiency=(ke + pe) / E, com_rise_mm=(apex[2] - com0[2]) * 1000,
                   max_pitch_flight_deg=max_pitch_flight,
                   landed_ms=None if landed is None else landed * 1000)
    res.update(nosing_hit=nosing_hit, wall_hit_speed=wall_hit_speed, end_com_mm=com_end.tolist(), end_tilt_deg=s.tilt_deg(),
               end_yaw_deg=s.yaw_deg())
    if with_step:
        on_tread = (com_end[2] > st["riser"] + 20) and (x_r < com_end[0] < x_r + st["tread"] + 40)
        res.update(on_step=bool(on_tread), upright=bool(s.tilt_deg() < 50), success=bool(on_tread))
    res["trace"] = rec
    return res, s


# -------------------------------------------------------------- video
class Video:
    def __init__(self, sim, path, fps=50, slow=1.0, w=960, h=540, cam=None):
        self.s = sim
        self.r = mujoco.Renderer(sim.model, h, w)
        self.cam = cam or mujoco.MjvCamera()
        self.opt = mujoco.MjvOption()
        self.opt.flags[mujoco.mjtVisFlag.mjVIS_RANGEFINDER] = 1
        self.every = max(1, int(1.0 / (fps * slow) / sim.model.opt.timestep))
        self.proc = subprocess.Popen(
            ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{w}x{h}",
             "-r", str(fps), "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "26", path],
            stdin=subprocess.PIPE)
        self.follow = None

    def grab(self, s=None):
        s = s or self.s
        if self.follow is not None:
            self.follow(self.cam, s)
        self.r.update_scene(s.d, self.cam, self.opt)
        self.proc.stdin.write(self.r.render().tobytes())

    def close(self):
        self.proc.stdin.close()
        self.proc.wait()
