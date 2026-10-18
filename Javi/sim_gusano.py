"""
Inchworm ("gusano") feasibility test in PyBullet.

Chain (side view, x = along the body, z = up):

    [extremo A]--J1--[medio 1]--J2--[medio 2]--J3--[extremo B]
       ventosa A                                     ventosa B

Key idea for moving in BOTH directions: the robot is NOT fixed to the world
(useFixedBase=False). Each suction cup is modelled as a breakable fixed
constraint between the foot and the world, which we create/remove at runtime.
Whichever foot is "stuck" acts as the base at that moment, so the same URDF
walks forwards or backwards just by swapping which foot is anchored.
Revolute joints already turn both ways (limits are +-lower/upper).

Usage:
  python3 sim_gusano.py                 # GUI, walks forward then backward
  python3 sim_gusano.py --direct        # headless, just prints the report
  python3 sim_gusano.py --servo-kgcm 3.5 --cycles 4
  python3 sim_gusano.py --segment-g 200 230 215 200 --servo-kgcm 4 2 4
"""
import argparse
import math
import os
import tempfile

import pybullet as p
import pybullet_data

G = 9.81
KGCM_TO_NM = G / 100.0  # 1 kg*cm = 0.0981 N*m

# ---------------------------------------------------------------- parameters
# Dimensions in metres, taken from the FreeCAD meshes (modelo1)
EXT = (0.050, 0.030, 0.025)   # extremo box  (length, width, height)
MED = (0.040, 0.030, 0.025)   # medio box
VEN_R, VEN_H = 0.015, 0.020   # ventosa cylinder

# Masses in kg (PLA masses from the URDF export + servos)
M_EXT, M_MED, M_VEN = 0.0465, 0.0372, 0.0175
M_SERVO = 0.060

# Which link carries the body of each servo (servo i drives joint i)
#   J1 servo in extremo A, J2 servo in medio 1, J3 servo in extremo B
SERVO_HOSTS = ("footA", "medio1", "footB")

# If set: TOTAL mass in kg of [footA, medio1, medio2, footB] (PLA + servo +
# whatever else). Each segment is rescaled to it, keeping its mass distribution.
SEG_MASS = None
SEGMENTS = ("footA", "medio1", "medio2", "footB")

# Gait (radians). Symmetric arch: q = (-a, 2a, -a) keeps both feet parallel.
A_MIN = math.radians(10)   # "stretched"
A_MAX = math.radians(55)   # "contracted"
LIFT = math.radians(12)    # extra tilt to lift the free foot off the ground
PHASE_T = 0.8              # seconds per gait phase
SERVO_SPEED = math.radians(60) / 0.15  # typical hobby servo: 0.15 s / 60 deg


# ---------------------------------------------------------------- URDF build
def box_inertia(m, sx, sy, sz):
    return (m * (sy**2 + sz**2) / 12, m * (sx**2 + sz**2) / 12, m * (sx**2 + sy**2) / 12)


def combine(parts):
    """parts: list of (mass, (cx,cy,cz), (sx,sy,sz)) -> mass, com, diag inertia about com."""
    m = sum(pt[0] for pt in parts)
    com = [sum(pt[0] * pt[1][k] for pt in parts) / m for k in range(3)]
    I = [0.0, 0.0, 0.0]
    for mi, c, s in parts:
        ix, iy, iz = box_inertia(mi, *s)
        dx, dy, dz = (c[k] - com[k] for k in range(3))
        I[0] += ix + mi * (dy**2 + dz**2)
        I[1] += iy + mi * (dx**2 + dz**2)
        I[2] += iz + mi * (dx**2 + dy**2)
    return m, com, I


def link_xml(name, visuals, parts, color):
    if SEG_MASS:
        k = SEG_MASS[SEGMENTS.index(name)] / sum(pt[0] for pt in parts)
        parts = [(pt[0] * k, pt[1], pt[2]) for pt in parts]
    m, com, I = combine(parts)
    geo = ""
    for kind, xyz, dims in visuals:
        if kind == "box":
            g = '<box size="%g %g %g"/>' % dims
        else:
            g = '<cylinder radius="%g" length="%g"/>' % dims
        o = '<origin xyz="%g %g %g"/>' % xyz
        geo += ('<visual>%s<geometry>%s</geometry><material name="%s"><color rgba="%s"/></material></visual>'
                '<collision>%s<geometry>%s</geometry></collision>') % (o, g, name, color, o, g)
    return ('<link name="%s">%s<inertial><origin xyz="%g %g %g"/><mass value="%g"/>'
            '<inertia ixx="%g" iyy="%g" izz="%g" ixy="0" ixz="0" iyz="0"/></inertial></link>'
            % (name, geo, *com, m, *I))


def joint_xml(name, parent, child, xyz, tau_max):
    return ('<joint name="%s" type="revolute"><parent link="%s"/><child link="%s"/>'
            '<origin xyz="%g %g %g"/><axis xyz="0 1 0"/>'
            '<limit lower="-2.0" upper="2.0" effort="%g" velocity="%g"/></joint>'
            % (name, parent, child, *xyz, tau_max, SERVO_SPEED))


def build_urdf(taus):
    ex, ey, ez = EXT
    mx, my, mz = MED
    servo = (0.040, 0.020, 0.036)  # MG996R-ish body, only used for inertia

    def servo_part(host, pos):
        return [(M_SERVO, pos, servo)] if host in SERVO_HOSTS else []

    # footA: frame at the bottom centre of the suction cup; hinge J1 on the top edge
    footA_vis = [("cylinder", (0, 0, VEN_H / 2), (VEN_R, VEN_H)),
                 ("box", (0, 0, VEN_H + ez / 2), EXT)]
    footA_parts = [(M_VEN, (0, 0, VEN_H / 2), (2 * VEN_R, 2 * VEN_R, VEN_H)),
                   (M_EXT, (0, 0, VEN_H + ez / 2), EXT)] + \
        servo_part("footA", (ex / 2 - 0.015, 0, VEN_H + ez / 2))

    # medio links: frame on the hinge (top edge), body hangs below and goes +x
    med_vis = [("box", (mx / 2, 0, -mz / 2), MED)]
    med1_parts = [(M_MED, (mx / 2, 0, -mz / 2), MED)] + servo_part("medio1", (mx - 0.012, 0, -mz / 2))
    med2_parts = [(M_MED, (mx / 2, 0, -mz / 2), MED)] + servo_part("medio2", (mx - 0.012, 0, -mz / 2))

    # footB: mirror of footA, frame on the J3 hinge
    footB_vis = [("box", (ex / 2, 0, -ez / 2), EXT),
                 ("cylinder", (ex / 2, 0, -ez - VEN_H / 2), (VEN_R, VEN_H))]
    footB_parts = [(M_EXT, (ex / 2, 0, -ez / 2), EXT),
                   (M_VEN, (ex / 2, 0, -ez - VEN_H / 2), (2 * VEN_R, 2 * VEN_R, VEN_H))] + \
        servo_part("footB", (0.015, 0, -ez / 2))

    grey, blue, red = "0.4 0.4 0.45 1", "0.3 0.5 0.8 1", "0.8 0.35 0.3 1"
    xml = '<?xml version="1.0"?><robot name="gusano">'
    xml += link_xml("footA", footA_vis, footA_parts, red)
    xml += link_xml("medio1", med_vis, med1_parts, blue)
    xml += link_xml("medio2", med_vis, med2_parts, blue)
    xml += link_xml("footB", footB_vis, footB_parts, grey)
    xml += joint_xml("J1", "footA", "medio1", (ex / 2, 0, VEN_H + ez), taus[0])
    xml += joint_xml("J2", "medio1", "medio2", (mx, 0, 0), taus[1])
    xml += joint_xml("J3", "medio2", "footB", (mx, 0, 0), taus[2])
    xml += "</robot>"
    path = os.path.join(tempfile.gettempdir(), "gusano.urdf")
    with open(path, "w") as f:
        f.write(xml)
    return path


# ---------------------------------------------------------------- simulation
FOOT_A, FOOT_B = -1, 2  # PyBullet link indices (base = -1)


class Gusano:
    def __init__(self, tau_max, suction_n, gui):
        self.tau_max = tau_max
        self.suction_n = suction_n
        p.connect(p.GUI if gui else p.DIRECT)
        p.setAdditionalSearchPath(pybullet_data.getDataPath())
        p.setGravity(0, 0, -G)
        self.dt = 1.0 / 240
        p.setTimeStep(self.dt)
        self.gui = gui
        plane = p.loadURDF("plane.urdf")
        p.changeDynamics(plane, -1, lateralFriction=0.8)
        self.id = p.loadURDF(build_urdf(tau_max), [0, 0, 0.0005], useFixedBase=False,
                             flags=p.URDF_USE_SELF_COLLISION | p.URDF_USE_SELF_COLLISION_EXCLUDE_PARENT)
        for link in (FOOT_A, FOOT_B):
            p.changeDynamics(self.id, link, lateralFriction=0.8)
        for j in range(3):  # disable default velocity motors
            p.setJointMotorControl2(self.id, j, p.VELOCITY_CONTROL, force=0)
        if gui:
            p.resetDebugVisualizerCamera(0.35, 0, -15, [0.09, 0, 0.04])
            p.configureDebugVisualizer(p.COV_ENABLE_GUI, 0)
        self.anchors = {}
        self.q = self.arch(A_MIN)
        for j in range(3):
            p.resetJointState(self.id, j, self.q[j])
        self.peak = [0.0, 0.0, 0.0]
        self.max_err = [0.0, 0.0, 0.0]
        self.lost_grip = False

    @staticmethod
    def arch(a, lift=0.0, free=None):
        """Joint targets for arch angle a. lift>0 raises the free foot (kept level)."""
        q1, q2, q3 = -a, 2 * a, -a
        if free == FOOT_B:   # A anchored: tilt more at J1, compensate at J3
            q1, q3 = q1 - lift, q3 + lift
        elif free == FOOT_A:  # B anchored: tilt more at J3, compensate at J1
            q1, q3 = q1 + lift, q3 - lift
        return [q1, q2, q3]

    def foot_pose(self, link):
        if link == -1:
            return p.getBasePositionAndOrientation(self.id)
        s = p.getLinkState(self.id, link)
        return s[0], s[1]

    def anchor(self, link):
        pos, orn = self.foot_pose(link)
        cid = p.createConstraint(self.id, link, -1, -1, p.JOINT_FIXED, [0, 0, 0],
                                 [0, 0, 0], pos, childFrameOrientation=orn)
        p.changeConstraint(cid, maxForce=self.suction_n)
        self.anchors[link] = (cid, pos)

    def release(self, link):
        cid, _ = self.anchors.pop(link)
        p.removeConstraint(cid)

    def step(self, n=1):
        for _ in range(n):
            for j in range(3):
                p.setJointMotorControl2(self.id, j, p.POSITION_CONTROL, targetPosition=self.q[j],
                                        force=self.tau_max[j], maxVelocity=SERVO_SPEED)
            p.stepSimulation()
            for j in range(3):
                pos, _, _, tau = p.getJointState(self.id, j)
                self.peak[j] = max(self.peak[j], abs(tau))
            # anchored foot dragged away -> suction cup would have popped off
            for link, (_, pos0) in self.anchors.items():
                pos, _ = self.foot_pose(link)
                if math.dist(pos, pos0) > 0.005:
                    self.lost_grip = True
            if self.gui:
                import time
                time.sleep(self.dt)

    def move_to(self, target, T=PHASE_T):
        start = list(self.q)
        n = int(T / self.dt)
        for i in range(1, n + 1):
            s = i / n
            s = s * s * (3 - 2 * s)  # smoothstep
            self.q = [a + (b - a) * s for a, b in zip(start, target)]
            self.step()
        self.step(int(0.3 / self.dt))  # settle, then measure tracking error
        for j in range(3):
            err = abs(p.getJointState(self.id, j)[0] - target[j])
            self.max_err[j] = max(self.max_err[j], err)

    def swing(self, free, a_from, a_to):
        """Release `free` foot, lift it, change arch, put it down, re-anchor."""
        self.release(free)
        self.move_to(self.arch(a_from, LIFT, free))
        self.move_to(self.arch(a_to, LIFT, free))
        self.move_to(self.arch(a_to, 0.0, free))
        self.step(int(0.2 / self.dt))
        self.anchor(free)

    def cycle(self, direction):
        """One inchworm step. direction=+1 moves towards foot B, -1 towards foot A."""
        lead, trail = (FOOT_B, FOOT_A) if direction > 0 else (FOOT_A, FOOT_B)
        self.swing(trail, A_MIN, A_MAX)  # pull rear foot in
        self.swing(lead, A_MAX, A_MIN)   # push front foot out

    def centre_x(self):
        return 0.5 * (self.foot_pose(FOOT_A)[0][0] + self.foot_pose(FOOT_B)[0][0])


def static_check(taus):
    """Worst case by hand: chain stretched flat, either foot stuck, everything on
    the other side of the joint held straight out horizontally."""
    ex, mx = EXT[0], MED[0]
    joints_x = (0.0, mx, 2 * mx)  # along the body, measured from J1
    if SEG_MASS:  # each segment's mass acts at roughly its centre
        loads = list(zip(SEG_MASS, (-ex / 2, mx / 2, 1.5 * mx, 2 * mx + ex / 2)))
    else:
        servo_x = {"footA": -0.015, "medio1": mx - 0.012, "medio2": 2 * mx - 0.012,
                   "footB": 2 * mx + 0.015}
        loads = [(M_EXT + M_VEN, -ex / 2), (M_MED, mx / 2), (M_MED, 1.5 * mx),
                 (M_EXT + M_VEN, 2 * mx + ex / 2)]
        loads += [(M_SERVO, servo_x[h]) for h in SERVO_HOSTS]
    print("Total mass: %.0f g" % (sum(m for m, _ in loads) * 1000))
    print("Static worst case (rest of body cantilevered from the joint):")
    for j, xj in enumerate(joints_x):
        left = sum(m * G * (xj - x) for m, x in loads if x < xj)
        right = sum(m * G * (x - xj) for m, x in loads if x > xj)
        tau = max(left, right)
        print("  J%d  %.2f kg*cm  (servo %.1f kg*cm -> margin x%.1f)"
              % (j + 1, tau / KGCM_TO_NM, taus[j] / KGCM_TO_NM, taus[j] / tau))
    print()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--direct", action="store_true", help="no GUI")
    ap.add_argument("--servo-kgcm", type=float, nargs="+", default=[7.0],
                    help="1 value for all joints, or 3 values for J1 J2 J3")
    ap.add_argument("--suction-n", type=float, default=20.0, help="max holding force of a cup")
    ap.add_argument("--cycles", type=int, default=3)
    ap.add_argument("--segment-g", type=float, nargs="+",
                    help="total mass in grams: 1 value for all, or 4 for footA medio1 medio2 footB")
    args = ap.parse_args()
    if len(args.servo_kgcm) not in (1, 3):
        ap.error("--servo-kgcm takes 1 or 3 values (there are 3 joints: J1 J2 J3)")
    kgcm = args.servo_kgcm * 3 if len(args.servo_kgcm) == 1 else args.servo_kgcm
    if args.segment_g:
        if len(args.segment_g) not in (1, 4):
            ap.error("--segment-g takes 1 or 4 values (footA medio1 medio2 footB)")
        seg = args.segment_g * 4 if len(args.segment_g) == 1 else args.segment_g
        global SEG_MASS
        SEG_MASS = [m / 1000 for m in seg]

    tau_max = [k * KGCM_TO_NM for k in kgcm]
    static_check(tau_max)

    g = Gusano(tau_max, args.suction_n, gui=not args.direct)
    g.step(int(0.3 / g.dt))
    g.anchor(FOOT_A)
    g.anchor(FOOT_B)
    g.step(int(0.3 / g.dt))

    x0 = g.centre_x()
    for _ in range(args.cycles):
        g.cycle(+1)
    x1 = g.centre_x()
    for _ in range(args.cycles):
        g.cycle(-1)
    x2 = g.centre_x()

    print("Forward : %+.1f mm in %d cycles" % ((x1 - x0) * 1000, args.cycles))
    print("Backward: %+.1f mm in %d cycles" % ((x2 - x1) * 1000, args.cycles))
    print("\nJoint  servo       peak torque           usage  max tracking error")
    sat = False
    for j in range(3):
        use = g.peak[j] / tau_max[j]
        sat = sat or use > 0.95
        print("J%d     %4.1f kg*cm  %.3f N*m (%.2f kg*cm)  %3.0f %%  %.1f deg%s" % (
            j + 1, kgcm[j], g.peak[j], g.peak[j] / KGCM_TO_NM, 100 * use,
            math.degrees(g.max_err[j]), "  <-- SATURATED" if use > 0.95 else ""))
    print()
    print("Suction cups held: %s" % ("NO, a cup was pulled off" if g.lost_grip else "yes"))
    ok = not sat and not g.lost_grip and max(g.max_err) < math.radians(3)
    print("FEASIBLE" if ok else "NOT FEASIBLE with these parameters")

    if not args.direct:
        input("Enter to quit")
    p.disconnect()


if __name__ == "__main__":
    main()
