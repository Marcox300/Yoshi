"""
Re-export the CAD into simulation/mujoco/models/ (run with FreeCAD, not the venv):

    FreeCADCmd simulation/mujoco/scripts/export_meshes.py    # reads models/cad/jordan.FCStd
    JORDAN=/path/to/other.FCStd FreeCADCmd export_meshes.py

The CAD has a top `Assembly` holding `LauncherAssembly` and `BaseAssembly`.

- Launcher parts are written in launcher coordinates (z along the rods), as before. The moving parts
  (carriage, struts, foot) are written relative to the latched carriage centre, whatever stroke the
  assembly was saved at; the hook is written upright.
- Base parts (plate, wedge, battery, electronics, skids, side plates, N20s, legs) are written in the
  robot frame: x forward (CAD +Y), y left (CAD -X), z up from the floor (skid bottoms), origin under the
  plate centre.
- models/cad_layout.json holds where the launcher sits on the base, the leg pivots, the plate size,
  the ToF positions and the solid volume of every part. build_model.py reads it.
- Hexapod legs (BaseAssembly links hx*): written per moving group in the
  side frame (see hexapod.py) as models/hx_<group>_<side>.stl, with models/hexapod_layout.json (pivots, feet,
  volumes, where the plates sit). If the CAD has no four-bar legs any more, their old meshes and pivots are kept
  so LEGS="fourbar" still runs for comparison.
"""
import json
import os

import FreeCAD
import MeshPart
import Part

HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in dir() else os.getcwd()
ROOT = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
CAD = os.environ.get("JORDAN") or os.path.join(ROOT, "models", "cad", "jordan.FCStd")
OUT = os.path.join(ROOT, "simulation", "models")
os.makedirs(OUT, exist_ok=True)
# bought parts only need their outline: coarser mesh keeps models/ small (deflection in mm)
COARSE = {"motor", "pulley", "servo", "esp32", "buck", "imu", "tof_l", "tof_r", "n20_l", "n20_r"}
LATCHED_CARRIAGE_BOTTOM = 93.5          # slider upper limit
PLA = 1.24                              # g/cm^3

V = FreeCAD.Vector
doc = FreeCAD.openDocument(CAD)
asms = {o.Label: o for o in doc.Objects if o.TypeId == "Assembly::AssemblyObject"}
LA, BA = asms["LauncherAssembly"], asms["BaseAssembly"]


def links_of(asm):
    return [o for o in asm.Group if o.TypeId == "App::Link"]


def find_all(asm, prefix):
    return [o for o in links_of(asm) if o.LinkedObject.Label.startswith(prefix) or o.Label.startswith(prefix)]


def find(asm, prefix):
    f = find_all(asm, prefix)
    return f[0] if f else None


# ---------------------------------------------------------------- frames
# launcher-local -> base-local
L2B = BA.Placement.inverse().multiply(LA.Placement).toMatrix()

plate = find(BA, "base")
skids = find_all(BA, "skid")
z_floor = min(s.Shape.BoundBox.ZMin for s in skids)
# plate outline: cut just above its bottom face
pb = plate.Shape.BoundBox
sec = plate.Shape.slice(V(0, 0, 1), pb.ZMin + 1.0)
xs = [v.Point.x for w in sec for v in w.Vertexes]
ys = [v.Point.y for w in sec for v in w.Vertexes]
xc, yc = (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2
plate_len, plate_wid = max(ys) - min(ys), max(xs) - min(xs)

# base-local -> robot:  x_r = Y - yc,  y_r = -(X - xc),  z_r = Z - z_floor
B2R = FreeCAD.Matrix(0, 1, 0, -yc,
                     -1, 0, 0, xc,
                     0, 0, 1, -z_floor,
                     0, 0, 0, 1)
L2R = B2R.multiply(L2B)


def to_robot(p):
    return B2R.multVec(p)


def write(name, shape, matrix=None, dz=0.0):
    fine = name not in COARSE
    s = shape.copy()
    if dz:
        s.translate(V(0, 0, dz))
    if matrix is not None:          # rigid: base-local -> robot
        s.transformShape(matrix)
    m = MeshPart.meshFromShape(Shape=s, LinearDeflection=0.25 if fine else 1.0, AngularDeflection=0.35 if fine else 0.8)
    if not fine and m.CountFacets > 4000:
        m.decimate(0.2, 1.0 - 4000.0 / m.CountFacets)    # keep ~4000 facets
    m.transform(FreeCAD.Matrix(0.001, 0, 0, 0, 0, 0.001, 0, 0, 0, 0, 0.001, 0, 0, 0, 0, 1))
    m.write(os.path.join(OUT, name + ".stl"))
    print("%-12s %6d facets" % (name, m.CountFacets))


volumes = {}


def vol(name, o):
    volumes[name] = round(o.Shape.Volume / 1000.0, 2)     # cm^3


# ---------------------------------------------------------------- launcher (launcher coordinates)
car = find(LA, "carriage")
cb = car.Shape.BoundBox
latched_centre = LATCHED_CARRIAGE_BOTTOM + cb.ZLength / 2
shift = LATCHED_CARRIAGE_BOTTOM - cb.ZMin            # move the saved stroke to latched
rel = shift - latched_centre                          # ... then make it relative to the carriage centre

rods = sorted(find_all(LA, "Cylinder"), key=lambda o: o.Shape.BoundBox.Center.x)
frame = dict(base=find(LA, "launcherBase"), bridge=find(LA, "TopBridge"), mast=find(LA, "topMast"),
             spool=find(LA, "motorSpool"), rod_l=rods[0], rod_r=rods[1], bracket=find(LA, "servoBracket"),
             servo=find(LA, "SG90"), motor=find(LA, "JGA25"), pulley=find(LA, "SKF_625"))
def servo_without_horns(o):
    """The SG90 model carries its horns; the sim moves its own horn (build_model._latch), so leave them out:
    they are the children wholly in front of the servo (launcher y < -16)."""
    keep = [c.Shape.transformed(o.Placement.toMatrix()) for c in o.LinkedObject.Group
            if c.Shape.Volume > 0 and c.Shape.transformed(o.Placement.toMatrix()).BoundBox.YMax >= -16.0]
    return Part.makeCompound(keep) if keep else o.Shape


for name, o in frame.items():
    if o is not None:
        write(name, servo_without_horns(o) if name == "servo" else o.Shape)
        vol(name, o)

hook = find(LA, "hook")
if hook is not None:     # export upright (0 deg) regardless of the angle it was saved at
    raw = hook.LinkedObject.Shape.copy()
    raw.transformShape(hook.LinkedObject.Placement.inverse().toMatrix())
    raw.Placement = FreeCAD.Placement(hook.Placement.Base, FreeCAD.Rotation(180, 0, 0))
    write("hook", raw)
    vol("hook", hook)

write("carriage", car.Shape, dz=rel)
vol("carriage", car)
foot = find(LA, "jumpFoot")
if foot is not None:
    write("jumpfoot", foot.Shape, dz=rel)
    vol("jumpfoot", foot)
struts = find_all(LA, "strut")
if struts:
    s = struts[0].Shape
    for t in struts[1:]:
        s = s.fuse(t.Shape)
    write("struts", s, dz=rel)

# ---------------------------------------------------------------- base (robot frame)
side = lambda objs: sorted(objs, key=lambda o: o.Shape.BoundBox.Center.x)   # CAD -X first = robot left
tofs = side(find_all(BA, "LaserSensor"))
cranks = side(find_all(BA, "crank"))
rockers = side(find_all(BA, "rocker"))
couplers = side(find_all(BA, "Coupler"))
sideplates = side(find_all(BA, "sidePlate"))
n20s = side(find_all(BA, "Motor_N20"))
skids_fr = sorted(skids, key=lambda o: -o.Shape.BoundBox.Center.y)          # CAD +Y first = front

at = lambda l, i: l[i] if len(l) > i else None       # four-bar parts are gone once the hexapod is in
base_parts = dict(plate=plate, wedge=find(BA, "wedge"), battery=find(BA, "battery"),
                  esp32=find(BA, "esp32"), buck=find(BA, "LM2596"), imu=find(BA, "GY_521"),
                  tof_l=tofs[0], tof_r=tofs[1], skid_f=skids_fr[0], skid_r=skids_fr[1],
                  side_l=at(sideplates, 0), side_r=at(sideplates, 1), n20_l=n20s[0], n20_r=n20s[1],
                  crank_l=at(cranks, 0), crank_r=at(cranks, 1), coupler_l=at(couplers, 0), coupler_r=at(couplers, 1),
                  rocker_l=at(rockers, 0), rocker_r=at(rockers, 1))
for name, o in base_parts.items():
    if o is not None:
        write(name, o.Shape, B2R)
        vol(name, o)


# ---------------------------------------------------------------- leg pivots (robot frame) from the joints
def joint_point(j, k):
    ref = getattr(j, "Reference%d" % k)
    pl = getattr(j, "Placement%d" % k)
    name = ref[1][0].split(".")[0]
    part = next((o for o in BA.Group if o.Name == name), ref[0])
    return part, to_robot(part.Placement.multiply(pl).Base)


pivots = {"l": {}, "r": {}}
for j in BA.Group:
    if getattr(j, "JointType", None) not in ("Revolute", "Cylindrical"):
        continue
    (p1, a), (p2, b) = joint_point(j, 1), joint_point(j, 2)
    names = {p1.LinkedObject.Label.split("Mirror")[0].lower(), p2.LinkedObject.Label.split("Mirror")[0].lower()}
    sd = "l" if a.y > 0 else "r"
    key = {frozenset({"sideplate", "crank"}): "O2", frozenset({"sideplate", "rocker"}): "O4",
           frozenset({"crank", "coupler"}): "A", frozenset({"coupler", "rocker"}): "B"}.get(frozenset(names))
    if key:
        pivots[sd][key] = [round(a.x, 3), round(a.y, 3), round(a.z, 3)]
old_layout = os.path.join(OUT, "cad_layout.json")
if not any(pivots.values()) and os.path.exists(old_layout):      # no four-bar in the CAD: keep the last one
    with open(old_layout) as f:
        pivots = json.load(f).get("legs", pivots)
    print("no four-bar legs in the CAD: kept the previous four-bar pivots and meshes for LEGS='fourbar'")
    for k, v in json.load(open(old_layout)).get("volume_cm3", {}).items():
        if k.split("_")[0] in ("side", "crank", "coupler", "rocker"):
            volumes.setdefault(k, v)


# ---------------------------------------------------------------- N20 gearbox faces (robot frame)
def n20_face(o, shaft_len=9.0):
    """Shaft axis point on the gearbox face, from the motor model's r 1.25 shaft circles."""
    pts = []
    for e in o.Shape.Edges:
        try:
            c = e.Curve
        except Exception:
            continue
        if c.TypeId == "Part::GeomCircle" and abs(c.Radius - 1.25) < 0.05:
            pts.append((c.Center, c.Axis))
    cen = o.Shape.BoundBox.Center
    tip, ax = max(pts, key=lambda pa: (pa[0] - cen).Length)
    ax = FreeCAD.Vector(ax)
    if (tip - cen).dot(ax) < 0:
        ax = -ax
    p = to_robot(tip - ax * shaft_len)
    return [round(p.x, 3), round(p.y, 3), round(p.z, 3)]


n20_faces = {"l": n20_face(n20s[0]), "r": n20_face(n20s[1])}


# ---------------------------------------------------------------- hexapod legs (side frame per side)
def split_volume(link):
    """(printed, steel) volume in mm3 of an assembly link: sets (App::Part) hold a printed part + hardware (hw_*)."""
    obj = link.LinkedObject
    kids = [c for c in obj.Group if c.TypeId == "App::Link"] if obj.TypeId == "App::Part" else []
    if not kids:
        return link.Shape.Volume, 0.0
    pv = sum(c.LinkedObject.Shape.Volume for c in kids if not c.LinkedObject.Name.startswith("hw_"))
    sv = sum(c.LinkedObject.Shape.Volume for c in kids if c.LinkedObject.Name.startswith("hw_"))
    return pv, sv


def export_hexapod():
    hx = {o.Label: o for o in links_of(BA) if o.Label.startswith("hx")}
    if not hx:
        return None
    sheet = doc.getObject("hexMounts") or doc.getObject("hexParams")
    prm = lambda a: float(sheet.get(a))
    try:                                                  # silicone sleeves on the feet add their wall
        foot_extra = prm("tubeWall") if prm("footSleeve") > 0.5 else 0.0
    except Exception:
        foot_extra = 0.0
    fast = doc.getObject("fasteners")
    dens = float(fast.get("steelDensity")) if fast else 7.85
    out = {}
    fr = "hxFrame" if "hxFrameR" in hx else "hxPlate"          # sets (plate + bracket + hardware) or bare plate
    plate_r = to_robot(hx[fr + "R"].Placement.Base)
    crank_r = to_robot(hx["hxCrankR"].Placement.Base)
    mount = dict(x=round(crank_r.x, 3), y_in=round(-plate_r.y, 3), z=round(crank_r.z, 3))
    for sd, tag, sg in (("l", "L", 1), ("r", "R", -1)):
        off = FreeCAD.Vector(mount["x"], sg * mount["y_in"], mount["z"])
        M = FreeCAD.Matrix(B2R)
        M.move(-off)                                      # robot frame -> side frame (pure shift)
        side2 = lambda v: (lambda q: [round(q.x, 3), round(q.z, 3)])(M.multVec(v))
        L = lambda n: hx[n + tag]
        groups = dict(
            frame=[fr] + (["hxMount"] if "hxMount" + tag in hx else [])
            + [n[:-1] for n in hx if n.endswith(tag) and n[:-1].rstrip("0123456789") in ("hxSpacerA", "hxSpacerB", "hxSpacerD")],
            crank=["hxCrank"], mid=["hxMiddle"], conn=["hxRocker"], rear=["hxLegRear"], front=["hxLegFront"],
            link_rear=["hxLinkRear"] + [n[:-1] for n in hx if n.endswith(tag) and n.startswith("hxSpacerRear")],
            link_front=["hxLinkFront"] + [n[:-1] for n in hx if n.endswith(tag) and n.startswith("hxSpacerFront")],
        )
        vols, steel = {}, {}
        for g, names in groups.items():
            shp = L(names[0]).Shape
            for n in names[1:]:
                shp = shp.fuse(L(n).Shape)
            write("hx_%s_%s" % (g, sd), shp, M)
            pv, sv = zip(*(split_volume(L(n)) for n in names))
            vols[g] = round(sum(pv) / 1000.0, 2)
            steel[g] = round(sum(sv) * dens / 1000.0, 2)
        # older builds: spacers (anilla) only as joint offsets in the CAD assembly: add their volume for the mass
        if not any(n.startswith("hxSpacer") for n in hx) and fr == "hxPlate":
            an = [o for o in doc.getObjectsByLabel("anilla") if o.TypeId == "PartDesign::Body"]
            va = an[0].Shape.Volume / 1000.0 if an else 0.0
            n_fixed = 2 * prm("legLayer") + prm("rockerLayer")         # under the front/rear legs and the rocker
            n_front = max(prm("legLayer") - 2, 0)                       # between the front link and its leg
            vols["frame"] = round(vols["frame"] + n_fixed * va, 2)
            vols["link_front"] = round(vols["link_front"] + n_front * va, 2)
        V = FreeCAD.Vector
        pts = dict(
            C=side2(L("hxCrank").Placement.Base), A=side2(L("hxLegRear").Placement.Base), B=side2(L("hxLegFront").Placement.Base),
            D=side2(L("hxRocker").Placement.Base),
            P=side2(L("hxCrank").Placement.multVec(V(-prm("crankR"), 0, 0))),
            Q=side2(L("hxMiddle").Placement.multVec(V(prm("midLen"), 0, 0))),
            T_rear=side2(L("hxLinkRear").Placement.Base), T_front=side2(L("hxLinkFront").Placement.Base),
            F_rear=side2(L("hxLegRear").Placement.multVec(V(-prm("legHalf"), 0, 0))),
            F_front=side2(L("hxLegFront").Placement.multVec(V(-prm("legHalf"), 0, 0))),
            F_mid=side2(L("hxMiddle").Placement.multVec(V(-prm("midLen"), 0, 0))),
        )
        ys = [M.multVec(L(n).Shape.BoundBox.Center).y for n in (fr, "hxLegRear")]
        out[sd] = dict(file=os.path.abspath(CAD), points=pts, foot_r=prm("footR") + foot_extra, volume_cm3=vols, hardware_g=steel,
                       y_out=[round(min(ys), 1), round(max(ys), 1)])
    out["mount"] = mount
    with open(os.path.join(OUT, "hexapod_layout.json"), "w") as f:
        json.dump(out, f, indent=1)
    print("hexapod mount (robot frame):", mount)
    return mount


hexa_mount = export_hexapod()

# ---------------------------------------------------------------- tof: front face centre + facing
tof = {}
for nm in ("tof_l", "tof_r"):
    bb = base_parts[nm].Shape.BoundBox
    c = to_robot(bb.Center)
    tof[nm] = dict(x=round(c.x + bb.YLength / 2, 2), y=round(c.y, 2), z=round(c.z, 2))

layout = dict(
    cad=os.path.abspath(CAD),
    launcher_to_robot=[[L2R.A[4 * i + k] for k in range(4)] for i in range(3)],   # 3x4, mm
    latched_carriage_centre=latched_centre,
    plate=dict(len=round(plate_len, 2), wid=round(plate_wid, 2), z_bottom=round(pb.ZMin - z_floor, 2),
               x_front=round(max(ys) - yc, 2), x_rear=round(min(ys) - yc, 2)),
    legs=pivots, tof=tof, volume_cm3=volumes, n20_face=n20_faces, hexapod_mount=hexa_mount,
)
with open(os.path.join(OUT, "cad_layout.json"), "w") as f:
    json.dump(layout, f, indent=1)
print("plate %.1f x %.1f (robot x %.1f..%.1f), floor at CAD z %.2f" % (plate_len, plate_wid, min(ys) - yc, max(ys) - yc, z_floor))
print("latched carriage centre z = %.1f mm (CARRIAGE_Z_LOADED in config/params.py)" % latched_centre)
print("legs", json.dumps(pivots))
print("wrote", os.path.join(OUT, "cad_layout.json"))
