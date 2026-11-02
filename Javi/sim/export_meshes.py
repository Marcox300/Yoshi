"""
Re-export the CAD into sim/meshes/ (run with FreeCAD, not the venv):

    cd sim && FreeCADCmd export_meshes.py             # reads ../jordan.FCStd
    JORDAN=/path/to/other.FCStd FreeCADCmd export_meshes.py

The CAD has a top `Assembly` holding `LauncherAssembly` and `BaseAssembly`.

- Launcher parts are written in launcher coordinates (z along the rods), as before. The moving parts
  (carriage, struts, foot) are written relative to the latched carriage centre, whatever stroke the
  assembly was saved at; the hook is written upright.
- Base parts (plate, wedge, battery, electronics, skids, side plates, N20s, legs) are written in the
  robot frame: x forward (CAD +Y), y left (CAD -X), z up from the floor (skid bottoms), origin under the
  plate centre.
- meshes/cad_layout.json holds where the launcher sits on the base, the leg pivots, the plate size,
  the ToF positions and the solid volume of every part. build_model.py reads it.
"""
import json
import os

import FreeCAD
import MeshPart

HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in dir() else os.getcwd()
CAD = os.environ.get("JORDAN") or os.path.join(HERE, "..", "jordan.FCStd")
OUT = os.path.join(HERE, "meshes")
os.makedirs(OUT, exist_ok=True)
# bought parts only need their outline: coarser mesh keeps meshes/ small (deflection in mm)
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
for name, o in frame.items():
    if o is not None:
        write(name, o.Shape)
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

base_parts = dict(plate=plate, wedge=find(BA, "wedge"), battery=find(BA, "battery"),
                  esp32=find(BA, "esp32"), buck=find(BA, "LM2596"), imu=find(BA, "GY_521"),
                  tof_l=tofs[0], tof_r=tofs[1], skid_f=skids_fr[0], skid_r=skids_fr[1],
                  side_l=sideplates[0], side_r=sideplates[1], n20_l=n20s[0], n20_r=n20s[1],
                  crank_l=cranks[0], crank_r=cranks[1], coupler_l=couplers[0], coupler_r=couplers[1],
                  rocker_l=rockers[0], rocker_r=rockers[1])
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
           frozenset({"crank", "coupler"}): "A", frozenset({"coupler", "rocker"}): "B"}[frozenset(names)]
    pivots[sd][key] = [round(a.x, 3), round(a.y, 3), round(a.z, 3)]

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
    legs=pivots, tof=tof, volume_cm3=volumes,
)
with open(os.path.join(OUT, "cad_layout.json"), "w") as f:
    json.dump(layout, f, indent=1)
print("plate %.1f x %.1f (robot x %.1f..%.1f), floor at CAD z %.2f" % (plate_len, plate_wid, min(ys) - yc, max(ys) - yc, z_floor))
print("latched carriage centre z = %.1f mm (CARRIAGE_Z_LOADED in params.py)" % latched_centre)
print("legs", json.dumps(pivots))
print("wrote", os.path.join(OUT, "cad_layout.json"))
