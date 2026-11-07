"""
Export the three-leg-per-side linkage (design/CAD/andar) into sim/meshes/ (run with FreeCAD, not the venv):

    cd sim && FreeCADCmd export_hexapod.py

Reads movimiento_derecho.FCStd (right side) and movimiento_izquierdo.FCStd (its mirror, left side).
Each file is one side: support plate `soporte`, crank `rotacion` on the motor, middle leg `pierna2`
(crank pin + `conector` rocker), front/rear legs `pierna1` swung by two `uniones` links from the crank pin.

Meshes are written per moving group in the "side frame": x along the plate (CAD X, crank axle at 0),
z up (CAD Y, crank axle at 0), y outward from the plate's inner face (right side -y, left side +y).
build_model.py moves them to the robot (HEXA in params.py).
meshes/hexapod_layout.json: pivots and foot centres (x, z in the side frame) and part volumes.
"""
import json
import os

import FreeCAD
import MeshPart

HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in dir() else os.getcwd()
ANDAR = os.environ.get("ANDAR") or os.path.join(HERE, "..", "..", "design", "CAD", "andar")
OUT = os.path.join(HERE, "meshes")
FILES = dict(r="movimiento_derecho.FCStd", l="movimiento_izquierdo.FCStd")
V = FreeCAD.Vector


def kind(o):
    return o.LinkedObject.Document.Name     # soporte, anilla, rotacion, pierna1, pierna2, uniones, conector


def write(name, shapes, M):
    s = shapes[0].copy()
    for t in shapes[1:]:
        s = s.fuse(t)
    s.transformShape(M)
    m = MeshPart.meshFromShape(Shape=s, LinearDeflection=0.25, AngularDeflection=0.35)
    m.transform(FreeCAD.Matrix(0.001, 0, 0, 0, 0, 0.001, 0, 0, 0, 0, 0.001, 0, 0, 0, 0, 1))
    m.write(os.path.join(OUT, name + ".stl"))
    print("%-16s %6d facets" % (name, m.CountFacets))


layout = {}
for sd, fn in FILES.items():
    doc = FreeCAD.openDocument(os.path.join(ANDAR, fn))
    doc.recompute()
    links = [o for o in doc.Objects if o.TypeId == "App::Link"]
    joints = [o for o in doc.Objects if getattr(o, "JointType", None) == "Revolute"]

    def gpt(j, k):
        part = getattr(j, "Reference%d" % k)[0]
        return part, part.Placement.multiply(getattr(j, "Placement%d" % k)).Base

    crank = next(o for o in links if kind(o) == "rotacion")
    C = next(gpt(j, 2 if gpt(j, 1)[0] == crank else 1)[1] for j in joints
             if {kind(gpt(j, 1)[0]), kind(gpt(j, 2)[0])} == {"rotacion", "soporte"})
    # side frame: x = X - Cx, y = -Z (outward, plate inner face at Z = 0), z = Y - Cy. Proper rotation.
    M = FreeCAD.Matrix(1, 0, 0, -C.x,
                       0, 0, -1, 0,
                       0, 1, 0, -C.y,
                       0, 0, 0, 1)
    to2 = lambda p: [round(p.x - C.x, 3), round(p.y - C.y, 3)]

    legs1 = sorted([o for o in links if kind(o) == "pierna1"], key=lambda o: o.Shape.BoundBox.Center.x)
    rear, front = legs1
    unions = sorted([o for o in links if kind(o) == "uniones"], key=lambda o: o.Shape.BoundBox.Center.x)
    mid = next(o for o in links if kind(o) == "pierna2")
    conn = next(o for o in links if kind(o) == "conector")

    pts = {}
    for j in joints:
        (a, pa), (b, pb) = gpt(j, 1), gpt(j, 2)
        ks = {kind(a), kind(b)}
        names = {a.Name, b.Name}
        if ks == {"pierna1", "anilla"} and abs(pa.y) < 1 and abs(pb.y) < 1:
            pts["A" if rear.Name in names else "B"] = to2(pa)          # leg pivots on the plate
        elif ks == {"pierna2", "rotacion"}:
            pts["P"] = to2(pa)                                          # crank pin
        elif ks == {"uniones", "pierna1"} or (ks == {"anilla", "pierna1"}):
            pts["T_rear" if rear.Name in names else "T_front"] = to2(pa)   # link -> leg top
        elif ks == {"conector", "anilla"}:
            pts["D"] = to2(pa)                                          # rocker pivot on the plate
        elif ks == {"conector", "pierna2"}:
            pts["Q"] = to2(pa)                                          # middle leg -> rocker
    pts["C"] = [0.0, 0.0]

    def foot(o):    # the r = 4 mm round end of a leg
        for e in o.LinkedObject.Shape.Edges:
            c = e.Curve
            if c.TypeId == "Part::GeomCircle" and abs(c.Radius - 4.0) < 0.01 and c.Center.x < 0:
                return to2(o.Placement.multVec(c.Center)), round(c.Radius, 2)
    pts["F_rear"], r_foot = foot(rear)
    pts["F_front"], _ = foot(front)
    pts["F_mid"], _ = foot(mid)

    ring_at = lambda o, p: abs(o.Placement.Base.x - C.x - p[0]) < 0.5 and abs(o.Placement.Base.y - C.y - p[1]) < 0.5
    rings = [o for o in links if kind(o) == "anilla"]
    groups = dict(
        frame=[o for o in links if kind(o) == "soporte"] + [o for o in rings if not ring_at(o, pts["T_front"]) and not ring_at(o, pts["T_rear"])],
        crank=[crank], mid=[mid], conn=[conn], rear=[rear], front=[front],
        link_rear=[unions[0]] + [o for o in rings if ring_at(o, pts["T_rear"])],
        link_front=[unions[1]] + [o for o in rings if ring_at(o, pts["T_front"])],
    )
    vols = {}
    for g, objs in groups.items():
        write("hx_%s_%s" % (g, sd), [o.Shape for o in objs], M)
        vols[g] = round(sum(o.Shape.Volume for o in objs) / 1000.0, 2)
    y = [o.Shape.BoundBox for o in links]
    layout[sd] = dict(file=os.path.abspath(os.path.join(ANDAR, fn)), points=pts, foot_r=r_foot, volume_cm3=vols,
                      y_out=[round(min(-b.ZMax for b in y), 2), round(max(-b.ZMin for b in y), 2)])
    print(sd, json.dumps(pts))
    FreeCAD.closeDocument(doc.Name)

with open(os.path.join(OUT, "hexapod_layout.json"), "w") as f:
    json.dump(layout, f, indent=1)
print("wrote", os.path.join(OUT, "hexapod_layout.json"))
