"""
Export every printed part of models/cad/jordan.FCStd as an STL for slicing (run with FreeCAD, not the venv):

    FreeCADCmd models/scripts/freecad/export_stl.py
    JORDAN=/path/to/other.FCStd FreeCADCmd export_stl.py

One file per part, in mm, in the part's own coordinates (orient it in the slicer). Mirrored parts get
their own file. Bought parts (motors, electronics, bearings, rods, carbon struts) are not exported.
Print settings and quantities: docs/mechanical/BOM.md.
"""
import os

import FreeCAD
import MeshPart

HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in dir() else os.getcwd()
ROOT = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
CAD = os.environ.get("JORDAN") or os.path.join(ROOT, "models", "cad", "jordan.FCStd")
STL_ROOT = os.path.join(ROOT, "models", "stl")

def output_dir(label):
    if label in {"hook", "anilla", "latchSwitchCap"}:
        category = "gripper"
    elif label in {"driverHolder", "driverClamp", "powerSwitchBox", "motorSpool", "servoBracket"}:
        category = "components"
    elif label in {"launcherBase", "carriage", "TopBridge", "topMast", "jumpFoot", "base"}:
        category = "assemblies"
    else:
        category = "robot"
    folder = os.path.join(STL_ROOT, category)
    os.makedirs(folder, exist_ok=True)
    return folder

# body label in the CAD -> how many to print (for the whole robot)
PRINTED = {
    # launcher
    "launcherBase": 1, "carriage": 1, "TopBridge": 1, "topMast": 1, "motorSpool": 1, "servoBracket": 1,
    "hook": 1, "jumpFoot": 1,
    # chassis
    "base": 1, "wedge": 1, "skid": 2,
    # hexapod legs (teammate parts + mounts)
    "legPlate": 1, "legPlateL": 1, "legMount": 1, "legMountL": 1, "legCrank": 2,
    "pierna1": 4, "pierna2": 2, "uniones": 4, "conector": 2, "anilla": 20,
    # electronics mounts
    "driverHolder": 2, "driverClamp": 4, "latchSwitchCap": 1, "powerSwitchBox": 1,
}
OBSOLETE = ("sidePlate", "sidePlateMirrored", "crank", "Coupler", "CouplerMirror", "rocker")   # four-bar legs

doc = FreeCAD.openDocument(CAD)
missing = []
for label, qty in PRINTED.items():
    objs = [o for o in doc.getObjectsByLabel(label) if o.TypeId == "PartDesign::Body"] or doc.getObjectsByLabel(label)
    if not objs or objs[0].Shape.isNull():
        missing.append(label)
        continue
    shape = objs[0].Shape
    mesh = MeshPart.meshFromShape(Shape=shape, LinearDeflection=0.01, AngularDeflection=0.0873,
                                  Relative=False)          # 0.01 mm chord, 5 deg
    out = os.path.join(output_dir(label), f"{label}.stl")
    mesh.write(out)
    bb = shape.BoundBox
    print(f"{label:18s} x{qty}  {shape.Volume / 1000:6.1f} cm3  "
          f"{bb.XLength:5.1f} x {bb.YLength:5.1f} x {bb.ZLength:5.1f} mm  {mesh.CountFacets} facets")
for label in OBSOLETE:                                     # old four-bar legs: not printed any more
    old = os.path.join(HERE, f"{label}.stl")
    if os.path.exists(old):
        os.remove(old)
        print(f"removed obsolete {label}.stl")
if missing:
    print("NOT FOUND in the CAD (renamed?):", ", ".join(missing))
