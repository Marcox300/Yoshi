"""
Link the screw holes of the hand-made parts in jordan.FCStd to the `fasteners` sheet (fasteners.M3_clear, ...).

    In the GUI: open jordan.FCStd, run build_hexapod_mounts.py first (it creates the `fasteners` sheet),
    then Macro > Macros... > bind_fasteners.py > Execute, check the report, save.
    FreeCADCmd models/scripts/freecad/bind_fasteners.py  # headless dry run on models/cad/jordan.FCStd; nothing saved

Only holes whose meaning is clear are linked; every value must already equal the table's, so nothing changes size
(checked: every body's volume before / after). Already-linked entries are skipped, so it can run again.
In a sketch the constraint still shows its value (3.40 mm); double-click it: the box shows fasteners.M3_clear.
Not linked (unclear what they are): wedge / skid Ø4 x 6 pockets, skid Ø6.4 x 2, base Ø3 x 5 blind holes, base Ø5
standoffs with Ø2.3 holes, launcherBase Ø3.5 pair, rod / strut sockets, pegs, spool hole.
"""
import os

import FreeCAD as App

HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in dir() else os.getcwd()

# body label, sketch name, constraint index, fasteners alias, current value
SKETCHES = [
    ("carriage", "Sketch054", 0, "M3_clear", 3.4), ("TopBridge", "Sketch043", 8, "M3_clear", 3.4),
    ("TopBridge", "Sketch052", 0, "M3_clear", 3.4), ("TopBridge", "Sketch059", 1, "M3_clear", 3.4),
    ("hook", "Sketch053", 36, "M3_clear", 3.4), ("servoBracket", "Sketch055", 16, "M3_clear", 3.4),
    ("base", "Sketch084", 18, "M3_clear", 3.4), ("base", "Sketch098", 18, "M3_clear", 3.4),
    ("base", "Sketch098", 37, "M3_clear", 3.4), ("wedge", "Sketch080", 1, "M3_clear", 3.4),
    ("TopBridge", "Sketch045", 18, "M3_trapD", 6.6), ("TopBridge", "Sketch061", 36, "M3_trapD", 6.6),
    ("TopBridge", "Sketch061", 37, "M3_trapD", 6.6),
    ("servoBracket", "Sketch057", 18, "M2_tap", 1.8),            # SG90 tab screws cut their thread
]
# feature name, property, fasteners alias, current value
FEATURES = [
    ("Pocket004", "Length", "M3_trapH", 2.5), ("Pocket012", "Length", "M3_trapH", 2.5),   # TopBridge nut traps
    ("Hole", "Diameter", "M5_clear", 5.5), ("Hole003", "Diameter", "M3_clear", 3.4),
    ("Hole004", "Diameter", "M3_clear", 3.4), ("Hole005", "Diameter", "M3_clear", 3.4),
    ("Hole006", "Diameter", "M3_clear", 3.4), ("Hole008", "Diameter", "M2_2_clear", 2.42),
    ("Hole009", "Diameter", "M2_2_clear", 2.42), ("Hole010", "Diameter", "M2_2_clear", 2.42),
    ("Hole007", "Diameter", "M2_2_tap", 1.95),
]


def body_of(o):
    return next((p for p in o.InList if p.TypeId == "PartDesign::Body"), None)


def bound(o, path):
    return any(p == path for p, _ in o.ExpressionEngine)


def fix_dotted(o, path):
    """Earlier runs stored sketch links as '.Constraints[i]': they evaluate, but the sketch editor only shows a
    formula for 'Constraints[i]' (the form FreeCAD itself writes). Re-store them in that form."""
    old = [(p, e) for p, e in o.ExpressionEngine if p == "." + path]
    for p, e in old:
        o.setExpression(p, None)
        o.setExpression(path, e)
    return bool(old)


def main():
    if App.GuiUp and App.ActiveDocument is not None and "JORDAN" not in os.environ:
        doc = App.ActiveDocument
    else:
        doc = App.openDocument(os.environ.get("JORDAN") or os.path.join(HERE, "..", "..", "..", "models", "cad", "jordan.FCStd"))
    fs = doc.getObject("fasteners")
    if fs is None:
        raise RuntimeError("no `fasteners` sheet: run build_hexapod_mounts.py first")
    bodies = [o for o in doc.Objects if o.TypeId == "PartDesign::Body" and not o.Name.startswith("hw_")]
    before = {b.Name: b.Shape.Volume for b in bodies}
    done, skipped, already, fixed = 0, [], 0, 0
    for body, sk, ci, alias, val in SKETCHES:
        s = doc.getObject(sk)
        b = s and body_of(s)
        c = s.Constraints[ci] if s and ci < len(s.Constraints) else None
        path = f"Constraints[{ci}]"
        if s and fix_dotted(s, path):
            print(f"  {body}/{sk} constraint {ci}: link re-stored so the sketch editor shows it")
            fixed += 1
            continue
        if s and bound(s, path):
            already += 1
            continue
        if not (b and b.Label == body and c and c.Type == "Diameter" and abs(c.Value - val) < 1e-6
                and abs(float(fs.get(alias)) - val) < 1e-9):
            skipped.append(f"{body}/{sk}[{ci}]")
            continue
        s.setExpression(path, f"fasteners.{alias}")
        print(f"  {body}/{sk} constraint {ci}: Ø{val} -> fasteners.{alias}")
        done += 1
    for nm, prop, alias, val in FEATURES:
        f = doc.getObject(nm)
        if f and bound(f, prop):
            already += 1
            continue
        if not (f and abs(float(getattr(f, prop)) - val) < 1e-6 and abs(float(fs.get(alias)) - val) < 1e-9):
            skipped.append(f"{nm}.{prop}")
            continue
        f.setExpression(prop, f"fasteners.{alias}")
        print(f"  {body_of(f).Label}/{nm}.{prop}: {val} -> fasteners.{alias}")
        done += 1
    doc.recompute()
    changed = [doc.getObject(n).Label for n, v in before.items()
               if abs(doc.getObject(n).Shape.Volume - v) > 1e-6 * max(1.0, v)]
    print(f"linked {done}, re-stored {fixed}, already linked {already}, skipped (changed in the CAD, check by hand) {skipped}")
    print(f"bodies checked {len(before)}, volume changed: {changed or 'none'}")
    if changed:
        print("SOMETHING CHANGED SIZE: undo (Ctrl+Z) or close without saving")
    elif App.GuiUp:
        print("done: save the document")
    else:
        print("headless dry run: nothing saved")


main()
