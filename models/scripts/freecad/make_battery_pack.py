"""
Battery pack (Gecoty 6 V 2400 mAh NiMH: 5 AA cells side by side, shrink-wrapped) instead of the `battery` box.

    In the GUI: open jordan.FCStd, Macro > Macros... > make_battery_pack.py > Execute, check, save.
    FreeCADCmd make_battery_pack.py      # headless: dry run, nothing saved

Makes (or rebuilds):
  BatteryPack (VarSet)   cells, cellD, cellLen, wrap: change them and recompute, the pack follows
  batteryPack (Body, in EComponents)   film web between the cell centres + one cell (sketch + pad) + a
                                       LinearPattern of `cells` along x
Then points the assembly's battery001 link at the new body (same corner origin as the old box: x along the row,
y across, z up the cells) and replaces its joint by `batteryToBase` (Fixed, hidden) so it stays where the box was,
bottom on the holder floor. The old `battery` box is kept, hidden; delete it when you are happy.
AA cell: Ø14.5 x 50.5 mm (IEC max). Measure the real pack: wrap is the shrink film per side.
"""
import os

import FreeCAD as App
import Part
import Sketcher

V, P, R = App.Vector, App.Placement, App.Rotation
HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in dir() else os.getcwd()
VS = "BatteryPack"
PARAMS = [("cells", "App::PropertyInteger", 5, "cells in the row"),
          ("cellD", "App::PropertyLength", 14.5, "AA cell diameter"),
          ("cellLen", "App::PropertyLength", 50.5, "AA cell length (with the + nub)"),
          ("wrap", "App::PropertyLength", 0.3, "shrink film thickness per side")]


def hide(o):
    o.Visibility = False
    if App.GuiUp:
        o.ViewObject.Visibility = False


def varset(doc):
    vs = doc.getObject(VS)
    if vs is None:
        vs = doc.addObject("App::VarSet", VS)
    for name, typ, val, doc_ in PARAMS:
        if name not in vs.PropertiesList:
            vs.addProperty(typ, name, "Battery", doc_)
            setattr(vs, name, val)
    return vs


def build_body(doc):
    b = doc.getObject("batteryPack")
    if b:                                                 # re-run: keep the body (the assembly links to it)
        b.removeObjectsFromDocument()
        doc.recompute()
    else:
        b = doc.addObject("PartDesign::Body", "batteryPack")
        b.Label = "batteryPack"
    grp = next((g for g in doc.Objects if g.TypeId == "App::DocumentObjectGroup" and g.Label == "EComponents"), None)
    if grp and b not in grp.Group:
        grp.addObject(b)
    pitch = f"{VS}.cellD"                                   # cells touch; the film only wraps the outside
    dia = f"({VS}.cellD + 2 * {VS}.wrap)"
    c0 = f"({VS}.cellD / 2 + {VS}.wrap)"                     # first cell centre
    # film web along the row (the cells only touch on a line, PartDesign can't fuse that): centre to centre
    w = b.newObject("Sketcher::SketchObject", "film")
    w.AttachmentSupport = [([f for f in b.Origin.OriginFeatures if f.Role == "XY_Plane"][0], "")]
    w.MapMode = "FlatFace"
    x0, x1, y0, y1 = 7.55, 67.95, 2.0, 13.1
    L = [w.addGeometry(Part.LineSegment(V(*a_, 0), V(*b_, 0)), False) for a_, b_ in
         (((x0, y0), (x1, y0)), ((x1, y0), (x1, y1)), ((x1, y1), (x0, y1)), ((x0, y1), (x0, y0)))]
    for i in range(4):
        w.addConstraint(Sketcher.Constraint("Coincident", L[i], 2, L[(i + 1) % 4], 1))
    for i, t in ((0, "Horizontal"), (2, "Horizontal"), (1, "Vertical"), (3, "Vertical")):
        w.addConstraint(Sketcher.Constraint(t, L[i]))
    for typ, pt, val, ex in (("DistanceX", (L[0], 1), x0, c0), ("DistanceY", (L[0], 1), y0, f"{dia} * 0.15"),
                             ("DistanceX", (L[1], 2), x1, f"{c0} + ({VS}.cells - 1) * {pitch}"),
                             ("DistanceY", (L[1], 2), y1, f"{dia} * 0.85")):
        i = w.addConstraint(Sketcher.Constraint(typ, -1, 1, pt[0], pt[1], val))
        w.setExpression(f"Constraints[{i}]", ex)
    hide(w)
    web = b.newObject("PartDesign::Pad", "filmPad")
    web.Profile = w
    web.Length = 51.0
    web.setExpression("Length", f"{VS}.cellLen + 2 * {VS}.wrap")
    s = b.newObject("Sketcher::SketchObject", "cell")
    s.AttachmentSupport = [([f for f in b.Origin.OriginFeatures if f.Role == "XY_Plane"][0], "")]
    s.MapMode = "FlatFace"
    r = 7.55
    g = s.addGeometry(Part.Circle(V(r, r, 0), V(0, 0, 1), r), False)
    s.addConstraint(Sketcher.Constraint("Diameter", g, 2 * r))
    s.setExpression("Constraints[0]", dia)
    s.addConstraint(Sketcher.Constraint("DistanceX", -1, 1, g, 3, r))
    s.setExpression("Constraints[1]", c0)
    s.addConstraint(Sketcher.Constraint("DistanceY", -1, 1, g, 3, r))
    s.setExpression("Constraints[2]", c0)
    hide(s)
    pad = b.newObject("PartDesign::Pad", "cellPad")
    pad.Profile = s
    pad.Length = 51.0
    pad.setExpression("Length", f"{VS}.cellLen + 2 * {VS}.wrap")
    lp = b.newObject("PartDesign::LinearPattern", "row")
    lp.Originals = [pad]
    lp.Direction = (s, ["H_Axis"])
    lp.Occurrences = 5
    lp.setExpression("Occurrences", f"{VS}.cells")
    lp.Length = 60.0
    lp.setExpression("Length", f"({VS}.cells - 1) * {pitch}")
    lp.Refine = False
    b.Tip = lp
    doc.recompute()
    for sk in (w, s):
        if not sk.FullyConstrained:
            raise RuntimeError(f"{sk.Label} sketch is not fully constrained")
    if len(b.Shape.Solids) != 1:
        raise RuntimeError("battery pack did not fuse into one solid")
    return b


def _edge_near(obj, p_local):
    best, name = 1e9, "Edge1"
    for i, e in enumerate(obj.Shape.Edges):
        try:
            c = e.Curve
        except Exception:
            continue
        d = (e.Vertexes[0].Point - p_local).Length if e.Vertexes else 1e9
        if d < best:
            best, name = d, f"Edge{i + 1}"
    return name


def relink(doc, body):
    """battery001 -> the pack. Its old joint(s) are replaced by one Fixed joint to base001 with explicit frames,
    so the battery stays exactly where the box was (re-pointing the old face reference moves it)."""
    import JointObject
    BA = [o for o in doc.Objects if o.TypeId == "Assembly::AssemblyObject" and o.Label == "BaseAssembly"][0]
    bl = [o for o in BA.Group if o.Label == "battery001"][0]
    base = [o for o in BA.Group if o.Label == "base001"][0]
    jg = [o for o in BA.Group if o.TypeId == "Assembly::JointGroup"][0]
    plc = P(bl.Placement)
    old_j = [j for j in jg.Group if any(getattr(j, f"Reference{k}", None) and getattr(j, f"Reference{k}")[0] == bl
                                        for k in (1, 2))]
    labels = [j.Label for j in old_j]
    for j in old_j:
        doc.removeObject(j.Name)
    old = bl.LinkedObject
    if old is not None and old.TypeId == "Part::Box":          # keep the pack centred where the box was
        bb = body.Shape.BoundBox
        plc = plc.multiply(P(V((float(old.Length) - bb.XLength) / 2, (float(old.Width) - bb.YLength) / 2, 0), R()))
    bl.LinkedObject = body
    bl.Placement = plc
    doc.recompute()
    s1, s2 = _edge_near(body, V()), _edge_near(base.LinkedObject, base.Placement.inverse().multVec(plc.Base))
    j = jg.newObject("App::FeaturePython", "Joint")
    JointObject.Joint(j, JointObject.JointTypes.index("Fixed"))
    if App.GuiUp:
        JointObject.ViewProviderJoint(j.ViewObject)
    j.Label = "batteryToBase"
    j.Detach1 = j.Detach2 = True
    # frames first (battery origin, and the same point in the base's frame), then the references: setting a
    # reference or a frame can snap the part, so it is put back before solving
    j.Placement1 = P()
    j.Placement2 = base.Placement.inverse().multiply(plc)
    j.Reference1 = [bl, [s1, s1]]
    j.Reference2 = [base, [s2, s2]]
    j.Placement1 = P()
    j.Placement2 = base.Placement.inverse().multiply(plc)
    bl.Placement = plc
    hide(j)
    doc.recompute()
    res = BA.solve()
    doc.recompute()
    moved = (bl.Placement.Base - plc.Base).Length            # (after the centring shift)
    if old is not None and old.TypeId == "Part::Box":
        hide(old)
    return res, moved, labels


def main():
    if App.GuiUp and App.ActiveDocument is not None and "JORDAN" not in os.environ:
        doc = App.ActiveDocument
    else:
        doc = App.openDocument(os.environ.get("JORDAN") or os.path.join(HERE, "..", "..", "..", "models", "cad", "jordan.FCStd"))
    varset(doc)
    body = build_body(doc)
    bb = body.Shape.BoundBox
    print(f"battery pack: {bb.XLength:.1f} x {bb.YLength:.1f} x {bb.ZLength:.1f} mm, {body.Shape.Volume / 1000:.1f} cm3")
    res, moved, js = relink(doc, body)
    print(f"battery001 -> batteryPack; joint {js} replaced by batteryToBase; solve {res}, battery moved {moved:.3f} mm")
    base = [o for o in doc.Objects if o.Label == "base001"][0]
    bl = [o for o in doc.Objects if o.Label == "battery001"][0]
    print(f"overlap with the base (holder walls): {bl.Shape.common(base.Shape).Volume:.2f} mm3")
    print("done: check it and save" if App.GuiUp else "headless dry run: nothing saved")


main()
