"""
Main power switch (KCD11 mini rocker) in a small bracket on the back of the wedge, between the two driver holders.

    In the GUI: open jordan.FCStd, Macro > Macros... > make_power_switch.py > Execute, check the report, save.
    FreeCADCmd make_power_switch.py      # headless: dry run, nothing saved

Needs the `fasteners` sheet. Sizes in the `powerSwitch` sheet (your edits are kept on a re-run), from the KCD11
drawing: bezel 15 x 10.5, body 13.6 x 8.7, 11 deep behind the panel + ~7 of terminals.

  powerSwitchBox   flange screwed to the wedge (2 x M3 into pilots), an open-top channel for the switch body and
                   terminals (reach in from the top to solder / plug), and a 1.5 mm panel at the back end with the
                   KCD11 cut-out: the snap clips only grip a thin panel. Rocker faces the back of the robot.
  kcd11            simple model of the switch (bezel, rocker, body, 2 terminals).
  wedge pilots     pocket feature `powerSwitchPilots` at the end of the wedge body. Delete it to undo.
Wiring: battery -> fuse -> this switch -> drivers + LM2596.
"""
import os

import FreeCAD as App
import Part
import Sketcher

V, P, R = App.Vector, App.Placement, App.Rotation
HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in dir() else os.getcwd()
SHEET = "powerSwitch"
E = lambda a: f"{SHEET}.{a}"
F = lambda a: f"fasteners.{a}"
PARAMS = [
    ("# KCD11 (from the drawing)", None, ""),
    ("bezelW", 15.0, "bezel width"),
    ("bezelH", 10.5, "bezel height"),
    ("bezelT", 1.5, "bezel thickness (sits on the panel)"),
    ("bodyW", 13.6, "body width behind the panel"),
    ("bodyH", 8.7, "body height behind the panel"),
    ("bodyD", 11.0, "body depth behind the panel"),
    ("termL", 7.0, "terminals beyond the body"),
    ("cutFit", 0.1, "panel cut-out = body + cutFit per side (tune if loose / tight)"),
    ("# bracket", None, ""),
    ("panelT", 1.5, "panel at the cut-out (the clips grip 1-2 mm)"),
    ("wall", 2.0, "channel walls and floor"),
    ("flangeT", 3.0, "flange against the wedge"),
    ("flangeExtra", 8.0, "flange beyond the channel each side (M3 holes in it)"),
    ("termRoom", 4.0, "free room behind the terminals for wires"),
    ("# where (BaseAssembly)", None, ""),
    ("xC", -3.0, "switch centre x (between the driver holders)"),
    ("lift", 27.0, "switch centre above the base top"),
    ("pilotDepth", 8.0, "M3 pilot depth in the wedge"),
    ("# derived", None, ""),
    ("cutW", "=bodyW + 2 * cutFit", "cut-out width"),
    ("cutH", "=bodyH + 2 * cutFit", "cut-out height"),
    ("boxW", "=bodyW + 2 * cutFit + 2 * wall", "channel outer width"),
    ("boxH", "=bodyH + 2 * cutFit + 2 * wall", "channel outer height"),
    ("boxL", "=flangeT + termRoom + termL + bodyD + panelT", "flange face -> panel outer face"),
]


def hide(o):
    o.Visibility = False
    if App.GuiUp:
        o.ViewObject.Visibility = False


class SK:
    """Fully constrained sketch builder; every coordinate bound to a sheet expression (0 -> on the axis)."""

    def __init__(self, body, name, plane, off_expr=None, off=0.0):
        self.s = body.newObject("Sketcher::SketchObject", name)
        self.s.AttachmentSupport = [([f for f in body.Origin.OriginFeatures if f.Role == plane][0], "")]
        self.s.MapMode = "FlatFace"
        if off_expr:
            self.s.AttachmentOffset = P(V(0, 0, off), R())
            self.s.setExpression("AttachmentOffset.Base.z", off_expr)
        hide(self.s)

    def _xy(self, g, pos, val, expr, axis):
        typ, ax = ("DistanceX", -2) if axis == "x" else ("DistanceY", -1)
        if abs(val) < 1e-9:
            self.s.addConstraint(Sketcher.Constraint("PointOnObject", g, pos, ax))
            return
        if val > 0:
            i = self.s.addConstraint(Sketcher.Constraint(typ, -1, 1, g, pos, val))
            if expr:
                self.s.setExpression(f"Constraints[{i}]", expr)
        else:
            i = self.s.addConstraint(Sketcher.Constraint(typ, g, pos, -1, 1, -val))
            if expr:
                self.s.setExpression(f"Constraints[{i}]", f"-({expr})")

    def poly(self, pts):
        """pts: [(x, y, xexpr, yexpr)] closed polygon; each vertex pinned by its own x / y."""
        n = len(pts)
        L = [self.s.addGeometry(Part.LineSegment(V(pts[i][0], pts[i][1], 0), V(pts[(i + 1) % n][0], pts[(i + 1) % n][1], 0)), False)
             for i in range(n)]
        for i in range(n):
            self.s.addConstraint(Sketcher.Constraint("Coincident", L[i], 2, L[(i + 1) % n], 1))
        for i, (x, y, ex, ey) in enumerate(pts):
            self._xy(L[i], 1, x, ex, "x")
            self._xy(L[i], 1, y, ey, "y")

    def rect(self, x0, y0, x1, y1, ex0=None, ey0=None, ex1=None, ey1=None):
        self.poly([(x0, y0, ex0, ey0), (x1, y0, ex1, ey0), (x1, y1, ex1, ey1), (x0, y1, ex0, ey1)])

    def hole(self, x, y, d, ex=None, ey=None, ed=None):
        g = self.s.addGeometry(Part.Circle(V(x, y, 0), V(0, 0, 1), d / 2), False)
        self._xy(g, 3, x, ex, "x")
        self._xy(g, 3, y, ey, "y")
        i = self.s.addConstraint(Sketcher.Constraint("Diameter", g, d))
        if ed:
            self.s.setExpression(f"Constraints[{i}]", ed)

    def check(self, label):
        self.s.recompute()
        if not self.s.FullyConstrained:
            raise RuntimeError(f"{label}: sketch {self.s.Name} is not fully constrained")


def pad(b, sk, name, expr, length=1.0, reversed_=False, symmetric=False):
    f = b.newObject("PartDesign::Pad", name)
    f.Profile = sk.s
    f.Length = length
    f.setExpression("Length", expr)
    f.Reversed = reversed_
    if symmetric:
        f.SideType = "Symmetric"
    return f


def pocket(b, sk, name, expr=None, reversed_=False):
    f = b.newObject("PartDesign::Pocket", name)
    f.Profile = sk.s
    if expr:
        f.Type = "Length"
        f.setExpression("Length", expr)
        f.Reversed = reversed_
    else:
        f.Type = "ThroughAll"
        f.SideType = "Symmetric"
    return f



def sheet(doc, home):
    sh = doc.getObject(SHEET)
    kept = {}
    if sh:
        for a, val, _ in PARAMS:
            if isinstance(val, float) and sh.getCellFromAlias(a):
                kept[a] = sh.getContents(sh.getCellFromAlias(a))
        doc.removeObject(SHEET)
        doc.recompute()
    sh = doc.addObject("Spreadsheet::Sheet", SHEET)
    home.addObject(sh)
    sh.set("A1", "parameter"), sh.set("B1", "value (mm)"), sh.set("C1", "what it is")
    for row, (a, val, note) in enumerate(PARAMS, start=2):
        sh.set(f"A{row}", "'" + a)
        if val is None:
            continue
        sh.set(f"B{row}", kept.get(a, val if isinstance(val, str) else str(val)))
        sh.setAlias(f"B{row}", a)
        sh.set(f"C{row}", "'" + note)
    doc.recompute()
    return sh, {a: float(sh.get(a)) for a, val, _ in PARAMS if val is not None}


# Local frame: x across, z up, the box runs along +y from the wedge face (y = 0) to the panel (y = boxL).
# Sketches on the XZ plane (sketch x = x, sketch y = z) are padded along y; `along` fixes the direction.
def along(b, f, y0, y1):
    """Make pad / pocket f cover y0..y1 (FreeCAD's XZ plane normal points to -y: flip if needed)."""
    b.Document.recompute()
    bb = f.Shape.BoundBox
    if bb.YMax < (y0 + y1) / 2:
        f.Reversed = not f.Reversed
        b.Document.recompute()


def xz(b, name, y):
    s = SK(b, name, "XZ_Plane", None, 0.0)
    s.s.AttachmentOffset = P(V(0, 0, -y), R())                     # XZ normal is -y: offset -y puts it at +y
    return s


def make_box(doc, home, v, fv):
    b = doc.addObject("PartDesign::Body", "powerSwitchBox")
    home.addObject(b)
    W, H, ft, L, w, fe = v["boxW"], v["boxH"], v["flangeT"], v["boxL"], v["wall"], v["flangeExtra"]
    s = xz(b, "flange", 0.0)
    s.rect(-W / 2 - fe, -H / 2, W / 2 + fe, H / 2, f"-({E('boxW')} / 2 + {E('flangeExtra')})", f"-{E('boxH')} / 2",
           f"{E('boxW')} / 2 + {E('flangeExtra')}", f"{E('boxH')} / 2")
    for sg in (-1, 1):
        s.hole(sg * (W / 2 + fe / 2), 0, fv["M3_clear"], f"{'-' if sg < 0 else ''}({E('boxW')} / 2 + {E('flangeExtra')} / 2)",
               None, F("M3_clear"))
    s.check("flange")
    f = pad(b, s, "flangePad", E("flangeT"))
    along(b, f, 0, ft)
    s = xz(b, "channel", ft)                                       # U: floor + 2 walls, open top
    pts = [(-W / 2, -H / 2), (W / 2, -H / 2), (W / 2, H / 2), (W / 2 - w, H / 2), (W / 2 - w, -H / 2 + w),
           (-W / 2 + w, -H / 2 + w), (-W / 2 + w, H / 2), (-W / 2, H / 2)]
    ex = {W / 2: f"{E('boxW')} / 2", -W / 2: f"-{E('boxW')} / 2", W / 2 - w: f"{E('boxW')} / 2 - {E('wall')}",
          -W / 2 + w: f"-({E('boxW')} / 2 - {E('wall')})"}
    ez = {H / 2: f"{E('boxH')} / 2", -H / 2: f"-{E('boxH')} / 2", -H / 2 + w: f"-({E('boxH')} / 2 - {E('wall')})"}
    s.poly([(x, z, ex[x], ez[z]) for x, z in pts])
    s.check("channel")
    f = pad(b, s, "channelPad", f"{E('boxL')} - {E('flangeT')} - {E('panelT')}")
    along(b, f, ft, L - v["panelT"])
    s = xz(b, "panel", L - v["panelT"])                            # panel with the KCD11 cut-out
    s.rect(-W / 2, -H / 2, W / 2, H / 2, f"-{E('boxW')} / 2", f"-{E('boxH')} / 2", f"{E('boxW')} / 2", f"{E('boxH')} / 2")
    s.rect(-v["cutW"] / 2, -v["cutH"] / 2, v["cutW"] / 2, v["cutH"] / 2, f"-{E('cutW')} / 2", f"-{E('cutH')} / 2",
           f"{E('cutW')} / 2", f"{E('cutH')} / 2")
    s.check("panel")
    f = pad(b, s, "panelPad", E("panelT"))
    along(b, f, L - v["panelT"], L)
    return b


def make_switch(doc, home, v):
    """KCD11, local: panel outer face at y = 0, bezel + rocker towards +y, body + terminals towards -y."""
    b = doc.addObject("PartDesign::Body", "kcd11")
    b.Label = "KCD11 rocker switch"
    home.addObject(b)
    parts = [("bezel", 0.0, v["bezelW"], v["bezelH"], "bezelW", "bezelH", E("bezelT"), 0.0, v["bezelT"]),
             ("body", 0.0, v["bodyW"], v["bodyH"], "bodyW", "bodyH", E("bodyD"), -v["bodyD"], 0.0)]
    for nm, y, wv, hv, wa, ha, dexpr, y0, y1 in parts:
        s = xz(b, nm, y)
        s.rect(-wv / 2, -hv / 2, wv / 2, hv / 2, f"-{E(wa)} / 2", f"-{E(ha)} / 2", f"{E(wa)} / 2", f"{E(ha)} / 2")
        s.check(nm)
        f = pad(b, s, nm + "Pad", dexpr)
        along(b, f, y0, y1)
    s = xz(b, "rocker", v["bezelT"])                                # rocker, half pressed
    s.rect(-5.0, -3.5, 5.0, 3.5)
    s.check("rocker")
    f = pad(b, s, "rockerPad", "2.5")
    along(b, f, v["bezelT"], v["bezelT"] + 2.5)
    s = xz(b, "terminals", -v["bodyD"])
    s.rect(-4.0, -2.4, -3.2, 2.4)
    s.rect(3.2, -2.4, 4.0, 2.4)
    s.check("terminals")
    f = pad(b, s, "terminalsPad", E("termL"))
    along(b, f, -v["bodyD"] - v["termL"], -v["bodyD"])
    return b


def wedge_pilots(doc, v, plc_ba, wl):
    """Pocket at the end of the wedge body: 2 M3 pilots under the flange screws, from the back face."""
    wb = wl.LinkedObject
    before = wb.Shape.Volume
    inv = wl.Placement.inverse()
    W, fe = v["boxW"], v["flangeExtra"]
    pts = [inv.multVec(plc_ba.multVec(V(sg * (W / 2 + fe / 2), 0, 0))) for sg in (-1, 1)]
    yface = sum(p.y for p in pts) / 2
    s = wb.newObject("Sketcher::SketchObject", "powerSwitchPilotsSketch")
    s.AttachmentSupport = [([f for f in wb.Origin.OriginFeatures if f.Role == "XZ_Plane"][0], "")]
    s.MapMode = "FlatFace"
    s.AttachmentOffset = P(V(0, 0, -yface), R())
    sk = SK.__new__(SK)
    sk.s = s
    for p in pts:
        sk.hole(p.x, p.z, 2.5, None, None, F("M3_tap"))
    sk.check("wedge pilots")
    hide(s)
    f = wb.newObject("PartDesign::Pocket", "powerSwitchPilots")
    f.Profile = s
    f.Type = "Length"
    f.setExpression("Length", E("pilotDepth"))
    doc.recompute()
    if before - wb.Shape.Volume < 1.0:
        f.Reversed = True
        doc.recompute()
    expect = 2 * 3.14159 * (float(doc.getObject("fasteners").get("M3_tap")) / 2) ** 2 * v["pilotDepth"]
    return before - wb.Shape.Volume, expect


def cleanup(doc):
    BA = [o for o in doc.Objects if o.TypeId == "Assembly::AssemblyObject" and o.Label == "BaseAssembly"][0]
    jg = [g for g in BA.Group if g.TypeId == "Assembly::JointGroup"][0]
    for j in [j for j in jg.Group if j.Label.startswith("powerSwitchToWedge")]:
        doc.removeObject(j.Name)
    for o in [o for o in BA.Group if o.TypeId == "App::Link" and o.Name.startswith("hxPowerSwitch")]:
        doc.removeObject(o.Name)
    part = doc.getObject("powerSwitchSet")
    if part:
        for c in list(part.Group):
            doc.removeObject(c.Name)
        doc.removeObject(part.Name)
    for n in ("powerSwitchPilots", "powerSwitchPilotsSketch"):
        o = doc.getObject(n)
        if o:
            body = next((p for p in o.InList if p.TypeId == "PartDesign::Body"), None)
            if body:                                                # re-links the feature chain + Tip
                body.removeObject(o)
            doc.removeObject(n)
    for n in ("powerSwitchBox", "kcd11"):
        o = doc.getObject(n)
        if o:
            o.removeObjectsFromDocument()
            doc.removeObject(n)
    doc.recompute()



def refresh_refs(doc):
    """Joints made by these macros reference an edge of the wedge / bridge; adding a feature to that body later
    (pilots, notch) can lose it ('?Edge1': it still solves, but warns). Re-point such references to a current edge,
    keeping every part and joint frame where it is. Only joints with explicit frames (Detach) are touched."""
    fixed = []
    for asm in [o for o in doc.Objects if o.TypeId == "Assembly::AssemblyObject"]:
        jgs = [g for g in asm.Group if g.TypeId == "Assembly::JointGroup"]
        if not jgs:
            continue
        links = [o for o in asm.Group if o.TypeId == "App::Link"]
        for j in jgs[0].Group:
            for k in (1, 2):
                ref = getattr(j, f"Reference{k}", None)
                if not ref or not ref[0] or not getattr(j, f"Detach{k}", False):
                    continue
                if not any("?" in s for s in ref[1]):
                    continue
                keep = {o.Name: P(o.Placement) for o in links}
                p1, p2 = P(j.Placement1), P(j.Placement2)
                clean = [s.replace("?", "") for s in ref[1]]
                setattr(j, f"Reference{k}", [ref[0], clean])
                j.Placement1, j.Placement2 = p1, p2
                for o in links:
                    o.Placement = keep[o.Name]
                fixed.append(j.Label)
    if fixed:
        doc.recompute()
        for asm in [o for o in doc.Objects if o.TypeId == "Assembly::AssemblyObject" and o.Label in ("BaseAssembly", "LauncherAssembly")]:
            asm.solve()
        doc.recompute()
    return fixed

def main():
    import JointObject
    if App.GuiUp and App.ActiveDocument is not None and "JORDAN" not in os.environ:
        doc = App.ActiveDocument
    else:
        doc = App.openDocument(os.environ.get("JORDAN") or os.path.join(HERE, "..", "..", "..", "models", "cad", "jordan.FCStd"))
    fs = doc.getObject("fasteners")
    if fs is None:
        raise RuntimeError("no `fasteners` sheet: run build_hexapod_mounts.py first")
    fv = {a: float(fs.get(a)) for a in ("M3_clear", "M3_tap")}
    grp = doc.getObject("hexElectronics") or doc.addObject("App::DocumentObjectGroup", "hexElectronics")
    cleanup(doc)
    sh, v = sheet(doc, grp)
    box, sw = make_box(doc, grp, v, fv), make_switch(doc, grp, v)
    for o in (box, sw):
        hide(o)
    doc.recompute()
    for o in (box, sw):
        if o.Shape.isNull() or not o.Shape.isValid() or len(o.Shape.Solids) != 1:
            raise RuntimeError(f"{o.Label} did not build as one solid")
    BA = [o for o in doc.Objects if o.TypeId == "Assembly::AssemblyObject" and o.Label == "BaseAssembly"][0]
    jg = [o for o in BA.Group if o.TypeId == "Assembly::JointGroup"][0]
    wedge = [o for o in BA.Group if o.Label == "wedge001"][0]
    part = doc.addObject("App::Part", "powerSwitchSet")
    grp.addObject(part)
    hide(part)
    for obj, plc, nm in ((box, P(), "powerSwitchSet_box"), (sw, P(V(0, v["boxL"], 0), R()), "powerSwitchSet_switch")):
        l = doc.addObject("App::Link", nm)
        l.LinkedObject = obj
        l.Placement = plc
        part.addObject(l)
    m3 = doc.getObject("hw_M3x12")
    if m3:                                                          # heads on the flange, into the wedge
        for sg in (-1, 1):
            l = doc.addObject("App::Link", "powerSwitchSet_m3")
            l.LinkedObject = m3
            l.Placement = P(V(sg * (v["boxW"] / 2 + v["flangeExtra"] / 2), v["flangeT"], 0), R(V(0, 0, 1), V(0, -1, 0)))
            part.addObject(l)
    wb = wedge.Shape.BoundBox
    plc = P(V(v["xC"], wb.YMin, wb.ZMin + v["lift"]), R(V(0, 0, 1), 180))   # local +y -> robot back (-Y)
    cut, expect = wedge_pilots(doc, v, plc, wedge)                 # the wedge first, then the joint to it
    l = doc.addObject("App::Link", "hxPowerSwitch")
    l.Label = "hxPowerSwitch"
    l.LinkedObject = part
    l.Placement = plc
    BA.addObject(l)
    doc.recompute()
    j = jg.newObject("App::FeaturePython", "Joint")
    JointObject.Joint(j, JointObject.JointTypes.index("Fixed"))
    if App.GuiUp:
        JointObject.ViewProviderJoint(j.ViewObject)
    j.Label = "powerSwitchToWedge"
    j.Detach1 = j.Detach2 = True
    j.Placement1, j.Placement2 = P(), wedge.Placement.inverse().multiply(plc)
    j.Reference1 = [l, ["powerSwitchSet_box.Edge1"] * 2]
    j.Reference2 = [wedge, ["Edge1", "Edge1"]]
    j.Placement1, j.Placement2 = P(), wedge.Placement.inverse().multiply(plc)
    l.Placement = plc
    hide(j)
    doc.recompute()
    res = BA.solve()
    doc.recompute()
    moved = (l.Placement.Base - plc.Base).Length
    bb = box.Shape.BoundBox
    print(f"box {bb.XLength:.1f} x {bb.YLength:.1f} x {bb.ZLength:.1f} mm (flange width x length x height); "
          f"cut-out {v['cutW']:.1f} x {v['cutH']:.1f} in a {v['panelT']} panel")
    print(f"BaseAssembly solve {res}, switch moved {moved:.3f} mm; wedge `powerSwitchPilots` removed {cut:.0f} mm3 "
          f"(2 full-depth pilots would be {expect:.0f}: less = the wedge wall there is thinner than pilotDepth)")
    # overlaps with the robot, and the switch inside its box
    LA = [o for o in doc.Objects if o.TypeId == "Assembly::AssemblyObject" and o.Label == "LauncherAssembly"][0]
    others = []
    for asm in (BA, LA):
        for o in asm.Group:
            if o.TypeId == "App::Link" and o != l:
                try:
                    others.append((o.Label, o.Shape.transformed(asm.Placement.toMatrix())))
                except Exception:
                    pass
    world = [(c.LinkedObject.Label, c.LinkedObject.Shape.transformed(c.Placement.toMatrix()).transformed(plc.toMatrix())
              .transformed(BA.Placement.toMatrix())) for c in part.Group]
    for nm, s in world:
        hits = [f"{n} {s.common(o).Volume:.1f} mm3" for n, o in others if s.BoundBox.intersect(o.BoundBox) and s.common(o).Volume > 0.05]
        print(f"  {nm}: overlaps {hits or 'none'}")
    swb, bxb = world[1][1], world[0][1]
    print(f"  switch x box: {swb.common(bxb).Volume:.2f} mm3 (0 = body passes the cut-out, bezel on the panel)")
    base = [o for n, o in others if n == "base001"][0]
    print(f"  rocker {(swb.BoundBox.YMin - base.BoundBox.YMin):.1f} mm in from the base's rear edge; box bottom "
          f"{bxb.BoundBox.ZMin - base.BoundBox.ZMin - 4.0:.1f} mm above the base plate top")
    fx = refresh_refs(doc)
    if fx:
        print(f"re-pointed lost references (parts kept in place): {fx}")
    print("done: check it and save" if App.GuiUp else "headless dry run: nothing saved")


main()
