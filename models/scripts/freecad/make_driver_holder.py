"""
Holders for the two TB6612FNG boards on the back of the wedge, plus the M3 pilot holes in the wedge.

    In the GUI: open jordan.FCStd, Macro > Macros... > make_driver_holder.py > Execute, check the report, save.
    FreeCADCmd make_driver_holder.py      # headless: dry run, nothing saved

Needs the `fasteners` sheet (build_hexapod_mounts.py makes it). Sizes in the `driverSlot` sheet (your edits are kept
on a re-run): measure the board and change boardW / boardH / pcbT, or fitW if the print is tight / loose.

How it holds a board with no mounting holes (pin rows vertical, pins pointing backwards):
  driverHolder   a pocket the size of the board (+ fitW), open towards the back of the robot. End walls locate the
                 board left / right, the rails top / bottom, two ledges under the bare top / bottom edges hold it off
                 the plate (compClear for the components behind it). Ledges and clamps are only in the middle
                 (pinClear from each end) so the pin rows and their solder tails never touch the holder.
  driverClamp    a small tab over the middle of the top edge and one over the bottom edge, each held by an M2 screw
                 into the rail: the board is pressed straight in from the back (nothing slides past the pins) and
                 clamped. Undo two screws to swap it.
  wedge pilots   a pocket feature added at the end of the wedge body (`driverPilots`): Ø fasteners.M3_tap holes,
                 pilotDepth deep, where the holders' M3 screws go. Delete that feature to undo it.

Makes: driverHolder, driverClamp, tb6612Board (a simple model of your board), drvScrewM2 (Bodies, folder Drivers);
App::Parts driverSetL / driverSetR (holder + board + 2 clamps + 2 M2 + 2 M3) linked into BaseAssembly with one
Fixed joint each to wedge001 (hidden). Your downloaded TB6612 models are hidden, not deleted.
"""
import os

import FreeCAD as App
import Part
import Sketcher

V, P, R = App.Vector, App.Placement, App.Rotation
HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in dir() else os.getcwd()
SHEET = "driverSlot"
E = lambda a: f"{SHEET}.{a}"
F = lambda a: f"fasteners.{a}"
PARAMS = [
    ("# board (measure yours)", None, ""),
    ("boardW", 20.5, "PCB edge without pins (horizontal)"),
    ("boardH", 20.1, "PCB edge with the pin rows (vertical)"),
    ("pcbT", 1.6, "PCB thickness"),
    ("compClear", 3.0, "tallest component / solder tail on the back + margin = gap plate -> board"),
    ("pinRowIn", 1.3, "pin row centre from the PCB edge"),
    ("fitW", 0.3, "pocket longer / taller than the board (print clearance)"),
    ("# holder", None, ""),
    ("plateT", 2.5, "back plate against the wedge"),
    ("railW", 4.0, "rail width top / bottom (takes the M2 clamp screw; at least M2 clearance + 1.6)"),
    ("endT", 2.0, "end walls left / right"),
    ("ledgeW", 1.5, "ledge under the board edge"),
    ("pinClear", 3.5, "ledges / clamps stay this far from each end (pin rows)"),
    ("screwOff", 5.0, "M3 holes this far each side of the centre"),
    ("# clamps", None, ""),
    ("grip", 1.0, "clamp overlap onto the board edge"),
    ("tabL", 9.0, "clamp length (along the edge)"),
    ("tabT", 1.5, "clamp thickness"),
    ("m2Len", 6.0, "M2 screw length (clamp + into the rail)"),
    ("# where (BaseAssembly x of each board centre; height above the base top)", None, ""),
    ("xLeft", -46.0, "left board centre"),
    ("xRight", 40.0, "right board centre"),
    ("lift", 15.0, "holder bottom above the base top (clears the ESP32 / LM2596 below)"),
    ("pilotDepth", 8.0, "M3 pilot depth in the wedge"),
    ("# derived", None, ""),
    ("yIn", "=(boardH + fitW) / 2", "pocket half height"),
    ("yOut", "=(boardH + fitW) / 2 + railW", "holder half height"),
    ("yHole", "=(boardH + fitW) / 2 + railW / 2", "M2 clamp screw from the centre"),
    ("zBoard", "=plateT + compClear", "board back face (= ledge top)"),
    ("zFront", "=plateT + compClear + pcbT", "board front face = rail / end wall top"),
    ("slotL", "=boardW + fitW", "pocket length"),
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


# ------------------------------------------------------------------ sheet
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
    if home:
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


# ------------------------------------------------------------------ parts. Holder frame: x along the board from the
# left end of the pocket, y up from the pocket centre, z out of the wedge face (towards the back of the robot)
def make_holder(doc, home, v):
    b = doc.addObject("PartDesign::Body", "driverHolder")
    home.addObject(b)
    L, e, yo, yi = v["slotL"], v["endT"], v["yOut"], v["yIn"]
    s = SK(b, "block", "XY_Plane")
    s.rect(-e, -yo, L + e, yo, f"-{E('endT')}", f"-{E('yOut')}", f"{E('slotL')} + {E('endT')}", E("yOut"))
    s.check("holder block")
    pad(b, s, "blockPad", E("zFront"))
    s = SK(b, "pocket", "XY_Plane", E("plateT"), v["plateT"])        # the board pocket, down to the plate
    s.rect(0, -yi, L, yi, None, f"-{E('yIn')}", E("slotL"), E("yIn"))
    s.check("holder pocket")
    pocket(b, s, "pocketCut", f"{E('zFront')} - {E('plateT')}", reversed_=True)
    s = SK(b, "ledges", "XY_Plane", E("plateT"), v["plateT"])        # ledges under the bare edges, middle only
    pc, lw = v["pinClear"], v["ledgeW"]
    for sg in (-1, 1):
        y0, y1 = sg * (yi - lw), sg * yi
        ey0 = f"{'-' if sg < 0 else ''}({E('yIn')} - {E('ledgeW')})"
        ey1 = f"{'-' if sg < 0 else ''}{E('yIn')}"
        s.rect(pc, min(y0, y1), L - pc, max(y0, y1), E("pinClear"), ey0 if sg > 0 else ey1,
               f"{E('slotL')} - {E('pinClear')}", ey1 if sg > 0 else ey0)
    s.check("holder ledges")
    pad(b, s, "ledgesPad", E("compClear"))
    s = SK(b, "screws", "XY_Plane")                                  # 2 x M3 to the wedge, 2 x M2 pilots (clamps)
    c = L / 2
    for sg in (-1, 1):
        s.hole(c + sg * v["screwOff"], 0, 3.4, f"{E('slotL')} / 2 {'-' if sg < 0 else '+'} {E('screwOff')}", None, F("M3_clear"))
    s.check("holder M3")
    pocket(b, s, "m3Cut")
    s = SK(b, "clampPilots", "XY_Plane", E("zFront"), v["zFront"])
    for sg in (-1, 1):
        s.hole(c, sg * v["yHole"], 1.8, f"{E('slotL')} / 2", f"{'-' if sg < 0 else ''}{E('yHole')}", F("M2_tap"))
    s.check("holder M2 pilots")
    pocket(b, s, "m2Cut", f"{E('m2Len')} - {E('tabT')} + 0.5")
    return b


def make_clamp(doc, home, v):
    """Tab on top of the rail, overlapping the board edge by `grip`. Frame: centred on its screw, z 0..tabT,
    +y = away from the board."""
    b = doc.addObject("PartDesign::Body", "driverClamp")
    home.addObject(b)
    tl, w, g = v["tabL"], v["railW"], v["grip"]
    s = SK(b, "tab", "XY_Plane")
    s.rect(-tl / 2, -(w / 2 + g), tl / 2, w / 2, f"-{E('tabL')} / 2", f"-({E('railW')} / 2 + {E('grip')})",
           f"{E('tabL')} / 2", f"{E('railW')} / 2")
    s.hole(0, 0, 2.4, None, None, F("M2_clear"))
    s.check("clamp")
    pad(b, s, "tabPad", E("tabT"))
    return b


def make_m2(doc, home, fv):
    """M2 pan head screw: head below z = 0, shank along +z (same convention as the leg hardware)."""
    b = doc.addObject("PartDesign::Body", "drvScrewM2")
    b.Label = "M2 pan head (driver clamps)"
    home.addObject(b)
    s = SK(b, "head", "XY_Plane")
    s.hole(0, 0, fv["M2_headD"], None, None, F("M2_headD"))
    s.check("M2 head")
    pad(b, s, "headPad", F("M2_headH"), reversed_=True)
    s = SK(b, "shank", "XY_Plane")
    s.hole(0, 0, fv["M2_d"], None, None, F("M2_d"))
    s.check("M2 shank")
    pad(b, s, "shankPad", E("m2Len"))
    return b


def make_board(doc, home, v):
    """PCB (back face z = 0) centred on the origin, chip on the back (-z), 2 x 8 pins out of the front (+z)."""
    b = doc.addObject("PartDesign::Body", "tb6612Board")
    home.addObject(b)
    W, H = v["boardW"], v["boardH"]
    s = SK(b, "pcb", "XY_Plane")
    s.rect(-W / 2, -H / 2, W / 2, H / 2, f"-{E('boardW')} / 2", f"-{E('boardH')} / 2", f"{E('boardW')} / 2", f"{E('boardH')} / 2")
    s.check("pcb")
    pad(b, s, "pcbPad", E("pcbT"))
    s = SK(b, "chip", "XY_Plane")
    s.rect(-3.25, -2.5, 3.25, 2.5)
    s.check("chip")
    pad(b, s, "chipPad", f"{E('compClear')} * 0.4", reversed_=True)
    for sg, nm in ((-1, "rowL"), (1, "rowR")):                       # header plastic + pins, along y
        x = sg * (W / 2 - v["pinRowIn"])
        ex = f"{'-' if sg < 0 else ''}({E('boardW')} / 2 - {E('pinRowIn')})"
        s = SK(b, nm, "XY_Plane", E("pcbT"), v["pcbT"])
        s.rect(x - 1.27, -10.16, x + 1.27, 10.16, f"{ex} - 1.27", "-10.16", f"{ex} + 1.27", "10.16")
        s.check(nm)
        pad(b, s, nm + "Plastic", "2.5")
        s = SK(b, nm + "Pins", "XY_Plane", f"{E('pcbT')} + 2.5", v["pcbT"] + 2.5)
        s.rect(x - 0.32, -9.2, x + 0.32, 9.2, f"{ex} - 0.32", "-9.2", f"{ex} + 0.32", "9.2")
        s.check(nm + " pins")
        pad(b, s, nm + "PinsPad", "6")
    return b


ROT = R(App.Matrix(1, 0, 0, 0, 0, 0, -1, 0, 0, 1, 0, 0, 0, 0, 0, 1))   # holder x->+X, y->+Z, z->-Y (BaseAssembly)


def holder_plc(v, wedge, xc):
    wb = wedge.Shape.BoundBox                                       # back face of the wedge, base top
    return P(V(xc - v["slotL"] / 2, wb.YMin, wb.ZMin + v["lift"] + v["yOut"]), ROT)


def build_sets(doc, home, holder, clamp, board, m2, v):
    import JointObject
    BA = [o for o in doc.Objects if o.TypeId == "Assembly::AssemblyObject" and o.Label == "BaseAssembly"][0]
    jg = [o for o in BA.Group if o.TypeId == "Assembly::JointGroup"][0]
    wedge = [o for o in BA.Group if o.Label == "wedge001"][0]
    m3 = doc.getObject("hw_M3x10")
    out = []
    for side, xc in (("L", v["xLeft"]), ("R", v["xRight"])):
        name = f"driverSet{side}"
        part = doc.addObject("App::Part", name)
        home.addObject(part)
        hide(part)

        def add(obj, plc, nm):
            l = doc.addObject("App::Link", nm)
            l.LinkedObject = obj
            l.Placement = plc
            part.addObject(l)
        c = v["slotL"] / 2
        add(holder, P(), f"{name}_holder")
        add(board, P(V(c, 0, v["zBoard"]), R()), f"{name}_board")
        for sg in (-1, 1):                                          # clamps top / bottom, M2 through them
            y = sg * v["yHole"]
            add(clamp, P(V(c, y, v["zFront"]), R(V(0, 0, 1), 0 if sg > 0 else 180)), f"{name}_clamp")
            add(m2, P(V(c, y, v["zFront"] + v["tabT"]), R(V(1, 0, 0), 180)), f"{name}_m2")
            if m3:                                                  # M3 heads on the plate, into the wedge
                add(m3, P(V(c + sg * v["screwOff"], 0, v["plateT"]), R(V(1, 0, 0), 180)), f"{name}_m3")
        plc = holder_plc(v, wedge, xc)
        l = doc.addObject("App::Link", f"hxDriver{side}")
        l.LinkedObject = part
        l.Placement = plc
        l.Label = f"hxDriver{side}"
        BA.addObject(l)
        doc.recompute()
        j = jg.newObject("App::FeaturePython", "Joint")
        JointObject.Joint(j, JointObject.JointTypes.index("Fixed"))
        if App.GuiUp:
            JointObject.ViewProviderJoint(j.ViewObject)
        j.Label = f"driver{side}ToWedge"
        j.Detach1 = j.Detach2 = True
        j.Placement1, j.Placement2 = P(), wedge.Placement.inverse().multiply(plc)
        j.Reference1 = [l, [f"{name}_holder.Edge1"] * 2]
        j.Reference2 = [wedge, ["Edge1", "Edge1"]]
        j.Placement1, j.Placement2 = P(), wedge.Placement.inverse().multiply(plc)
        l.Placement = plc
        hide(j)
        out.append((l, plc))
    doc.recompute()
    res = BA.solve()
    doc.recompute()
    moved = max((l.Placement.Base - p.Base).Length for l, p in out)
    return BA, [l for l, _ in out], res, moved


def wedge_pilots(doc, v):
    """Pocket at the end of the wedge body: the 4 M3 pilots under the holders' screws, from the back face."""
    BA = [o for o in doc.Objects if o.TypeId == "Assembly::AssemblyObject" and o.Label == "BaseAssembly"][0]
    wl = [o for o in BA.Group if o.Label == "wedge001"][0]
    wb = wl.LinkedObject                                             # the wedge body
    before = wb.Shape.Volume
    inv = wl.Placement.inverse()
    pts = []                                                         # pilot centres on the back face, body coords
    for xc in (v["xLeft"], v["xRight"]):
        hp = holder_plc(v, wl, xc)
        for sg in (-1, 1):
            pts.append(inv.multVec(hp.multVec(V(v["slotL"] / 2 + sg * v["screwOff"], 0, 0))))
    yface = sum(p.y for p in pts) / len(pts)
    s = wb.newObject("Sketcher::SketchObject", "driverPilotsSketch")
    s.AttachmentSupport = [([f for f in wb.Origin.OriginFeatures if f.Role == "XZ_Plane"][0], "")]
    s.MapMode = "FlatFace"
    s.AttachmentOffset = P(V(0, 0, -yface), R())                     # XZ plane normal is -Y: offset along it
    for p in pts:                                                    # sketch x = body x, sketch y = body z
        g = s.addGeometry(Part.Circle(V(p.x, p.z, 0), V(0, 0, 1), 1.25), False)
        s.addConstraint(Sketcher.Constraint("DistanceX", -1, 1, g, 3, p.x) if p.x > 0 else
                        Sketcher.Constraint("DistanceX", g, 3, -1, 1, -p.x))
        s.addConstraint(Sketcher.Constraint("DistanceY", -1, 1, g, 3, p.z) if p.z > 0 else
                        Sketcher.Constraint("DistanceY", g, 3, -1, 1, -p.z))
        i = s.addConstraint(Sketcher.Constraint("Diameter", g, 2.5))
        s.setExpression(f"Constraints[{i}]", F("M3_tap"))
    hide(s)
    f = wb.newObject("PartDesign::Pocket", "driverPilots")
    f.Profile = s
    f.Type = "Length"
    f.setExpression("Length", E("pilotDepth"))
    doc.recompute()
    cut = before - wb.Shape.Volume
    if cut < 1.0:                                                    # went the wrong way (into air): turn it round
        f.Reversed = True
        doc.recompute()
        cut = before - wb.Shape.Volume
    expect = 4 * 3.14159 * (float(doc.getObject("fasteners").get("M3_tap")) / 2) ** 2 * v["pilotDepth"]
    return s, f, cut, expect


def checks(doc, BA, links, holder):
    LA = [o for o in doc.Objects if o.TypeId == "Assembly::AssemblyObject" and o.Label == "LauncherAssembly"][0]
    others = []
    for asm in (BA, LA):
        for o in asm.Group:
            if o.TypeId == "App::Link" and o not in links:
                try:
                    others.append((o.Label, o.Shape.transformed(asm.Placement.toMatrix())))
                except Exception:
                    pass
    wedge = [s for n, s in others if n == "wedge001"][0]
    for l in links:
        part = l.LinkedObject
        world = [(c.LinkedObject.Label, c.LinkedObject.Shape.transformed(c.Placement.toMatrix())
                  .transformed(l.Placement.toMatrix()).transformed(BA.Placement.toMatrix())) for c in part.Group]
        for nm, sh in world:
            hits = [f"{n} {sh.common(o).Volume:.1f} mm3" for n, o in others
                    if sh.BoundBox.intersect(o.BoundBox) and sh.common(o).Volume > 0.05]
            inside = [f"{n2} {sh.common(o2).Volume:.1f} mm3" for n2, o2 in world
                      if n2 != nm and sh.BoundBox.intersect(o2.BoundBox) and sh.common(o2).Volume > 0.05]
            print(f"  {l.Label}/{nm}: overlaps {hits or 'none'}; inside the set {inside or 'none'}")
        bb, n_in, n_all = holder.Shape.BoundBox, 0, 0
        for i in range(1, 10):
            for k in range(1, 6):
                gp = BA.Placement.multVec(l.Placement.multVec(V(bb.XMin + bb.XLength * i / 10, bb.YMin + bb.YLength * k / 6, -1.0)))
                n_all += 1
                n_in += wedge.isInside(gp, 0.01, True)
        print(f"  {l.Label}: back plate on the wedge face: {100 * n_in / n_all:.0f} % of its area")


def cleanup(doc):
    BA = [o for o in doc.Objects if o.TypeId == "Assembly::AssemblyObject" and o.Label == "BaseAssembly"][0]
    jg = [g for g in BA.Group if g.TypeId == "Assembly::JointGroup"][0]
    for o in [o for o in BA.Group if o.TypeId == "App::Link" and o.Label.startswith("hxDriver")]:
        for j in list(jg.Group):
            if any(getattr(j, f"Reference{k}", None) and getattr(j, f"Reference{k}")[0] == o for k in (1, 2)):
                doc.removeObject(j.Name)
        doc.removeObject(o.Name)
    for n in ("driverSetL", "driverSetR"):
        part = doc.getObject(n)
        if part:
            for c in list(part.Group):
                doc.removeObject(c.Name)
            doc.removeObject(n)
    for n in ("driverPilots", "driverPilotsSketch"):                # wedge feature from an earlier run
        o = doc.getObject(n)
        if o:
            body = next((p for p in o.InList if p.TypeId == "PartDesign::Body"), None)
            if body:                                                # re-links the feature chain + Tip
                body.removeObject(o)
            doc.removeObject(n)
    for n in ("driverHolder", "driverClamp", "tb6612Board", "drvScrewM2"):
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
    if App.GuiUp and App.ActiveDocument is not None and "JORDAN" not in os.environ:
        doc = App.ActiveDocument
    else:
        doc = App.openDocument(os.environ.get("JORDAN") or os.path.join(HERE, "..", "..", "..", "models", "cad", "jordan.FCStd"))
    fs = doc.getObject("fasteners")
    if fs is None:
        raise RuntimeError("no `fasteners` sheet: run build_hexapod_mounts.py first")
    fv = {a: float(fs.get(a)) for a in ("M3_clear", "M3_tap", "M2_tap", "M2_clear", "M2_d", "M2_headD", "M2_headH")}
    grp = doc.getObject("hexElectronics")
    if grp is None:
        grp = doc.addObject("App::DocumentObjectGroup", "hexElectronics")
        grp.Label = "Drivers"
    cleanup(doc)
    sh, v = sheet(doc, grp)
    if v["railW"] < fv["M2_clear"] + 1.6:                            # the clamp's M2 needs wall round it
        raise RuntimeError(f"driverSlot.railW = {v['railW']} is too narrow for the M2 clamp screw (min {fv['M2_clear'] + 1.6:.1f})")
    holder, clamp, board, m2 = make_holder(doc, grp, v), make_clamp(doc, grp, v), make_board(doc, grp, v), make_m2(doc, grp, fv)
    for o in (holder, clamp, board, m2):
        hide(o)
    doc.recompute()
    for o in (holder, clamp, board, m2):
        if o.Shape.isNull() or not o.Shape.isValid() or len(o.Shape.Solids) != 1:
            raise RuntimeError(f"{o.Label} did not build as one solid")
    for o in doc.RootObjects:                                         # the downloaded models: keep, hidden
        if o.Label.startswith("TB6612"):
            hide(o)
    s, f, cut, expect = wedge_pilots(doc, v)                       # the wedge first, then the joints to it
    BA, links, res, moved = build_sets(doc, grp, holder, clamp, board, m2, v)
    bb = holder.Shape.BoundBox
    print(f"holder {bb.XLength:.1f} x {bb.YLength:.1f} x {bb.ZLength:.1f} mm, clamp {clamp.Shape.BoundBox.XLength:.1f}"
          f" x {clamp.Shape.BoundBox.YLength:.1f} x {clamp.Shape.BoundBox.ZLength:.1f} mm")
    print(f"BaseAssembly solve {res}, drivers moved {moved:.3f} mm")
    print(f"wedge: `driverPilots` removed {cut:.0f} mm3 (4 pilots should be {expect:.0f}); "
          f"sketch fully constrained: {s.FullyConstrained}")
    checks(doc, BA, links, holder)
    fx = refresh_refs(doc)
    if fx:
        print(f"re-pointed lost references (parts kept in place): {fx}")
    print("done: check it and save" if App.GuiUp else "headless dry run: nothing saved")


main()
