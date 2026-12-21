"""
LATCHED micro switch (KW12-3, roller lever) for the launcher: tells the ESP32 the carriage is caught, so the winch
stops instead of stalling.

    In the GUI: open jordan.FCStd, Macro > Macros... > make_latch_switch.py > Execute, check the report, save.
    FreeCADCmd make_latch_switch.py      # headless: dry run, nothing saved

Needs: the `fasteners` sheet and your imported switch model `Fim de Curso - KW12-3 v5` (its body, mounting holes
and free roller height are read from it, so a better model later just updates everything).

How it works: latched, the gap carriage top -> bridge underside is only ~6 mm, the switch is 10.4 tall with the
roller 24.6 above its base. So it hangs upside down in a notch cut into the back of the bridge, its length along
the bridge (the bridge is a 20 mm deep beam: a front-to-back slot would cut it in two), held by a printed cap on the
bridge top: 2 x M2 front-to-back through the cap walls and the switch's holes (nuts on the far side), 2 x M3 through
a flange at the front into the bridge. The terminals stick out of the top. Free, the roller's lowest point is
`contactAbove` above the latched carriage top: the winch pulls the carriage past the catch, the carriage lifts the
roller, click. Pulled further (up to the bridge) the lever folds up into the notch. Default place: x -37.8..-17.9,
between the left rod and the mast screws, roller over solid carriage top (no pockets), away from the hook / servo.

Makes: latchSwitchCap (Body) + latchScrewM2 (M2 x m2Len), App::Part latchSwitchSet (cap + your switch + 2 M2 +
2 M3) in LauncherAssembly with one Fixed joint to TopBridge002 (hidden); sheet `latchSwitch`; a pocket feature at
the end of the TopBridge body (`latchSwitchSlot`: the through-slot + 2 M3 pilots for the cap). Delete that feature
to undo it on the bridge.
"""
import math
import os

import FreeCAD as App
import Part
import Sketcher

V, P, R = App.Vector, App.Placement, App.Rotation
HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in dir() else os.getcwd()
SHEET = "latchSwitch"
E = lambda a: f"{SHEET}.{a}"
F = lambda a: f"fasteners.{a}"
MODEL = "Fim de Curso - KW12-3 v5"
PARAMS = [
    ("# read from your switch model (every run)", None, ""),
    ("swL", "read", "body length (along the lever)"),
    ("swT", "read", "body thickness (mounting holes go through it)"),
    ("swH", "read", "body height"),
    ("rollerLow", "read", "free roller's lowest point, from the body base (terminal side)"),
    ("hole1", "read", "mounting hole 1, along the body length"),
    ("hole2", "read", "mounting hole 2"),
    ("holeZ", "read", "mounting holes, from the body base"),
    ("carriageTop", "read", "latched carriage top (LauncherAssembly z)"),
    ("bridgeUnder", "read", "bridge underside"),
    ("bridgeTop", "read", "bridge top"),
    ("# where / how", None, ""),
    ("contactAbove", 1.5, "free roller this far above the latched carriage top (tune: smaller = clicks earlier)"),
    ("swX", -37.8, "switch body from x = swX to swX + swL (LauncherAssembly), roller end at swX"),
    ("swY", -10.0, "switch body from y = swY to swY + swT (bridge back face at -10: the notch is open there)"),
    ("swGap", 0.2, "slot / cap clearance around the body, per side"),
    ("wall", 1.8, "cap side walls"),
    ("flangeL", 7.0, "cap flange at the front (holds the 2 M3)"),
    ("flangeW", 16.0, "flange width (x), centred on the switch"),
    ("m3Space", 10.0, "the 2 M3 in the flange, this far apart"),
    ("pilotDepth", 8.0, "M3 pilot depth in the bridge"),
    ("m2Len", 12.0, "M2 screws through cap + switch + cap (nut on the far side)"),
    ("# derived", None, ""),
    ("zBase", "=carriageTop + contactAbove + rollerLow", "switch base (upside down: terminals up)"),
    ("capH", "=carriageTop + contactAbove + rollerLow - bridgeTop", "cap height above the bridge top"),
]


def hide(o):
    o.Visibility = False
    if App.GuiUp:
        o.ViewObject.Visibility = False


class SK:
    """Fully constrained sketch builder; coordinates bound to signed sheet expressions (0 -> on the axis)."""

    def __init__(self, body, name, plane, off_expr=None, off=0.0):
        self.s = body.newObject("Sketcher::SketchObject", name)
        self.s.AttachmentSupport = [([f for f in body.Origin.OriginFeatures if f.Role == plane][0], "")]
        self.s.MapMode = "FlatFace"
        if off_expr is not None:
            self.s.AttachmentOffset = P(V(0, 0, off), R())
            if isinstance(off_expr, str):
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

    def rect(self, x0, y0, x1, y1, ex0=None, ey0=None, ex1=None, ey1=None):
        pts = [(x0, y0, ex0, ey0), (x1, y0, ex1, ey0), (x1, y1, ex1, ey1), (x0, y1, ex0, ey1)]
        L = [self.s.addGeometry(Part.LineSegment(V(pts[i][0], pts[i][1], 0), V(pts[(i + 1) % 4][0], pts[(i + 1) % 4][1], 0)), False)
             for i in range(4)]
        for i in range(4):
            self.s.addConstraint(Sketcher.Constraint("Coincident", L[i], 2, L[(i + 1) % 4], 1))
        for i, (x, y, ex, ey) in enumerate(pts):
            self._xy(L[i], 1, x, ex, "x")
            self._xy(L[i], 1, y, ey, "y")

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


def pad(b, sk, name, expr, length=1.0, reversed_=False):
    f = b.newObject("PartDesign::Pad", name)
    f.Profile = sk.s
    f.Length = length
    f.setExpression("Length", expr)
    f.Reversed = reversed_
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


def read_model(doc, LA):
    """Switch geometry from the imported model, in its own frame (body base z = 0, lever up +z, length along x,
    thickness along y), and the latched carriage / bridge heights."""
    m = [o for o in doc.Objects if o.Label == MODEL]
    if not m:
        raise RuntimeError(f"switch model '{MODEL}' not found (import it first)")
    m = m[0]
    kids = {c.Label: c for c in m.Group}
    body = kids.get("Corpo") or max((c for c in m.Group if hasattr(c, "Shape")), key=lambda c: c.Shape.Volume)
    bb = body.Shape.BoundBox
    allbb = Part.makeCompound([c.Shape for c in m.Group if hasattr(c, "Shape") and not c.Shape.isNull()]).BoundBox
    holes = sorted({(round(e.Curve.Center.x, 3), round(e.Curve.Center.z, 3)) for e in body.Shape.Edges
                    if e.Curve.TypeId == "Part::GeomCircle" and 0.9 < e.Curve.Radius < 1.5})
    car = [o for o in LA.Group if o.Label == "carriage001"][0]
    br = [o for o in LA.Group if o.Label == "TopBridge002"][0]
    return m, dict(swL=round(bb.XLength, 3), swT=round(bb.YLength, 3), swH=round(bb.ZLength, 3),
                   rollerLow=round(allbb.ZMax - bb.ZMin, 3), hole1=holes[0][0] - bb.XMin, hole2=holes[-1][0] - bb.XMin,
                   holeZ=holes[0][1] - bb.ZMin, carriageTop=round(car.Shape.BoundBox.ZMax, 3),
                   bridgeUnder=round(br.Shape.BoundBox.ZMin, 3), bridgeTop=round(br.Shape.BoundBox.ZMax, 3)), (bb.XMin, bb.YMin, bb.ZMin)


def sheet(doc, measured):
    sh = doc.getObject(SHEET)
    kept = {}
    if sh:
        for a, val, _ in PARAMS:
            if isinstance(val, float) and sh.getCellFromAlias(a):
                kept[a] = sh.getContents(sh.getCellFromAlias(a))
        doc.removeObject(SHEET)
        doc.recompute()
    sh = doc.addObject("Spreadsheet::Sheet", SHEET)
    sh.set("A1", "parameter"), sh.set("B1", "value (mm)"), sh.set("C1", "what it is")
    for row, (a, val, note) in enumerate(PARAMS, start=2):
        sh.set(f"A{row}", "'" + a)
        if val is None:
            continue
        sh.set(f"B{row}", str(measured[a]) if val == "read" else (val if isinstance(val, str) else kept.get(a, str(val))))
        sh.setAlias(f"B{row}", a)
        sh.set(f"C{row}", "'" + note)
    doc.recompute()
    return sh, {a: float(sh.get(a)) for a, val, _ in PARAMS if val is not None}


def make_cap(doc, grp, v, fv):
    """Cap frame: origin at (swX, swY, bridgeTop) in LauncherAssembly, axes as the assembly. The switch body sits at
    x 0..swL, y 0..swT; the flange is in front (+y)."""
    b = doc.addObject("PartDesign::Body", "latchSwitchCap")
    grp.addObject(b)
    g, w, T, L = v["swGap"], v["wall"], v["swT"], v["swL"]
    gw = f"({E('swGap')} + {E('wall')})"
    s = SK(b, "box", "XY_Plane")
    s.rect(-(g + w), -(g + w), L + g + w, T + g + w, f"-{gw}", f"-{gw}", f"{E('swL')} + {gw}", f"{E('swT')} + {gw}")
    s.check("cap box")
    pad(b, s, "boxPad", E("capH"))
    s = SK(b, "flange", "XY_Plane")                                  # front flange for the 2 M3
    fw, fl = v["flangeW"], v["flangeL"]
    s.rect(L / 2 - fw / 2, T + g + w, L / 2 + fw / 2, T + g + w + fl, f"{E('swL')} / 2 - {E('flangeW')} / 2",
           f"{E('swT')} + {gw}", f"{E('swL')} / 2 + {E('flangeW')} / 2", f"{E('swT')} + {gw} + {E('flangeL')}")
    s.check("cap flange")
    pad(b, s, "flangePad", E("capH"))
    s = SK(b, "slot", "XY_Plane")                                    # the switch body passes through
    s.rect(-g, -g, L + g, T + g, f"-{E('swGap')}", f"-{E('swGap')}", f"{E('swL')} + {E('swGap')}", f"{E('swT')} + {E('swGap')}")
    s.check("cap slot")
    pocket(b, s, "slotCut")
    s = SK(b, "m3", "XY_Plane")
    ym = T + g + w + fl / 2
    for sg in (-1, 1):
        s.hole(L / 2 + sg * v["m3Space"] / 2, ym, fv["M3_clear"], f"{E('swL')} / 2 {'-' if sg < 0 else '+'} {E('m3Space')} / 2",
               f"{E('swT')} + {gw} + {E('flangeL')} / 2", F("M3_clear"))
    s.check("cap M3")
    pocket(b, s, "m3Cut")
    s = SK(b, "m2", "XZ_Plane")                                      # M2 front-to-back through walls + switch
    zh = v["capH"] - v["holeZ"]                                      # (switch upside down: base at the cap top)
    for k in ("hole1", "hole2"):
        s.hole(v[k], zh, fv["M2_clear"], E(k), f"{E('capH')} - {E('holeZ')}", F("M2_clear"))
    s.check("cap M2")
    pocket(b, s, "m2Cut")
    return b


def make_m2(doc, grp, fv):
    b = doc.addObject("PartDesign::Body", "latchScrewM2")
    b.Label = "M2 pan head (latch switch)"
    grp.addObject(b)
    s = SK(b, "head", "XY_Plane")
    s.hole(0, 0, fv["M2_headD"], None, None, F("M2_headD"))
    s.check("M2 head")
    pad(b, s, "headPad", F("M2_headH"), reversed_=True)
    s = SK(b, "shank", "XY_Plane")
    s.hole(0, 0, fv["M2_d"], None, None, F("M2_d"))
    s.check("M2 shank")
    pad(b, s, "shankPad", E("m2Len"))
    return b


def bridge_feature(doc, v, fv):
    """Notch for the switch (open to the bridge's back face) + 2 M3 pilots, as one pocket at the end of the
    TopBridge body. The bridge must stay one piece."""
    LA = [o for o in doc.Objects if o.TypeId == "Assembly::AssemblyObject" and o.Label == "LauncherAssembly"][0]
    bl = [o for o in LA.Group if o.Label == "TopBridge002"][0]
    body = bl.LinkedObject
    inv = bl.Placement.inverse()                                     # assembly -> body coordinates
    before, shape0 = body.Shape.Volume, bl.Shape.copy()
    g, T, L, w, fl = v["swGap"], v["swT"], v["swL"], v["wall"], v["flangeL"]
    a0, a1 = V(v["swX"] - g, v["swY"] - g, v["bridgeTop"]), V(v["swX"] + L + g, v["swY"] + T + g, v["bridgeTop"])
    p0, p1 = inv.multVec(a0), inv.multVec(a1)
    ym = v["swY"] + T + g + w + fl / 2
    pil_a = [V(v["swX"] + L / 2 + sg * v["m3Space"] / 2, ym, v["bridgeTop"]) for sg in (-1, 1)]
    s = body.newObject("Sketcher::SketchObject", "latchSwitchSlotSketch")
    s.AttachmentSupport = [([f for f in body.Origin.OriginFeatures if f.Role == "XY_Plane"][0], "")]
    s.MapMode = "FlatFace"
    s.AttachmentOffset = P(V(0, 0, p0.z), R())                       # on the bridge top
    sk = SK.__new__(SK)
    sk.s = s
    sk.rect(min(p0.x, p1.x), min(p0.y, p1.y), max(p0.x, p1.x), max(p0.y, p1.y))
    for pa in pil_a:
        p = inv.multVec(pa)
        sk.hole(p.x, p.y, fv["M3_tap"], None, None, F("M3_tap"))
    sk.check("bridge notch")
    hide(s)
    f = body.newObject("PartDesign::Pocket", "latchSwitchSlot")
    f.Profile = s
    f.Type = "ThroughAll"
    doc.recompute()
    if before - body.Shape.Volume < 1.0:
        f.Reversed = True
        doc.recompute()
    cut = before - body.Shape.Volume
    th = v["bridgeTop"] - v["bridgeUnder"]
    tool = Part.makeBox(L + 2 * g, T + 2 * g, th, V(a0.x, a0.y, v["bridgeUnder"]))
    for pa in pil_a:
        tool = tool.fuse(Part.makeCylinder(fv["M3_tap"] / 2, th, V(pa.x, pa.y, v["bridgeUnder"])))
    expect = shape0.common(tool).Volume
    return cut, expect, len(body.Shape.Solids)


def build(doc, grp, model, mframe, cap, m2, v):
    import JointObject
    LA = [o for o in doc.Objects if o.TypeId == "Assembly::AssemblyObject" and o.Label == "LauncherAssembly"][0]
    jg = [o for o in LA.Group if o.TypeId == "Assembly::JointGroup"][0]
    br = [o for o in LA.Group if o.Label == "TopBridge002"][0]
    part = doc.addObject("App::Part", "latchSwitchSet")
    grp.addObject(part)
    hide(part)

    def add(obj, plc, nm):
        l = doc.addObject("App::Link", nm)
        l.LinkedObject = obj
        l.Placement = plc
        part.addObject(l)
        return l
    add(cap, P(), "latchSwitchSet_cap")
    # switch upside down (turned 180 deg about x): length along +x, thickness from y = swT down to 0, lever down
    rot = R(V(1, 0, 0), 180)
    x0, y0, z0 = mframe
    sw_plc = P(V(0, v["swT"], v["zBase"] - v["bridgeTop"]), rot).multiply(P(V(-x0, -y0, -z0), R()))
    add(model, sw_plc, "latchSwitchSet_switch")
    zh = v["capH"] - v["holeZ"]
    yo = -(v["swGap"] + v["wall"])
    for k in ("hole1", "hole2"):                                     # M2 from the back wall, nut in front
        add(m2, P(V(v[k], yo, zh), R(V(0, 0, 1), V(0, 1, 0))), "latchSwitchSet_m2")
    m3 = doc.getObject("hw_M3x12")
    if m3:
        ym = v["swT"] + v["swGap"] + v["wall"] + v["flangeL"] / 2
        for sg in (-1, 1):
            add(m3, P(V(v["swL"] / 2 + sg * v["m3Space"] / 2, ym, v["capH"]), R(V(1, 0, 0), 180)), "latchSwitchSet_m3")
    plc = P(V(v["swX"], v["swY"], v["bridgeTop"]), R())
    l = doc.addObject("App::Link", "latchSwitchLink")
    l.Label = "latchSwitchLink"
    l.LinkedObject = part
    l.Placement = plc
    LA.addObject(l)
    doc.recompute()
    j = jg.newObject("App::FeaturePython", "Joint")
    JointObject.Joint(j, JointObject.JointTypes.index("Fixed"))
    if App.GuiUp:
        JointObject.ViewProviderJoint(j.ViewObject)
    j.Label = "latchSwitchToBridge"
    j.Detach1 = j.Detach2 = True
    j.Placement1, j.Placement2 = P(), br.Placement.inverse().multiply(plc)
    j.Reference1 = [l, ["latchSwitchSet_cap.Edge1"] * 2]
    j.Reference2 = [br, ["Edge1", "Edge1"]]
    j.Placement1, j.Placement2 = P(), br.Placement.inverse().multiply(plc)
    l.Placement = plc
    hide(j)
    doc.recompute()
    res = LA.solve()
    doc.recompute()
    return LA, l, res, (l.Placement.Base - plc.Base).Length


def checks(doc, LA, link, v):
    """Overlaps with the rest of the launcher, the roller over the carriage, and a carriage sweep through the click."""
    car = [o for o in LA.Group if o.Label == "carriage001"][0]
    part = link.LinkedObject
    pieces = [(c.LinkedObject.Label, Part.getShape(c.LinkedObject).transformed(c.Placement.toMatrix())
               .transformed(link.Placement.toMatrix())) for c in part.Group]
    # the model App::Part: getShape includes its own placement; use the link chain without it
    sw = [c for c in part.Group if c.Name.startswith("latchSwitchSet_switch")][0]
    swshape = Part.makeCompound([k.Shape for k in sw.LinkedObject.Group if hasattr(k, "Shape") and not k.Shape.isNull()])
    swshape = swshape.transformed(sw.Placement.toMatrix()).transformed(link.Placement.toMatrix())
    pieces = [(n, s) for n, s in pieces if not n.startswith(MODEL)] + [("KW12-3", swshape)]
    for n, s in pieces:
        hits = []
        for o in LA.Group:
            if o.TypeId != "App::Link" or o == link:
                continue
            os_ = o.Shape
            if s.BoundBox.intersect(os_.BoundBox):
                vol = s.common(os_).Volume
                if vol > 0.05:
                    hits.append(f"{o.Label} {vol:.1f} mm3")
        print(f"  {n}: overlaps at the latched carriage {hits or 'none'}")
    rb = swshape.BoundBox
    print(f"  switch lowest point z {rb.ZMin:.2f}; latched carriage top {v['carriageTop']:.2f}; bridge underside "
          f"{v['bridgeUnder']:.2f}")
    # roller footprint on the carriage top: is the carriage solid under it?
    probe = Part.makeBox(rb.XLength, 3, 2, V(rb.XMin, 0, v["carriageTop"] - 2))
    roller = [k for k in sw.LinkedObject.Group if k.Label == "Roldana"]
    if roller:
        rs = roller[0].Shape.transformed(sw.Placement.toMatrix()).transformed(link.Placement.toMatrix()).BoundBox
        probe = Part.makeBox(rs.XLength, rs.YLength, 2, V(rs.XMin, rs.YMin, v["carriageTop"] - 2))
        print(f"  roller at x {rs.XMin:.1f}..{rs.XMax:.1f}, y {rs.YMin:.1f}..{rs.YMax:.1f}: carriage top under it "
              f"{100 * car.Shape.common(probe).Volume / probe.Volume:.0f} % solid")
    corpo = [k for k in sw.LinkedObject.Group if k.Label == "Corpo"]
    fixed = [s for n, s in pieces if n not in ("KW12-3",)]
    if corpo:
        fixed.append(corpo[0].Shape.transformed(sw.Placement.toMatrix()).transformed(link.Placement.toMatrix()))
    fixed = Part.makeCompound(fixed)
    room = v["bridgeUnder"] - v["carriageTop"]
    for dz in [k * 0.5 for k in range(int(room * 2) + 1)]:           # carriage pulled up past the latch
        moved = car.Shape.transformed(P(V(0, 0, dz), R()).toMatrix())
        print(f"    carriage +{dz:.1f} mm: lever pushed {max(0.0, v['carriageTop'] + dz - rb.ZMin):.1f} mm,"
              f" carriage x (switch body, cap, screws) {moved.common(fixed).Volume:.1f} mm3")


def cleanup(doc):
    LA = [o for o in doc.Objects if o.TypeId == "Assembly::AssemblyObject" and o.Label == "LauncherAssembly"][0]
    jg = [g for g in LA.Group if g.TypeId == "Assembly::JointGroup"][0]
    for j in [j for j in jg.Group if j.Label.startswith("latchSwitchToBridge")]:
        doc.removeObject(j.Name)
    for o in [o for o in LA.Group if o.TypeId == "App::Link" and o.Name.startswith("latchSwitch")]:
        for j in list(jg.Group):
            if any(getattr(j, f"Reference{k}", None) and getattr(j, f"Reference{k}")[0] == o for k in (1, 2)):
                doc.removeObject(j.Name)
        doc.removeObject(o.Name)
    part = doc.getObject("latchSwitchSet")
    if part:
        for c in list(part.Group):
            doc.removeObject(c.Name)
        doc.removeObject(part.Name)
    for n in ("latchSwitchSlot", "latchSwitchSlotSketch"):
        o = doc.getObject(n)
        if o:
            body = next((p for p in o.InList if p.TypeId == "PartDesign::Body"), None)
            if body:                                                # re-links the feature chain + Tip
                body.removeObject(o)
            doc.removeObject(n)
    for n in ("latchSwitchCap", "latchScrewM2"):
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
    fv = {a: float(fs.get(a)) for a in ("M3_clear", "M3_tap", "M2_clear", "M2_d", "M2_headD", "M2_headH")}
    cleanup(doc)
    LA = [o for o in doc.Objects if o.TypeId == "Assembly::AssemblyObject" and o.Label == "LauncherAssembly"][0]
    model, measured, mframe = read_model(doc, LA)
    sh, v = sheet(doc, measured)
    grp = doc.getObject("hexElectronics") or doc.addObject("App::DocumentObjectGroup", "hexElectronics")
    grp.addObject(sh)
    cap, m2 = make_cap(doc, grp, v, fv), make_m2(doc, grp, fv)
    hide(cap), hide(m2)
    doc.recompute()
    for o in (cap, m2):
        if o.Shape.isNull() or not o.Shape.isValid() or len(o.Shape.Solids) != 1:
            raise RuntimeError(f"{o.Label} did not build as one solid")
    hide(model)
    cut, expect, nsol = bridge_feature(doc, v, fv)                 # the bridge first, then the joint to it
    LA, link, res, moved = build(doc, grp, model, mframe, cap, m2, v)
    bb = cap.Shape.BoundBox
    print(f"switch from the model: {v['swL']} x {v['swT']} x {v['swH']} mm, roller {v['rollerLow']} above the base, "
          f"holes at {v['hole1']:.2f} / {v['hole2']:.2f}, {v['holeZ']:.2f} up")
    print(f"cap {bb.XLength:.1f} x {bb.YLength:.1f} x {bb.ZLength:.1f} mm; switch base at z {v['zBase']:.2f} "
          f"({v['capH']:.2f} above the bridge top)")
    print(f"LauncherAssembly solve {res}, switch moved {moved:.3f} mm")
    print(f"bridge: `latchSwitchSlot` removed {cut:.0f} mm3 (notch + 2 pilots should take {expect:.0f}); "
          f"bridge is {nsol} solid{'s: CUT IN TWO' if nsol != 1 else ' (one piece)'}")
    checks(doc, LA, link, v)
    fx = refresh_refs(doc)
    if fx:
        print(f"re-pointed lost references (parts kept in place): {fx}")
    print("done: check it and save" if App.GuiUp else "headless dry run: nothing saved")


main()
