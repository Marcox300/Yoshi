"""
Hexapod legs (N20 on the crank) in jordan.FCStd: makes the mounts and the leg hardware, uses the teammate's leg parts.

    To build: in the GUI open jordan.FCStd, Macro > Macros... > build_hexapod_mounts.py > Execute, check, save.
    FreeCADCmd build_hexapod_mounts.py           # headless: build + checks (solve, parts list, sweep), NOT saved
    JORDAN=/other/copy.FCStd FreeCADCmd build_hexapod_mounts.py   # same on another file
    REIMPORT=1 ...                               # copy the teammate parts in again (newer version)
    TEAM=/other/folder REIMPORT=1 ...
    SWEEP=0 ...                                  # skip the collision sweep (~1 min)
Only the GUI run saves: a headless build has no view providers for what it creates (joints without their GUI part,
every PartDesign feature left visible, no colours), and pasting the old GuiDocument.xml back does not match the
new objects, so the file opened in the GUI looks broken.

Teammate parts (soporte, rotacion, pierna1, pierna2, uniones, conector, anilla) are copies inside this file, with their
own sketches and features, unchanged. They are found by label wherever you keep them; only when missing (or REIMPORT=1)
they are copied from models/cad/design_parts/diametro4_3 into HexLegs/Marco. Nothing outside jordan.FCStd is referenced.

Sheets (all sketches fully constrained and bound to them):
  fasteners   screw / nut table for the whole robot (one row per size: clearance, pilot, head, nut, nut trap ...).
              Created once, never overwritten: edit it freely, other parts of the robot reference it too.
  hexMounts   leg mount dimensions + a parts list generated from the model. Values you change are kept on re-runs.

What the script makes (each re-run rebuilds these, in the folders where you keep them):
  legPlate      soporte (binder) + N20 face (bushing hole, 2 M1.6 counterbored) + pivots opened to M4 clearance
                + 2 M3 bracket screws counterbored in the outer face (the crank sweeps over them)
  legCrank      rotacion (binder) + N20 D-hole + M3 pilot in the crank-pin end (cap screw + anilla washer)
                + (crankGrub = 1) radial M2 hole for a grub screw that clamps the shaft's flat
  legMount      L-bracket: leaf bolted to the plate (2 M3), flange on the base (2 M3), gusset
  legPlateL / legMountL   left-hand plate and bracket (same sketches and sheet values, z mirrored)
  Hardware/     screws and nuts as simple bodies driven by `fasteners` (button / pan head, nyloc, hex nut)
  Sets/         one App::Part per rigid group: the printed part + the screws, nuts and anillas fixed to it
                (frame R/L = plate + bracket + pivot bolts + spacers; crank; middle leg; rear leg; front leg)
BaseAssembly: the sets are linked in, 12 joints per side (all hidden): frame->base, N20->frame, 10 revolutes.
Hardware rides inside its set, so it adds no joints; spacers are real anillas inside the sets.

Frames: BaseAssembly X = robot right (-y), Y = forward, Z = up. Plate / mount bodies use the soporte's own frame
(x along the plate, rear pivot at 0; y up; z = thickness, outward on the right side).
"""
import math
import os
import re
from collections import Counter

import FreeCAD as App
import Part
import Sketcher

V = App.Vector
P = App.Placement
R = App.Rotation
HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in dir() else os.getcwd()
TEAM = os.environ.get("TEAM") or os.path.join(HERE, "..", "..", "..", "models", "cad", "design_parts", "diametro4_3")
SHEET = "hexMounts"
E = lambda a: f"{SHEET}.{a}"
FAST = "fasteners"
F = lambda a: f"{FAST}.{a}"

# ------------------------------------------------------------------ fastener table (whole robot)
FAST_COLS = [("d", "nominal Ø"), ("clear", "clearance hole"), ("tap", "pilot: the screw cuts its own thread in the plastic"),
             ("headD", "head Ø"), ("headH", "head height"), ("nutAF", "hex nut across flats (ISO 4032)"),
             ("nutH", "hex nut height"), ("nylocH", "nyloc nut height (ISO 10511)"),
             ("trapD", "nut trap: hexagon corner-to-corner Ø"), ("trapH", "nut trap depth")]
FAST_ROWS = [   # alias prefix, name, values in FAST_COLS order (None = not used)
    ("M1_6", "M1.6 pan head ISO 7045", [1.6, 1.8, 1.3, 3.2, 1.3, 3.2, 1.3, None, 3.9, 1.4]),
    ("M2", "M2 pan head ISO 7045", [2.0, 2.4, 1.8, 4.0, 1.6, 4.0, 1.6, None, 4.8, 1.7]),
    ("M2_2", "M2.2 self-tapping (SG90 screws)", [2.2, 2.42, 1.95, 4.2, 1.6, None, None, None, None, None]),
    ("M3", "M3 button head ISO 7380", [3.0, 3.4, 2.5, 5.7, 1.65, 5.5, 2.4, 4.0, 6.6, 2.5]),
    ("M4", "M4 button head ISO 7380", [4.0, 4.3, 3.3, 7.6, 2.2, 7.0, 3.2, 5.0, 8.3, 3.3]),
    ("M5", "M5 button head ISO 7380", [5.0, 5.5, 4.2, 9.5, 2.75, 8.0, 4.7, 5.0, 9.5, 4.8]),
]
FAST_EXTRA = [("headTol", 0.4, "counterbore Ø = headD + headTol"),
              ("headDepthTol", 0.2, "counterbore depth = headH + headDepthTol"),
              ("steelDensity", 7.85, "g/cm3: hardware mass for the sim")]
STD_LEN = (3, 4, 5, 6, 8, 10, 12, 16, 20, 25, 30, 35, 40, 45, 50)
SMALL = ("M1_6", "M2", "M2_2")          # pan heads

# ------------------------------------------------------------------ leg mount parameters
# alias, value or =formula, note.   "read" values are measured from the parts every run
PARAMS = [
    ("# from the teammate parts (read by the script on every run, do not edit)", None, ""),
    ("crankX", "read", "soporte: crank axle (N20) x"),
    ("rearX", "read", "soporte: rear leg pivot x"),
    ("frontX", "read", "soporte: front leg pivot x"),
    ("rockerX", "read", "soporte: middle-leg rocker pivot x"),
    ("rockerZ", "read", "soporte: middle-leg rocker pivot height"),
    ("crankR", "read", "rotacion: crank pin radius"),
    ("pinLen", "read", "rotacion: crank pin end, from the crank's plate side"),
    ("discR", "read", "rotacion: crank disc radius"),
    ("legHalf", "read", "pierna1: pivot -> top hole (= pivot -> foot)"),
    ("midLen", "read", "pierna2: crank pin -> rocker hole (= crank pin -> foot)"),
    ("linkLen", "read", "uniones: leg top -> crank pin"),
    ("rockerLen", "read", "conector: pivot -> middle leg"),
    ("footR", "read", "rounded foot end radius"),
    ("thick", "read", "part thickness (= anilla thickness)"),
    ("baseThick", "read", "base plate thickness at the bracket holes"),
    ("# stack along the pins: anillas between the plate and a part (one anilla = one part thickness)", None, ""),
    ("legLayer", 3.0, "anillas under the front/rear legs"),
    ("rockerLayer", 2.0, "anillas under the middle-leg rocker"),
    ("# N20 (with encoder). Screws: fasteners.M1_6_*", None, ""),
    ("n20HoleD", 4.4, "bushing hole through the plate"),
    ("n20ScrewSpacing", 9.0, "M1.6 holes in the gearbox face, along its 12 mm side (here along the bar). Check with calipers"),
    ("n20ShaftD", 3.1, "D-hole for the 3 mm shaft"),
    ("n20Flat", 1.05, "D-hole flat, from the centre"),
    ("hubFillD", 5.0, "fills the teammate's Ø4 crank hole before cutting the D-hole"),
    ("n20Boss", 0.75, "bushing standing out of the gearbox face (sits inside n20HoleD)"),
    ("n20Shaft", 9.0, "shaft beyond the bushing (N20 model); plate + crank use 8 - n20Boss, trim the rest"),
    ("n20Screw", 5.0, "M1.6 screw length (2.5 mm into the gearbox: longer ones can reach the gears)"),
    ("# feet: silicone tube 4 x 6 (ID x OD) slit lengthwise, pushed onto the rounded foot edge, a drop of CA", None, ""),
    ("footSleeve", 1.0, "1 = model the sleeves on the 6 feet, 0 = bare feet"),
    ("tubeWall", 1.0, "tube wall = how much the sleeve adds to the foot radius"),
    ("tubeCover", 2.0, "how far the slit tube reaches onto the leg faces"),
    ("# crank pin cap: M3 into a pilot in the pin end, an anilla as washer", None, ""),
    ("capEngage", 8.0, "M3 thread length inside the pin"),
    ("capDepth", 10.0, "pilot hole depth"),
    ("# crank grub screw: M2 set screw through the crank disc's edge onto the shaft flat (holds it on the shaft)", None, ""),
    ("crankGrub", 1.0, "1 = add the grub screw hole + screw, 0 = leave it out (glue / press fit instead)"),
    ("grubLen", 8.0, "grub screw length; from the flat it ends this far out (disc edge at discR)"),
    ("# mounting on the robot", None, ""),
    ("plateInnerY", 94.0, "plate inner face from the robot centre (N20 + encoder ~34 mm must clear the wedge at 56)"),
    ("axleX", 0.0, "crank axle, robot x (forward)"),
    ("axleHeight", 46.0, "crank axle above the floor (front/rear feet reach the skid bottoms)"),
    ("baseTop", 22.0, "top of the base plate above the floor"),
    ("plateCentreY", "read", "robot x = 0 in BaseAssembly Y (measured from the base)"),
    ("baseHoleX", 64.0, "existing M3 holes in the base (old side plates): |X|"),
    ("baseHoleY1", 8.0, "... rear hole, BaseAssembly Y"),
    ("baseHoleY2", 24.0, "... front hole, BaseAssembly Y"),
    ("mountMargin", 5.0, "bracket beyond the screw holes"),
    ("leafTop", 6.0, "bracket leaf top, above the crank axle (bolts to the soporte bar at height 0)"),
    ("gussetL", 18.0, "gusset length along the flange"),
    ("gussetH", 14.0, "gusset height up the leaf"),
    ("gussetT", 3.0, "gusset thickness"),
    ("# derived (formulas)", None, ""),
    ("tabBottom", "=baseTop - axleHeight", "flange underside, height from the crank axle"),
    ("axleY", "=axleX + plateCentreY", "crank axle, BaseAssembly Y"),
    ("holeX1", "=crankX + baseHoleY1 - axleY", "rear screw column, soporte x"),
    ("holeX2", "=crankX + baseHoleY2 - axleY", "front screw column, soporte x"),
    ("mountX1", "=holeX1 - mountMargin", "bracket rear edge"),
    ("mountX2", "=holeX2 + mountMargin", "bracket front edge"),
    ("flangeLen", "=plateInnerY - baseHoleX + 6", "flange from the plate inner face to past the base holes"),
    ("holeIn", "=plateInnerY - baseHoleX", "base holes, inward from the plate inner face"),
    ("gussetX", "=(holeX1 + holeX2) / 2", "gusset between the two columns"),
]
OWNED = ("legPlate", "legPlateL", "legCrank", "legMount", "legMountL", "soporteBinder", "soporteBinderL", "rotacionBinder",
         "legPlateMirrored", "legMountMirrored")                  # (the last two: older builds)
TEAM_PARTS = ("soporte", "rotacion", "pierna1", "pierna2", "uniones", "conector", "anilla")
LAYER = dict(crank=1, link_front=2, link_rear=3)
# this script's assembly links / joints (other macros use hxDriver*, hxPowerSwitch: never touch those)
OURS = ("hxFrame", "hxCrank", "hxMiddle", "hxRocker", "hxLinkRear", "hxLinkFront", "hxLegRear", "hxLegFront",
        "hxMount", "hxPlate", "hxSpacer", "hxN20")                   # (last four: older builds)


def ours(label):
    return label.startswith(OURS)


def hide(o):
    o.Visibility = False
    if App.GuiUp:
        o.ViewObject.Visibility = False


# ------------------------------------------------------------------ sketch helper
class SK:
    """Fully constrained sketch builder; value constraints can be named and bound to a sheet."""

    def __init__(self, body, name, plane, offset_expr=None, offset=0.0):
        self.s = body.newObject("Sketcher::SketchObject", name)
        feat = [f for f in body.Origin.OriginFeatures if f.Role == plane][0]
        self.s.AttachmentSupport = [(feat, "")]
        self.s.MapMode = "FlatFace"
        if offset_expr:
            self.s.AttachmentOffset = P(V(0, 0, offset), R())
            self.s.setExpression("AttachmentOffset.Base.z", offset_expr)
        self.s.Visibility = False

    def line(self, a, b):
        return self.s.addGeometry(Part.LineSegment(V(a[0], a[1], 0), V(b[0], b[1], 0)), False)

    def arc(self, c, r, a0, a1):
        return self.s.addGeometry(Part.ArcOfCircle(Part.Circle(V(c[0], c[1], 0), V(0, 0, 1), r), a0, a1), False)

    def circle(self, c, r):
        return self.s.addGeometry(Part.Circle(V(c[0], c[1], 0), V(0, 0, 1), r), False)

    def con(self, c, name=None, expr=None):
        i = self.s.addConstraint(c)
        if name:
            self.s.renameConstraint(i, name)
            if expr:
                self.s.setExpression(f"Constraints.{name}", expr)
        return i

    # signed coordinate of a point; expr gives the signed value, negative ones flip the constraint; 0 -> on the axis
    def dx(self, g, pos, val, name=None, expr=None):
        if abs(val) < 1e-9:
            return self.con(Sketcher.Constraint("PointOnObject", g, pos, -2))
        if val > 0:
            return self.con(Sketcher.Constraint("DistanceX", -1, 1, g, pos, val), name, expr)
        return self.con(Sketcher.Constraint("DistanceX", g, pos, -1, 1, -val), name, expr and f"-({expr})")

    def dy(self, g, pos, val, name=None, expr=None):
        if abs(val) < 1e-9:
            return self.con(Sketcher.Constraint("PointOnObject", g, pos, -1))
        if val > 0:
            return self.con(Sketcher.Constraint("DistanceY", -1, 1, g, pos, val), name, expr)
        return self.con(Sketcher.Constraint("DistanceY", g, pos, -1, 1, -val), name, expr and f"-({expr})")

    def hole(self, c, d, ex=None, ey=None, ed=None, tag=""):
        g = self.circle(c, d / 2)
        self.dx(g, 3, c[0], ex and f"x{tag}", ex)
        self.dy(g, 3, c[1], ey and f"y{tag}", ey)
        self.con(Sketcher.Constraint("Diameter", g, d), ed and f"d{tag}", ed)
        return g

    def rect(self, x0, y0, x1, y1, ex=(None,) * 4, tag=""):
        l = [self.line((x0, y0), (x1, y0)), self.line((x1, y0), (x1, y1)),
             self.line((x1, y1), (x0, y1)), self.line((x0, y1), (x0, y0))]
        for i in range(4):
            self.con(Sketcher.Constraint("Coincident", l[i], 2, l[(i + 1) % 4], 1))
        self.con(Sketcher.Constraint("Horizontal", l[0]))
        self.con(Sketcher.Constraint("Horizontal", l[2]))
        self.con(Sketcher.Constraint("Vertical", l[1]))
        self.con(Sketcher.Constraint("Vertical", l[3]))
        self.dx(l[0], 1, x0, ex[0] and f"x0{tag}", ex[0])
        self.dy(l[0], 1, y0, ex[1] and f"y0{tag}", ex[1])
        self.dx(l[1], 2, x1, ex[2] and f"x1{tag}", ex[2])
        self.dy(l[1], 2, y1, ex[3] and f"y1{tag}", ex[3])

    def check(self, label):
        self.s.recompute()
        if not self.s.FullyConstrained:
            raise RuntimeError(f"{label}: sketch {self.s.Name} is not fully constrained")


def pad(b, sk, name, expr=None, length=4.0, symmetric=False, reversed_=False):
    f = b.newObject("PartDesign::Pad", name)
    f.Profile = sk.s
    f.Length = length
    if expr:
        f.setExpression("Length", expr)
    if symmetric:
        f.SideType = "Symmetric"
    f.Reversed = reversed_
    f.Refine = True
    return f


def pocket(b, sk, name, depth_expr=None, reversed_=False):
    """Through all both ways, or depth_expr deep into the body (against the sketch normal, or along it if reversed_)."""
    f = b.newObject("PartDesign::Pocket", name)
    f.Profile = sk.s
    if depth_expr:
        f.Type = "Length"
        f.Length = 1.0
        f.setExpression("Length", depth_expr)
        f.Reversed = reversed_
    else:
        f.Type = "ThroughAll"
        f.SideType = "Symmetric"      # cut both ways from the sketch plane
    f.Refine = True
    return f


# ------------------------------------------------------------------ sheets
def ensure_fasteners(doc):
    """The robot-wide fastener table. Created once; on later runs only missing entries are added."""
    sh = doc.getObject(FAST)
    if sh is None:
        sh = doc.addObject("Spreadsheet::Sheet", FAST)
        sh.set("A1", "size")
        for k, (col, note) in enumerate(FAST_COLS):
            sh.set(f"{chr(66 + k)}1", col)
            sh.set(f"{chr(66 + k)}2", "'" + note)
        sh.set(f"{chr(66 + len(FAST_COLS))}1", "alias = <size>_<column>, e.g. fasteners.M3_clear")
    used = lambda a: bool(sh.getCellFromAlias(a))
    row = 3
    while sh.getContents(f"A{row}"):
        row += 1
    for pre, name, vals in FAST_ROWS:
        todo = [(k, x) for k, x in enumerate(vals) if x is not None and not used(f"{pre}_{FAST_COLS[k][0]}")]
        if not todo:
            continue
        sh.set(f"A{row}", "'" + name)
        for k, x in todo:
            cell = f"{chr(66 + k)}{row}"
            sh.set(cell, str(x))
            sh.setAlias(cell, f"{pre}_{FAST_COLS[k][0]}")
        row += 1
    for alias, x, note in FAST_EXTRA:
        if used(alias):
            continue
        row += 1
        sh.set(f"A{row}", "'" + alias)
        sh.set(f"B{row}", str(x))
        sh.setAlias(f"B{row}", alias)
        sh.set(f"C{row}", "'" + note)
    doc.recompute()
    fv = {}
    for pre, _, vals in FAST_ROWS:
        for k, x in enumerate(vals):
            a = f"{pre}_{FAST_COLS[k][0]}"
            if used(a):
                fv[a] = float(sh.get(a))
    for alias, _, _ in FAST_EXTRA:
        fv[alias] = float(sh.get(alias))
    return sh, fv


def make_sheet(doc, home, measured, kept):
    sh = doc.addObject("Spreadsheet::Sheet", SHEET)
    home.addObject(sh)
    for col, txt in (("A1", "parameter"), ("B1", "value (mm / count)"), ("C1", "what it is")):
        sh.set(col, txt)
    for row, (alias, val, note) in enumerate(PARAMS, start=2):
        sh.set(f"A{row}", "'" + alias)
        if val is None:
            continue
        if val == "read":
            cell = str(measured.get(alias, 0.0))
        elif isinstance(val, str):
            cell = val
        else:
            cell = kept.get(alias, str(val))           # your edits survive a re-run
        sh.set(f"B{row}", cell)
        sh.setAlias(f"B{row}", alias)
        sh.set(f"C{row}", "'" + note)
    doc.recompute()
    return sh


def kept_values(doc):
    sh = doc.getObject(SHEET) or doc.getObject("hexParams")
    if sh is None:
        return {}
    out = {}
    for alias, val, _ in PARAMS:
        if isinstance(val, float) and sh.getCellFromAlias(alias):
            c = sh.getContents(sh.getCellFromAlias(alias))
            if c and not c.startswith("="):
                out[alias] = c
    return out


def values(sh):
    return {a: float(sh.get(a)) for a, val, _ in PARAMS if val is not None}


def write_bom(sh, counts, notes):
    row = len(PARAMS) + 3
    sh.set(f"A{row}", "'# parts list, whole robot (counted from the assembly on every run)")
    for name, n in sorted(counts.items(), key=lambda kv: (notes.get(kv[0], "z"), kv[0])):
        row += 1
        alias = "bom_" + re.sub(r"\W", "_", name)
        sh.set(f"A{row}", "'" + name)
        sh.set(f"B{row}", str(n))
        sh.setAlias(f"B{row}", alias)
        sh.set(f"C{row}", "'" + notes.get(name, ""))


# ------------------------------------------------------------------ teammate parts
def find_team(doc):
    found = {}
    for n in TEAM_PARTS:
        b = [o for o in doc.getObjectsByLabel(n) if o.TypeId == "PartDesign::Body"]
        if b:
            found[n] = b[0]
    return found


def import_team(doc, grp):
    """Copy the teammate bodies (with their sketches and features) into this document; nothing stays linked."""
    out = {}
    for n in TEAM_PARTS:
        path = os.path.abspath(os.path.join(TEAM, n + ".FCStd"))
        src = App.openDocument(path, hidden=True)
        body = [o for o in src.Objects if o.TypeId == "PartDesign::Body"][0]
        cp = doc.copyObject(body, True)
        cp = cp[0] if isinstance(cp, (list, tuple)) else cp
        cp.Label = n
        grp.addObject(cp)
        out[n] = cp
        App.closeDocument(src.Name)
    doc.recompute()
    return out


def circles(body, r, tol=0.03):
    """Centres (x, y) of the circular edges of radius r in a body, rounded, unique."""
    pts = set()
    for e in body.Shape.Edges:
        c = e.Curve
        if c.TypeId in ("Part::GeomCircle",) and abs(c.Radius - r) < tol:
            pts.add((round(c.Center.x, 2), round(c.Center.y, 2)))
    return sorted(pts)


def read_team(t):
    """Linkage numbers measured from the teammate parts."""
    sop = circles(t["soporte"], 2.0)                          # 4 pivot holes, all on Ø4
    ys0 = sorted(p for p in sop if abs(p[1]) < 0.01)          # rear, crank, front on the bar
    rocker = [p for p in sop if abs(p[1]) > 0.01][0]
    boss = circles(t["rotacion"], 4.0)                        # crank pin boss
    hole = lambda b, r: [p[0] for p in circles(t[b], r)]
    bb = t["soporte"].Shape.BoundBox
    return dict(rearX=ys0[0][0], crankX=ys0[1][0], frontX=ys0[2][0], rockerX=rocker[0], rockerZ=rocker[1],
                crankR=abs(boss[0][0]), pinLen=round(t["rotacion"].Shape.BoundBox.ZMax, 3),
                discR=round(t["rotacion"].Shape.BoundBox.YMax, 3),
                legHalf=max(hole("pierna1", 2.15)), midLen=max(hole("pierna2", 2.15)),
                linkLen=max(hole("uniones", 4.12)), rockerLen=max(hole("conector", 2.15)),
                footR=foot_r(t["pierna1"]), thick=round(bb.ZLength, 3))


def foot_r(body):
    """Radius of the leg's rounded foot end (the end arc on the -x side)."""
    rs = [e.Curve.Radius for e in body.Shape.Edges
          if e.Curve.TypeId == "Part::GeomCircle" and e.Curve.Center.x < -20 and e.Curve.Radius > 2.5]
    return round(min(rs), 3)


def binder(doc, grp, name, src):
    b = doc.addObject("PartDesign::SubShapeBinder", name)
    b.Support = [(src, ("",))]
    hide(b)
    grp.addObject(b)
    return b


# ------------------------------------------------------------------ printed parts
def make_plate(doc, homes, t, v, sg=1):
    """sg = 1: right plate, outer face at z = thick. sg = -1: left-hand plate, same soporte (z 0..thick) with the
    counterbores in the z = 0 face (the outer face on the left); its set places it at z -thick..0."""
    name, bname = ("legPlate", "soporteBinder") if sg > 0 else ("legPlateL", "soporteBinderL")
    b = doc.addObject("PartDesign::Body", name)
    homes(name).addObject(b)
    b.BaseFeature = binder(doc, homes(bname), bname, t["soporte"])
    outer = (E("thick"), v["thick"]) if sg > 0 else (None, 0.0)
    cx, o = v["crankX"], v["n20ScrewSpacing"] / 2
    sx = lambda sgn: f"{E('crankX')} {sgn} {E('n20ScrewSpacing')} / 2"
    s = SK(b, "n20Face", "XY_Plane")                                  # N20 bushing hole + 2 M1.6 along the bar
    s.hole((cx, 0), v["n20HoleD"], E("crankX"), None, E("n20HoleD"), "Shaft")
    s.hole((cx - o, 0), 1.8, sx("-"), None, F("M1_6_clear"), "S1")
    s.hole((cx + o, 0), 1.8, sx("+"), None, F("M1_6_clear"), "S2")
    s.check("legPlate N20")
    pocket(b, s, "n20FaceCut")
    cb = lambda size: f"{F(size + '_headD')} + {F('headTol')}"
    cd = lambda size: f"{F(size + '_headH')} + {F('headDepthTol')}"
    s = SK(b, "n20Heads", "XY_Plane", *outer)                           # screw heads sunk in the outer face
    s.hole((cx - o, 0), 3.6, sx("-"), None, cb("M1_6"), "H1")
    s.hole((cx + o, 0), 3.6, sx("+"), None, cb("M1_6"), "H2")
    s.check("legPlate N20 heads")
    pocket(b, s, "n20HeadsCut", cd("M1_6"), sg < 0)
    s = SK(b, "mountScrews", "XY_Plane")                              # bracket screws through the bar
    s.hole((v["holeX1"], 0), 3.4, E("holeX1"), None, F("M3_clear"), "1")
    s.hole((v["holeX2"], 0), 3.4, E("holeX2"), None, F("M3_clear"), "2")
    s.check("legPlate mount screws")
    pocket(b, s, "mountScrewsCut")
    s = SK(b, "mountHeads", "XY_Plane", *outer)                         # ...heads sunk: the crank pin sweeps here
    s.hole((v["holeX1"], 0), 6.1, E("holeX1"), None, cb("M3"), "1")
    s.hole((v["holeX2"], 0), 6.1, E("holeX2"), None, cb("M3"), "2")
    s.check("legPlate mount heads")
    pocket(b, s, "mountHeadsCut", cd("M3"), sg < 0)
    s = SK(b, "pivots", "XY_Plane")                                   # soporte's Ø4 pivots -> M4 clearance
    s.hole((v["rearX"], 0), 4.3, E("rearX"), None, F("M4_clear"), "A")
    s.hole((v["frontX"], 0), 4.3, E("frontX"), None, F("M4_clear"), "B")
    s.hole((v["rockerX"], v["rockerZ"]), 4.3, E("rockerX"), E("rockerZ"), F("M4_clear"), "D")
    s.check("legPlate pivots")
    pocket(b, s, "pivotsCut")
    return b


def make_crank(doc, homes, t, v):
    b = doc.addObject("PartDesign::Body", "legCrank")
    homes("legCrank").addObject(b)
    b.BaseFeature = binder(doc, homes("rotacionBinder"), "rotacionBinder", t["rotacion"])
    s = SK(b, "hubFill", "XY_Plane")                                  # close the Ø4 hole...
    g = s.circle((0, 0), v["hubFillD"] / 2)
    s.con(Sketcher.Constraint("Coincident", g, 3, -1, 1))
    s.con(Sketcher.Constraint("Diameter", g, v["hubFillD"]), "hubFillD", E("hubFillD"))
    s.check("legCrank fill")
    pad(b, s, "hubFillPad", E("thick"))
    s = SK(b, "shaftD", "XY_Plane")                                   # ...and cut the N20 D-hole
    rr, fl = v["n20ShaftD"] / 2, v["n20Flat"]
    af = math.asin(fl / rr)
    arc = s.arc((0, 0), rr, math.pi - af, 2 * math.pi + af)
    ln = s.line((rr * math.cos(af), fl), (-rr * math.cos(af), fl))
    s.con(Sketcher.Constraint("Coincident", arc, 3, -1, 1))
    s.con(Sketcher.Constraint("Diameter", arc, 2 * rr), "n20ShaftD", E("n20ShaftD"))
    s.con(Sketcher.Constraint("Coincident", arc, 2, ln, 1))
    s.con(Sketcher.Constraint("Coincident", ln, 2, arc, 1))
    s.con(Sketcher.Constraint("Horizontal", ln))
    s.dy(ln, 1, fl, "n20Flat", E("n20Flat"))
    s.check("legCrank D")
    pocket(b, s, "shaftCut")
    s = SK(b, "pinCap", "XY_Plane", E("pinLen"), v["pinLen"])         # M3 pilot in the crank-pin end
    s.hole((-v["crankR"], 0), 2.5, f"-{E('crankR')}", None, F("M3_tap"), "Cap")
    s.check("legCrank pin cap")
    pocket(b, s, "pinCapCut", E("capDepth"))
    if v["crankGrub"] > 0.5:
        # radial hole on +y (the D flat faces +y), in the middle of the disc thickness, from the edge to the flat.
        # Sketch on the XZ plane moved out to the disc edge: sketch x = x, sketch y = z.
        s = SK(b, "grubHole", "XZ_Plane", f"-{E('discR')}", -v["discR"])
        s.hole((0, v["thick"] / 2), 1.8, None, f"{E('thick')} / 2", F("M2_tap"), "Grub")
        s.check("legCrank grub hole")
        f = pocket(b, s, "grubHoleCut", f"{E('discR')} - {E('n20Flat')}")
        if abs(_cut_volume(b, f)) < 1.0:                       # cut went outward into air: turn it round
            f.Reversed = True
    return b


def _cut_volume(b, f):
    b.Document.recompute()
    return f.BaseFeature.Shape.Volume - f.Shape.Volume


def make_mount(doc, homes, v, sg=1):
    """L-bracket in the soporte frame: leaf against the plate's inner face (right: z -thick..0), flange on the base
    top going inward. sg = -1: the left-hand bracket (z mirrored)."""
    name = "legMount" if sg > 0 else "legMountL"
    b = doc.addObject("PartDesign::Body", name)
    homes(name).addObject(b)
    th, tb = v["thick"], v["tabBottom"]
    s = SK(b, "leaf", "XY_Plane", f"-{E('thick')}", -th) if sg > 0 else SK(b, "leaf", "XY_Plane")
    s.rect(v["mountX1"], tb, v["mountX2"], v["leafTop"], (E("mountX1"), E("tabBottom"), E("mountX2"), E("leafTop")), "Leaf")
    s.check("legMount leaf")
    pad(b, s, "leafPad", E("thick"))
    # flange: horizontal, on the plane y = tabBottom (XZ plane's normal is -y), going inward (-z)
    s = SK(b, "flange", "XZ_Plane", f"-{E('tabBottom')}", -tb)
    if sg > 0:
        s.rect(v["mountX1"], -v["flangeLen"], v["mountX2"], 0.0, (E("mountX1"), f"-{E('flangeLen')}", E("mountX2"), None), "Flange")
    else:
        s.rect(v["mountX1"], 0.0, v["mountX2"], v["flangeLen"], (E("mountX1"), None, E("mountX2"), E("flangeLen")), "Flange")
    s.check("legMount flange")
    pad(b, s, "flangePad", E("thick"), reversed_=True)                # up from the base top
    s = SK(b, "gusset", "YZ_Plane", E("gussetX"), v["gussetX"])       # sketch x = height, y = z (inward < 0)
    y0, z0, gl = tb + th, -sg * th, -sg * v["gussetL"]
    l1 = s.line((y0, z0), (y0, z0 + gl))
    l2 = s.line((y0, z0 + gl), (y0 + v["gussetH"], z0))
    l3 = s.line((y0 + v["gussetH"], z0), (y0, z0))
    for a, c in ((l1, l2), (l2, l3), (l3, l1)):
        s.con(Sketcher.Constraint("Coincident", a, 2, c, 1))
    s.con(Sketcher.Constraint("Vertical", l1))
    s.con(Sketcher.Constraint("Horizontal", l3))
    s.dx(l1, 1, y0, "flangeTop", f"{E('tabBottom')} + {E('thick')}")
    s.dy(l1, 1, z0, "leafInner", f"-{E('thick')}" if sg > 0 else E("thick"))
    pts = (2, 1) if sg > 0 else (1, 2)
    s.con(Sketcher.Constraint("DistanceY", l1, pts[0], l1, pts[1], v["gussetL"]), "gussetL", E("gussetL"))
    s.con(Sketcher.Constraint("DistanceX", l3, 2, l3, 1, v["gussetH"]), "gussetH", E("gussetH"))
    s.check("legMount gusset")
    pad(b, s, "gussetPad", E("gussetT"), symmetric=True)
    s = SK(b, "leafScrews", "XY_Plane")
    s.hole((v["holeX1"], 0), 3.4, E("holeX1"), None, F("M3_clear"), "1")
    s.hole((v["holeX2"], 0), 3.4, E("holeX2"), None, F("M3_clear"), "2")
    s.check("legMount leaf screws")
    pocket(b, s, "leafScrewsCut")
    s = SK(b, "baseScrews", "XZ_Plane", f"-{E('tabBottom')}", -tb)
    hy, ey = -sg * v["holeIn"], (f"-{E('holeIn')}" if sg > 0 else E("holeIn"))
    s.hole((v["holeX1"], hy), 3.4, E("holeX1"), ey, F("M3_clear"), "1")
    s.hole((v["holeX2"], hy), 3.4, E("holeX2"), ey, F("M3_clear"), "2")
    s.check("legMount base screws")
    pocket(b, s, "baseScrewsCut")
    return b


# ------------------------------------------------------------------ hardware (simple bodies driven by `fasteners`)
class Hardware:
    """Screw: head below z = 0, shank along +z. Nut: z 0..height, centred on the axis."""

    def __init__(self, doc, grp, fv):
        self.doc, self.grp, self.fv, self.cache = doc, grp, fv, {}

    def _body(self, name, label):
        b = self.doc.addObject("PartDesign::Body", name)
        b.Label = label
        self.grp.addObject(b)
        hide(b)
        return b

    def screw(self, size, need):
        L = next(x for x in STD_LEN if x >= need - 1e-6)
        key = ("screw", size, L)
        kept = self.doc.getObject(f"hw_{size}x{L}")
        if key not in self.cache and kept is not None:               # kept from the last run (other macros use it)
            self.cache[key] = kept
        if key not in self.cache:
            nm = size.replace("_", ".")
            b = self._body(f"hw_{size}x{L}", f"{nm}x{L} {'pan' if size in SMALL else 'button'} head")
            s = SK(b, "head", "XY_Plane")
            s.hole((0, 0), self.fv[f"{size}_headD"], None, None, F(f"{size}_headD"), "H")
            s.check(b.Label)
            pad(b, s, "headPad", F(f"{size}_headH"), reversed_=True)
            s = SK(b, "shank", "XY_Plane")
            s.hole((0, 0), self.fv[f"{size}_d"], None, None, F(f"{size}_d"), "S")
            s.check(b.Label)
            pad(b, s, "shankPad", length=float(L))
            self.cache[key] = b
        return self.cache[key]

    def grub(self, size, L):
        """Set screw (headless), z 0..L."""
        key = ("grub", size, L)
        if key not in self.cache:
            b = self._body(f"hw_Grub{size}x{L:g}", f"{size.replace('_', '.')}x{L:g} grub screw")
            s = SK(b, "body", "XY_Plane")
            s.hole((0, 0), self.fv[f"{size}_d"], None, None, F(f"{size}_d"), "G")
            s.check(b.Label)
            pad(b, s, "grubPad", length=float(L))
            self.cache[key] = b
        return self.cache[key]

    def nut(self, size, nyloc=False):
        key = ("nut", size, nyloc)
        if key not in self.cache:
            import ProfileLib.RegularPolygon as RP
            nm = size.replace("_", ".")
            b = self._body(f"hw_{'Nyloc' if nyloc else 'Nut'}{size}", f"{nm} {'nyloc' if nyloc else 'hex'} nut")
            s = SK(b, "hex", "XY_Plane")
            r0 = self.fv[f"{size}_nutAF"] / math.sqrt(3)
            RP.makeRegularPolygon(s.s, 6, V(0, 0, 0), V(r0, 0, 0), False)
            circ = [i for i, g in enumerate(s.s.Geometry) if g.TypeId == "Part::GeomCircle"][0]
            s.con(Sketcher.Constraint("Coincident", circ, 3, -1, 1))
            s.con(Sketcher.Constraint("Diameter", circ, 2 * r0), "corners", f"2 * {F(size + '_nutAF')} / sqrt(3)")
            s.con(Sketcher.Constraint("PointOnObject", 0, 1, -1))
            s.check(b.Label)
            pad(b, s, "nutPad", F(f"{size}_{'nylocH' if nyloc else 'nutH'}"))
            s = SK(b, "bore", "XY_Plane")
            s.hole((0, 0), self.fv[f"{size}_d"], None, None, F(f"{size}_d"), "B")
            s.check(b.Label)
            pocket(b, s, "borePocket")
            self.cache[key] = b
        return self.cache[key]


class SetBuilder:
    """An App::Part holding a printed part (at its origin) and the hardware fixed to it, placed by axis."""

    def __init__(self, doc, grp, name, main, mirror=False, main_plc=None):
        self.doc, self.mirror = doc, mirror
        self.part = doc.addObject("App::Part", name)
        grp.addObject(self.part)
        hide(self.part)
        self.add(main, name=f"{name}_main", plc=main_plc or P())

    def add(self, obj, pos=V(), axis=V(0, 0, 1), off=V(), name=None, plc=None):
        """Hardware by position + axis (mirrored in z for a left-hand set); printed parts by an explicit plc."""
        if plc is None:
            if self.mirror:
                pos, axis = V(pos.x, pos.y, -pos.z), V(axis.x, axis.y, -axis.z)
            plc = P(pos, R(V(0, 0, 1), axis)).multiply(P(off, R()))
        l = self.doc.addObject("App::Link", name or "hwLink")
        l.LinkedObject = obj
        l.Placement = plc
        self.part.addObject(l)
        return l


def make_sleeve(doc, grp, v):
    """Slit silicone tube on a foot: half ring round the foot centre (origin), on the far side from the leg (x < 0),
    radius footR + tubeWall, wrapping tubeCover onto both faces of the thick leg (z 0..thick)."""
    b = doc.addObject("PartDesign::Body", "footSleeve")
    b.Label = "foot sleeve (silicone tube 4x6, slit)"
    grp.addObject(b)
    hide(b)
    fr, w, c, th = v["footR"], v["tubeWall"], v["tubeCover"], v["thick"]
    s = SK(b, "outer", "XY_Plane", f"-{E('tubeWall')}", -w)
    s.hole((0, 0), 2 * (fr + w), None, None, f"2 * ({E('footR')} + {E('tubeWall')})", "O")
    s.check("sleeve outer")
    pad(b, s, "outerPad", f"{E('thick')} + 2 * {E('tubeWall')}")
    s = SK(b, "inner", "XY_Plane")                                   # open middle: the tube only grips the edge
    s.hole((0, 0), 2 * (fr - c), None, None, f"2 * ({E('footR')} - {E('tubeCover')})", "I")
    s.check("sleeve inner")
    pocket(b, s, "innerCut")
    s = SK(b, "leg", "XY_Plane")                                     # the leg's own foot end
    s.hole((0, 0), 2 * fr, None, None, f"2 * {E('footR')}", "L")
    s.check("sleeve leg")
    f = pocket(b, s, "legCut", E("thick"), reversed_=True)
    s = SK(b, "half", "XY_Plane")                                    # keep only the tip side (x < 0)
    R2 = fr + w + 1
    s.rect(0, -R2, R2, R2, (None, f"-({E('footR')} + {E('tubeWall')} + 1)", f"{E('footR')} + {E('tubeWall')} + 1",
                            f"{E('footR')} + {E('tubeWall')} + 1"), "H")
    s.check("sleeve half")
    pocket(b, s, "halfCut")
    doc.recompute()
    if abs(f.BaseFeature.Shape.Volume - f.Shape.Volume) < 1e-6:     # leg pocket went into air: turn it round
        f.Reversed = not f.Reversed
        doc.recompute()
    return b


def make_sets(doc, grp, hw, t, parts, v, fv):
    th = v["thick"]
    an = t["anilla"]
    bb = an.Shape.BoundBox
    an_off = V(-bb.Center.x, -bb.Center.y, -bb.ZMin)
    up, down = V(0, 0, 1), V(0, 0, -1)
    M4, M3 = "M4", "M3"
    nyl, nut3 = hw.nut(M4, nyloc=True), hw.nut(M3)
    sets = {}
    # frames (plate + bracket + everything fixed to them)
    for sd, mir in (("r", False), ("l", True)):
        s = SetBuilder(doc, grp, f"frameSet{sd.upper()}", parts["plate" if sd == "r" else "plate_l"], mirror=mir,
                       main_plc=P(V(0, 0, -th if mir else 0), R()))
        s.add(parts["mount" if sd == "r" else "mount_l"], name=f"frameSet{sd.upper()}_mount", plc=P())
        for x, y, n_an in ((v["rearX"], 0.0, v["legLayer"]), (v["frontX"], 0.0, v["legLayer"]),
                           (v["rockerX"], v["rockerZ"], v["rockerLayer"])):
            n_an = int(n_an)
            top = th * (n_an + 2)                                   # plate + anillas + the moving part
            s.add(hw.screw(M4, top + fv["M4_nylocH"]), V(x, y, 0), up)
            for k in range(1, n_an + 1):
                s.add(an, V(x, y, th * k), up, an_off)
            s.add(nyl, V(x, y, top), up)
        z16 = th - (fv["M1_6_headH"] + fv["headDepthTol"])          # N20 screws: heads in the counterbores
        for sgn in (-1, 1):
            s.add(hw.screw("M1_6", v["n20Screw"]), V(v["crankX"] + sgn * v["n20ScrewSpacing"] / 2, 0, z16), down)
        z3 = th - (fv["M3_headH"] + fv["headDepthTol"])
        for hx in (v["holeX1"], v["holeX2"]):
            s.add(hw.screw(M3, z3 + th + fv["M3_nutH"]), V(hx, 0, z3), down)          # leaf: head in the plate
            s.add(nut3, V(hx, 0, -th), down)
            ytop, ybot = v["tabBottom"] + th, v["tabBottom"] - v["baseThick"]           # flange + base, nut under
            s.add(hw.screw(M3, th + v["baseThick"] + fv["M3_nutH"]), V(hx, ytop, -v["holeIn"]), V(0, -1, 0))
            s.add(nut3, V(hx, ybot, -v["holeIn"]), V(0, -1, 0))
        sets[f"frame_{sd}"] = s.part
    # crank: cap anilla + M3 into the pin end
    s = SetBuilder(doc, grp, "crankSet", parts["crank"])
    pin = V(-v["crankR"], 0, v["pinLen"])
    s.add(an, pin, up, an_off)
    s.add(hw.screw(M3, th + v["capEngage"]), pin + V(0, 0, th), down)
    if v["crankGrub"] > 0.5:                                         # grub from the flat outwards, mid-disc
        s.add(hw.grub("M2", v["grubLen"]), V(0, v["n20Flat"], th / 2), V(0, 1, 0))
    sets["crank"] = s.part
    # moving legs: bolt from the inner side through the lower part(s), nyloc on top of the leg
    lay = layers(v)
    sleeve = make_sleeve(doc, grp, v) if v["footSleeve"] > 0.5 else None
    for key, body, x, lower in (("rear", t["pierna1"], v["legHalf"], lay["link_rear"]),
                                ("front", t["pierna1"], v["legHalf"], lay["link_front"]),
                                ("mid", t["pierna2"], v["midLen"], lay["rocker"])):
        dl = int(round((lay["middle"] if key == "mid" else lay["outer"]) - lower))
        s = SetBuilder(doc, grp, f"{key}Set", body)
        for k in range(1, dl):
            s.add(an, V(x, 0, -th * k), up, an_off)
        s.add(hw.screw(M4, th * (dl + 1) + fv["M4_nylocH"]), V(x, 0, -th * dl), up)
        s.add(nyl, V(x, 0, th), up)
        if sleeve is not None:                                       # foot: -legHalf (pierna1), -midLen (pierna2)
            s.add(sleeve, V(-x, 0, 0), up)
        sets[key] = s.part
    return sets


def layers(v):
    leg_layer, rock_layer = int(v["legLayer"]) + 1, int(v["rockerLayer"]) + 1
    return dict(LAYER, middle=leg_layer, outer=leg_layer, rocker=rock_layer)


# ------------------------------------------------------------------ kinematics + poses
def _circ2(p1, r1, p2, r2):
    dx, dy = p2[0] - p1[0], p2[1] - p1[1]
    L = math.hypot(dx, dy)
    x = (r1 * r1 - r2 * r2 + L * L) / (2 * L)
    h = math.sqrt(max(r1 * r1 - x * x, 0.0))
    ex, ey = dx / L, dy / L
    return ((p1[0] + x * ex - h * ey, p1[1] + x * ey + h * ex), (p1[0] + x * ex + h * ey, p1[1] + x * ey - h * ex))


def kinematics(v, th=0.0, prev=None):
    """Side view, origin on the crank axle. th = crank turn from the CAD pose (pin forward). Each loop takes the
    branch of the CAD pose (upper) at th = 0, then the one nearest the previous pose."""
    cx = v["crankX"]
    A, B, D = (v["rearX"] - cx, 0.0), (v["frontX"] - cx, 0.0), (v["rockerX"] - cx, v["rockerZ"])
    Pp = (v["crankR"] * math.cos(th), v["crankR"] * math.sin(th))
    pick = lambda k, c: (max(c, key=lambda q: q[1]) if prev is None
                         else min(c, key=lambda q: math.hypot(q[0] - prev[k][0], q[1] - prev[k][1])))
    return dict(A=A, B=B, C=(0.0, 0.0), D=D, P=Pp, Q=pick("Q", _circ2(Pp, v["midLen"], D, v["rockerLen"])),
                T_rear=pick("T_rear", _circ2(A, v["legHalf"], Pp, v["linkLen"])),
                T_front=pick("T_front", _circ2(B, v["legHalf"], Pp, v["linkLen"])))


def frames(v, sg, origin):
    th, cx = v["thick"], v["crankX"]
    Mr = R(App.Matrix(0, 0, 1, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 1))   # soporte x->+Y, y->+Z, z->+X
    Mp = R(App.Matrix(0, 0, sg, 0, 1, 0, 0, 0, 0, sg, 0, 0, 0, 0, 0, 1))  # moving parts: z outward
    plate_plc = P(origin - Mr.multVec(V(cx, 0, 0)), Mr)                   # (mirrored copies keep the rotation)

    def place(layer, o2, phi):
        return P(origin + V(sg * layer * th, o2[0], o2[1]), Mp.multiply(R(V(0, 0, 1), math.degrees(sg * phi))))
    return plate_plc, place


def poses(v, K, place):
    ang = lambda a, b: math.atan2(b[1] - a[1], b[0] - a[0])
    lay = layers(v)
    return dict(crank=place(lay["crank"], K["C"], ang(K["P"], K["C"])),
                mid=place(lay["middle"], K["P"], ang(K["P"], K["Q"])),
                rock=place(lay["rocker"], K["D"], ang(K["D"], K["Q"])),
                linkRear=place(lay["link_rear"], K["T_rear"], ang(K["T_rear"], K["P"])),
                legRear=place(lay["outer"], K["A"], ang(K["A"], K["T_rear"])),
                linkFront=place(lay["link_front"], K["T_front"], ang(K["T_front"], K["P"])),
                legFront=place(lay["outer"], K["B"], ang(K["B"], K["T_front"])))


# ------------------------------------------------------------------ assembly
def build_assembly(doc, sets, t, v):
    import JointObject

    BA = [o for o in doc.Objects if o.TypeId == "Assembly::AssemblyObject" and o.Label == "BaseAssembly"][0]
    jg = [o for o in BA.Group if o.TypeId == "Assembly::JointGroup"][0]
    links = {o.Label: o for o in BA.Group if o.TypeId == "App::Link"}
    n20 = {"r": links["Motor_N20_100rpm002"], "l": links["Motor_N20_100rpm001"]}
    lay = layers(v)
    th = v["thick"]
    K = kinematics(v)
    ay, az = v["axleY"], v["axleHeight"] + v["_zfloor"]
    cx = v["crankX"]

    def link(name, obj, plc):
        l = doc.addObject("App::Link", name)
        l.LinkedObject = obj
        l.Placement = plc
        BA.addObject(l)
        return l

    def joint(kind, l1, j1, l2, j2, label):
        j = jg.newObject("App::FeaturePython", "Joint")
        JointObject.Joint(j, JointObject.JointTypes.index(kind))
        if App.GuiUp:
            JointObject.ViewProviderJoint(j.ViewObject)
        j.Label = label
        s1, s2 = _edge_near(l1, j1.Base), _edge_near(l2, j2.Base)
        j.Reference1 = [l1, [s1, s1]]
        j.Reference2 = [l2, [s2, s2]]
        j.Detach1 = j.Detach2 = True          # explicit frames: the pin axes and layers below
        j.Placement1, j.Placement2 = _own(l1, s1, ba_glob).inverse().multiply(j1), _own(l2, s2, ba_glob).inverse().multiply(j2)
        hide(j)
        return j

    base = links["base001"]
    import UtilsAssembly
    ba_glob = UtilsAssembly.getGlobalPlacement([base, [_edge_near(base, V())]]).multiply(base.Placement.inverse())
    for sd, sg in (("r", 1), ("l", -1)):
        tag = sd.upper()
        origin = V(sg * v["plateInnerY"], ay, az)                          # crank axle on the plate inner face
        plate_plc, place = frames(v, sg, origin)
        pz = poses(v, K, place)
        frame = link(f"hxFrame{tag}", sets[f"frame_{sd}"], plate_plc)
        joint("Fixed", frame, P(), base, base.Placement.inverse().multiply(frame.Placement), f"hxFrameToBase{tag}")
        n = n20[sd]
        n.Placement = n20_on_axle(n, origin, sg, v["n20Shaft"] + v["n20Boss"], v["n20ScrewSpacing"])
        joint("Fixed", n, P(), frame, frame.Placement.inverse().multiply(n.Placement), f"hxN20ToFrame{tag}")

        def pjcs(pt, k):        # on the plate's outer face at a side-view point, k mm further out; z outward
            flip = R() if sg > 0 else R(V(1, 0, 0), 180)
            return P(V(cx + pt[0], pt[1], th * sg), flip).multiply(P(V(0, 0, k), R()))

        crank = link(f"hxCrank{tag}", sets["crank"], pz["crank"])
        joint("Revolute", crank, P(), frame, pjcs(K["C"], 0), f"hxCrankAxle{tag}")
        pin = lambda k: P(V(-v["crankR"], 0, k), R())
        mid = link(f"hxMiddle{tag}", sets["mid"], pz["mid"])
        joint("Revolute", mid, P(), crank, pin((lay["middle"] - lay["crank"]) * th), f"hxMiddleOnCrank{tag}")
        rock = link(f"hxRocker{tag}", t["conector"], pz["rock"])
        joint("Revolute", rock, P(), frame, pjcs(K["D"], (lay["rocker"] - 1) * th), f"hxRockerPivot{tag}")
        joint("Revolute", mid, P(V(v["midLen"], 0, 0), R()), rock,
              P(V(v["rockerLen"], 0, (lay["middle"] - lay["rocker"]) * th), R()), f"hxMiddleToRocker{tag}")
        for end, piv in (("Rear", "A"), ("Front", "B")):
            ll = lay[f"link_{end.lower()}"]
            lk = link(f"hxLink{end}{tag}", t["uniones"], pz[f"link{end}"])
            joint("Revolute", lk, P(V(v["linkLen"], 0, 0), R()), crank, pin((ll - lay["crank"]) * th), f"hxLink{end}OnCrank{tag}")
            leg = link(f"hxLeg{end}{tag}", sets[end.lower()], pz[f"leg{end}"])
            joint("Revolute", leg, P(), frame, pjcs(K[piv], (lay["outer"] - 1) * th), f"hxLeg{end}Pivot{tag}")
            joint("Revolute", leg, P(V(v["legHalf"], 0, 0), R()), lk, P(V(0, 0, (lay["outer"] - ll) * th), R()),
                  f"hxLeg{end}ToLink{tag}")
    doc.recompute()
    expected = {o.Name: P(o.Placement) for o in BA.Group if o.TypeId == "App::Link" and ours(o.Label)}
    res = BA.solve()
    doc.recompute()
    worst = max((o.Placement.Base - expected[o.Name].Base).Length for o in BA.Group if o.Name in expected)
    nj = sum(1 for j in jg.Group if ours(j.Label))
    print("BaseAssembly solve: %s, largest move of a new part %.3f mm, %d leg joints" % (res, worst, nj))
    return BA


def n20_on_axle(n, target, sg, face_to_tip, spacing):
    """N20 link placement: shaft on the crank axle (along sg*X), gearbox face against the plate's inner face, and
    turned about the shaft so its two M1.6 face holes (`spacing` apart) run along the bar (BaseAssembly Y), on the
    plate's holes. Uses the motor model's own geometry: shaft tip circle (r 1.25) and the face hole circles."""
    circ = []
    for e in n.Shape.Edges:
        try:
            c = e.Curve
        except Exception:
            continue
        if c.TypeId == "Part::GeomCircle":
            circ.append((c.Radius, V(c.Center), V(c.Axis)))
    cen = n.Shape.BoundBox.Center
    tip, axis = max(((c, a) for r, c, a in circ if abs(r - 1.25) < 0.05), key=lambda pa: (pa[0] - cen).Length)
    if (tip - cen).dot(axis) < 0:
        axis = -axis
    face = tip - axis * face_to_tip
    holes = []
    for r, c, _ in circ:
        d = c - face
        rad = d - axis * d.dot(axis)
        if abs(r - 0.5) < 0.05 and abs(d.dot(axis)) < 0.1 and abs(rad.Length - spacing / 2) < 0.15:
            holes.append(rad)
    move = P(target, R()).multiply(P(V(), R(axis, V(sg, 0, 0)))).multiply(P(-face, R()))
    if not holes:
        print("  N20: face holes not found in the model, left unrotated about the shaft")
        return move.multiply(n.Placement)
    ax, d = V(sg, 0, 0), move.Rotation.multVec(holes[0])
    ang = math.degrees(math.atan2(d.cross(V(0, 1, 0)).dot(ax), d.dot(V(0, 1, 0))))
    ang = (ang + 90) % 180 - 90                                       # the pair is symmetric: smallest turn
    roll = P(target, R(ax, ang)).multiply(P(-target, R()))
    return roll.multiply(move).multiply(n.Placement)


def _own(link, sub, ba_glob):
    """The solver measures a joint frame from the global placement of the referenced element's owner, which is not
    always the link's (in a set it is the printed part's, e.g. the left plate sits at z -thick). Returns that offset
    from the link, so the frames given in link coordinates land where intended."""
    import UtilsAssembly
    g = UtilsAssembly.getGlobalPlacement([link, [sub]])
    return ba_glob.multiply(link.Placement).inverse().multiply(g)


def _edge_near(link, p_local):
    """A circular edge near a local point (the joint's visible reference). In a set: an edge of its printed part."""
    obj, pre = link.LinkedObject, ""
    mains = [c for c in obj.Group if c.TypeId == "App::Link"] if obj.TypeId == "App::Part" else []
    if mains:
        obj, pre = mains[0].LinkedObject, mains[0].Name + "."
    best, name = 1e9, "Edge1"
    for i, e in enumerate(obj.Shape.Edges):
        try:
            c = e.Curve
        except Exception:
            continue
        if c.TypeId == "Part::GeomCircle" and (c.Center - p_local).Length < best:
            best, name = (c.Center - p_local).Length, f"Edge{i + 1}"
    return pre + name


# ------------------------------------------------------------------ parts list + collision sweep
def pieces(link):
    """(name, shape in the link's own frame, is hardware) for a BaseAssembly link; sets give one per child."""
    obj = link.LinkedObject
    if obj.TypeId != "App::Part" or not any(c.TypeId == "App::Link" for c in obj.Group):
        return [(link.Label, link.Shape.transformed(link.Placement.inverse().toMatrix()), False)]   # as the link shows it
    out = []
    for c in obj.Group:
        if c.TypeId == "App::Link":
            sh = Part.getShape(c.LinkedObject).transformed(c.Placement.toMatrix())
            out.append((f"{link.Label}/{c.LinkedObject.Label}", sh, c.LinkedObject.Name.startswith("hw_")))
    return out


def parts_list(BA):
    counts, notes = Counter(), {}
    for o in BA.Group:
        if o.TypeId != "App::Link" or not ours(o.Label):
            continue
        objs = [c.LinkedObject for c in o.LinkedObject.Group if c.TypeId == "App::Link"] \
            if o.LinkedObject.TypeId == "App::Part" else [o.LinkedObject]
        for b in objs:
            name = b.Label
            counts[name] += 1
            notes[name] = "buy" if b.Name.startswith("hw_") else ("cut from tube" if b.Name.startswith("footSleeve") else "print")
    return counts, notes


def sweep(doc, BA, v, n=36):
    """Turn both cranks a full turn (n steps); report every pair of pieces that overlaps, worst angle."""
    links = [o for o in BA.Group if o.TypeId == "App::Link"]
    moving = {f"{k}{t}" for k in ("hxCrank", "hxMiddle", "hxRocker", "hxLinkRear", "hxLegRear", "hxLinkFront", "hxLegFront")
              for t in "RL"}
    keymap = dict(hxCrank="crank", hxMiddle="mid", hxRocker="rock", hxLinkRear="linkRear", hxLegRear="legRear",
                  hxLinkFront="linkFront", hxLegFront="legFront")
    pcs = {o.Label: pieces(o) for o in links}
    static = {o.Label: o.Placement for o in links if o.Label not in moving}
    worst, stats = {}, Counter()
    prev = None
    for i in range(n):
        th = 2 * math.pi * i / n
        K = kinematics(v, th, prev)
        prev = K
        plc = dict(static)
        for sd, sg in (("R", 1), ("L", -1)):
            origin = V(sg * v["plateInnerY"], v["axleY"], v["axleHeight"] + v["_zfloor"])
            pz = poses(v, K, frames(v, sg, origin)[1])
            for k, key in keymap.items():
                plc[k + sd] = pz[key]
        world = []
        for lab, plist in pcs.items():
            m = plc[lab].toMatrix()
            for nm, sh, _ in plist:
                s2 = sh.transformed(m)
                world.append((lab, nm, s2, s2.BoundBox))
        for a in range(len(world)):
            la, na, sa, ba = world[a]
            for b in range(a + 1, len(world)):
                lb, nb, sb, bbb = world[b]
                if la == lb or (i > 0 and la not in moving and lb not in moving) or not ba.intersect(bbb):
                    continue
                stats["pairs"] += 1
                try:
                    vol = sa.common(sb).Volume
                except Exception:
                    stats["failed"] += 1
                    continue
                if vol > 0.5 and vol > worst.get((na, nb), (0, 0))[0]:
                    worst[(na, nb)] = (vol, round(math.degrees(th)))
    print("  sweep: %d piece pairs touched bounding boxes, %d boolean failures" % (stats["pairs"], stats["failed"]))
    return worst


# ------------------------------------------------------------------ housekeeping
def remove_previous(doc):
    """Drop an earlier build: hx* links/joints, the script's parts and the Hardware/Sets contents. Returns where each
    of the script's objects lived (folder) so the rebuild puts them back there. Teammate copies are left alone."""
    homes = {"_external": []}
    # links made by the other macros (drivers, switches) to this script's screws: re-pointed after the rebuild
    for l in doc.Objects:
        tgt = getattr(l, "LinkedObject", None) if l.TypeId == "App::Link" else None
        if tgt is not None and tgt.Name.startswith("hw_") and not any(
                p.Name.startswith(("frameSet", "crankSet", "rearSet", "frontSet", "midSet")) for p in l.InList):
            homes["_external"].append((l.Name, tgt.Name))
    BA = [o for o in doc.Objects if o.TypeId == "Assembly::AssemblyObject" and o.Label == "BaseAssembly"][0]
    jg = [o for o in BA.Group if o.TypeId == "Assembly::JointGroup"][0]
    old = ("sidePlate", "crank", "Coupler", "rocker")
    gone = [o for o in BA.Group if o.TypeId == "App::Link"
            and (ours(o.Label) or any(o.LinkedObject.Label.startswith(p) for p in old))]
    n20 = [o for o in BA.Group if o.TypeId == "App::Link" and o.Label.startswith("Motor_N20")]
    for j in list(jg.Group):
        refs = [r[0] for r in (getattr(j, "Reference1", None), getattr(j, "Reference2", None)) if r]
        if ours(j.Label) or any(r in gone or r in n20 for r in refs):
            doc.removeObject(j.Name)
    for o in gone:
        doc.removeObject(o.Name)
    folder = lambda o: next((p for p in o.InList if p.TypeId == "App::DocumentObjectGroup"), None)
    shared = {t for _, t in homes["_external"]}                       # screws the other macros use: keep them
    for gname in ("hexSets", "hexHardware"):
        g = doc.getObject(gname)
        if g:
            for o in list(g.Group):
                if o.Name in shared:
                    continue
                if o.TypeId == "App::Part":
                    for c in list(o.Group):
                        doc.removeObject(c.Name)
                if o.TypeId == "PartDesign::Body":
                    o.removeObjectsFromDocument()
                if doc.getObject(o.Name):
                    doc.removeObject(o.Name)
    for name in OWNED + (SHEET, "hexParams"):
        o = doc.getObject(name)
        if o is None:
            continue
        homes[name] = folder(o)
        if o.TypeId == "PartDesign::Body":
            o.removeObjectsFromDocument()
        doc.removeObject(name)
    doc.recompute()
    return homes


def group(doc, name, label, parent=None):
    g = doc.getObject(name)
    if g is None:
        g = doc.addObject("App::DocumentObjectGroup", name)
        g.Label = label
        if parent:
            parent.addObject(g)
    return g


def measure(doc):
    """Floor (skid bottoms) Z, robot x = 0 (plate centre) Y, base thickness at the bracket holes (BaseAssembly)."""
    BA = [o for o in doc.Objects if o.TypeId == "Assembly::AssemblyObject" and o.Label == "BaseAssembly"][0]
    zf = min(o.Shape.BoundBox.ZMin for o in BA.Group if o.TypeId == "App::Link" and o.LinkedObject.Label.startswith("skid"))
    base = [o for o in BA.Group if o.Label == "base001"][0]
    sec = base.Shape.slice(V(0, 0, 1), base.Shape.BoundBox.ZMin + 1.0)
    ys = [p.Point.y for w in sec for p in w.Vertexes]
    hx = dict((a, val) for a, val, _ in PARAMS)
    probe = Part.makeCylinder(0.8, 1000, V(hx["baseHoleX"] + 2.5, hx["baseHoleY1"], -500))   # beside the hole
    bt = base.Shape.common(probe).BoundBox.ZLength
    return zf, (min(ys) + max(ys)) / 2, round(bt, 3)


def main():
    if App.GuiUp and App.ActiveDocument is not None and "JORDAN" not in os.environ:
        doc = App.ActiveDocument
    else:
        doc = App.openDocument(os.environ.get("JORDAN") or os.path.join(HERE, "..", "..", "..", "models", "cad", "jordan.FCStd"))
    kept = kept_values(doc)
    homes = remove_previous(doc)
    top = group(doc, "HexLegs", "HexLegs")
    home = lambda name: homes.get(name) or top
    external = homes.pop("_external")
    t = find_team(doc)
    if len(t) < len(TEAM_PARTS) or os.environ.get("REIMPORT"):
        for o in t.values():
            o.removeObjectsFromDocument()
            doc.removeObject(o.Name)
        t = import_team(doc, group(doc, "Group003", "Marco", top))
        print("teammate parts copied in from", os.path.abspath(TEAM))
    for n in ("soporte", "rotacion", "anilla"):        # legPlate / legCrank / the sets show these
        hide(t[n])
    _, fv = ensure_fasteners(doc)
    measured = read_team(t)
    zf, yc, bt = measure(doc)
    measured.update(plateCentreY=round(yc, 2), baseThick=bt)
    sh = make_sheet(doc, home(SHEET), measured, kept)
    v = values(sh)
    v["_zfloor"] = zf
    print("from the parts:", {k: measured[k] for k in measured})
    parts = dict(plate=make_plate(doc, home, t, v), crank=make_crank(doc, home, t, v), mount=make_mount(doc, home, v))
    parts["plate_l"] = make_plate(doc, home, t, v, -1)
    parts["mount_l"] = make_mount(doc, home, v, -1)
    for o in parts.values():
        hide(o)                                          # shown through the sets
    hw = Hardware(doc, group(doc, "hexHardware", "Hardware", top), fv)
    sets = make_sets(doc, group(doc, "hexSets", "Sets", top), hw, t, parts, v, fv)
    relinked = []
    for lname, tname in external:                                    # the other macros' screws, same bodies again
        l = doc.getObject(lname)
        m = re.match(r"hw_(M[0-9_]+)x([0-9.]+)$", tname)
        if l is None:
            continue
        if doc.getObject(tname) is None and m:
            hw.screw(m.group(1), float(m.group(2)))
        if doc.getObject(tname) is not None:
            l.LinkedObject = doc.getObject(tname)
            relinked.append(lname)
    if relinked:
        print(f"re-pointed {len(relinked)} screw links of the other macros (drivers, switches) to the rebuilt screws")
    doc.recompute()
    for o in list(parts.values()) + [b for b in hw.cache.values()]:
        if o.Shape.isNull() or not o.Shape.isValid():
            raise RuntimeError(f"{o.Label} did not build")
    BA = build_assembly(doc, sets, t, v)
    counts, notes = parts_list(BA)
    write_bom(sh, counts, notes)
    doc.recompute()
    print("parts list:", dict(counts))
    if os.environ.get("SWEEP", "1") != "0":
        worst = sweep(doc, BA, v)
        print("collision sweep (full crank turn, 10 deg steps), overlaps > 0.5 mm3:" if worst else
              "collision sweep (full crank turn, 10 deg steps): no overlaps")
        for (a, b), (vol, deg) in sorted(worst.items(), key=lambda kv: -kv[1][0]):
            print(f"   {vol:8.1f} mm3 at {deg:3d} deg   {a}  x  {b}")
    if App.GuiUp:
        print("built: check it and save the document")
    else:
        print("headless run: checks only, %s not saved (run the macro in the GUI to update it)" % doc.FileName)


main()
