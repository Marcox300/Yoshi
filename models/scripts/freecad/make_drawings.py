"""
TechDraw drawings (planos) of jordanv2.FCStd: a general sheet, one per sub-assembly, one per printed part.

    In the GUI: open models/cad/jordanv2.FCStd, Macro > Macros... > make_drawings.py > Execute, PDFs go to
    docs/mechanical/planos/ (one per sheet + planos_yoshi.pdf; only planos_yoshi.pdf is versioned); at the end it
    asks whether to save the pages into the .FCStd.
    Without a window (builds, exports the PDFs, saves the .FCStd and quits; run it from this folder):
        PLANOS_BATCH=1 QT_QPA_PLATFORM=offscreen freecad make_drawings.py
    FreeCADCmd make_drawings.py          # headless check: builds the pages and prints the dimensions, nothing saved
    ONLY=hook,base ...                   # only those sheets;  FORCE=1 ...  rebuild every sheet

Only what changed is rebuilt: each page keeps a fingerprint of its source shape, its EXTRA entry and this
script's drawing code. An unchanged page is kept as it is (also anything added to it by hand) and so is its PDF;
the title block is refreshed. The first run takes ~15 min (the assemblies' hidden lines); later runs only the time
of the sheets that changed.

Sheets, ISO 5457 frame + ISO 7200 title block (filled in from TITLE_BLOCK and PARTS below):
  YOS-00  general assembly, A3: alzado / planta / perfil izquierdo, isometric, overall size, parts list
  YOS-01  launcher sub-assembly, A3, in its own frame (not tilted 25 deg as in the robot)
  YOS-02  base sub-assembly (chassis, legs, electronics), A3
  YOS-03  leg mechanism (right side; the left one is its mirror image), A3, seen from the side
  YOS-04+ one A4 (portrait) per printed part: first-angle alzado / planta / perfil izquierdo with hidden lines,
          isometric, overall size, one diameter per hole size ("n×" when the view shows n of them) and the hole
          positions (HOLE_POSITIONS)
Sheets listed in EXTRA also get a section (Sección A-A) and a detail (Detalle B), on A3.

The alzado is the robot seen from the front; for a part, flat parts are seen from above and the others from the
side that shows the longer horizontal extent. Scale: the largest standard one (2:1, 1:1, 1:2, 1:5 ...) at which
the views fit clear of the title block; written in the title block. Run it again after a CAD change: it rebuilds
the pages of what changed (losing anything added by hand to those). Pages are left with KeepUpdated off, so
editing the CAD does not re-run the hidden-line removal on every recompute. Notches, steps, angles and fillets
are not dimensioned: add those by hand where a part needs them, and drag labels that land badly.
"""
import datetime
import hashlib
import os
import shutil
import subprocess
import sys
import time

import FreeCAD as App
import TechDraw

V = App.Vector
SCRIPT = os.path.abspath(__file__) if "__file__" in dir() else os.path.join(os.getcwd(), "make_drawings.py")
HERE = os.path.dirname(SCRIPT)
CAD = os.environ.get("JORDAN") or os.path.join(HERE, "..", "..", "cad", "jordanv2.FCStd")
OUT = os.environ.get("PLANOS_OUT") or os.path.join(HERE, "..", "..", "..", "docs", "mechanical", "planos")
TEMPLATES = os.path.join(App.getResourceDir(), "Mod", "TechDraw", "Templates", "ISO")
GROUP = "Planos"

# Title block (ISO 5457 / 7200 template fields)
TITLE_BLOCK = dict(
    creator="Javi",
    approval_person="Javi",
    legal_owner_1="URJC",
    legal_owner_2="Mecatrónica",
    legal_owner_3="Robot Yoshi",
    legal_owner_4="",
    responsible_department="Mecatrónica",
    document_status="Finalizado",
    general_tolerances="ISO 2768-m",
    language_code="ES",
    revision_index="A",
    date_of_issue=datetime.date.today().strftime("%d/%m/%Y"),
)
PREFIX = "YOS"                       # drawing number: YOS-00, YOS-01, ...
MATERIAL = "PLA (impresión 3D)"

# Printed parts: body label -> (quantity, description). Same list as stl/export_stl.py and docs/BOM.md §1.
PARTS = {
    "launcherBase": (1, "Base del lanzador"),
    "carriage": (1, "Carro del lanzador"),
    "TopBridge": (1, "Puente superior del lanzador"),
    "topMast": (1, "Mástil de la polea"),
    "motorSpool": (1, "Carrete del cabrestante"),
    "servoBracket": (1, "Soporte del servo SG90"),
    "hook": (1, "Gancho del pestillo"),
    "jumpFoot": (1, "Pie de salto"),
    "base": (1, "Placa base del chasis"),
    "wedge": (1, "Cuña de 25° del lanzador"),
    "skid": (2, "Patín delantero / trasero"),
    "legPlate": (1, "Placa de patas, derecha"),
    "legPlateL": (1, "Placa de patas, izquierda"),
    "legMount": (1, "Escuadra de patas, derecha"),
    "legMountL": (1, "Escuadra de patas, izquierda"),
    "legCrank": (2, "Manivela de las patas"),
    "pierna1": (4, "Pata delantera / trasera"),
    "pierna2": (2, "Pata central"),
    "uniones": (4, "Biela manivela-pata"),
    "conector": (2, "Balancín de la pata central"),
    "anilla": (20, "Arandela separadora"),
    "driverHolder": (2, "Soporte del driver TB6612"),
    "driverClamp": (4, "Pisador del driver TB6612"),
    "latchSwitchCap": (1, "Tapa del final de carrera"),
    "powerSwitchBox": (1, "Caja del interruptor"),
}
# Leg mechanism of the right side, as placed in BaseAssembly (the left side is its mirror image)
LEGS = ["hxFrameR", "hxCrankR", "hxMiddleR", "hxRockerR", "hxLinkRearR", "hxLegRearR", "hxLinkFrontR",
        "hxLegFrontR", "Motor_N20_100rpm002"]
ASSEMBLIES = [   # key (= CAD label unless sources), title, two lines under it (<= ~32 characters each)
    dict(key="Assembly", title="Robot Yoshi", sub=("Conjunto general", "Escalador de un peldaño")),
    dict(key="LauncherAssembly", title="Lanzador", sub=("Subconjunto lanzador", "Gomas, carro, cabrestante")),
    dict(key="BaseAssembly", title="Base", sub=("Subconjunto base", "Chasis, patas y electrónica")),
    dict(key="Patas", title="Patas", sub=("Mecanismo de patas, lado dcho.", "El izquierdo es simétrico"),
         sources=LEGS, side="right"),
]
# Section and detail views, by sheet (part label or assembly key). Such sheets go on A3.
#   section=(kind, where): kind "Left" cuts with a vertical plane across the alzado and is seen like the perfil
#     izquierdo, "Top" cuts with a horizontal plane and is seen like the planta. where: 0..1 across the alzado
#     (0 = left / bottom edge), "holes" = through the row of holes nearest the middle, or a CAD label = through
#     the centre of that object.
#   detail=(view, where, radius): an enlarged circle of radius mm of "Front" (the alzado) or "Section"; where:
#     (u, v) 0..1 across that view (0, 0 = bottom left) or a CAD label = centred on that object. On assemblies
#     only "Front": FreeCAD 26.3 crashes on a detail of an assembly's section.
EXTRA = {
    "launcherBase": dict(section=("Left", "holes"), detail=("Section", (0.5, 0.5), 10)),
    "base": dict(section=("Left", "holes"), detail=("Section", (0.3, 0.88), 12)),
    "Patas": dict(section=("Left", "hxCrankR"), detail=("Front", "hxCrankR", 14)),
}
VIEWS = [("Front", "Alzado"), ("Top", "Planta"), ("Left", "Perfil izquierdo"), ("Iso", "Isométrica")]
# Layout, mm on paper
DIM_GAP = 7.0          # view edge to its overall dimension line
DIM_ROOM = 16.0        # room kept for an overall dimension (line + text)
GAP = 22.0             # between the views of the projection group (captions go in it)
CAPTION = 9.0          # room under a view for its caption
HOLE_GAP = 9.0         # view edge to a diameter's text
MAX_HOLE_DIMS = 5      # different hole diameters dimensioned per part
HOLE_POSITIONS = True  # also dimension the hole centres from the left and bottom edges of their view
POS_STEP = 7.0         # between stacked hole-position dimensions
MAX_POS = 5            # hole-position dimensions per direction and view (the rest are left to the user)
SEC_ROOM = 11.0        # around an alzado with a section line (its arrows and letters)
SCALES = (10, 5, 2, 1, 1 / 2, 1 / 5, 1 / 10, 1 / 20)   # standard scales (UNE-EN ISO 5455), largest first


def body(doc, label):
    objs = [o for o in doc.getObjectsByLabel(label) if o.TypeId == "PartDesign::Body"]
    return objs[0] if objs else None


# ---------------------------------------------------------------- clean up a previous run
def remove_pages(doc, pages):
    """Delete pages with their template, views and the dimensions on them."""
    doomed = []

    def add(o):
        if o is None or o in doomed:
            return
        doomed.append(o)
        for v in getattr(o, "Views", []) or []:
            add(v)
        if o.TypeId == "TechDraw::DrawPage":
            add(o.Template)
    for o in pages:
        add(o)
    for o in list(doc.Objects):               # dimensions hang on the views
        if o.TypeId.startswith("TechDraw::DrawViewDim") and any(r[0] in doomed for r in o.References2D):
            add(o)
    for o in reversed(doomed):
        if doc.getObject(o.Name) is not None:
            doc.removeObject(o.Name)


# ---------------------------------------------------------------- what changed since the last run
def code_hash():
    """Hash of the drawing code and its settings (not the title block): changing them rebuilds every sheet."""
    try:
        src = open(SCRIPT, encoding="utf-8").read()
        src = src[src.index("# Layout, mm on paper"):src.index("# ---------------------------------------------------------------- main")]
    except (OSError, ValueError):
        src = ""
    return hashlib.sha1(src.encode()).hexdigest()


def shape_sig(o):
    """Cheap signature of an object's shape and placement: changes when the geometry does."""
    sh = o.Shape
    bb = sh.BoundBox
    tip = sum((v.Point for v in sh.Vertexes), V())
    return (o.Label, len(sh.Faces), len(sh.Edges), len(sh.Vertexes),
            tuple(round(v, 3) for v in (bb.XMin, bb.YMin, bb.ZMin, bb.XMax, bb.YMax, bb.ZMax)),
            round(sum(e.Length for e in sh.Edges), 2), tuple(round(c, 2) for c in tip),
            tuple(round(q, 6) for q in o.Placement.Rotation.Q))


def page_views(page):
    return [v for v in page.Views if v.isDerivedFrom("TechDraw::DrawViewPart")]


# ---------------------------------------------------------------- geometry helpers
def view_axes(obj, robot=False):
    """(direction, x direction) of the alzado, in global coordinates, for obj drawn in its own frame.

    Robot / sub-assemblies: seen from the front of the robot (CAD +Y is forward, +Z up).
    Parts: flat parts (thin in z) are seen from above with the long side across; others from the side that
    shows the longer horizontal extent, z up."""
    rot = obj.Placement.Rotation
    if robot:
        d, x = V(0, 1, 0), V(-1, 0, 0)
    else:
        lx, ly, lz = size_along(obj.Shape, rot.multVec(V(1, 0, 0)), rot.multVec(V(0, 1, 0)), rot.multVec(V(0, 0, 1)))
        if lz < 0.6 * min(lx, ly):
            d, x = V(0, 0, 1), (V(1, 0, 0) if lx >= ly else V(0, 1, 0))
        elif lx >= ly:
            d, x = V(0, -1, 0), V(1, 0, 0)
        else:
            d, x = V(1, 0, 0), V(0, 1, 0)
    return rot.multVec(d), rot.multVec(x)


def bounds(shape, a, b, c):
    """Bounding box of shape in the frame of the (unit, orthogonal, right-handed) axes a, b, c."""
    m = App.Matrix(a.x, a.y, a.z, 0, b.x, b.y, b.z, 0, c.x, c.y, c.z, 0, 0, 0, 0, 1)
    return shape.transformed(m).BoundBox


def size_along(shape, *axes):
    """Extent of shape along each (unit, orthogonal) axis."""
    bb = bounds(shape, *axes)
    return bb.XLength, bb.YLength, bb.ZLength


def circles3d(shape, d):
    """Centres of the full circles of shape (hole and boss edges) whose axis is along d."""
    return [e.Curve.Location for e in shape.Edges
            if e.Curve.TypeId == "Part::GeomCircle" and e.isClosed() and abs(e.Curve.Axis.dot(d)) > 0.999]


def tilt(vd, vx):
    """Turn a view direction by 0.06 deg: OCC's hidden-line removal hangs on exact side views of assemblies."""
    vd = (vd + (vx + vd.cross(vx)) * 1e-3).normalize()
    return vd, (vx - vd * vx.dot(vd)).normalize()


def scale_text(s):
    return f"{round(s)} : 1" if s >= 1 else f"1 : {round(1 / s)}"


def wait_for_views(views, timeout=900):
    """In the GUI, TechDraw removes hidden lines in a background thread: wait until every view has edges."""
    if not App.GuiUp:
        return
    from PySide import QtGui
    t0 = time.time()
    while time.time() - t0 < timeout:
        QtGui.QApplication.processEvents()
        if all(v.getVisibleEdges() for v in views):
            for _ in range(20):                 # let the face pass and the page catch up
                QtGui.QApplication.processEvents()
                time.sleep(0.02)
            return
        time.sleep(0.1)
    print("timed out waiting for the hidden-line removal")


# ---------------------------------------------------------------- pages and views
def make_page(doc, grp, name, size):
    """size: e.g. "A4_Portrait" or "A3_Landscape" (ISO 5457 template with the ISO 7200 title block)."""
    page = doc.addObject("TechDraw::DrawPage", name)
    tpl = doc.addObject("TechDraw::DrawSVGTemplate", name + "_tpl")
    tpl.Template = os.path.join(TEMPLATES, f"{size}_ISO5457_advanced.svg")
    page.Template = tpl
    grp.addObject(page)
    return page


def overlaps(a, b):
    return a[0] < b[2] and b[0] < a[2] and a[1] < b[3] and b[1] < a[3]


def dim_box(r, side):
    """Room taken by an overall dimension above / left of view rectangle r (text and arrows reach past
    a narrow view)."""
    if side == "above":
        mid, half = (r[0] + r[2]) / 2, max(r[2] - r[0], 24) / 2 + 2
        return (mid - half, r[3], mid + half, r[3] + DIM_ROOM)
    mid, half = (r[1] + r[3]) / 2, max(r[3] - r[1], 24) / 2 + 2
    return (r[0] - DIM_ROOM, mid - half, r[0], mid + half)


def place(w, h, taken, area, centre=False, cap=0.0, step=4.0):
    """Rectangle (x0, y0, x1, y1) for a w x h view with its caption (cap mm wide) underneath, clear of taken: the
    first free spot scanning from the top left, or with centre the middle of the free space around it. None if
    nothing fits."""
    def free(x, y):                                       # x, y: top left corner of the view
        mid, half = x + w / 2, max(w, cap) / 2
        for r in ((x - 3, y - h - 1, x + w + 3, y + 3), (mid - half - 2, y - h - CAPTION - 3, mid + half + 2, y - h)):
            if r[0] < area[0] or r[2] > area[2] or r[1] < area[1] or r[3] > area[3]:
                return False
            if any(overlaps(r, t) for t in taken):
                return False
        return True
    y = area[3] - 3
    while y - h - CAPTION - 3 >= area[1]:
        x = area[0] + 3
        while x + w + 3 <= area[2]:
            if free(x, y):
                if centre:
                    x1 = x
                    while free(x1 + step, y):
                        x1 += step
                    y1 = y
                    while free((x + x1) / 2, y1 - step):
                        y1 -= step
                    if free((x + x1) / 2, (y + y1) / 2):
                        x, y = (x + x1) / 2, (y + y1) / 2
                return (x, y - h, x + w, y)
            x += step
        y -= step
    return None


def caption_box(r, text, drop=0.0):
    """Room of a caption centred under view rectangle r (~2.6 mm per character), drop mm lower."""
    half = max(r[2] - r[0], 2.6 * len(text)) / 2
    mid = (r[0] + r[2]) / 2
    return (mid - half, r[1] - drop - CAPTION, mid + half, r[1] - drop)


def layout(page, size, extras, reserve=None, bands=None, sec=False):
    """Place alzado (top left), planta (below it, first angle), perfil izquierdo (right of it) at the largest
    standard scale that keeps them, their dimensions and captions inside the frame and clear of the title block
    (and of reserve), with room for the extra views (section, detail, isometric) in the space left. Hole-position
    dimensions give way to the scale (fewer are tried before a smaller scale), unless that leaves fewer than half
    of them: then one scale smaller is used if it keeps clearly more.

    extras: [(key, kind, (w, h) in model mm, caption)], kind "section" (same scale), "detail" (at least twice
    the scale) or "iso" (the scale or smaller). bands: {view: (n horizontal, n vertical)} hole-position dimensions
    wanted. Returns scale, {extra: scale}, rects {view or extra: (x0, y0, x1, y1) on the page, "area",
    "obstacles", "sec_room"} and the bands that fit."""
    W, H = page.Template.Width.Value, page.Template.Height.Value
    area = (25, 15, W - 15, H - 15)                           # inside the ISO 5457 frame and zone strip
    blocked = [(W - 195, 0, W, 76)] + ([reserve] if reserve else [])
    fw, fh, dp = size
    want = [(bands or {}).get(p, (0, 0)) for p in ("Front", "Top", "Left")]     # already <= MAX_POS
    caps = sorted({MAX_POS, 3, 2, 0}, reverse=True)
    combos = sorted(((cu, cv) for cu in caps for cv in caps), key=lambda c: -(c[0] + c[1]))
    combos = [c for i, c in enumerate(combos)                 # drop combos that change nothing
              if [(min(u, c[0]), min(v, c[1])) for u, v in want]
              not in [[(min(u, o[0]), min(v, o[1])) for u, v in want] for o in combos[:i]]]
    band = lambda n: DIM_GAP + POS_STEP * n if n else 0.0     # stacked position dims next to a view edge
    e = SEC_ROOM if sec else 0.0                              # section line arrows around the alzado

    def attempt(s, cu, cv, last):
        nb = [(min(u, cu), min(v, cv)) for u, v in want]
        (nuF, nvF), (nuT, nvT), (nuL, nvL) = nb
        left = max(DIM_ROOM + e + POS_STEP * nvF, band(nvT) + 4)
        above = DIM_ROOM + e + POS_STEP * max(nuF, nuL)
        f = (area[0] + left, area[3] - above - s * fh, area[0] + left + s * fw, area[3] - above)
        lft = (f[2] + GAP + e, f[1], f[2] + GAP + e + s * dp, f[3])
        top = (f[0], f[1] - GAP - e - s * dp, f[2], f[1] - GAP - e)
        zones = [(f[0] - left, f[1] - e, f[2] + e, f[3] + above),                 # views with their dims
                 (lft[0], lft[1], lft[2] + band(nvL), lft[3] + above),
                 (top[0] - band(nvT), top[1] - band(nuT), top[2], top[3]),
                 caption_box(f, "Alzado", e + 6 if e else 0),                    # captions
                 caption_box(lft, "Perfil izquierdo"),
                 caption_box(top, "Planta", band(nuT))]
        slack = lambda i: 4 if i >= 3 else 0                                     # captions may reach the strip
        fits = (all(z[0] >= area[0] - slack(i) and z[2] <= area[2] + slack(i) and z[1] >= area[1]
                    for i, z in enumerate(zones))
                and not any(overlaps(z, bl) for z in zones for bl in blocked))
        if not fits and not last:
            return None
        taken = blocked + [(z[0] - 3, z[1] - 3, z[2] + 3, z[3] + 3) for z in zones]
        scales, rects = {}, {}
        for key, kind, (w, h), cap in extras:
            if kind == "section":
                ks = [s]
            elif kind == "detail":
                big = [k for k in SCALES if k >= 2 * s]
                ks = [k for k in big if k * w <= 90] or big[-1:] or [2 * s]
            else:
                ks = [k for k in SCALES if s / 10 <= k <= s]
            r = None
            for k in ks:
                r = place(k * w, k * h, taken, area, centre=(kind == "iso"), cap=2.6 * (len(cap) + 8))
                if r:
                    break
            if r is None:
                if kind != "iso" and not last:
                    return None                               # a section or detail must fit
                k = ks[-1]                                    # nowhere to go: top right corner, fix it by hand
                r = (area[2] - k * w - 5, area[3] - k * h - 5, area[2] - 5, area[3] - 5)
            scales[key], rects[key] = k, r
            taken += [(r[0] - 5, r[1] - 5, r[2] + 5, r[3] + 5), caption_box(r, cap + " (1 : 10)")]
        return dict(s=s, nb=nb, kept=sum(u + v for u, v in nb), left=left, above=above, f=f, lft=lft, top=top,
                    zones=zones, scales=scales, rects=rects)

    def best_at(i):
        last = i == len(SCALES) - 1
        return next((r for cu, cv in combos for r in [attempt(SCALES[i], cu, cv, last)] if r), None)
    i = next(i for i in range(len(SCALES)) if best_at(i))
    res = best_at(i)
    wanted = sum(u + v for u, v in want)
    if res["kept"] < wanted / 2 and i + 1 < len(SCALES):      # one scale smaller if it keeps many more positions
        nxt = best_at(i + 1)
        if nxt and nxt["kept"] > res["kept"] + 2:
            res = nxt
    s, f, lft, top, zones, scales, rects = (res[k] for k in ("s", "f", "lft", "top", "zones", "scales", "rects"))
    left, above = res["left"], res["above"]
    (nuF, nvF), (nuT, nvT), (nuL, nvL) = res["nb"]

    fe = (f[0] - e, f[1] - e, f[2] + e, f[3] + e)             # the alzado and its section line
    obstacles = blocked + [(r[0] - 1, r[1] - 1, r[2] + 1, r[3] + 1) for r in (fe, top, lft)] + zones[3:] + [
        dim_box(fe, "above"), dim_box(fe, "left"), dim_box(lft, "above")]
    for key, _, _, cap in extras:
        r = rects[key]
        obstacles += [(r[0] - 1, r[1] - 1, r[2] + 1, r[3] + 1), caption_box(r, cap)]
    for n, r in ((nuF, (f[0] - 3, f[3] + DIM_ROOM + e, f[2] + 3, f[3] + above)),      # hole-position bands
                 (nvF, (f[0] - left, f[1] - 3, f[0] - DIM_ROOM - e, f[3] + 3)),
                 (nuT, (top[0] - 3, top[1] - band(nuT), top[2] + 3, top[1])),
                 (nvT, (top[0] - band(nvT), top[1] - 3, top[0], top[3] + 3)),
                 (nuL, (lft[0] - 3, lft[3] + DIM_ROOM, lft[2] + 3, lft[3] + above)),
                 (nvL, (lft[2], lft[1] - 3, lft[2] + band(nvL), lft[3] + 3))):
        if n:
            obstacles.append(r)
    rects.update(Front=f, Top=top, Left=lft, area=area, obstacles=obstacles, sec_room=e)
    fitted = dict(Front=(nuF, nvF), Top=(nuT, nvT), Left=(nuL, nvL)) if bands else None
    return s, scales, rects, fitted


def section_geometry(doc, shape, d, x, up, kind, where):
    """Cutting plane and view axes of a section (see EXTRA), and where its geometry lands in the view."""
    if kind == "Left":     # vertical plane across the alzado, seen like the perfil izquierdo
        n, sx, axis, other, arrows = -x, d, x, up, "Right"
    else:                  # horizontal plane, seen from above like the planta
        n, sx, axis, other, arrows = up, x, up, x, "Down"
    bb = bounds(shape, axis, other, axis.cross(other))
    lo, hi = bb.XMin, bb.XMax
    if isinstance(where, (int, float)):
        t = lo + where * (hi - lo)
    elif where == "holes":
        ts = sorted({round(c.dot(axis), 2) for c in circles3d(shape, d)})
        t = min(ts, key=lambda v: abs(v - (lo + hi) / 2)) if ts else (lo + hi) / 2
    else:
        t = doc.getObjectsByLabel(where)[0].Shape.BoundBox.Center.dot(axis)
    c = shape.BoundBox.Center
    origin = c + axis * (t - c.dot(axis))
    sup = n.cross(sx)
    sb = bounds(shape, sx, sup, n)
    o2 = V(origin.dot(sx), origin.dot(sup), 0)          # the section view is centred on its cutting point
    return dict(n=n, sx=sx, sup=sup, origin=origin, arrows=arrows, size=(sb.XLength, sb.YLength),
                offset=V(sb.Center.x - o2.x, sb.Center.y - o2.y, 0), bb=sb, o2=o2)


def detail_anchor(doc, shape, x, up, sec, base, where):
    """AnchorPoint of a detail: model mm from the centre of its base view."""
    if base == "Section":
        ax, ay, bb, c = sec["sx"], sec["sup"], sec["bb"], sec["o2"]
    else:
        bb = bounds(shape, x, up, x.cross(up))
        ax, ay, c = x, up, V(bb.Center.x, bb.Center.y, 0)
    if isinstance(where, str):
        p = doc.getObjectsByLabel(where)[0].Shape.BoundBox.Center
        raw = V(p.dot(ax), p.dot(ay), 0)
    else:
        raw = V(bb.XMin + where[0] * bb.XLength, bb.YMin + where[1] * bb.YLength, 0)
    return raw - c


def make_views(doc, page, sources, shape, d, x, robot, hidden, reserve=None, extra=None, holes=False):
    """First-angle alzado / planta / perfil izquierdo, optional section and detail, and an isometric view."""
    up = d.cross(x)
    size = size_along(shape, x, up, d)                       # width, height, depth of the alzado
    iso_d = (d + x + up).normalize()                         # from front-top-right of the alzado
    iso_x = (x - d).normalize()
    # first angle: planta (seen from above) goes below the alzado, perfil izquierdo (seen from its left) right
    dirs = dict(Front=(d, x), Top=(up, x), Left=(-x, d), Iso=(iso_d, iso_x))
    bands = None
    if holes and HOLE_POSITIONS:
        bands = {}
        for p in ("Front", "Top", "Left"):
            vd, vx = dirs[p]
            cs = circles3d(shape, vd)
            bands[p] = (min(MAX_POS, len({round(c.dot(vx), 1) for c in cs})),
                        min(MAX_POS, len({round(c.dot(vd.cross(vx)), 1) for c in cs})))
    extra = extra or {}
    extras, sec = [], None
    if "section" in extra:
        sec = section_geometry(doc, shape, d, x, up, *extra["section"])
        extras.append(("Section", "section", sec["size"], "Sección A-A"))
    if "detail" in extra:
        dbase, dwhere, radius = extra["detail"]
        if robot and dbase == "Section":     # FreeCAD 26.3 crashes on a detail of an assembly's section
            print(f"{page.Name}: the detail is taken from the alzado (a detail of an assembly section crashes)")
            dbase = "Front"
        extras.append(("Detail", "detail", (2 * radius, 2 * radius), "Detalle B (10 : 1)"))
    extras.append(("Iso", "iso", size_along(shape, iso_x, iso_d.cross(iso_x), iso_d)[:2], "Isométrica (1 : 10)"))
    scale, scales, rects, bands = layout(page, size, extras, reserve, bands, sec is not None)
    if robot:
        for p in ("Front", "Top", "Left"):
            dirs[p] = tilt(*dirs[p])
    centre = lambda r: ((r[0] + r[2]) / 2, (r[1] + r[3]) / 2)

    items = {}
    for p, caption in VIEWS:
        v = doc.addObject("TechDraw::DrawViewPart", f"{page.Name}_{p}")
        page.addView(v)
        v.Source = sources
        v.Direction, v.XDirection = dirs[p]
        v.ScaleType = "Custom"
        v.Scale = scales["Iso"] if p == "Iso" else scale
        v.HardHidden = hidden and p != "Iso"
        v.Caption = caption + (f" ({scale_text(scales['Iso'])})" if p == "Iso" and scales["Iso"] != scale else "")
        v.X, v.Y = centre(rects[p])
        if p == "Front" and sec:                          # caption below the section line's arrows
            v.CaptionSnap = "NoSnap"
            v.CaptionLocation = V(0, -((rects["Front"][3] - rects["Front"][1]) / 2 + SEC_ROOM + 6), 0)
        if p == "Top" and bands and bands["Top"][0]:      # caption below the hole-position dimensions
            r = rects["Top"]
            v.CaptionSnap = "NoSnap"
            v.CaptionLocation = V(0, -((r[3] - r[1]) / 2 + DIM_GAP + POS_STEP * bands["Top"][0] + 2), 0)
        items[p] = v
    if sec:
        v = doc.addObject("TechDraw::DrawViewSection", f"{page.Name}_Section")
        page.addView(v)
        v.BaseView = items["Front"]
        v.Source = sources
        n, sx = tilt(sec["n"], sec["sx"]) if robot else (sec["n"], sec["sx"])
        v.SectionNormal = n
        v.Direction, v.XDirection = n, sx
        v.SectionOrigin = sec["origin"]
        v.SectionSymbol = "A"
        v.SectionDirection = sec["arrows"]
        v.ScaleType = "Custom"
        v.Scale = scale
        v.Caption = "Sección A-A"
        cx, cy = centre(rects["Section"])
        v.X, v.Y = cx - sec["offset"].x * scale, cy - sec["offset"].y * scale
        items["Section"] = v
    if "detail" in extra:
        base = items["Section" if dbase == "Section" and sec else "Front"]
        v = doc.addObject("TechDraw::DrawViewDetail", f"{page.Name}_Detail")
        page.addView(v)
        v.BaseView = base
        v.Source = sources
        v.Direction, v.XDirection = base.Direction, base.XDirection
        v.AnchorPoint = detail_anchor(doc, shape, x, up, sec, "Section" if base.Name.endswith("Section") else "Front",
                                      dwhere)
        v.Radius = radius
        v.Reference = "B"
        v.ScaleType = "Custom"
        v.Scale = scales["Detail"]
        v.Caption = f"Detalle B ({scale_text(scales['Detail'])})"
        v.X, v.Y = centre(rects["Detail"])
        items["Detail"] = v
    return scale, items, size, rects, bands


# ---------------------------------------------------------------- dimensions
def add_dim(doc, page, view, kind, refs, x, y, fmt=None):
    if kind == "extent":
        dim = TechDraw.makeExtentDim(view, [], refs)      # refs: 0 horizontal, 1 vertical
    else:
        dim = doc.addObject("TechDraw::DrawViewDimension", "Dimension")
        dim.Type = kind
        dim.MeasureType = "Projected"
        dim.References2D = refs
        page.addView(dim)
        if kind == "Diameter" and App.GuiUp and hasattr(dim.ViewObject, "StandardAndStyle"):
            dim.ViewObject.StandardAndStyle = "ISO Referencing"      # horizontal text on a shoulder
    dim.X, dim.Y = x, y
    if fmt:
        dim.FormatSpec = fmt
    return dim


def overall_dims(doc, page, items, rects, fmt=None):
    """Width above and height left of the alzado, depth above the perfil (paper mm from each view centre)."""
    f, e = rects["Front"], rects["sec_room"]
    hw, hh = (f[2] - f[0]) / 2, (f[3] - f[1]) / 2
    return [add_dim(doc, page, items["Front"], "extent", 0, 0, hh + DIM_GAP + e, fmt),
            add_dim(doc, page, items["Front"], "extent", 1, -hw - DIM_GAP - e, 0, fmt),
            add_dim(doc, page, items["Left"], "extent", 0, 0, hh + DIM_GAP, fmt)]


def circles(view):
    """Visible full circles of a view, also those the hidden-line pass split into visible arcs:
    [(edge index, centre, radius)], centre and radius in paper mm from the view centre, one per circle.
    getEdgeByIndex gives the edges unscaled and in the dimensions' frame; getVisibleEdges scaled, y flipped."""
    k = view.getScale()
    vis = {(round(e.Curve.Location.x / k, 2), round(-e.Curve.Location.y / k, 2), round(e.Curve.Radius / k, 3),
            round(e.FirstParameter, 2), round(e.LastParameter, 2))
           for e in view.getVisibleEdges() if e.Curve.TypeId == "Part::GeomCircle"}
    found, i = {}, 0
    while True:
        try:
            e = view.getEdgeByIndex(i)
        except Exception:
            break
        if e.Curve.TypeId == "Part::GeomCircle":
            c, r = e.Curve.Location, e.Curve.Radius
            arc = (round(c.x, 2), round(c.y, 2), round(r, 3), round(e.FirstParameter, 2), round(e.LastParameter, 2))
            if arc in vis:
                idx, arcs = found.setdefault(arc[:3], (i, {}))
                arcs[arc[3:]] = abs(e.LastParameter - e.FirstParameter)
        i += 1
    return [(idx, V(cx * k, cy * k, 0), r * k) for (cx, cy, r), (idx, arcs) in found.items()
            if sum(arcs.values()) > 6.28]


def vertices(view):
    """[(index, x, y)] of the view's vertices, unscaled, in the dimensions' frame (circle centres included)."""
    out, i = [], 0
    while True:
        try:
            p = view.getVertexByIndex(i).Point
        except Exception:
            return out
        out.append((i, p.x, p.y))
        i += 1


def hole_dims(doc, page, items, rects):
    """One diameter per hole size, on the first view (alzado, planta, perfil) that shows it as a circle,
    "n×" in front when that view shows n of them. The text goes in the free spot nearest to the hole, outside
    the views, their captions and dimensions, the title block and the labels already placed."""
    done, dims = set(), []
    taken = list(rects["obstacles"])
    ax0, ay0, ax1, ay1 = rects["area"]
    for p in ("Front", "Top", "Left"):
        view = items[p]
        vr = rects[p]
        cx, cy = (vr[0] + vr[2]) / 2, (vr[1] + vr[3]) / 2            # view centre on the page
        sizes = {}
        for i, c, r in circles(view):
            sizes.setdefault(round(2 * r / view.getScale(), 1), []).append((i, c, r))
        for dia in sorted(sizes, reverse=True):
            if dia in done or len(done) >= MAX_HOLE_DIMS:
                continue
            group = sizes[dia]
            i, c, r = max(group, key=lambda t: (t[1].x, -t[1].y))       # the right / bottom-most one
            hx, hy = cx + c.x, cy + c.y                                  # hole centre on the page
            fmt = f"{len(group)}× ⌀%.2w" if len(group) > 1 else None
            tw = 2.7 * len(f"{len(group)}x D{dia:g}" if fmt else f"D{dia:g}") + 5    # text + shoulder, mm
            cands = []
            for k in range(-6, 7):
                cands += [(vr[2] + 3 + tw / 2, hy + 6 * k), (vr[0] - 3 - tw / 2, hy + 6 * k),
                          (hx + 8 * k, vr[3] + 4), (hx + 8 * k, vr[1] - 4)]
            for k in range(1, 9):                                        # past the dimensions above
                cands += [(hx + 8 * j, vr[3] + DIM_ROOM + 6 * k) for j in range(-4, 5)]
            best = None
            for x, y in cands:
                box = (x - tw / 2, y - 2.5, x + tw / 2, y + 2.5)
                if box[0] < ax0 or box[2] > ax1 or box[1] < ay0 or box[3] > ay1:
                    continue
                if any(overlaps(box, o) for o in taken):
                    continue
                dist = (x - hx) ** 2 + (y - hy) ** 2
                if best is None or dist < best[0]:
                    best = (dist, x, y, box)
            if best is None:
                continue                                                 # no room: leave it to the user
            done.add(dia)
            _, x, y, box = best
            taken.append(box)
            dims.append(add_dim(doc, page, view, "Diameter", [(view, f"Edge{i}")], x - cx, y - cy, fmt))
    return dims


def datum(view, verts, cs, axis):
    """Vertex to measure hole positions from along axis (0 x, 1 y): one on the left / bottom edge of the view,
    or, when that edge is round (no vertex on it), the centre of the largest circle. None if neither."""
    k = view.getScale()
    edges = view.getVisibleEdges()                             # scaled, y flipped
    lo = min(e.BoundBox.XMin for e in edges) / k if axis == 0 else -max(e.BoundBox.YMax for e in edges) / k
    on_edge = [t for t in verts if abs(t[1 + axis] - lo) < 0.02]
    if on_edge:
        return min(on_edge, key=lambda t: t[2 - axis])          # the bottom / left one of them
    if cs:
        _, c, r = max(cs, key=lambda t: t[2])
        at = [t for t in verts if abs(t[1] - c.x / k) < 0.01 and abs(t[2] - c.y / k) < 0.01]
        if at and abs((c.x, c.y)[axis] / k - r / k - lo) < 0.05:
            return at[0]
    return None


def hole_positions(doc, page, items, rects, bands):
    """Hole centres measured from the left and the bottom edge of their view (or the centre of a round outline),
    as stacked parallel dimensions (shortest nearest the view): horizontal ones above the alzado and the perfil
    and below the planta, vertical ones left of the alzado and the planta and right of the perfil. One per
    distinct distance, at most the number layout() made room for. Returns the dimensions and how many distances
    were left out."""
    dims, left_out = [], 0
    for p in ("Front", "Top", "Left"):
        nu, nv = bands.get(p, (0, 0))
        view = items[p]
        k = view.getScale()
        verts = vertices(view)
        cs = circles(view)
        if not verts or not cs:
            continue
        at = {}
        for i, x, y in verts:
            at.setdefault((round(x, 2), round(y, 2)), i)
        r = rects[p]
        hw, hh = (r[2] - r[0]) / 2, (r[3] - r[1]) / 2
        dx, dy = datum(view, verts, cs, 0), datum(view, verts, cs, 1)
        e = rects["sec_room"] if p == "Front" else 0.0
        sgn_u = -1 if p == "Top" else 1                         # horizontal ones below the planta
        sgn_v = 1 if p == "Left" else -1                        # vertical ones right of the perfil
        for axis, n, dat, sgn, first in ((0, nu, dx, sgn_u, 1 if p != "Top" else 0),
                                           (1, nv, dy, sgn_v, 1 if p == "Front" else 0)):
            if dat is None:
                continue
            vals = {}
            for _, c, _ in cs:
                cx, cy = c.x / k, c.y / k
                vi = at.get((round(cx, 2), round(cy, 2)))
                if vi is None:
                    continue
                if vi == dat[0]:
                    continue
                val = round(abs((cx, cy)[axis] - dat[1 + axis]), 1)
                if val < 0.1:
                    continue
                near = sgn * (cy, cx)[axis]                     # keep the hole nearest the dimensions
                if val not in vals or near > vals[val][1]:
                    vals[val] = (vi, near, cx, cy)
            ordered = sorted(vals.items())
            left_out += max(0, len(ordered) - n)
            for j, (val, (vi, _, cx, cy)) in enumerate(ordered[:n]):
                off = DIM_GAP + e + POS_STEP * (j + first)
                if axis == 0:
                    kind, x, y = "DistanceX", (dat[1] + cx) / 2 * k, sgn * (hh + off)
                else:
                    kind, x, y = "DistanceY", sgn * (hw + off), (dat[2] + cy) / 2 * k
                dims.append(add_dim(doc, page, view, kind,
                                    [(view, f"Vertex{dat[0]}"), (view, f"Vertex{vi}")], x, y))
    return dims, left_out


# ---------------------------------------------------------------- parts list (general sheet)
LIST_COLS = (("Nº", 10), ("Pieza", 34), ("Cant.", 12), ("Plano", 20))      # mm on paper
LIST_ROW = 5.5                                                              # mm per row


def parts_list_size():
    return sum(w for _, w in LIST_COLS), LIST_ROW * (len(PARTS) + 1)


def parts_list(doc, page, x, y):
    """Parts list (an SVG table: 1 unit = 1 mm on the page) with its top left corner at (x, y)."""
    rows = [tuple(c for c, _ in LIST_COLS)]
    for n, (label, (qty, _)) in enumerate(PARTS.items(), start=len(ASSEMBLIES)):
        rows.append((str(n - len(ASSEMBLIES) + 1), label, str(qty), f"{PREFIX}-{n:02d}"))
    w, h = parts_list_size()
    line = 'stroke="#000" stroke-width="{}"'
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}mm" height="{h}mm" viewBox="0 0 {w} {h}">',
           f'<rect x="0" y="0" width="{w}" height="{h}" fill="none" {line.format(0.5)}/>']
    for r, row in enumerate(rows):
        yb = (r + 1) * LIST_ROW
        if r < len(rows) - 1:
            out.append(f'<line x1="0" y1="{yb}" x2="{w}" y2="{yb}" {line.format(0.5 if r == 0 else 0.25)}/>')
        cx = 0
        for (head, cw), val in zip(LIST_COLS, row):
            weight = ' font-weight="bold"' if r == 0 else ""
            val = val.replace("&", "&amp;").replace("<", "&lt;")
            out.append(f'<text x="{cx + 1.5}" y="{yb - 1.6}" font-family="osifont" font-size="3"{weight}>{val}</text>')
            cx += cw
    cx = 0
    for _, cw in LIST_COLS[:-1]:
        cx += cw
        out.append(f'<line x1="{cx}" y1="0" x2="{cx}" y2="{h}" {line.format(0.25)}/>')
    out.append("</svg>")
    view = doc.addObject("TechDraw::DrawViewSymbol", page.Name + "_list")
    page.addView(view)
    view.Symbol = "\n".join(out)
    view.X, view.Y = x + w / 2, y - h / 2
    return view


# ---------------------------------------------------------------- sheets
def fill_title(page, n, total, title, sub, doc_type, scale, material):
    t = dict(page.Template.EditableTexts)
    t.update(TITLE_BLOCK)
    t.update(title=title, supplementary_title_1=sub[0], supplementary_title_2=sub[1],
             document_type=doc_type, drawing_number=f"{PREFIX}-{n:02d}", sheet_number=f"{n + 1} / {total}",
             scale=scale if isinstance(scale, str) else scale_text(scale), part_material=material)
    page.Template.EditableTexts = t


def assembly_sheet(doc, grp, n, total, a):
    """a: an ASSEMBLIES entry. Drawn in the frame of its (single) source, from the front or the right side."""
    import Part
    objs = [doc.getObjectsByLabel(lab)[0] for lab in a.get("sources", [a["key"]])]
    if len(objs) == 1:
        shape, rot = objs[0].Shape, objs[0].Placement.Rotation
    else:
        shape, rot = Part.makeCompound([o.Shape for o in objs]), App.Rotation()
    d, x = (V(1, 0, 0), V(0, 1, 0)) if a.get("side") == "right" else (V(0, 1, 0), V(-1, 0, 0))
    d, x = rot.multVec(d), rot.multVec(x)
    page = make_page(doc, grp, f"P{n:02d}_{a['key']}", "A3_Landscape")
    reserve = None
    if n == 0:      # general sheet: parts list in the top right corner
        W, H = page.Template.Width.Value, page.Template.Height.Value
        lw, lh = parts_list_size()
        reserve = (W - 15 - lw - 5, H - 15 - lh - 5, W, H)
        parts_list(doc, page, W - 15 - lw, H - 15)
    scale, items, size, rects, bands = make_views(doc, page, objs, shape, d, x, True, False, reserve,
                                                  EXTRA.get(a["key"]))
    fill_title(page, n, total, a["title"], a["sub"], "Plano de conjunto", scale, "Varios (ver lista de piezas)")
    return dict(page=page, scale=scale, items=items, size=size, rects=rects, bands=bands, holes=False)


def part_sheet(doc, grp, n, total, label, qty, desc):
    b = body(doc, label)
    page = make_page(doc, grp, f"P{n:02d}_{label}", "A3_Landscape" if label in EXTRA else "A4_Portrait")
    d, x = view_axes(b)
    scale, items, size, rects, bands = make_views(doc, page, [b], b.Shape, d, x, False, True, None,
                                                  EXTRA.get(label), holes=True)
    fill_title(page, n, total, label, (desc, f"Cantidad: {qty}"), "Plano de pieza", scale, MATERIAL)
    return dict(page=page, scale=scale, items=items, size=size, rects=rects, bands=bands, holes=True)


# ---------------------------------------------------------------- main
def build(doc):
    """Make the pages that are missing or whose source changed. Returns (pages made, pages kept)."""
    only = os.environ.get("ONLY", "").split(",") if os.environ.get("ONLY") else None   # e.g. ONLY=hook,base
    force = bool(os.environ.get("FORCE"))
    grp = doc.getObject(GROUP) or doc.addObject("App::DocumentObjectGroup", GROUP)
    missing = [p for p in PARTS if body(doc, p) is None]
    missing += [f"{lab} ({a['key']})" for a in ASSEMBLIES for lab in a.get("sources", [a["key"]])
                if not doc.getObjectsByLabel(lab)]
    total = len(ASSEMBLIES) + len(PARTS)
    code = code_hash()

    plan = []                                   # n, key, page name, sources, other inputs of the fingerprint
    for n, a in enumerate(ASSEMBLIES):
        labels = a.get("sources", [a["key"]])
        if all(doc.getObjectsByLabel(lab) for lab in labels):
            rows = [(lab, q) for lab, (q, _) in PARTS.items()] if n == 0 else None     # the parts list
            plan.append((n, a["key"], f"P{n:02d}_{a['key']}", [doc.getObjectsByLabel(lab)[0] for lab in labels],
                         (EXTRA.get(a["key"]), a, rows)))
    for n, label in enumerate(PARTS, start=len(ASSEMBLIES)):
        if label not in missing:
            plan.append((n, label, f"P{n:02d}_{label}", [body(doc, label)], EXTRA.get(label)))
    if only is not None:
        plan = [t for t in plan if t[1] in only]

    t0 = time.time()
    todo, kept, stale = [], [], []
    names = {t[2] for t in plan}
    if only is None:                            # pages of sheets that no longer exist (renamed, renumbered)
        stale = [o for o in grp.Group if o.TypeId == "TechDraw::DrawPage" and o.Name not in names]
    for n, key, name, objs, other in plan:
        fp = hashlib.sha1(repr((code, [shape_sig(o) for o in objs], other)).encode()).hexdigest()
        page = doc.getObject(name)
        if page is not None and not force and getattr(page, "Fingerprint", "") == fp:
            kept.append((n, key, page))
            continue
        if page is not None:
            stale.append(page)
        todo.append((n, key, fp))
    remove_pages(doc, stale)
    doc.recompute()

    sheets = []
    for n, key, fp in todo:
        if n < len(ASSEMBLIES):
            s = assembly_sheet(doc, grp, n, total, ASSEMBLIES[n])
        else:
            s = part_sheet(doc, grp, n, total, key, *PARTS[key])
        s["fp"] = fp
        sheets.append(s)
    for n, key, page in kept:                   # same drawing; refresh the title block (number, date, names)
        if n < len(ASSEMBLIES):
            a = ASSEMBLIES[n]
            fill_title(page, n, total, a["title"], a["sub"], "Plano de conjunto",
                       page.Template.EditableTexts.get("scale", ""), "Varios (ver lista de piezas)")
        else:
            qty, desc = PARTS[key]
            fill_title(page, n, total, key, (desc, f"Cantidad: {qty}"), "Plano de pieza",
                       page.Template.EditableTexts.get("scale", ""), MATERIAL)
    print(f"{len(sheets)} sheets to make, {len(kept)} unchanged (kept)")

    doc.recompute()                                       # hidden-line removal: the slow part
    wait_for_views([v for s in sheets for k, v in s["items"].items() if k != "Detail"])
    wait_for_views([s["items"]["Detail"] for s in sheets if "Detail" in s["items"]], timeout=60)
    for s in sheets:
        if "Detail" in s["items"] and not s["items"]["Detail"].getVisibleEdges():
            print(f"{s['page'].Name}: the detail circle misses the part, move it (EXTRA)")

    for s in sheets:
        s["dims"] = overall_dims(doc, s["page"], s["items"], s["rects"], None if s["holes"] else "%.0f")
        s["left_out"] = 0
        if s["holes"]:
            s["dims"] += hole_dims(doc, s["page"], s["items"], s["rects"])
            if s["bands"]:
                pos, s["left_out"] = hole_positions(doc, s["page"], s["items"], s["rects"], s["bands"])
                s["dims"] += pos
    for s in sheets:                                      # only the dimensions: doc.recompute() would redo the views
        for dm in s["dims"]:
            dm.recompute()
    for s in sheets:
        dims = s["dims"]
        bad = [dm.Name for dm in dims if dm.getRawValue() <= 0]
        vals = ", ".join(dm.getText() for dm in dims)
        more = [f"{k.lower()} {scale_text(s['items'][k].Scale)}" for k in ("Section", "Detail") if k in s["items"]]
        more += [f"{s['left_out']} hole positions left out"] if s["left_out"] else []
        print(f"{s['page'].Name:24s} {scale_text(s['scale']):>7s}  {vals}" + (f"  [{'; '.join(more)}]" if more else "")
              + (f"  BAD: {bad}" if bad else ""))
        page = s["page"]
        page.KeepUpdated = False
        page.addProperty("App::PropertyString", "Fingerprint", "Planos",
                         "Source and settings this page was made from: while they match, a new run keeps the page")
        page.Fingerprint = s["fp"]                        # last: an interrupted run leaves no false match
    print(f"pages done in {time.time() - t0:.0f} s")
    if missing:
        print("NOT FOUND in the CAD (renamed?):", ", ".join(missing))
    return [s["page"] for s in sheets], [page for _, _, page in kept]


def export_pdfs(doc, built, kept):
    """PDF of every page made now, and of kept pages that have none yet; then all sheets in one PDF."""
    import FreeCADGui as Gui
    import TechDrawGui
    from PySide import QtGui
    mdi = Gui.getMainWindow().findChild(QtGui.QMdiArea)
    os.makedirs(OUT, exist_ok=True)
    pdf = lambda page: os.path.join(OUT, f"{page.Name}.pdf")
    grp = doc.getObject(GROUP)
    pages = sorted((o for o in grp.Group if o.TypeId == "TechDraw::DrawPage"), key=lambda o: o.Name)
    if not os.environ.get("ONLY"):           # full run: drop sheets of an earlier run that no longer exist
        keep = {os.path.basename(pdf(page)) for page in pages}
        for f in os.listdir(OUT):
            old_join = f.startswith("planos_") and f.endswith(".pdf") and f != "planos_yoshi.pdf"
            if old_join or f[:1] == "P" and f[1:3].isdigit() and f[3:4] == "_" and f.endswith(".pdf") and f not in keep:
                os.remove(os.path.join(OUT, f))
    redo = [p for p in kept if not os.path.exists(pdf(p))]
    if redo:                                 # a reopened file has no view geometry: compute those pages again
        for page in redo:
            page.KeepUpdated = True
            for v in page_views(page):
                v.touch()
        doc.recompute()
        wait_for_views([v for p in redo for v in page_views(p) if not v.isDerivedFrom("TechDraw::DrawViewDetail")])
        wait_for_views([v for p in redo for v in page_views(p) if v.isDerivedFrom("TechDraw::DrawViewDetail")], 60)
        for page in redo:
            for v in page.Views:
                if v.TypeId.startswith("TechDraw::DrawViewDim"):
                    v.recompute()
            page.KeepUpdated = False
    for page in list(built) + redo:
        page.ViewObject.doubleClicked()         # the page needs its window open to print
        Gui.updateGui()
        TechDrawGui.exportPageAsPdf(page, pdf(page))
        if mdi is not None and mdi.activeSubWindow() is not None:
            mdi.activeSubWindow().close()       # many open pages eat memory; reopen one by double-clicking it
    print(f"{len(built) + len(redo)} PDFs written, {len(kept) - len(redo)} unchanged")
    files = [pdf(p) for p in pages if os.path.exists(pdf(p))]
    joined = os.path.join(OUT, "planos_yoshi.pdf")
    if not join_pdfs(files, joined):
        joined = None
        print("No pypdf / PyPDF2 / pdfunite found: one PDF per sheet only, not joined")
    print(f"PDFs in {OUT}")
    return joined


def join_pdfs(files, out):
    """All sheets in one PDF: poppler's pdfunite if installed, else pypdf / PyPDF2 (FreeCAD often ships one)."""
    if len(files) < 2:
        return False
    if shutil.which("pdfunite") and subprocess.run(["pdfunite", *files, out]).returncode == 0:
        return True
    for mod in ("pypdf", "PyPDF2"):
        try:
            lib = __import__(mod)
        except ImportError:
            continue
        # keep every reader alive until written: PyPDF2 tracks copied objects by id(reader), and a freed
        # reader's id reused by the next one makes it copy objects of an earlier sheet (repeated/blank pages)
        readers = [lib.PdfReader(f) for f in files]
        w = lib.PdfWriter()
        for r in readers:
            for pg in r.pages:
                w.add_page(pg)
        with open(out, "wb") as fh:
            w.write(fh)
        return True
    return False


def offer_save(doc, joined):
    """Ask in the GUI whether to save the pages into the .FCStd (the PDFs are already written)."""
    from PySide import QtGui
    import FreeCADGui as Gui
    where = joined or OUT
    ans = QtGui.QMessageBox.question(
        Gui.getMainWindow(), "Planos",
        f"PDFs saved:\n{where}\n\nSave {os.path.basename(doc.FileName)} with the pages under '{GROUP}'?",
        QtGui.QMessageBox.Save | QtGui.QMessageBox.No, QtGui.QMessageBox.No)
    if ans == QtGui.QMessageBox.Save:
        doc.save()
        print(f"saved {doc.FileName}")
    else:
        print("Not saved: check the pages, then save the file.")


def run(batch=False):
    doc = App.ActiveDocument
    if doc is None or os.path.basename(doc.FileName) != os.path.basename(CAD):
        doc = App.openDocument(CAD)
    built, kept = build(doc)
    if not App.GuiUp:
        print("headless run: checks only, not saved (PLANOS_BATCH=1 freecad ... makes the PDFs and saves)")
        return
    joined = export_pdfs(doc, built, kept)
    if batch:
        doc.save()
        print(f"saved {doc.FileName}")
    else:
        offer_save(doc, joined)


def batch():
    """PLANOS_BATCH=1: no questions, save, quit (exit code 1 on an error)."""
    import traceback
    code = 0
    try:
        run(batch=True)
    except Exception:
        traceback.print_exc()
        code = 1
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(code)


def main():
    if App.GuiUp and os.environ.get("PLANOS_BATCH"):
        from PySide import QtCore
        QtCore.QTimer.singleShot(2000, batch)       # after FreeCAD has finished starting
    else:
        run()


main()
