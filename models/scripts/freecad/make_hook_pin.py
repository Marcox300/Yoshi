"""
Latch trigger: a pusher pin on the hook's tail for the SG90 horn, and the horn turned to its rest pose.

    In the GUI: open jordanv2.FCStd, Macro > Macros... > make_hook_pin.py > Execute, check the report, save.
    JORDAN=jordanv2.FCStd FreeCADCmd make_hook_pin.py     # headless: dry run, nothing saved

Why: the horn arm turns in the plane y -20.45..-19.05 (launcher coordinates) and the hook plate is y -18.5..-12.5, so
the horn swings past in front of the hook without touching it. The pin sticks out of the hook's servo-side face into
the horn's plane: Ø3 x 2.5 at launcher (31.5, 139.5), i.e. Sketch053 coordinates (-1.5, 15.5), on the tail above the
bridge. It prints with the hook (flat on that face it would be a bump on the bed: print the hook on its back face).

The horn (single arm, stock length) hangs down from the shaft, tilted ~2.5 deg toward the latch end so its edge
rests on the pin. Fire = swing ~35 deg toward the middle (servo angle decreasing seen from the horn side may be
either sign on your servo: test it). It pushes the tail toward the middle, the jaw slides out from under the
roller; past ~3 deg the band load opens the hook by itself. Checked in the sim (simulation/mujoco/scripts/build_model.py LATCH): the hook
holds, trips in ~20 ms and re-catches when the winch pulls 3 mm past the catch. The SG90 needs ~0.05-0.09 N*m of
its ~0.18.

Makes: `hookPinSketch` + `hookPin` (Pad) at the end of the `hook` body; rotates the SG90 model's single-arm horn to
the rest pose and hides the other two horns. Run it again to redo; delete the two features to undo the hook.
"""
import math
import os

import FreeCAD as App
import Part
import Sketcher

V = App.Vector
HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in dir() else os.getcwd()
PIN = dict(sx=-1.5, sy=15.5, d=3.0, length=2.5)      # Sketch053 coordinates (mm)
SHAFT = V(34.7, 0, 149.0)                            # SG90 output shaft, launcher coordinates (axis along y)
HORN_PLANE_Y = (-20.45, -19.05)


def labelled(doc, label, type_id):
    return [o for o in doc.Objects if o.Label == label and o.TypeId == type_id]


def make_pin(doc, body, ref):
    for n in ("hookPin", "hookPinSketch"):
        o = doc.getObject(n)
        if o is not None:
            doc.removeObject(n)
    sk = body.newObject("Sketcher::SketchObject", "hookPinSketch")
    sk.AttachmentSupport = ref.AttachmentSupport
    sk.MapMode = ref.MapMode
    sk.AttachmentOffset = ref.AttachmentOffset
    c = sk.addGeometry(Part.Circle(V(PIN["sx"], PIN["sy"], 0), V(0, 0, 1), PIN["d"] / 2), False)
    sk.addConstraint(Sketcher.Constraint("Diameter", c, PIN["d"]))
    sk.addConstraint(Sketcher.Constraint("DistanceX", -1, 1, c, 3, PIN["sx"]))
    sk.addConstraint(Sketcher.Constraint("DistanceY", -1, 1, c, 3, PIN["sy"]))
    pad = body.newObject("PartDesign::Pad", "hookPin")
    pad.Profile = sk
    pad.Length = PIN["length"]
    sk.Visibility = False
    return sk, pad


def link_of(LA, body):
    return [o for o in LA.Group if o.TypeId == "App::Link" and o.LinkedObject == body][0]


def main():
    if App.GuiUp and App.ActiveDocument is not None and "JORDAN" not in os.environ:
        doc = App.ActiveDocument
    else:
        doc = App.openDocument(os.environ.get("JORDAN") or os.path.join(HERE, "..", "..", "..", "models", "cad", "jordanv2.FCStd"))
    LA = labelled(doc, "LauncherAssembly", "Assembly::AssemblyObject")[0]
    body = labelled(doc, "hook", "PartDesign::Body")[0]
    ref = doc.getObject("Sketch053")
    hook = link_of(LA, body)

    # pin: pad away from the hook plate, i.e. toward the horn (launcher -y)
    sk, pad = make_pin(doc, body, ref)
    doc.recompute()
    if hook.Shape.BoundBox.YMin > -18.5 - PIN["length"] + 0.1:
        pad.Reversed = True
        doc.recompute()
    bb = hook.Shape.BoundBox
    print(f"hook now y {bb.YMin:.2f}..{bb.YMax:.2f} (pin to {bb.YMin:.2f}; horn plane {HORN_PLANE_Y})")
    if abs(bb.YMin - (-18.5 - PIN["length"])) > 0.1 or len(body.Shape.Solids) != 1:
        raise RuntimeError("pin did not build on the servo side of the hook as one solid")

    # horn: the SG90 model carries three horns; keep the single arm, hang it down onto the pin
    servo = [o for o in LA.Group if o.TypeId == "App::Link" and o.Label.startswith("SG90")][0]
    part = servo.LinkedObject
    horns = []
    for ch in part.Group:
        b = ch.Shape.transformed(servo.Placement.toMatrix()).BoundBox
        if b.YMax < -16.0 and ch.Shape.Volume > 20:
            horns.append((b.XLength * b.ZLength, ch))
    horns.sort(key=lambda t: t[0])
    arm, others = horns[0][1], [h for _, h in horns[1:]]
    for h in others:
        h.Visibility = False
    if "hookPinHornPl" not in arm.PropertiesList:          # remember the imported pose so a re-run starts from it
        arm.addProperty("App::PropertyPlacement", "hookPinHornPl", "hookPin", "horn placement as imported")
        arm.hookPinHornPl = arm.Placement
    base = arm.hookPinHornPl
    L = servo.Placement
    pin = hook.Shape.common(Part.makeBox(20, 3.4, 20, V(20, -22, 130)))  # the pin alone (y -21..-18.6)

    def pose(deg):           # deg: arm angle from straight down, + toward +x (the latch end)
        rot = App.Placement(V(0, 0, 0), App.Rotation(V(0, 1, 0), -90.0 - deg), SHAFT)
        arm.Placement = L.inverse().multiply(rot).multiply(L).multiply(base)
        return arm.Shape.transformed(L.toMatrix())

    rest = None
    for tenth in range(300, -300, -5):                # come down from +30 deg until the arm meets the pin
        if pose(tenth / 10).common(pin).Volume > 1e-3:
            break
        rest = tenth / 10
    if rest is None:
        raise RuntimeError("horn already touches the pin at +30 deg: check the servo model")
    shape = pose(rest)
    doc.recompute()
    b = shape.BoundBox
    print(f"horn arm rests {rest:+.1f} deg from straight down (sim LATCH horn_rest_deg: 3.5), tip z {b.ZMin:.1f} "
          f"(bridge top 131.5), gap to pin {shape.distToShape(pin)[0]:.2f} mm")

    # clearances of the new pin and horn against their neighbours
    near = {o.Label: o for o in LA.Group if o.TypeId == "App::Link"
            and any(o.Label.startswith(p) for p in ("TopBridge", "servoBracket", "carriage"))}
    for nm, o in near.items():
        print(f"  pin  vs {nm}: {pin.distToShape(o.Shape)[0]:.2f} mm")
        print(f"  horn vs {nm}: {shape.distToShape(o.Shape)[0]:.2f} mm")
    print("done: check it and save" if App.GuiUp else "headless dry run: nothing saved")


main()
