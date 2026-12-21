"""Show finished part geometry without sketches, planes, or Assembly joints.

In FreeCAD: open jordanv2.FCStd and run show_tips.py from Macro > Macros....
It shows each PartDesign body's Tip and finished links/standalone feature tips,
then saves the view state. Construction sketches, origin planes and joints stay hidden.
Run in the GUI; FreeCADCmd has no ViewObject visibility state.
"""
import os

import FreeCAD as App


HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in dir() else os.getcwd()
doc = App.ActiveDocument
if doc is None:
    doc = App.openDocument(os.path.join(HERE, "..", "..", "..", "models", "cad", "jordanv2.FCStd"))
if not App.GuiUp:
    raise RuntimeError("Run show_tips.py in the FreeCAD GUI; FreeCADCmd cannot save view visibility.")

# Start from a clean view so only final solid geometry is displayed.
for obj in doc.Objects:
    try:
        obj.ViewObject.Visibility = False
    except Exception:
        pass

shown = set()
links = [o for o in doc.Objects if o.TypeId == "App::Link"]
linked_objects = {o.LinkedObject.Name for o in links if o.LinkedObject is not None}
assembly_links = {
    child.Name
    for assembly in doc.Objects
    if assembly.TypeId == "Assembly::AssemblyObject"
    for child in assembly.Group
    if child.TypeId == "App::Link"
}

# A PartDesign body displays its Tip unless an assembly link places that body.
# Showing both the source body and its link would duplicate it at the origin.
for body in (o for o in doc.Objects if o.TypeId == "PartDesign::Body"):
    tip = body.Tip
    if tip is not None and body.Name not in linked_objects:
        body.ViewObject.Visibility = True
        tip.ViewObject.Visibility = True
        shown.add(tip.Name)

# Assembly links are the placed instances; nested component links stay hidden.
for obj in links:
    if assembly_links and obj.Name not in assembly_links:
        continue
    try:
        if not obj.Shape.isNull() and obj.Shape.isValid() and obj.Shape.Solids:
            obj.ViewObject.Visibility = True
            shown.add(obj.Name)
    except Exception:
        pass

# Also support older standalone Part feature chains outside PartDesign bodies:
# show their terminal shape feature, not each intermediate result.
for obj in doc.Objects:
    if obj.Name in shown or obj.Name in linked_objects or obj.TypeId != "Part::Feature":
        continue
    if any(parent.TypeId == "PartDesign::Body" for parent in obj.InList):
        continue
    try:
        if obj.Shape.isNull() or not obj.Shape.isValid() or not obj.Shape.Solids:
            continue
        has_shape_child = any(
            child.TypeId == "Part::Feature"
            and not child.Shape.isNull()
            and child.Shape.Solids
            for child in obj.OutList
        )
        if not has_shape_child:
            obj.ViewObject.Visibility = True
            shown.add(obj.Name)
    except Exception:
        pass

Gui.activeDocument().activeView().fitAll()
doc.save()
print(f"Shown {len(shown)} final part shapes; planes, sketches, and joints remain hidden")
