doc = App.ActiveDocument
if doc is None:
    raise RuntimeError("Open the assembly document first.")

found = 0

for obj in doc.Objects:
    if obj.TypeId != "Sketcher::SketchObject":
        continue

    diameters = []
    for index, constraint in enumerate(obj.Constraints):
        # Driving/reference state belongs to the SketchObject API; it is not
        # exposed as constraint.isDriving in FreeCAD's Python bindings.
        if constraint.Type == "Diameter" and obj.getDriving(index):
            diameters.append(float(constraint.Value))

    if not diameters:
        continue

    found += 1
    unique = sorted(set(round(d, 4) for d in diameters))
    status = "OK" if len(unique) == 1 else "MISMATCH"

    print(
        "{} | {} | diameters: {} | {}".format(
            obj.Name,
            obj.Label,
            ", ".join("{} mm".format(d) for d in unique),
            status,
        )
    )

if found == 0:
    print("No driving diameter constraints found in sketch objects.")
