"""FreeCAD master retaining the imported U-yoke and an editable trim length."""

from pathlib import Path
import sys

from build_freecad import App, Part, V
import short_finger_layout as g

ROOT = Path(__file__).resolve().parent.parent
DEFAULT_INPUT = ROOT / "STEP" / "v04" / "FastHand_Palm_Fit_V04.step"


def normalized_source(path):
    assembly = Part.read(str(path))
    source, = [
        solid for solid in assembly.Solids
        if solid.BoundBox.XMax < -25 and abs(solid.Volume - 7179.568970468) < 0.01
    ]
    frame = App.Placement(V(-43, 0, 0), App.Rotation(
        V(*g.TRANSVERSE), V(0, 1, 0), V(*g.LONG_AXIS_UP), "ZXY"
    ))
    source.Placement = frame.inverse() * source.Placement
    return source


def box(doc, name, low, high):
    cutter = doc.addObject("Part::Box", name)
    cutter.Length = 100
    cutter.Width = 100
    cutter.Height = high - low
    cutter.Placement.Base = V(-50, -50, low)
    return cutter


def common(doc, name, first, second):
    result = doc.addObject("Part::Common", name)
    result.Base, result.Tool = first, second
    return result


def make_yoke(destination, source_path=DEFAULT_INPUT):
    doc = App.newDocument("ShortProximalYoke")
    params = doc.addObject("Spreadsheet::Sheet", "Dimensions")
    params.Label = "Short proximal yoke dimensions"
    params.setColumnWidth("A", 260)
    params.set("A1", "Removed length along finger axis")
    params.set("B1", f"{g.SHORTEN_BY:g} mm")
    params.setAlias("B1", "Shortening")
    params.set("A2", "Shoulder to elbow measured from CAD")
    params.set("B2", f"={g.ORIGINAL_AXIS_SPACING} mm - Shortening")
    params.set("A3", "Shortening range checked")
    params.set("B3", "8 to 12.5 mm")
    original = doc.addObject("Part::Feature", "OriginalYoke")
    original.Label = "Original U-yoke with Ø18 seats"
    original.Shape = normalized_source(source_path)

    moved = doc.addObject("Part::Feature", "ElbowBlank")
    moved.Label = "Yoke reference shifted toward shoulder"
    moved.Shape = original.Shape.copy()
    initial_z = moved.Placement.Base.z
    moved.setExpression("Placement.Base.z", f"({initial_z:.14g} mm) + Dimensions.Shortening")
    upper = common(doc, "ShoulderSegment", original, box(doc, "ShoulderLimit", g.SEAM_Z, 30))
    lower = common(doc, "ElbowSegment", moved, box(doc, "ElbowLimit", -95, g.SEAM_Z))

    body = doc.addObject("Part::Fuse", "ShortYoke")
    body.Label = "Proximal U-yoke 18 mm, shortened"
    body.Base, body.Tool, body.Refine = upper, lower, True
    doc.recompute()
    assert body.Shape.isValid() and len(body.Shape.Solids) == 1, (body.State, lower.State)
    if App.GuiUp:
        import FreeCADGui as Gui
        for feature in doc.Objects:
            if feature.ViewObject and hasattr(feature.ViewObject, "Visibility"):
                feature.Visibility = feature == body
        body.ViewObject.ShapeColor = (0.58, 0.67, 0.75)
        view = Gui.getDocument(doc.Name).activeView()
        view.viewAxonometric()
        view.fitAll()
    doc.recompute()
    doc.saveAs(str(destination))
    App.closeDocument(doc.Name)


if __name__ == "__main__":
    make_yoke(Path(sys.argv[1]).resolve())
