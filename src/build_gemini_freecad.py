"""Write editable FreeCAD documents for the Gemini 305 bracket and drilled palm."""

from pathlib import Path
import sys

from build_freecad import App, Part, Sketcher, V, add_pad, constrain_point
import gemini_layout as g


def orient_view(doc, body, color):
    if not App.GuiUp:
        return
    import FreeCADGui as Gui

    for feature in body.Group:
        if feature.ViewObject:
            feature.Visibility = feature == body.Tip
    body.ViewObject.ShapeColor = color
    active_view = Gui.getDocument(doc.Name).activeView()
    active_view.viewAxonometric()
    active_view.fitAll()


def make_bracket(path):
    doc = App.newDocument("Gemini305Bracket")
    body = doc.addObject("PartDesign::Body", "Bracket")
    body.Label = "Gemini 305 removable bracket"
    frame = App.Placement(V(0, g.PALM_FACE_Y, 0), App.Rotation(V(1, 0, 0), 90))
    add_pad(body, "Palm contact plate", g.base_outline(), g.base_holes(), 0, g.BASE_THICKNESS, frame=frame)
    frame = App.Placement(V(-g.WEB_WIDTH / 2, 0, 0), App.Rotation(V(1, 1, 1), 120))
    add_pad(body, "Central support web", g.web_outline(), [], 0, g.WEB_WIDTH, frame=frame)
    frame = App.Placement(V(*g.CAMERA_ROW_ORIGIN), App.Rotation(V(1, 0, 0), g.TILT))
    add_pad(
        body, "Inclined camera contact plate", g.camera_outline(), g.camera_holes(),
        0, g.CAMERA_PLATE_THICKNESS, frame=frame,
    )
    orient_view(doc, body, (0.84, 0.53, 0.24))
    doc.saveAs(str(path))
    App.closeDocument(doc.Name)


def make_palm(source, path):
    doc = App.openDocument(str(source))
    body = doc.getObject("Palm")
    body.Label = "FastHand FR3 collar palm with Gemini mount"
    profile = body.newObject("Sketcher::SketchObject", "CameraMountPilotSketch")
    profile.Label = "Two camera bracket pilots on the front palm face"
    profile.Placement = App.Placement(V(0, g.PALM_FACE_Y, 0), App.Rotation(V(1, 0, 0), 90))
    for x, z, radius in g.base_holes(g.PALM_PILOT_DIAMETER):
        index = profile.addGeometry(Part.Circle(V(x, z, 0), V(0, 0, 1), radius), False)
        constrain_point(profile, index, 3, (x, z), (x, z), None)
        profile.addConstraint(Sketcher.Constraint("Radius", index, radius))
    pocket = body.newObject("PartDesign::Pocket", "CameraMountPilots")
    pocket.Label = "Two 2.5 mm blind pilots, 8 mm deep"
    pocket.Profile = profile
    pocket.Length = g.PALM_PILOT_DEPTH
    doc.recompute()
    assert not pocket.Shape.isNull() and pocket.Shape.isValid() and len(pocket.Shape.Solids) == 1
    orient_view(doc, body, (0.31, 0.52, 0.60))
    doc.saveAs(str(path))
    App.closeDocument(doc.Name)


def make(output_dir, palm_source):
    make_bracket(output_dir / "Gemini305_Bracket.FCStd")
    make_palm(palm_source, output_dir / "FastHand_FR3_Palm_Gemini305.FCStd")


if __name__ == "__main__":
    make(Path(sys.argv[1]).resolve(), Path(sys.argv[2]).resolve())
