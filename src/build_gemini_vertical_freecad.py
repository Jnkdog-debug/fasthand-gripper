"""Write the vertical Gemini 305 bracket as three editable FreeCAD pads."""

from pathlib import Path
import sys

from build_freecad import App, V, add_pad
from build_gemini_freecad import orient_view
import gemini_layout as g
import gemini_vertical_layout as vertical


def make_bracket(path):
    doc = App.newDocument("Gemini305VerticalBracket")
    body = doc.addObject("PartDesign::Body", "Bracket")
    body.Label = "Gemini 305 vertical bracket"
    palm_frame = App.Placement(V(0, g.PALM_FACE_Y, 0), App.Rotation(V(1, 0, 0), 90))
    add_pad(body, "Palm contact plate", g.base_outline(), g.base_holes(),
            0, g.BASE_THICKNESS, frame=palm_frame)
    web_frame = App.Placement(V(-g.WEB_WIDTH / 2, 0, 0), App.Rotation(V(1, 1, 1), 120))
    add_pad(body, "Central support web", vertical.web_outline(), [],
            0, g.WEB_WIDTH, frame=web_frame)
    camera_frame = App.Placement(V(*vertical.CAMERA_ORIGIN), App.Rotation())
    add_pad(body, "Horizontal camera contact plate", g.camera_outline(), g.camera_holes(),
            0, g.CAMERA_PLATE_THICKNESS, frame=camera_frame)
    orient_view(doc, body, (0.84, 0.53, 0.24))
    doc.saveAs(str(path))
    App.closeDocument(doc.Name)


if __name__ == "__main__":
    make_bracket(Path(sys.argv[1]).resolve())
