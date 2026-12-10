"""Save a native FreeCAD palm variant with an editable collar bore dimension."""

from pathlib import Path
import sys

from build_freecad import App
from build_gemini_freecad import orient_view
import fr3_collar_layout as g
from fr3_collar_633_layout import COLLAR_INNER_DIAMETER


def make_palm(source, destination):
    doc = App.openDocument(str(source))
    body = doc.getObject("Palm")
    body.Label = "FastHand FR3 palm with 63.30 mm collar"
    profile = doc.getObject("CollarProfile")
    radius_index, = [
        index for index, constraint in enumerate(profile.Constraints)
        if constraint.Type == "Radius" and abs(constraint.Value - g.COLLAR_ID / 2) < 1e-6
    ]
    dimensions = doc.getObject("Dimensions")
    dimensions.set("A2", "FR3 collar bore diameter")
    dimensions.set("B2", f"{COLLAR_INNER_DIAMETER:.2f} mm")
    dimensions.setAlias("B2", "CollarInnerDiameter")
    profile.setExpression(f"Constraints[{radius_index}]", "Dimensions.CollarInnerDiameter / 2")
    doc.recompute()
    assert profile.FullyConstrained
    assert body.Shape.isValid() and len(body.Shape.Solids) == 1
    orient_view(doc, body, (0.31, 0.52, 0.60))
    doc.saveAs(str(destination))
    App.closeDocument(doc.Name)


if __name__ == "__main__":
    make_palm(Path(sys.argv[1]).resolve(), Path(sys.argv[2]).resolve())
