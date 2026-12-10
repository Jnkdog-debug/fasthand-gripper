"""FR3 short-finger installation with a 63.30 mm printed collar bore."""

import build123d as bd
from cad import model

from fr3_adapter import cylinder
import fr3_collar_layout as g
from fr3_collar_633_layout import COLLAR_INNER_DIAMETER
from gemini_mount import label, palm_with_gemini305_mount
from short_finger import gemini305_short_finger_fit


@model
def palm_collar_633():
    source = palm_with_gemini305_mount().shape
    outer = cylinder(0, g.CENTER_Y, g.SEAT_Z, g.COLLAR_OD, g.COLLAR_HEIGHT)
    bore = cylinder(0, g.CENTER_Y, g.SEAT_Z - 0.1, COLLAR_INNER_DIAMETER, g.COLLAR_HEIGHT + 0.2)
    body = source.fuse(outer.cut(bore))
    assert len(body.solids()) == 1 and body.is_valid
    return label(body, "FR3 collar palm ID 63.30 mm", "#4e8498")


@model
def short_finger_fit_collar_633():
    original = gemini305_short_finger_fit().shape
    palm, = [part for part in original.children if part.label == "FR3 collar palm with Gemini mount pilots"]
    parts = [palm_collar_633().shape if part is palm else part for part in original.children]
    return bd.Compound(children=parts, label="FastHand FR3 short fingers with 63.30 mm collar")


if __name__ == "__main__":
    palm_collar_633()
    short_finger_fit_collar_633()
