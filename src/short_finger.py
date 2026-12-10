"""Short proximal yoke and Gemini 305 installation assembly."""

import build123d as bd
from cad import model

from fr3_collar import SPAN
from gemini_mount import label
from gemini_vertical import gemini305_vertical_fit
import short_finger_layout as g


def finger_frame(side):
    return bd.Plane(
        origin=(side * SPAN / 2, 0, 0),
        x_dir=g.TRANSVERSE,
        z_dir=g.LONG_AXIS_UP,
    ).location


def finger_occurrences():
    stock = gemini305_vertical_fit().shape
    fingers = [child for child in stock.children if child.label.endswith("_reference_finger")]
    assert len(fingers) == 2
    fingers.sort(key=lambda child: child.bounding_box().center().X)
    return stock, fingers


def proximal_blank(finger, frame):
    yoke, = [child for child in finger.children if child.label == "Proximal_yoke_18mm"]
    return frame.inverse() * yoke


def limit_solid(z0, z1):
    return bd.Pos(-50, -50, z0) * bd.Box(
        100, 100, z1 - z0, align=(bd.Align.MIN, bd.Align.MIN, bd.Align.MIN)
    )


def shortened_yoke(blank):
    shoulder = blank.intersect(limit_solid(g.SEAM_Z, 30))
    elbow = blank.intersect(limit_solid(-95, g.SEAM_Z - g.SHORTEN_BY))
    shift = bd.Pos(0, 0, g.SHORTEN_BY)
    parts = [*shoulder, *[shift * piece for piece in elbow]]
    body = parts[0].fuse(*parts[1:])
    assert len(body.solids()) == 1 and body.is_valid
    return label(body, "Proximal yoke 18mm short 10mm", "#93aabf")


@model
def proximal_yoke_short_10():
    _, fingers = finger_occurrences()
    return shortened_yoke(proximal_blank(fingers[0], finger_frame(-1)))


def shorter_finger(side, stock, yoke):
    frame = finger_frame(side)
    elbow_shift = frame * bd.Pos(0, 0, g.SHORTEN_BY) * frame.inverse()
    root, = [child for child in stock.children if child.label == "NAUO5"]
    elbow = [
        child for child in stock.children
        if child.label in {"NAUO1", "Distal_yoke_18mm"}
        or child.bounding_box().min.Z < -95
    ]
    assert len(stock.children) == 5 and len(elbow) == 3
    parts = [root, frame * yoke, *[elbow_shift * child for child in elbow]]
    return bd.Compound(children=parts, label=stock.label)


@model
def gemini305_short_finger_fit():
    stock, fingers = finger_occurrences()
    base_yoke = proximal_yoke_short_10().shape
    # Both sides use the same yoke. The original right fingertip remains mirrored.
    for side, finger in zip((-1, 1), fingers):
        blank = proximal_blank(finger, finger_frame(side))
        other_yoke = shortened_yoke(blank)
        assert abs(other_yoke.volume - base_yoke.volume) < 1e-5
        assert abs(sum(piece.volume for piece in other_yoke.intersect(base_yoke)) - base_yoke.volume) < 1e-4
    updated_fingers = [
        shorter_finger(side, finger, base_yoke) for side, finger in zip((-1, 1), fingers)
    ]
    stationary = [part for part in stock.children if not part.label.endswith("_reference_finger")]
    return bd.Compound(children=[*stationary, *updated_fingers],
                       label="FastHand FR3 short proximal fingers with vertical Gemini 305")


if __name__ == "__main__":
    proximal_yoke_short_10()
    gemini305_short_finger_fit()
