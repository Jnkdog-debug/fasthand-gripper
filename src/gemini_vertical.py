"""Bracket and installation assembly for a vertically downward Gemini 305."""

import build123d as bd
from cad import model, step

import gemini_layout as g
import gemini_vertical_layout as vertical
from fr3_collar import fr3_collar_fit
from gemini_fit import CAMERA_STEP, camera_vendor_to_local
from gemini_mount import label, palm_with_gemini305_mount
from gripper import plate


@model
def gemini305_vertical_bracket():
    base_frame = bd.Pos(0, g.PALM_FACE_Y, 0) * bd.Rot(90, 0, 0)
    base = base_frame * plate(g.base_outline(), g.base_holes(), 0, g.BASE_THICKNESS)
    web_frame = bd.Plane(origin=(-g.WEB_WIDTH / 2, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0))
    web = web_frame.location * plate(vertical.web_outline(), [], 0, g.WEB_WIDTH)
    camera_plate = bd.Pos(*vertical.CAMERA_ORIGIN) * plate(
        g.camera_outline(), g.camera_holes(), 0, g.CAMERA_PLATE_THICKNESS
    )
    body = base.fuse(web, camera_plate)
    assert len(body.solids()) == 1 and body.is_valid
    return label(body, "Gemini 305 vertical bracket", "#d5883c")


@model
def gemini305_vertical_fit():
    fingers = [
        part for part in fr3_collar_fit().shape.children if part.bounding_box().min.Z < -90
    ]
    assert len(fingers) == 2
    pose = bd.Pos(*vertical.CAMERA_ORIGIN) * camera_vendor_to_local()
    housing, *lenses = sorted(step.read(CAMERA_STEP).solids(), key=lambda part: -part.volume)
    assert len(lenses) == 2
    camera = bd.Compound(
        children=[
            label(pose * housing, "Gemini 305 enclosure", "#3b4149"),
            *[label(pose * lens, f"Gemini 305 lens {i}", "#253a55") for i, lens in enumerate(lenses, 1)],
        ],
        label="Orbbec Gemini 305 USB (official CAD)",
    )
    return bd.Compound(
        children=[palm_with_gemini305_mount().shape, *fingers, gemini305_vertical_bracket().shape, camera],
        label="FastHand FR3 with vertical Gemini 305",
    )


if __name__ == "__main__":
    gemini305_vertical_bracket()
    gemini305_vertical_fit()
