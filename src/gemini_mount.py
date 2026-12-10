"""FastHand FR3 palm accessory for the USB Orbbec Gemini 305."""

import build123d as bd
from cad import model

import gemini_layout as g
from fr3_collar import fr3_collar_palm
from gripper import plate


TILT = model.param("camera_tilt_from_down", g.TILT, min=24, max=42, unit="deg")


def camera_frame():
    return bd.Pos(*g.CAMERA_ROW_ORIGIN) * bd.Rot(TILT, 0, 0)


def label(shape, name, color):
    shape.label = name
    shape.color = color
    return shape


@model
def gemini305_bracket():
    assert 0 < g.CAMERA_SCREW_LENGTH - g.CAMERA_PLATE_THICKNESS <= g.CAMERA_MAX_ENGAGEMENT
    base_plane = bd.Pos(0, g.PALM_FACE_Y, 0) * bd.Rot(90, 0, 0)
    base = base_plane * plate(g.base_outline(), g.base_holes(), 0, g.BASE_THICKNESS)
    web_plane = bd.Plane(origin=(-g.WEB_WIDTH / 2, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0))
    web = web_plane.location * plate(g.web_outline(TILT), [], 0, g.WEB_WIDTH)
    camera = camera_frame() * plate(g.camera_outline(), g.camera_holes(), 0, g.CAMERA_PLATE_THICKNESS)
    body = base.fuse(web, camera)
    assert len(body.solids()) == 1 and body.is_valid
    return label(body, "Gemini 305 removable bracket", "#d5883c")


@model
def palm_with_gemini305_mount():
    source = fr3_collar_palm().shape
    center_y = g.PALM_FACE_Y + (g.PALM_PILOT_DEPTH - 0.1) / 2
    tools = [
        bd.Pos(x, center_y, z) * bd.Rot(90, 0, 0) *
        bd.Cylinder(radius, g.PALM_PILOT_DEPTH + 0.1)
        for x, z, radius in g.base_holes(g.PALM_PILOT_DIAMETER)
    ]
    body = source.cut(*tools)
    assert len(body.solids()) == 1 and body.is_valid
    return label(body, "FR3 collar palm with Gemini mount pilots", "#4e8498")


if __name__ == "__main__":
    gemini305_bracket()
    palm_with_gemini305_mount()
