"""Dimensions in mm. World X is across the fingers and Z points to the wrist."""

from math import cos, radians, sin

PALM_FACE_Y = -46.0
PALM_SCREW_Z = 32.4
PALM_SCREW_PITCH = 20.0
PALM_PILOT_DIAMETER = 2.5
PALM_PILOT_DEPTH = 8.0
BASE_WIDTH = 28.0
BASE_HEIGHT = 14.0
BASE_THICKNESS = 4.0
WEB_WIDTH = 12.0

CAMERA_SCREW_PITCH = 20.0
CAMERA_MAX_ENGAGEMENT = 4.8
CAMERA_SCREW_LENGTH = 8.0
CAMERA_PLATE_THICKNESS = 4.0
CAMERA_PLATE_WIDTH = 30.0
CAMERA_PLATE_HEIGHT = 14.0
CAMERA_BODY_HEIGHT = 42.0
CAMERA_ROW_ORIGIN = (0.0, -73.0, 16.0)
TILT = 32.0
CLEARANCE_DIAMETER = 3.4


def clipped_rectangle(width, height, corner, center_y=0.0):
    x, y = width / 2, height / 2
    corners = [
        (-x + corner, -y), (x - corner, -y), (x, -y + corner),
        (x, y - corner), (x - corner, y), (-x + corner, y),
        (-x, y - corner), (-x, -y + corner),
    ]
    return [(u, v + center_y) for u, v in corners]


def hole_row(pitch, radius, y=0.0):
    return [(-pitch / 2, y, radius), (pitch / 2, y, radius)]


def base_outline():
    return clipped_rectangle(BASE_WIDTH, BASE_HEIGHT, 1.2, PALM_SCREW_Z)


def base_holes(diameter=CLEARANCE_DIAMETER):
    return hole_row(PALM_SCREW_PITCH, diameter / 2, PALM_SCREW_Z)


def camera_outline():
    return clipped_rectangle(CAMERA_PLATE_WIDTH, CAMERA_PLATE_HEIGHT, 1.5)


def camera_holes():
    return hole_row(CAMERA_SCREW_PITCH, CLEARANCE_DIAMETER / 2)


def camera_yz(v, w, tilt=TILT, origin=CAMERA_ROW_ORIGIN):
    angle = radians(tilt)
    return (
        origin[1] + v * cos(angle) - w * sin(angle),
        origin[2] + v * sin(angle) + w * cos(angle),
    )


def web_outline(tilt=TILT, origin=CAMERA_ROW_ORIGIN):
    # Overlap both pads by 0.8 mm so the three pads form one solid.
    join = CAMERA_PLATE_THICKNESS - 0.8
    base_y = PALM_FACE_Y - BASE_THICKNESS + 0.8
    # Keep the lower web edge behind the enclosure until past its upper edge.
    upper_relief = camera_yz(CAMERA_BODY_HEIGHT / 2 + 1.4, 1.2, tilt, origin)
    return [
        (base_y, PALM_SCREW_Z - 5),
        upper_relief,
        camera_yz(-5.8, join, tilt, origin),
        camera_yz(5.8, join, tilt, origin),
        (PALM_FACE_Y - 15, PALM_SCREW_Z + 3.4),
        (base_y, PALM_SCREW_Z + 5),
    ]
