"""Millimetres, in the servo STEP datum: output axis +Z, fingers extend +Y."""

CASE_HOLES = [(x, y, 1.05) for x in (-8, 8) for y in (-22.5, 7.5)]
HORN_HOLES = [(0, 0, 2.85), (6, 0, 1), (-6, 0, 1), (0, 6, 1), (0, -6, 1)]
CASE_FACE = 3.5
HORN_FACE = 6.5
ELBOW_LEVEL = HORN_FACE - CASE_FACE
CARRIER_T = 2.75
FINGER_T = 4.0
IDLER_FACE = -22.5
CHEEK_T = 2.75
SPACER_Y = 22.0
SPACER_HOLES = [(x, SPACER_Y, 1.3) for x in (-4.5, 4.5)]
SPACER_RADIUS = 2.65
HORN_WINDOW = 8.65
BASE_ANGLES = (-6, 11.8)
ELBOW_ANGLES = (-10, 18)
POSES = {"wide": (-6, -10), "nominal": (4, 8), "pinch": (11.8, 18)}

def rectangle(x0, x1, y0, y1):
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]

def base_outline(span):
    left, right = -span / 2, span / 2
    return [
        (left-13, -42), (right+13, -42), (right+13, 10),
        (right+10, 12), (right-10, 12), (right-13, 10),
        (right-13, -25), (left+13, -25), (left+13, 10),
        (left+10, 12), (left-10, 12), (left-13, 10),
    ]

def base_holes(span):
    return [(x + sign * span / 2, y, r) for x, y, r in CASE_HOLES for sign in (-1, 1)] + [
        (sign * span / 2, 0, HORN_WINDOW) for sign in (-1, 1)
    ] + [(x, y, 2.2) for x in (-12, 12) for y in (-37, -30)]

def proximal_outline(length):
    return [
        (-9,-10),(9,-10),(11,4),(9,12),(8,length-28),
        (12.5,length-25),(12.5,length+10),(10,length+12),(-10,length+12),
        (-12.5,length+10),(-12.5,length-25),(-8,length-28),(-9,12),(-11,4),
    ]

def proximal_holes(length):
    return HORN_HOLES + SPACER_HOLES + [(x, y + length, r) for x, y, r in CASE_HOLES] + [(0, length, HORN_WINDOW)]

U_BRIDGE_START = 16.0
U_BRIDGE_END = 20.0
TIP_MOUNT = [(0.0,-15.0),(0.0,-2.0)]

def distal_ear_outline():
    return [(-9,-9),(9,-9),(10,7),(7.5,U_BRIDGE_START),
            (7.5,U_BRIDGE_END),(-7.5,U_BRIDGE_END),(-7.5,U_BRIDGE_START),(-10,7)]

def distal_bridge_outline():
    return rectangle(-7.5,7.5,U_BRIDGE_START,U_BRIDGE_END)

def tip_outline(length, hand):
    profile = [(-7.5,U_BRIDGE_END),(7.5,U_BRIDGE_END),
               (5.5,length-21),(5.5,length-1),(4.5,length),(-4,length),
               (-7,length-4),(-8,length-20)]
    return profile if hand == 1 else [(-x,y) for x,y in reversed(profile)]

def pad_outline(length, hand, thickness):
    return rectangle(5.5,5.5+thickness,length-19,length-1) if hand == 1 else rectangle(-5.5-thickness,-5.5,length-19,length-1)


def proximal_rear_outline():
    return [(-9,-10),(9,-10),(11,4),(9,12),(8,25),(6,28),(-6,28),(-8,25),(-9,12),(-11,4)]

def rotor_component(bounds):
    x0,x1,y0,y1,z0,z1 = bounds
    return max(abs(x0),abs(x1),abs(y0),abs(y1)) < 8.8 and (
        z1 > 4.0 or (z0 < -21 and z1 < -16)
    )
