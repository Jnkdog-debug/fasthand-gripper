"""Millimetres. Global +Z toward the wrist, +Y along the motor shafts."""
SPACING = 86.0
TOP = 3.5          # Motor coordinate: first mounting face
BOTTOM = -19.5     # Motor coordinate: opposing mounting face
PLATE = 4.0
BRIDGE_BOTTOM = 24.8
BRIDGE_TOP = 37.0
WRIST_HEIGHT = 5.0
WRIST_HOLES = [(x,y,2.25) for x in (-15,15) for y in (-14,-2)]+[(0,-8,5)]
CASE_HOLES = [(-8,-22.5,1.05),(8,-22.5,1.05)]
WRIST_PROFILE = [(-20,-21),(20,-21),(22,-19),(22,3),(20,5),(-20,5),(-22,3),(-22,-19)]

def shift(profile,x):
    return [(u+x,v) for u,v in profile]

def holes_at(holes,x):
    return [(u+x,v,r) for u,v,r in holes]

def bridge_profile(span):
    edge=span/2+12
    return [(-edge+2,-23.5),(edge-2,-23.5),(edge,-21.5),(edge,5.5),
            (edge-2,7.5),(-edge+2,7.5),(-edge,5.5),(-edge,-21.5)]

def ear_profile(x):
    # Plan on the motor XY plane before turning the fingers downward.
    return shift([(-11.5,-30),(11.5,-30),(11.5,-17),(9.5,-14.5),
                  (-9.5,-14.5),(-11.5,-17)],x)
