"""Direct FR3 palm interface in the installed FastHand frame, dimensions in mm."""
from fr3_layout import ROBOT_HOLES, ROBOT_CLEARANCE, COUNTERBORE, COUNTERBORE_DEPTH, DOWEL, DOWEL_DIA, DOWEL_DEPTH, WIRE_DIA
from palm_layout import BRIDGE_BOTTOM, BRIDGE_TOP

CENTER_Y = -8.0
TRANSITION_VERTICES = [(x,y+CENTER_Y) for x in (-36,36) for y in (-15.5,15.5)]
FILLET = 2.0

def bridge_outline(span):
    edge=span/2+12
    points=[
        (-edge+2,-15.5),(-36,-15.5),(-25,-26),(-14,-34),
        (14,-34),(25,-26),(36,-15.5),(edge-2,-15.5),
        (edge,-13.5),(edge,13.5),(edge-2,15.5),(36,15.5),
        (25,26),(14,34),(-14,34),(-25,26),(-36,15.5),
        (-edge+2,15.5),(-edge,13.5),(-edge,-13.5),
    ]
    return [(x,y+CENTER_Y) for x,y in points]

def on_palm(holes,diameter):
    return [(x,y+CENTER_Y,diameter/2) for x,y in holes]
