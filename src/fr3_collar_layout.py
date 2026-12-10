"""Thicker direct palm with a shallow clearance collar around the FR3 spigot."""
from fr3_direct_layout import (
    BRIDGE_BOTTOM,CENTER_Y,ROBOT_HOLES,ROBOT_CLEARANCE,COUNTERBORE,COUNTERBORE_DEPTH,
    DOWEL,DOWEL_DIA,DOWEL_DEPTH,WIRE_DIA,FILLET,on_palm,
)

SEAT_Z=40.0
COLLAR_HEIGHT=3.0
COLLAR_ID=63.6
COLLAR_OD=74.0
TRANSITION_VERTICES=[(x,y+CENTER_Y) for x in (-39,39) for y in (-15.5,15.5)]

def bridge_outline(span):
    edge=span/2+12
    points=[
        (-edge+2,-15.5),(-39,-15.5),(-27,-30),(-15,-38),
        (15,-38),(27,-30),(39,-15.5),(edge-2,-15.5),
        (edge,-13.5),(edge,13.5),(edge-2,15.5),(39,15.5),
        (27,30),(15,38),(-15,38),(-27,30),(-39,15.5),
        (-edge+2,15.5),(-edge,13.5),(-edge,-13.5),
    ]
    return [(x,y+CENTER_Y) for x,y in points]
