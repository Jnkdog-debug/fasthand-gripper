"""FR3 adapter dimensions in mm, viewed from the robot-side face."""
from math import sqrt

PLATE_OD = 70.0
THICKNESS = 13.0
FR3_PCD = 50.0
OFFSET = FR3_PCD / (2 * sqrt(2))
ROBOT_HOLES = [(x,y) for x in (-OFFSET,OFFSET) for y in (-OFFSET,OFFSET)]
ROBOT_CLEARANCE = 6.6
COUNTERBORE = 11.5
COUNTERBORE_DEPTH = 6.5
DOWEL = (0.0,25.0)
DOWEL_DIA = 6.0
DOWEL_DEPTH = 6.0
PALM_HOLES = [(x,y) for x in (-15.0,15.0) for y in (-6.0,6.0)]
PALM_TAP_DRILL = 3.3
PALM_DRILL_DEPTH = 9.5
PALM_THREAD_DEPTH = 8.0
WIRE_DIA = 10.0
PALM_XYZ = (0.0,-8.0,42.0)
