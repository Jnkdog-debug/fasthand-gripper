"""Dimensions and datum for the shortened FastHand proximal yoke."""

from math import sqrt

ORIGINAL_AXIS_SPACING = 57.5
SHORTEN_BY = 10.0
SEAM_Z = -14.5
# From the shoulder seat to the elbow seat in the straight STEP assembly.
DX = 1.1204414946013
SINE = DX / ORIGINAL_AXIS_SPACING
COSINE = sqrt(1 - SINE**2)
LONG_AXIS_UP = (-SINE, 0, COSINE)
TRANSVERSE = (COSINE, 0, SINE)
