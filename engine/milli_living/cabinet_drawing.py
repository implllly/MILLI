"""Editable drawing for the flat-key cabinet lock in mm. CC0-1.0.

Bachmann, US 1,526,110, figs. 2–11. This is a nominal, independently
dimensioned reconstruction, rotated in the door plane. See cabinet_assets.
"""

from math import cos, radians, sin, sqrt

AXIS = 120.65
DRIVE, DEPTH = -23.6, 24.8
CRANK, LINK, DEAD = 9.2, 23.0, radians(4.5)
PIN_X, PIN_Z = CRANK * cos(DEAD), -CRANK * sin(DEAD)
SLIDE_X = PIN_X + sqrt(LINK * LINK - PIN_Z * PIN_Z)
WIDTH, THICK, NOTCH = 7.6, 2.4, 4.19
PLATES = (-19.25, -13.04)
BOW, BOW_R, BOW_HOLE = 44.0, 12.78, 6.12


def bit_runs():
    """Distance from key tip along shank, millimetres."""
    y = 0.0
    for v in PLATES:
        p = DEPTH + v
        yield y, p - 1.52, WIDTH
        yield p - 1.52, p + 1.52, NOTCH
        y = p + 1.52
    yield y, 33.41, WIDTH
