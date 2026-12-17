"""MILLI's editable dimensioned cross-section, mm. CC0-1.0.

The common SNAP LOCK cross-section and gauge references are documented
in zip_assets/SOURCE.md. Shared by the contact model and render worker.
"""

import numpy as np

WIDTH, LENGTH = 165.1, 149.225
COUNT, SPAN = 17, 157.1
PITCH = SPAN / COUNT
MOUTH = LENGTH / 2 - 13.7
X = (np.arange(COUNT) - (COUNT - 1) * 0.5) * PITCH
CLOSED, HALF = 70 * 0.0254, 55 * 0.0254
PROJECTION = {-1: 6 * 0.0254, 1: 5 * 0.0254}
WEB, SOCKET = 0.83, 1.02


def rib(side):
    r = WEB + PROJECTION[side]
    return [
        (side * y, z)
        for y, z in [
            (WEB - 0.21, 1.0),
            (r, 1.0),
            (r, 1.075),
            (WEB - 0.057, 1.35),
            (WEB - 0.21, 1.28),
        ]
    ]


def clasp(side):
    r = SOCKET - PROJECTION[side]
    return [
        (side * y, z)
        for y, z in [
            (r, -0.93),
            (r, -1.01),
            (SOCKET + 0.08, -1.26),
            (SOCKET + 0.25, -1.20),
            (SOCKET + 0.25, -0.93),
        ]
    ]
