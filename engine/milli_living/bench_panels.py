"""Axis-aligned work surfaces around the Tianji column, in millimetres.

This module is also imported by the standalone Cycles worker.
"""

COLUMN = (-99.0, -51.0, 9.1, 51.0)


def panels(left, bottom, right, top):
    """Subtract the mast cross-section plus 1 mm assembly clearance."""
    x0, y0, x1, y1 = COLUMN
    x0, x1 = max(left, x0 - 1), min(right, x1 + 1)
    y0, y1 = max(bottom, y0 - 1), min(top, y1 + 1)
    if x1 <= x0 or y1 <= y0:
        return [(left, bottom, right, top)]
    pieces = [
        (x1, bottom, right, top),
        (left, bottom, x0, top),
        (x0, bottom, x1, y0),
        (x0, y1, x1, top),
    ]
    return [
        bounds for bounds in pieces if bounds[0] < bounds[2] and bounds[1] < bounds[3]
    ]
