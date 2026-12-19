"""Shared keep-out areas for seeded Everyday placements, in millimetres."""

import numpy as np
from shapely import box, union_all
from shapely.affinity import rotate, translate


def _risers():
    # The same 121 x 118 x 42 rounded plate supports each PiPER base.
    plate = box(-45.5, -44, 45.5, 44).buffer(15, quad_segs=8)
    return union_all(
        [
            translate(rotate(plate, angle, use_radians=True), x, y)
            for x, y, angle in ((67, -70, 0), (79, 216, -0.39), (79, -216, 0.39))
        ]
    )


RISERS = _risers()
RISER_HEIGHT = 42.0
# Include both fixed camera posts. Use the union on every platform to keep
# the objects at identical poses for a given task and seed.
TABLE_MOUNTS = union_all([RISERS, box(-9, -17, 21, 17), box(3.5, 42, 28.5, 66)])

# PiPER at standby. The single and dual rigs align their three palms with
# the bench axes. Each pair of corners bounds one camera assembly, palm or
# finger in millimetres relative to its palm's XY position.
_HANDS = np.array([[366, -158, 0], [371, -201, 0], [371, 201, 0]])
_ENVELOPES = np.array(
    [
        [[14, -45.5, 230.8], [75.5, 45.5, 276]],
        [[-27, -56.1, 218.6], [27.4, 56.1, 272.7]],
        [[-15.1, -32.1, 143.8], [15.1, -26.9, 204]],
        [[-15.1, 26.9, 143.8], [15.1, 32.1, 204]],
    ]
)
_BOXES = (_HANDS[:, None, None, :] + _ENVELOPES).reshape(-1, 2, 3)
_CENTERS = _BOXES.mean(axis=1)
_HALF = np.ptp(_BOXES, axis=1) / 2


def clear_hands(center, rotation, size):
    """Test an oriented panel against all parked hand boxes by separating axes."""
    world = np.eye(3)
    cross = np.cross(world[:, None], rotation.T).reshape(-1, 3)
    axes = np.vstack((world, rotation.T, cross))
    radius = abs(axes @ rotation) @ (size * 0.5) + _HALF @ abs(axes.T)
    separated = abs((_CENTERS - center) @ axes.T) > radius
    return separated.any(axis=1).all()
