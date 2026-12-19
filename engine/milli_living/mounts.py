"""Shared keep-out areas for seeded Everyday placements, in millimetres."""

import numpy as np
from shapely import box, union_all
from shapely.affinity import rotate, translate

from .bench_panels import COLUMN, panels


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


# Cross sections at cable height. Coordinates are shared by all six rigs.
AC_FOOT = ((-66.1, -150, 47.6, 150), (-66.1, -300, 74, -150), (-66.1, 150, 74, 300))
BENCH_MOUNTS = union_all([TABLE_MOUNTS, box(*COLUMN), *(box(*b) for b in AC_FOOT)])


def clear_lead(points, transform, start, radius):
    """Rebend a loose lead without moving the plug or changing segment lengths."""
    from shapely import LineString

    def clear(path):
        xy = start[:2] + path[:, :2] @ transform[:2, :2].T
        return LineString(xy).distance(BENCH_MOUNTS) > radius

    if clear(points):
        return points
    delta = np.diff(points, axis=0)
    lengths = np.linalg.norm(delta[:, :2], axis=1)
    initial = np.arctan2(delta[0, 1], delta[0, 0])
    for sweep in (0.285, 0.265, 0.245, 0.30, -0.25, -0.285):
        angle = initial + np.arange(len(delta)) * sweep
        path = points.copy()
        steps = lengths[:, None] * np.column_stack((np.cos(angle), np.sin(angle)))
        path[1:, :2] = path[0, :2] + steps.cumsum(axis=0)
        if clear(path):
            return path
    return None


def station_contacts(root, platform):
    """Fit the frame to the fixed support without moving any workpiece."""
    from copy import deepcopy
    from engine.milli_robots.rig import fmt
    from .parts import box as collider

    world = root.find("worldbody")
    base = world.find("body[@name='base_link']")
    if platform == "ac":
        for i, (x0, y0, x1, y1) in enumerate(AC_FOOT):
            collider(
                base,
                f"plinth/{i}",
                ((x0 + x1) / 2, (y0 + y1) / 2, -42.5),
                (x1 - x0, y1 - y0, 85),
            )
        collider(base, "mast/support", (29.1, 0, 125), (35, 50, 250))
        collider(base, "mast/head", (51.8, 0, 260), (80.4, 50, 30))
    if platform != "tianji":
        return

    # The mobile chassis stands below bench height. Its upright passes through
    # the support plane. Retain the entire surrounding surface and friction.
    collider(base, "station/upright", (0, 0, 777), (102, 108.1, 382))
    for plane in world.findall("geom"):
        key = plane.get("name")
        if key not in {"desk", "underlay", "entry/floor", "balcony/floor"}:
            continue
        p = np.fromstring(plane.get("pos"), sep=" ") * 1000
        s = np.fromstring(plane.get("size"), sep=" ") * 1000
        left, bottom, _ = p - s
        right, top, _ = p + s
        sections = panels(left, bottom, right, top)
        for index, (u, v, w, h) in enumerate(sections):
            obj = plane if index == 0 else deepcopy(plane)
            if index:
                obj.set("name", f"{key}/panel{index}")
                world.append(obj)
            obj.set("pos", fmt(np.array([(u + w) / 2, (v + h) / 2, p[2]]) * 0.001))
            obj.set("size", fmt(np.array([(w - u) / 2, (h - v) / 2, s[2]]) * 0.001))
