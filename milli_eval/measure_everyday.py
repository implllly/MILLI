"""Read native Everyday observations for the v2 report, without evaluating rules.

Sources are relative to Everyday.report(). A latched event may have no numeric
sample from its event window. In particular a final turn angle is not the
angle at insertion, and continuous dwell is not an angular velocity reading.
"""

from collections.abc import Mapping
from math import isfinite

from .v2_rules import Rule


def _both(*fields):
    return tuple(f"{side}.{field}" for side in ("L", "R") for field in fields)


# Only these sources use the abbreviated L/R notation in the catalog.
_EARBUD_PATHS = {
    "bud_pickup": _both("lifted"),
    "bud_fit": _both("xy_mm", "z_mm", "yaw_deg", "tilt_deg"),
    "contacts": _both("both_pins_touch", "pins_mm", "tabs_N", "engaged"),
}

# Secondary witnesses available from the same native measurement. Keep peak
# and terminal samples in their own windows. Thresholds live in the rules.
_PLUG = {"mated": ("gripped", "lifted"), "released": ("touch",)}
_KEY = {"mated": ("gripped", "lifted")}
_JOTTER = {"mated": ("gripped",), "released": ("touch",)}
_LAPTOP = {
    "loaded": ("lifted", "entered"),
    "seated": ("depth_mm", "axis_error_mm", "tilt_deg", "spring_contact", "compression_mm"),
}
_REFILL = {"fed": ("gripped", "entered"), "seated": ("insertion_mm", "tilt_deg", "radial_mm")}

_EXTRA = {
    "lens": {"latched": ("turn_deg", "lock_bolt_mm", "lateral_mm", "height_mm", "tilt_deg")},
    "earbuds": {
        "lid_closed": ("lid_deg",),
        "load_guard": tuple(f"load_guard.peak.{field}" for field in
                            ("grip_N", "case_N", "lid_mNm", "dock_mm", "dock_rad")),
    },
    "binder": {"threaded": ("lifted",), "n_holes": ("holes", "offsets_mm")},
    "stapler": {
        "loaded": ("lifted",),
        "in_guide": ("tip_offsets_mm", "delta_z_mm", "stop_gap_mm"),
        "in_feed_contact": ("stop_gap_mm", "follower_mm"),
    },
    "zipper": {
        "seated_before_pull": ("captured_pin",),
        "inserted": ("pin_xy_mm",),
        "n_closed": ("closed",),
    },
    "lint-filter": {
        "flush": ("corner_heights_mm",),
        "hooks": ("offset_mm", "angle_deg"),
        "pressed": ("peak_travel_mm",),
        "latched": ("travel_mm", "offset_mm"),
    },
    **dict.fromkeys(("mac-mag", "mac-usb", "p52", "x230"), _PLUG),
    **dict.fromkeys(("cabinet", "cabinet-stocked", "chest", "chest-stocked"), _KEY),
    "jotter": _JOTTER,
    "jotter-change": {**_JOTTER, "old_pulled": ("old_pinched",), "old_distance_mm": ("old_xyz_mm",)},
    "pods": {"mated": ("gripped",), "released": ("touch",), "lift_mm": ("bud_lift_mm",)},
    "laptop-power": _LAPTOP,
    "laptop-usbc": {**_LAPTOP, "seated": (*_LAPTOP["seated"], "roll_deg")},
    "keycap": {
        "seated": ("lateral_mm", "axial_mm", "tilt_deg", "twist_deg", "flex_mm"),
        "pressed": ("max_travel_mm",),
        "returned": ("travel_mm",),
    },
    "remote": {"cells": ("compression_mm",)},
    "ear-tip": {
        "entered": ("picked",),
        "seated": ("depth_mm", "tilt_deg", "offset_mm", "twist_deg", "spread_mm"),
        "crossed": ("peak_spread_mm",),
        "withdrawn": ("released",),
    },
    "refill": _REFILL,
    "change-refill": {
        **_REFILL,
        "withdrawn": ("spent_gripped",),
        "spent_stable_s": ("spent_on_desk", "spent_tail_x_mm", "spent_tail_radial_mm"),
    },
    "door-key": {"seated": ("lifted", "entered")},
    "lockbox": {"inserted": ("picked",)},
    "shirt-button": {
        "through": ("touched", "entered"),
        "retained": ("offset_mm", "disc_low_mm", "spread_mm", "fold_deg"),
        "damaged": ("peak_spread_mm",),
    },
    "zip-bag": {"closed": ("stations", "max_gap_mm", "open_length_mm", "touched", "seated")},
    "bottle": {"engaged": ("lifted",)},
    "yellow-leaf": {
        "detached": ("peak_load_N",),
        "grasped_at_rupture": ("gripped",),
        "damaged": ("green_lost",),
    },
}


def _scalar(value):
    return type(value) in (bool, int) or (type(value) is float and isfinite(value))


def _read(metrics, path):
    if path == "xyz_in_mate_mm[0]":
        xyz = metrics.get("xyz_in_mate_mm")
        if isinstance(xyz, (list, tuple)) and len(xyz) == 3 and _scalar(xyz[0]):
            return xyz[0]
        return None
    value = metrics
    for field in path.split("."):
        if not isinstance(value, Mapping):
            return None
        value = value.get(field)
    if _scalar(value):
        return value
    if isinstance(value, (list, tuple)) and value:
        # In remote.measure(), a null slot means an observed empty position.
        if all(_scalar(v) or (path == "seated_cells" and v is None) for v in value):
            return list(value)
    return None


def measurements(task, rule, metrics):
    """Return only recorded values for a flat task slug and an Everyday Rule."""
    if not isinstance(task, str) or task not in _EXTRA or not isinstance(rule, Rule):
        return {}
    if not isinstance(metrics, Mapping):
        return {}
    paths = _EARBUD_PATHS.get(rule.key) if task == "earbuds" else None
    if paths is None:
        paths = tuple(rule.source.split(", "))
    paths += _EXTRA[task].get(rule.key, ())
    return {path: value for path in paths if (value := _read(metrics, path)) is not None}
