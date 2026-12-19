"""Diagnostic progress for failed Everyday rules with matching native readings.

Only a numeric shortfall can supply credit. Measurements at the boundary
or in the accepted range cannot quantify the failure, including when the
reported value has been rounded. Event-only observations, missing terms
and safety flags have no interpolant.
"""

from math import acos, cos, degrees, isclose, isfinite, radians


# Each timer is the native current uninterrupted interval.
_DWELL = {
    "lens": .15, "earbuds": .15, "binder": .16, "stapler": .15,
    "zipper": .18, "lint-filter": .15, "laptop-usbc": .25, "laptop-power": .25,
    "keycap": .18, "remote": .20, "ear-tip": .20, "refill": .18,
    "change-refill": .18, "door-key": .12, "lockbox": .12,
    "shirt-button": .20, "zip-bag": .20, "bottle": .20,
}
_PLUGS = ("mac-mag", "mac-usb", "p52", "x230")
_JOTTERS = ("jotter", "jotter-change")
_KEYS = ("cabinet", "cabinet-stocked", "chest", "chest-stocked")
_COUNTS = {
    ("binder", "n_holes"): 6, ("zipper", "n_closed"): 18,
    ("zip-bag", "closed"): 17, ("remote", "lifted"): 2,
}

# The hold_s tolerance is from products.measure.
_LOW = {
    **{(t, "stable_s"): s for t, s in _DWELL.items()},
    **{(t, "hold_s"): .24 - 1e-10 for t in (*_PLUGS, *_JOTTERS)},
    ("pods", "hold_s"): .24,
    **{(t, "open_hold_s"): .30 for t in _KEYS},
    **{(t, "open_deg"): 40. for t in _KEYS},
    ("zipper", "slider_mm"): 129.,
    ("jotter-change", "old_distance_mm"): 85.,
    ("pods", "lift_mm"): 6.,
    ("change-refill", "spent_stable_s"): .12,
    ("door-key", "swing_deg"): degrees(.128),
    ("lockbox", "lid_deg"): degrees(.29),
    ("bottle", "clockwise_deg"): 450.,
    ("yellow-leaf", "root_gap_mm"): 35.,
    ("yellow-leaf", "held_s"): .15,
}
_HIGH = {
    ("lens", "lateral_mm"): .88, ("lens", "tilt_deg"): 1.2,
    **{(t, "lateral_mm"): .18 if t.startswith("mac-") else .30 for t in _PLUGS},
    **{(t, "lateral_mm"): .56 for t in _JOTTERS},
    **{(t, "axis_deg"): 1.5 for t in _JOTTERS},
    ("x230", "axis_deg"): 3., ("pods", "lateral_mm"): .30,
    ("bottle", "lateral_mm"): .18, ("bottle", "tilt_deg"): .95,
}
_ABSOLUTE = {
    ("lens", "height_mm"): (.42, "height_mm"),
    ("binder", "open_deg"): (1.25, "open_deg"),
    ("stapler", "open_deg"): (1.2, "open_deg"),
    ("pods", "axial_fit"): (.32, "xyz_in_mate_mm[0]"),
    ("keycap", "returned"): (.18, "travel_mm"),
}


def _number(value):
    if type(value) not in (float, int) or not isfinite(value):
        raise ValueError
    return value


def _vector(data, field, size):
    values = data[field]
    if not isinstance(values, (list, tuple)) or len(values) != size:
        raise ValueError
    return tuple(_number(x) for x in values)


def _low(label, x, target):
    if x >= target:
        return None
    return max(0., x / target), f"{label} 下限进度 min(1, max(0, {x} / {target}))"


def _high(label, x, limit):
    if x < 0:
        raise ValueError
    if x <= limit:
        return None
    return max(0., 1 - (x - limit) / limit), f"{label} 上限进度 max(0, 1 − ({x} − {limit}) / {limit})"


def _signed(label, x, minus, plus):
    # Both tolerances are positive magnitudes relative to a target of zero.
    if x < 0:
        return _high(label + " 负偏差绝对值", -x, minus)
    return _high(label + " 正偏差", x, plus)


def _minimum(*parts):
    # Passing terms would be 1. Missing terms must instead abort the rule.
    failed = [p for p in parts if p is not None]
    if not failed:
        return None
    score, text = min(failed, key=lambda p: p[0])
    return score, "各项进度取最小值，最低项为 " + text


def _count(label, value, total):
    if type(value) is not int or not 0 <= value <= total:
        return None
    return _low(label + " 完成数", value, total)


def _lens(a):
    # photo.measure tests inserted separately as a prerequisite.
    turn = abs((_number(a["turn_deg"]) - 47 + 180) % 360 - 180)
    return _minimum(
        _high("横向偏差", _number(a["lateral_mm"]), .88),
        _high("高度偏差绝对值", abs(_number(a["height_mm"])), .42),
        _high("镜头倾角", _number(a["tilt_deg"]), 1.2),
        _high("相对 47° 的圆周角误差", turn, 3.5),
        _low("锁销伸出量", _number(a["lock_bolt_mm"]), .82),
    )


def _buds(a, contact):
    parts = []
    for side in ("L.", "R."):
        if contact:
            # Missing physical contact is not a measured force deficit.
            if a[side + "both_pins_touch"] is not True:
                return None
            if side + "tabs_N" in a and min(_vector(a, side + "tabs_N", 2)) <= .005:
                return None
            pins = _vector(a, side + "pins_mm", 2)
            parts.append(_low(side + "pins_mm 最小压入量", min(pins), .025))
        else:
            if a[side + "lifted"] is not True:
                return None
            yaw = abs((_number(a[side + "yaw_deg"]) + 180) % 360 - 180)
            parts.extend((
                _high(side + "xy_mm", _number(a[side + "xy_mm"]), .65),
                _high(side + "z_mm 绝对值", abs(_number(a[side + "z_mm"])), .24),
                _high(side + "yaw_deg 圆周角误差", yaw, 12.),
                _high(side + "tilt_deg", _number(a[side + "tilt_deg"]), 4.),
            ))
    return _minimum(*parts)


def _orientation(a, limit):
    # Same identity as v2_everyday._orientation for R and R @ Rx(pi).
    axis, angle = _number(a["axis_deg"]), _number(a["error_deg"])
    if not 0 <= axis <= angle <= 180:
        return None
    reverse_cos = cos(radians(axis)) - 1 - cos(radians(angle))
    if angle <= limit or (angle >= 180 - limit and reverse_cos >= cos(radians(limit))):
        return None
    reverse = degrees(acos(max(-1., min(1., reverse_cos))))
    if isclose(reverse, limit, rel_tol=0., abs_tol=1e-10):
        return None
    return _high("正反向较小角误差", min(angle, reverse), limit)


def _ear_tip(a):
    depth = _number(a["depth_mm"])
    return _minimum(
        _low("入座深度", depth, 3.43),
        _high("入座深度", max(0., depth), 4.24),
        _high("偏移", _number(a["offset_mm"]), .56),
        _high("倾角", _number(a["tilt_deg"]), 8.),
        _high("扭角", _number(a["twist_deg"]), 15.),
        _high("两侧最大张开量绝对值", max(map(abs, _vector(a, "spread_mm", 2))), .114),
    )


def _other(task, key, a):
    if task == "lens" and key == "latched":
        return _lens(a)
    if task == "earbuds" and key in ("bud_fit", "contacts"):
        return _buds(a, key == "contacts")
    if task == "binder" and key == "sheet_height":
        return _high("六孔最大高度", max(_vector(a, "heights_mm", 6)), 7.5)
    if task == "zipper" and key == "inserted":
        x, y = _vector(a, "pin_xy_mm", 2)
        return _minimum(_high("横向误差绝对值", abs(x), .58), _signed("纵向", y, .35, .63))
    if task == "lint-filter":
        if key == "flush":
            return _high("四角最大高度误差绝对值", max(map(abs, _vector(a, "corner_heights_mm", 4))), .35)
        if key == "pressed":
            # laundry measures travel only while hooked and touching the catch.
            x = _number(a["peak_travel_mm"])
            return _low("卡扣受压峰值", x, .43) if x >= 0 else None
        if key == "latched":
            return _minimum(_high("卡扣位移绝对值", abs(_number(a["travel_mm"])), .18),
                            _high("纵向偏差绝对值", abs(_vector(a, "offset_mm", 3)[1]), .51))
    if task in _PLUGS and key == "insertion_depth":
        depth, goal = _number(a["depth_mm"]), _number(a["goal_mm"])
        back = .23 if task == "mac-mag" else .5
        if goal <= back or goal - back <= depth <= goal + .36:
            return None
        return _signed("相对目标插深", depth - goal, back, .36)
    if task in ("mac-usb", "mac-mag", "p52", "pods") and key == "orientation":
        return _orientation(a, 6. if task == "pods" else 3.)
    if task in _JOTTERS and key == "axial_fit":
        return _signed("笔芯轴向", _number(a["xyz_in_mate_mm[0]"]), .7, 1.15)
    if task == "pods":
        if key == "clips":
            return _high("两侧卡齿最大位移绝对值", max(map(abs, _vector(a, "clip_mm", 2))), .10)
        if key == "bud_grip":
            pads = a["holding_bud"]
            if isinstance(pads, (list, tuple)) and pads and all(type(x) is int and 0 <= x <= 2 for x in pads):
                return _count("单臂最大接触指", max(pads), 2)
    if task == "remote" and key == "cells":
        slots = a["seated_cells"]
        if not isinstance(slots, (list, tuple)) or len(slots) != 2:
            return None
        cells = [v for v in slots if v is not None]
        if all(type(v) is int and v in (1, 2) for v in cells) and len(set(cells)) == len(cells):
            return _count("不同电池入槽", len(cells), 2)
    if task == "ear-tip":
        if key == "seated":
            return _ear_tip(a)
        if key == "crossed":
            # Both peak and crossing flags reset together on withdrawal.
            peaks = _vector(a, "peak_spread_mm", 2)
            if "crossed" in a:
                flags = a["crossed"]
                if not isinstance(flags, (list, tuple)) or len(flags) != 2:
                    return None
                if any(flag is not (x > .11) for flag, x in zip(flags, peaks)):
                    return None
            if min(peaks) >= 0:
                return _low("两侧接触凸缘时张开峰值的较小值", min(peaks), .11)
    if task == "bottle" and key == "gap_mm":
        return _signed("瓶口间隙", _number(a["gap_mm"]), .08, .14)
    return None


def partial(task: str, key: str, actual: dict) -> tuple[float, str] | None:
    """Read flat measurements for a FAIL only. The caller caps the score."""
    if not isinstance(task, str) or not isinstance(key, str) or not isinstance(actual, dict):
        return None
    pair = task, key
    try:
        if pair in _COUNTS:
            total = _COUNTS[pair]
            if pair == ("zip-bag", "closed") and actual.get("stations", total) != total:
                return None
            return _count(key, actual[key], total)
        if pair in _LOW:
            x = _number(actual[key])
            if x < 0 and key in ("stable_s", "hold_s", "open_hold_s", "held_s", "spent_stable_s",
                                 "old_distance_mm", "root_gap_mm"):
                return None
            return _low(key, x, _LOW[pair])
        if pair in _HIGH:
            return _high(key, _number(actual[key]), _HIGH[pair])
        if pair in _ABSOLUTE:
            limit, name = _ABSOLUTE[pair]
            return _high(name + " 绝对值", abs(_number(actual[name])), limit)
        return _other(task, key, actual)
    except (KeyError, ValueError, OverflowError):
        return None
