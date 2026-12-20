"""Continuous evidence for failed v2 checks in industrial tasks 01–09.

The caller owns the FAIL status and score cap. These functions never infer
unobserved contact, event duration, release, or validity from a terminal pose.
"""
from math import isclose, isfinite

from .measure_precision import _OVERLAP


def _number(value, signed=False):
    if type(value) not in (int, float) or not isfinite(value) or (not signed and value < 0):
        raise ValueError("invalid reading")
    return value


def _array(values, size, signed=False):
    if not isinstance(values, (list, tuple)) or len(values) != size or not size:
        raise ValueError("incomplete array")
    return [_number(v, signed) for v in values]


def _low(label, value, target):
    return min(1., _number(value) / target), f"{label} 达标比例 min(1, {value:.9g} / {target:g})"


def _high(label, value, limit):
    excess = max(0., _number(value) - limit)
    return max(0., 1. - excess / limit), (
        f"{label} 超限折减 min(1, max(0, 1 − ({value:.9g} − {limit:g}) / {limit:g}))")


def _combine(*parts):
    # A failed flag alone cannot quantify how close the attempt was. In
    # particular, reported numbers may be rounded into the passing region.
    value = min(v for v, _ in parts)
    if isclose(value, 1., rel_tol=1e-9):
        return None
    formulas = [s for _, s in parts]
    return value, formulas[0] if len(parts) == 1 else "取最小值（" + "，".join(formulas) + "）"


def _rj45(key, a):
    if key == "audit_depth":
        x = _number(a["final_pose_mm_deg[0]"], signed=True)
        return _combine(_low("轴向进度 max(0, 末位插深 mm)", max(0., x), 11.69))
    if key == "depth":
        lo = _number(a["detail.seating.min_depth_mm"], signed=True)
        hi = _number(a["detail.seating.max_depth_mm"], signed=True)
        if lo > hi:
            return None
        return _combine(_low("末段最小正向插深 mm", max(0., lo), 11.705),
                        _high("末段最大正向插深 mm", max(0., hi), 12.90))
    if key == "latch":
        angle = _number(a["detail.seating.tab_min_deg"], signed=True)
        return _combine(_low("压下角 max(0, −推进期最小舌角 °)", max(0., -angle), 2.),
                        _high("末段最大绝对舌角 °", a["detail.seating.tab_abs_deg"], .8))
    if key == "quality":
        return _combine(_high("配合穿透峰值 μm", a["detail.mate_um"], 20.),
                        _high("全局穿透峰值 μm", a["detail.peak_um"], 40.))
    if key == "control":
        if "detail.grip_samples" in a:
            if a.get("detail.grip_recovered") is not True:
                return None
            return _combine(_high("单次失力 ms", a["detail.grip_longest_ms"], .025),
                            _high("累计失力 ms", a["detail.grip_loss_ms"], .25))
        return _combine(_low("推进时双指最小夹持力 N", a["detail.min_grip"], .01))
    # pins lacks the wrong-pair peak. released lacks the retreat distance.
    # service_x is one sample, not the service-window minimum in pull.
    return None


def _stationary(a, limit):
    ticks = a["detail.ticks"]
    dt = _number(a["detail.dt"])
    if type(ticks) is not int or dt <= 0 or round(.2 / dt) < 1:
        return None
    return _combine(_low("已记录物理步数", ticks, round(.2 / dt)),
                    _high("末段位移极差 μm", a["detail.settled_um"], limit))


def _usb(key, a):
    if key == "depth":
        lo, hi = _array(a["detail.depth_range_mm"], 2, signed=True)
        target = _number(a["detail.depth_target_mm"])
        if lo > hi or target <= 0:
            return None
        error = max(abs(lo - target), abs(hi - target))
        return _combine(_high("末段最大绝对深度误差 mm", error, .040))
    if key == "alignment":
        return _combine(_high("最大横向误差 mm", a["detail.max_lateral_mm"], .18),
                        _high("最大姿态差 °", a["detail.rotation_deg"], 1.5))
    if key == "contacts":
        size = a["detail.desired_contacts"]
        if type(size) is not int or size <= 0:
            return None
        pins = _array(a["detail.pin_minimum_N"], size)
        count = a["detail.contact_count"]
        if type(count) is not int or count != sum(x > .005 for x in pins):
            return None
        return _combine(_low("各触点最小接触力 N", min(pins), .005),
                        _high("错接峰值 N", a["detail.wrong_pair_N"], .0005))
    if key == "retained":
        detents = _array(a["detail.detent_min_N"], 2)
        return _combine(_low("止挡最小受力 N", a["detail.at_stop_N"], .02),
                        _low("两侧卡点最小受力 N", min(detents), .01))
    if key == "stationary":
        return _stationary(a, 20.)
    if key == "released":
        return _combine(_low("工具离件距离 mm", a["detail.jaw_separation_from_part_mm"], 20.),
                        _high("夹爪残余力 N", a["detail.pad_residual_N"], .0001))
    if key == "resolution":
        return _combine(_high("内部穿透 μm", a["detail.max_internal_um"], 40.),
                        _high("触点穿透 μm", a["detail.max_signal_um"], 25.),
                        _high("全局穿透 μm", a["detail.max_all_um"], 100.))
    if key == "backed":
        springs = _array(a["detail.rear_spring_N"], 4)
        return _combine(_low("后排四处最小支承力 N", min(springs), .005))
    return None


def _icsp(key, a):
    if key == "through_all":
        # Each flag certifies one pin's entire geometric and emergence window.
        through, mapping = a["detail.through"], a["detail.pin_to_hole"]
        if (not isinstance(through, (list, tuple)) or len(through) != 6
                or not all(type(x) is bool for x in through)
                or not isinstance(mapping, (list, tuple)) or len(mapping) != 6
                or not all(type(x) is int for x in mapping) or sorted(mapping) != list(range(1, 7))):
            return None
        return _combine(_low("通过各自孔位且穿出量合格的针数", sum(through), 6))
    if key == "flush":
        # throughhole/model.py sets LAND = 0.035 mm above the board.
        lo, hi = _array(a["detail.lower_face_mm"], 2, signed=True)
        if hi < lo:
            return None
        return _combine(_low("底座最低点离板高度 mm", max(0., lo), .020),
                        _high("底座最高点离板高度 mm", max(0., hi), .075))
    if key == "stable":
        return _stationary(a, 12.)
    if key == "supported":
        return _combine(_low("最小支承力 N", a["detail.load_min_N"], .0015))
    if key == "carry" and type(a["detail.unsupported_ticks"]) is int and a["detail.unsupported_ticks"] == 0:
        return _combine(_low("抬升高度 mm", a["detail.vertical_lift_mm"], 4.),
                        _low("夹持时间 s", a["detail.duration_gripped_s"], .25))
    if key == "tilt":
        return _combine(_high("最大倾角 °", a["detail.maximum_tilt_deg"], 1.5))
    if key == "peak_pin":
        return _combine(_high("针脚穿透峰值 μm", a["detail.peak_pin_um"], 12.))
    if key == "all_contacts":
        return _combine(_high("全局穿透峰值 μm", a["detail.peak_all_um"], 45.))
    return None


_OVERLAP_LIMIT = {"jaw_penetration": 100., "socket": 20., "thread": 20.,
                  "guide": 14., "head": 50., "feeder": 50.}


def _m3(key, a):
    if key in _OVERLAP:
        peak = max(_number(a[f"detail.detail.peak_overlap_um[{i}]"]) for i in _OVERLAP[key])
        return _combine(_high("该接触区穿透峰值 μm", peak, _OVERLAP_LIMIT[key]))
    if key == "withdrawn":
        return _combine(_low("工具中心距螺钉 mm", a["detail.detail.tcp_distance_mm"], 14.))
    stage, _, name = key.partition(".")
    prefix = f"detail.detail.{stage}."
    if key == "half.part_still":
        return _combine(_high("半插深度极差 μm", a[prefix + "end_range_um"], 10.))
    if key == "store.location":
        return _combine(_high("供料座最大偏心 mm", a[prefix + "end_feed_error_mm"], .8))
    if key in ("store.steady_key", "store.steady_bolt"):
        part = name.removeprefix("steady_")
        return _combine(_high("归位后位移极差 μm", a[prefix + part + "_drift_um"], 15.))
    if key == "store.loaded":
        return _combine(_low("供料座最小承载 N", a[prefix + "end_feed_support_N"], .005))
    if stage not in ("drive", "undo"):
        return None
    if name == "angle":
        turns = max(0., _number(a[prefix + "turns"], signed=True))
        return _combine(_low("沿目标方向净转数", turns, 11.6), _high("沿目标方向净转数", turns, 12.4))
    if name == "pitch":
        pitch = _number(a[prefix + "pitch_mm"], signed=True)
        return _combine(_high("拟合螺距与 0.500 mm 的绝对差", abs(pitch - .5), .003))
    if name == "grasp_motion":
        ratio = _number(a[prefix + "gripped_motion"])
        if ratio <= 1:
            return _combine(_low("夹持转动占比", ratio, .90))
    if name in ("driven", "tool_drive"):
        ratio = _number(a[prefix + ("tool_motion" if name == "tool_drive" else "loaded_motion")])
        count = a[prefix + ("tool_quarters" if name == "tool_drive" else "quarter_turns_with_contact")]
        if ratio <= 1 and type(count) is int and 0 <= count <= 48:
            return _combine(_low("承力转动占比", ratio, .80), _low("有接触的四分之一圈区间数", count, 45))
    if name == "tilt":
        return _combine(_high("阶段末最大倾角 °", a[prefix + "tilt_deg"], 1.5))
    if name == "drift":
        return _combine(_high("阶段末插深极差 μm", a[prefix + "end_range_um"], 10.))
    if key == "drive.bearing":
        return _combine(_low("螺钉头最小承载 N", a[prefix + "min_seat_N"], 1.e-5))
    # depth_mm is only the final sample. load_average_N does not prove the
    # continuous support band for undo.bearing. Event ticks are not distances.
    return None


def partial(task: str, key: str, actual: dict) -> tuple[float, str] | None:
    """Return measured progress and its formula, or None if it cannot be established."""
    if not isinstance(actual, dict) or not isinstance(key, str):
        return None
    try:
        if task == "rj45":
            return _rj45(key, actual)
        if task in ("usb-c", "usb-a"):
            return _usb(key, actual)
        if task == "icsp":
            return _icsp(key, actual)
        if task in ("m3-insert", "m3-drive", "m3-loosen", "m3-return", "m3-cycle"):
            return _m3(key, actual)
    except (KeyError, ValueError, OverflowError):
        return None
    return None
