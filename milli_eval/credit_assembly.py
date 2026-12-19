"""Partial credit from recorded assembly witnesses, for failed rules only.

The caller owns pass/fail, prerequisite handling and the failure cap. Each
entry below needs all of its measurements. A passing-looking reading, a
generic safety/validity gate or an unmeasured condition has no estimate.
"""
from collections.abc import Mapping
from math import isfinite


def _number(x, signed=False):
    if type(x) not in (int, float) or not isfinite(x) or (x < 0 and not signed):
        raise ValueError
    return x


def _low(label, x, target):
    _number(x, signed=True)
    if target <= 0:
        raise ValueError
    return min(1., max(0., x / target)), f"{label}达标比例 max(0, min(1, {x:.10g}/{target:.10g}))"


def _high(label, x, limit):
    _number(x)
    if limit <= 0:
        raise ValueError
    return min(1., max(0., 1 - (x-limit)/limit)), (
        f"{label}超限折减 max(0, 1−max(0, {x:.10g}−{limit:.10g})/{limit:.10g})")


def _range(label, x, low, high):
    return _low(label, x, low) if x < low else _high(label, x, high)


def _minimum(*parts):
    value = min(p[0] for p in parts)
    # Do not assign credit merely because a rounded value sits on a strict boundary.
    if not isfinite(value) or value >= 1 - 1e-9:
        return None
    return float(value), ("取最低分，" if len(parts) > 1 else "") + "，".join(p[1] for p in parts)


def _contacts(n, count, wrong, substrate):
    if type(count) is not int or not 0 <= count <= n:
        return None
    # The count is the number of individual contacts above the force threshold
    # throughout the final 100 ms, not the peak count at any single tick.
    return _minimum(_low("末段持续导通触点数", count, n),
                    _high("异配峰值 N", wrong, .001), _high("绝缘接触力 N", substrate, .001))


def _balance(label, force, weight, ratio):
    if weight <= 0 or ratio*weight == 0:
        return None
    return _minimum(_high(label, abs(force-weight), ratio*weight))


def _recorded(ticks, dt, duration):
    if type(ticks) is not int or ticks <= 0 or dt <= 0 or round(duration/dt) < 1:
        raise ValueError
    return _low("记录物理步数", ticks, round(duration/dt))


def _exchange(prefix, number):
    # microstage.handover.exchange reports gap_ms only for a qualifying
    # shared-load run. The longest run need not be the one nearest release.
    gap = number(prefix + ".gap_ms")
    duration = number(prefix + ".longest_ms")
    if duration < 10:
        return None
    return _minimum(_high("合格共同承载结束至松手间隔 ms", gap, 2))


def _credit(task, key, actual):
    def raw(field):
        return actual["detail." + field] if "detail." + field in actual else actual[field]

    def num(field, signed=False):
        return _number(raw(field), signed)

    def ordered(*fields):
        times = [num(field) for field in fields]
        return all(a < b for a, b in zip(times, times[1:]))

    def dwell(label, ms):
        # These three native proof_ms counters already require simultaneous
        # contact, prescribed reactions, grip and posture at every tick.
        value = num("proof_ms")
        if value < ms - .000001:  # native 1e-9 s tolerance
            return _minimum(_low(label + "连续达标时长 ms", value, ms))

    # Physical overlaps are separate from solver validity in v2. Never
    # substitute a combined numerical flag for an absent measurement.
    if task == "ffc":
        if key == "overlap":
            return _minimum(_high("最大穿透量 µm", num("peak_um"), 20))
        if key == "crown_overlap":
            return _minimum(_high("触点穿透量 µm", num("crowns_um"), 8))
        if key == "stable":
            return _minimum(_recorded(raw("ticks"), num("dt"), .1),
                            _high("末段最大漂移 µm", num("stationary_um"), 15))
        if key == "level":
            return _minimum(_high("进线最大入射角 °", num("parallel_deg"), 1))
        if key == "correct":
            return _contacts(12, raw("contacts"), num("wrong_N"), num("substrate_N"))
        if key == "locked":
            return _minimum(_high("末段最大盖角 °", num("closed_deg"), 3),
                            _low("末段最小凸轮力 N", num("cam_min_N"), .005))
        if key == "release":
            return _minimum(_high("末段夹持力 N", num("last_jaw_N"), .0001),
                            _high("末段拨片力 N", num("off_clearance_N"), .0001))
        if key == "paddle":
            return _minimum(_low("盖角低于 75° 的拨片峰值力 N", num("lift_N"), .005),
                            _high("拨片峰值力 N", num("peak_paddle_N"), 3))

    if task == "m2":
        if key == "overlap":
            return _minimum(_high("最大穿透量 µm", num("overlap_um"), 25))
        if key == "signal_overlap":
            return _minimum(_high("信号触点穿透量 µm", num("signal_um"), 12))
        if key == "steady":
            return _minimum(_recorded(raw("ticks"), num("dt"), .1),
                            _high("板头漂移 µm", num("tip_drift_um"), 15),
                            _high("板尾漂移 µm", num("tail_drift_um"), 15))
        if key == "angle":
            return _minimum(_range("首次进槽俯仰角 °", num("first_pitch_deg", True), 20, 30))
        if key == "contacts":
            return _contacts(67, raw("contacts"), num("mispair_N"), num("dielectric_end_N"))
        if key == "support":
            return _minimum(_low("末段立柱支承 N", num("min_boss_N"), .008),
                            _low("末段压紧载荷 N", num("retainer_force_N"), .02))
        if key == "carry" and num("transport_gap_ms") == 0:
            duration = (num("key_entry_s") - num("pick_time_s")) * 1000
            if duration > 0:
                return _minimum(_low("连续搬运时长 ms", duration, 90))

    if task == "din-rail":
        if key == "overlap":
            return _minimum(_high("全局穿透量 µm", num("overlap_um"), 66),
                            _high("钩唇穿透量 µm", num("lip_um"), 31))
        if key == "two_sided_pull":
            return dwell("双侧反力拉验", 30)
        if key == "continuous_grip" and ordered("events.clear", "events.end_pull"):
            return _minimum(_high("搬运至拉验最大失夹时长 ms", num("max_drop_ms"), .41))

    if task in ("terminal", "terminal-release"):
        if key == "overlap":
            return _minimum(_high("全局穿透量 µm", num("overlap_um"), 75),
                            _high("弹片穿透量 µm", num("spring_um"), 38),
                            _high("导向穿透量 µm", num("guide_um"), 42))
        if key == "pull":
            return dwell("端子拉验", 40)
        if key == "hold" and ordered("events.lift", "events.end_pull"):
            if "detail.hold_rule" in actual or "hold_rule" in actual:
                if raw("hold_rule") != "single_face_v1" or raw("carry_single_face") is not True:
                    return None
                return _minimum(_high("搬运单次失夹 ms", num("carry_drop_ms"), .60),
                                _high("搬运累计失夹 ms", num("carry_drop_total_ms"), 1.20),
                                _high("跨界及入孔后最大失夹 ms", num("strict_drop_ms"), .41))
            return _minimum(_high("夹持中断时长 ms", num("drop_ms"), .41))
        if task == "terminal-release" and key == "unlock":
            if ordered("events.regrasp", "events.unlock", "events.escape", "events.clear"):
                fraction = num("open_fraction")
                if fraction <= 1:
                    return _minimum(_low("脱扣区间时长 ms", num("withdrawal_ms"), 6),
                                    _low("脱扣区间持续打开占比", fraction, 1))

    if task in ("bearing-lock", "bearing-seat", "circlip"):
        if key == "overlap":
            return _minimum(_high("全局穿透量 µm", num("overlap_um"), 33),
                            _high("轴孔穿透量 µm", num("bore_um"), 21),
                            _high("挡圈槽穿透量 µm", num("groove_um"), 22))
        if key == "delivery":
            return _minimum(_high("运抵轴肩最大失夹时长 ms", num("drop_ms"), .45))
        if task != "bearing-seat" and key == "transport":
            return _minimum(_high("挡圈最大失撑时长 ms", num("ring_gap_ms"), .42))
        if task != "bearing-seat" and key == "uninterrupted_support" and raw("support_rule") == "single_pad_v1":
            if raw("support_protected") is not True:
                return None
            return _minimum(_high("单次失撑 ms", num("support_drop_ms"), .10),
                            _high("累计失撑 ms", num("support_drop_total_ms"), .20))
        if task == "bearing-lock" and key == "proof":
            return dwell("挡圈上拉复查", 50)

    if task in ("seal", "seal-offset", "seal-transfer"):
        if key == "overlap":
            return _minimum(_high("全程穿透量 µm", num("max_overlap_um"), 250),
                            _high("末段穿透量 µm", num("end_overlap_um"), 28))
        if key == "gravity":
            return _balance("平均支承与自重的绝对偏差 N", num("vertical_N", True), num("weight_N"), .11)
        if key == "transport" and 0 < num("times_s.lift") < num("times_s.arrive"):
            return _minimum(_high("运至导锥最大失夹时长 ms", num("separation_ms"), .81))
        if key == "duration":
            ticks, dt = _number(actual["ticks"]), _number(actual["dt"])
            if type(ticks) is int and ticks > 0 and dt > 0:
                return _minimum(_range("物理步数×步长所得总时长 s", ticks*dt, .15, 15 + 1e-8))

    if task in ("lens-preload", "lens-seat"):
        if key == "settled":
            return _minimum(_recorded(actual["ticks"], _number(actual["dt"]), .15))
        if key == "start":
            return _minimum(_high("首次达标支承时间 s", num("times_s.support"), .05))
        if key == "carry":
            return _minimum(_high("移至镜座最大失夹时长 ms", num("gap_lens_ms"), .81))
        if key == "glass_balance":
            return _balance("镜片竖直合力与自重的绝对偏差 N", num("net_lens_contact_N", True),
                            num("lens_weight_N"), .04)

    if task == "lens-preload":
        if key == "ring_transfer" and ordered("times_s.mouth", "times_s.engage"):
            return _minimum(_high("压圈最大失夹时长 ms", num("gap_ring_ms"), .81))
        if key == "turned":
            return _minimum(_low("啮合后转角 °", num("thread.turn_deg", True), 360),
                            _low("进给 mm", num("thread.advance_mm", True), .45),
                            _high("单步最大转角 °", num("thread.largest_step_deg"), 1))
        if key == "driven":
            return _minimum(_low("带载顺时针转角 °", num("thread.powered_clockwise_deg"), 300),
                            _low("驱动功 mJ", num("thread.drive_work_mJ", True), .0001))
        if key == "helix":
            low, high = num("thread.min_gap_mm", True), num("thread.max_gap_mm", True)
            band = num("thread.band_mm")
            if low <= high and band > 0:
                deviation = max(0., -low, high-band)
                return _minimum(_high("超出螺纹间隙带的最大偏差 mm", deviation, .024),
                                _low("牙面承载时长 s", num("thread.load_time_s"), .6))

    if task in ("wire-pull", "wire-clips", "wire-ordered"):
        if key == "overlap":
            return _minimum(_high("全程穿透量 µm", num("max_overlap_um"), 110))
        if key == "end_overlap":
            return _minimum(_high("末段穿透量 µm", num("final_overlap_um"), 40))
        if key == "free_time":
            return _minimum(_recorded(actual["ticks"], _number(actual["dt"]), .15))
        if key == "feed":
            return _minimum(_high("供料支承建立时间 s", num("events_s.start"), .05))
        if key == "motion_radius":
            return _minimum(_low("全程最小弯曲半径 mm", num("min_radius_mm"), 36))
        if key == "final_radius":
            return _minimum(_low("末段最小弯曲半径 mm", num("min_end_radius_mm"), 18))
        if task != "wire-clips" and key in ("opening", "reclosure"):
            # Explicit null event times denote non-occurrence. An absent
            # field is unknown and never counted as a missed clip.
            closed = key == "reclosure"
            count = 0
            for i in range(3):
                clip = f"clips[{i}]."
                if closed:
                    passed = num(clip + "passed_s")
                time = raw(clip + ("locked_s" if closed else "passed_s"))
                if time is not None:
                    if _number(time) <= 0 or (closed and passed >= time):
                        return None
                    count += 1
            return _minimum(_low("穿越后重新锁定扣数" if closed else "受力张开并通过扣数", count, 3))

    if task in ("slide-cycle", "slide-extract", "slide-seat", "slide-guide"):
        if key == "overlap_ok":
            # judge2 normally retains only a boolean. Require both actual peaks.
            return _minimum(_high("全程穿透量 µm", num("max_overlap_um"), 45),
                            _high("末段穿透量 µm", num("final_overlap_um"), 8))
        if key == "feed":
            return _minimum(_high("首次连续支承起点 s", num("events_s.initial"), .06))
        if task != "slide-extract" and key == "stage_overlap":
            return _exchange("stage", num)
        if task == "slide-cycle" and key == "rack_overlap":
            return _exchange("rack", num)
        if task == "slide-extract" and key == "clear_of_source":
            xyz = raw("end_rack_mm")
            if isinstance(xyz, (tuple, list)) and len(xyz) == 3:
                x, y, _ = (_number(v, True) for v in xyz)
                return _minimum(_high("源槽上方纵向偏差 mm", abs(x), 20),
                                _high("源槽上方横向偏差 mm", abs(y), 10))

    if task in ("gauge-inspect", "gauge-lift", "gauge-first", "gauge-seat"):
        if key == "overlap":
            return _minimum(_high("最大穿透量 µm", num("depth_um"), 25))
        if key == "pin_overlap":
            depths = raw("pin_depth_um")
            if isinstance(depths, (tuple, list)) and len(depths) == 2:
                return _minimum(_high("双销最大穿透量 µm", max(map(_number, depths)), 1.25))
        if key == "source":
            return _minimum(_high("首次连续承托起点 s", num("events_s.stock"), .06))
        if task != "gauge-lift" and key == "carried":
            return _minimum(_high("套入长销前最大失夹时长 ms", num("grip_lapse_to_primary_ms"), 1))
        if task in ("gauge-inspect", "gauge-seat") and key == "in_tolerance":
            # A contained pin also certifies that the full 150 ms window exists.
            contained = [raw(f"min_straight[{i}].contained") for i in range(2)]
            if not all(type(v) is bool for v in contained) or sum(contained) != 1:
                return None
            parts = []
            for i, label, limit in ((0, "长销", 9.2), (1, "短销", 2.1)):
                base = f"min_straight[{i}]."
                length = num(base + "straight_mm", True)
                clearance = num(base + "clearance_um", True)
                if contained[i] != (length > limit and clearance >= -.25):
                    return None
                parts.append(_low(label + "最短直段 mm", length, limit))
                parts.append(_high(label + "最大干涉 µm", max(0., -clearance), .25))
            return _minimum(*parts)
        if task == "gauge-inspect" and key == "gauge_addresses":
            count, visits = raw("gauge.count"), raw("gauge.sequence")
            if (type(count) is int and isinstance(visits, (tuple, list)) and len(visits) == count
                    and all(type(i) is int and i in (0, 1, 2) for i in visits)
                    and type(raw("gauge.mistarget")) is int and num("gauge.mistarget") == 0):
                distinct = len(set(visits))
                if distinct != count:
                    limit = raw("gauge.recheck_limit")
                    if (type(limit) is not int or limit != 1 or count - distinct != 1
                            or not any(a == b for a, b in zip(visits, visits[1:]))):
                        return None
                return _minimum(_low("不同且准确的测点数", distinct, 3))
    return None


def partial(task: str, key: str, actual: dict) -> tuple[float, str] | None:
    """Score an evidenced shortfall only. Never infer an absent event or measurement."""
    if not isinstance(task, str) or not isinstance(key, str) or not isinstance(actual, Mapping):
        return None
    for name in ("detail.checks." + key, "checks." + key):
        if name in actual and actual[name] is not False:
            return None
    try:
        return _credit(task, key, actual)
    except (KeyError, ValueError, OverflowError):
        return None
