"""Protocol v4 rules for the thirty Everyday scenes.

Read only the public, JSON-compatible measurements from Everyday.report().
An event latch describes its own stage. A retained fit needs present-state
evidence too. Scene timers certify a continuous conjunction, including any
unreported velocity or contact checks, only for their stated interval.
No scene in this family performs a separate automated verification pull.
"""

from collections.abc import Mapping
from math import cos, degrees, radians

from .life_dimensions import _all_flags, _and, _both_buds, _flag, _number, _test, _vector
from .v2_rules import Rule


MOUNT, INSERT, LOCK = "mounting", "insertion", "locking"
REMOVE, INSPECT, QUALITY = "loosening", "inspection", "quality"
SAFETY, DIAG = "safety", "diagnostic"
FINAL, THROUGHOUT = "终态", "全程"
_RULES = {}


def rules(key):
    """Return the ordered physical checks for one native life/... ID."""
    return list(_RULES[key])


def _add(tasks, *checks):
    for name in tasks.split():
        _RULES["life/" + name] = checks


def _bit(field, group, text, window=FINAL, requires=(), *, wanted=True):
    return Rule(field, group, field, text, "布尔", window,
                lambda m: _flag(m, field, wanted), requires)


def _num(field, group, text, unit, predicate, requires=(), window=FINAL):
    return Rule(field, group, field, text, unit, window,
                lambda m: _test(m, field, predicate), requires)


def _release(text="夹爪已松开并撤离", requires=()):
    return _bit("released", QUALITY, text, requires=requires)


def _dwell(duration, text, requires=(), *, field="stable_s", exclusive=False, legacy_veto=None):
    def sustained(m):
        # Older observers zeroed some dwell intervals after a safety veto.
        # Such a zero cannot establish how long the functional fit lasted.
        seconds = m.get(field)
        if not _number(seconds):
            return None
        if seconds == 0 and legacy_veto and m.get("dwell_basis") != "functional":
            blocked = _guard(m) is False if legacy_veto == "load_guard" else m.get(legacy_veto) is True
            if blocked:
                return None
        return seconds > duration if exclusive else seconds >= duration

    sign = ">" if exclusive else "≥"
    return Rule(field, QUALITY, field, f"{text}，连续 {sign} {duration:g} s", "s",
                "终态连续保持", sustained, requires)


def _array_test(values, predicate):
    return _and(*(predicate(x) if _number(x) else None for x in values))


def _bud_in_well(bud):
    return _and(_test(bud, "xy_mm", lambda x: x < .65),
                _test(bud, "z_mm", lambda x: abs(x) < .24),
                _test(bud, "yaw_deg", lambda x: abs((x + 180) % 360 - 180) < 12),
                _test(bud, "tilt_deg", lambda x: x < 4))


def _controlled_detachment(m):
    # Older observations certify direct capture only. A missing bridge
    # cannot be reconstructed from eventual detachment or final grip.
    if "controlled_detachment" in m:
        return _flag(m, "controlled_detachment")
    return True if _flag(m, "grasped_at_rupture") else None


def _two_pins(bud):
    return _and(_flag(bud, "both_pins_touch"),
                _vector(bud, "pins_mm", 2, lambda v: _array_test(v, lambda x: x > .025)))


def _guard(m):
    guard = m.get("load_guard")
    return _flag(guard, "valid") if isinstance(guard, Mapping) else None


def _fabric_safe(m):
    # The native damage latch also includes disc tunnelling. Where it fired,
    # only an independent mechanical witness can resolve the cause.
    spread = m.get("peak_spread_mm")
    fold = m.get("fold_deg")
    if isinstance(spread, (list, tuple)) and any(_number(x) and x > 6.18 for x in spread):
        return False
    if isinstance(fold, (list, tuple)) and any(_number(x) and abs(x) > degrees(.86) for x in fold):
        return False
    if m.get("damaged") is False:
        return True
    depth = m.get("penetration_mm")
    if m.get("damaged") is True and _number(depth) and 0 <= depth <= .25:
        return False
    return None


def _rings_still(m):
    # desk.measure does not expose hinge velocity. Only positive dwell implies
    # that the instantaneous closure and the velocity gate both passed.
    return True if _test(m, "stable_s", lambda t: t > 0) else None


def _cells(m):
    def both(slots):
        # A null inside the reported pair means an observed empty slot.
        if all(v is None or type(v) is int for v in slots):
            return set(slots) == {1, 2}
        return None

    return _vector(m, "seated_cells", 2, both)


# everyday-1. See the measure methods of photo, buds, desk, stapler,
# zipper and laundry in engine/milli_living.
_add("lens",
     _bit("lifted", MOUNT, "夹持镜头并抬高至相对机身高度 > 7 mm", "拿起时"),
     _num("lateral_mm", MOUNT, "镜头横向偏差 < 0.88 mm", "mm", lambda x: x < .88),
     _num("height_mm", MOUNT, "高度偏差绝对值 < 0.42 mm", "mm", lambda x: abs(x) < .42),
     _num("tilt_deg", MOUNT, "倾角 < 1.2°", "°", lambda x: x < 1.2),
     _bit("inserted", INSERT, "镜头入座时标线偏角绝对值 ≤ 5°", "插入时", ("lifted",)),
     _bit("latched", LOCK, "仍在座内，转至 47° 的偏差 < 3.5°，锁销伸出 > 0.82 mm",
          requires=("inserted",)),
     _release("夹指脱离，指尖距镜头 > 68 mm"),
     _dwell(.15, "锁销在位且撤手，线速度 < 4 mm/s，角速度 < 0.1 rad/s", ("latched",)))

_add("earbuds",
     Rule("bud_pickup", DIAG, "L/R.lifted", "两耳均曾双指夹起", "布尔", "拿起时",
          lambda m: _both_buds(m, lambda b: _flag(b, "lifted"))),
     Rule("bud_fit", MOUNT, "L/R.{xy_mm, z_mm, yaw_deg, tilt_deg}",
          "两耳各在对应槽内，径向 < 0.65 mm，高差绝对值 < 0.24 mm，"
          "偏航误差 < 12°，倾角 < 4°", "mm, °", FINAL, lambda m: _both_buds(m, _bud_in_well)),
     Rule("contacts", INSERT, "L/R.both_pins_touch, L/R.pins_mm",
          "两耳各有两片触点接触，单片受力 > 0.005 N 且压入 > 0.025 mm", "N, mm", FINAL,
          lambda m: _both_buds(m, _two_pins), ("bud_fit",)),
     _bit("lid_closed", QUALITY, "盒盖开角绝对值 < 1.5° 且角速度绝对值 < 0.04 rad/s"),
     Rule("load_guard", SAFETY, "load_guard.valid",
          "夹持力、盒体受力、盖力矩、支座位移和转角峰值分别低于 56 N、20 N、90 mNm、2 mm、0.074 rad",
          "N, mNm, mm, rad", THROUGHOUT, _guard),
     _release("不接触耳机与盖，指尖距盒体 > 85 mm"),
     _dwell(.15, "双耳接通，合盖撤手", ("contacts",), legacy_veto="load_guard"))

_add("binder",
     _bit("threaded", INSERT, "曾夹起活页并在开角 > 40° 时穿过六柱", "穿孔时"),
     _num("n_holes", INSERT, "仍套在立柱上的孔为 6 个", "孔", lambda x: x == 6, ("threaded",)),
     Rule("sheet_height", MOUNT, "heights_mm", "六孔处的高度均 < 7.5 mm", "mm", FINAL,
          lambda m: _vector(m, "heights_mm", 6, lambda v: _array_test(v, lambda x: x < 7.5)),
          ("n_holes",)),
     _num("open_deg", LOCK, "书环开角绝对值 < 1.25°", "°", lambda x: abs(x) < 1.25, ("threaded",)),
     Rule("rings_still", LOCK, "stable_s", "角速度绝对值 < 0.05 rad/s。未单独记录角速度，"
          "稳定计时 > 0 可确认，计时为零则未知", "rad/s", FINAL, _rings_still, ("open_deg",)),
     _release("活页夹不再受触，指尖高度 > 67 mm"),
     _dwell(.16, "活页就位、书环闭合停稳并撤手", ("threaded",)))

_add("stapler",
     _bit("loaded", DIAG, "提起钉条后曾在仓盖开角 > 70° 时装入导轨", "装入时"),
     _bit("in_guide", MOUNT, "钉条仍在导轨，两端横向误差 ≤ 0.58 mm，高差绝对值 < 0.26 mm，"
          "竖直方向余弦 > 0.998，前端间隙在 (−0.08, 43) mm"),
     _bit("in_feed_contact", INSERT, "推块接触钉条，前端间隙在 (−0.1, 0.38) mm，"
          "推块相对 −13.4 mm 的误差 < 0.46 mm", requires=("in_guide",)),
     _num("open_deg", QUALITY, "仓盖开角绝对值 < 1.2°", "°", lambda x: abs(x) < 1.2),
     _release("指尖高度 > 69 mm"),
     _dwell(.15, "导轨、送钉和仓盖均到位并撤手", ("in_feed_contact",)))

_add("zipper",
     _bit("seated_before_pull", DIAG, "已接触插销并在拉头行程 < 1 mm 时将插销送入底盒", "拉动前"),
     _bit("inserted", INSERT, "插销仍在底盒，横向误差绝对值 < 0.58 mm，纵向偏差在 (−0.35, 0.63) mm"),
     _bit("moved_slider", DIAG, "插入后抓拉片并将拉头拉过 12 mm", "拉动时", ("seated_before_pull",)),
     _num("slider_mm", LOCK, "拉头行程 ≥ 129 mm", "mm", lambda x: x >= 129, ("inserted",)),
     _num("n_closed", LOCK, "18 处链齿全部扣合，位移在 (4.05, 5.36) mm，高差绝对值 < 0.115 mm",
          "处", lambda x: x == 18),
     _release("不再接触插销和拉片，指尖高度 > 52 mm"),
     _dwell(.18, "插销在位、拉头到位、链齿锁合并撤手", ("inserted", "n_closed")))

_add("lint-filter",
     _bit("lifted", MOUNT, "夹持滤网并抬高至相对机身高度 > 13 mm", "拿起时"),
     _bit("flush", MOUNT, "四角高度误差绝对值均 < 0.35 mm", requires=("lifted",)),
     Rule("hooks", INSERT, "hooks", "两个底脚仍在槽内，横向偏差绝对值 < 0.64 mm，"
          "纵向在 (−46.97, −44.86) mm，高度在 (2.89, 4.81) mm", "mm", FINAL,
          lambda m: _all_flags(m, "hooks", 2), ("lifted",)),
     _bit("pressed", LOCK, "底脚入槽后曾压动卡扣超过 0.43 mm", "压下时", ("lifted",)),
     _bit("latched", LOCK, "卡扣回弹后位移绝对值 < 0.18 mm，滤网纵向偏差绝对值 < 0.51 mm",
          requires=("pressed",)),
     _release("指尖高度 > 78 mm"),
     _dwell(.15, "底脚、四角和卡扣在位并撤手", ("pressed",)))


# In products.py the mated/turned latches survive withdrawal. For plugs,
# cartridges and tips reconstruct the final fit as well.
def _orientation(m, limit):
    # trace(R @ Rx(pi)) = 2 * R[0,0] - trace(R). Thus both orientations
    # can be tested from error_deg and axis_deg without a rotation matrix.
    angle, axis = m.get("error_deg"), m.get("axis_deg")
    if _number(angle) and 0 <= angle < limit:
        return True
    if _number(axis) and axis >= limit:
        return False
    if not (_number(angle) and 0 <= angle <= 180 and _number(axis) and 0 <= axis <= 180):
        return None
    if angle <= 180 - limit:
        return False
    return cos(radians(axis)) - 1 - cos(radians(angle)) > cos(radians(limit))


def _angle(limit, group):
    return Rule("orientation", group, "axis_deg, error_deg",
                f"正向与绕插入轴翻转 180° 两种姿态的较小角误差 < {limit}°",
                "°", FINAL, lambda m: _orientation(m, limit), ("mated",))


def _depth_rule(back):
    def within(m):
        x, target = m.get("depth_mm"), m.get("goal_mm")
        if _number(x) and _number(target):
            return target - back <= x <= target + .36
        return None

    return Rule("insertion_depth", INSERT, "depth_mm, goal_mm",
                f"插深相对目标值的偏差在 [−{back:g}, +0.36] mm", "mm", FINAL, within, ("mated",))


def _product_hold(text):
    return _dwell(.24 - 1e-10, f"{text}（原生容差 1e−10 s）", ("mated",), field="hold_s")


for _plug in ("mac-mag", "mac-usb", "p52", "x230"):
    _offset = .18 if _plug.startswith("mac-") else .30
    _add(_plug,
         _bit("mated", INSERT, "双指夹持抬高至少 6 mm 后曾达到接口的插深、偏移和角度要求", "首次配合时"),
         _depth_rule(.23 if _plug == "mac-mag" else .50),
         _num("lateral_mm", INSERT, f"径向偏移 < {_offset:g} mm", "mm",
              lambda x, limit=_offset: x < limit, ("mated",)),
         (_num("axis_deg", INSERT, "圆口插头轴向偏角 < 3°", "°", lambda x: x < 3, ("mated",))
          if _plug == "x230" else _angle(3, INSERT)),
         _release("夹指不接触插头"),
         _product_hold("松手后插头保持配合"))


def _refill_axial(m):
    return _vector(m, "xyz_in_mate_mm", 3,
                   lambda xyz: -.7 < xyz[0] < 1.15 if _number(xyz[0]) else None)


for _exchange in (False, True):
    _old = (
        _bit("old_pulled", REMOVE, "在距笔杆基准 < 10 mm 处夹住旧芯后，沿轴抽至 > 77.3 mm", "抽出时"),
        _bit("old_removed", REMOVE, "曾将旧芯移至距基准 ≥ 85 mm 处并松手", "置换前", ("old_pulled",)),
        _num("old_distance_mm", REMOVE, "旧芯仍距基准 ≥ 85 mm", "mm", lambda x: x >= 85, ("old_removed",)),
    ) if _exchange else ()
    _add("jotter-change" if _exchange else "jotter", *_old,
         _bit("mated", INSERT, "夹持过新芯并达到笔杆配合条件", "送芯时", ("old_removed",) if _exchange else ()),
         Rule("axial_fit", INSERT, "xyz_in_mate_mm[0]", "新芯轴向位置在 (−0.7, 1.15) mm",
              "mm", FINAL, _refill_axial, ("mated",)),
         _num("lateral_mm", INSERT, "新芯横向偏移 < 0.56 mm", "mm", lambda x: x < .56, ("mated",)),
         _num("axis_deg", INSERT, "新芯轴向偏角 < 1.5°", "°", lambda x: x < 1.5, ("mated",)),
         _release("夹指不接触新芯"),
         _product_hold("新芯入座且已松手" + ("，旧芯保持分离且未接触夹指" if _exchange else "")))

_OPENING = (
    _bit("mated", INSERT, "提起钥匙后曾插到位，插深偏差在 (−0.9, 0.35) mm，横向 < 0.50 mm，轴偏 < 3°",
         "插钥匙时"),
    _bit("turned", REMOVE, "钥匙到位期间锁芯曾转至 ≥ 80°", "转锁时", ("mated",)),
    _num("open_deg", REMOVE, "门或盖的开角 ≥ 40°", "°", lambda x: x >= 40, ("turned",)),
    _dwell(.30, "有效转锁后开角保持 ≥ 40°，允许扶住或抽出钥匙", ("open_deg",), field="open_hold_s"),
)

_add("cabinet chest", *_OPENING)
for _stocked, _items in (("cabinet-stocked", ("书", "青罐", "白罐")), ("chest-stocked", ("手镯", "戒指"))):
    _add(_stocked, *_OPENING,
         Rule("contents_safe", SAFETY, "contents_retained, contents_off_desk",
              "、".join(_items) + "均未完全离开内腔，也未接触桌面", "布尔", THROUGHOUT,
              lambda m, size=len(_items): _and(_all_flags(m, "contents_retained", size),
                                               _all_flags(m, "contents_off_desk", size))))


def _bud_gripped(m):
    pads = m.get("holding_bud")
    if not isinstance(pads, (list, tuple)) or not pads:
        return None
    if not all(type(x) is int and 0 <= x <= 2 for x in pads):
        return None
    return 2 in pads


_add("pods",
     _bit("mated", LOCK, "夹持部件后两侧卡齿曾对位回弹", "扣合时"),
     Rule("axial_fit", LOCK, "xyz_in_mate_mm[0]", "耳套轴向偏差绝对值 < 0.32 mm", "mm", FINAL,
          lambda m: _vector(m, "xyz_in_mate_mm", 3,
                            lambda p: abs(p[0]) < .32 if _number(p[0]) else None), ("mated",)),
     _num("lateral_mm", LOCK, "耳套横向偏移 < 0.30 mm", "mm", lambda x: x < .30, ("mated",)),
     _angle(6, LOCK),
     Rule("clips", LOCK, "clip_mm", "两侧卡齿位移绝对值均 < 0.10 mm", "mm", FINAL,
          lambda m: _vector(m, "clip_mm", 2, lambda v: _array_test(v, lambda x: abs(x) < .10)), ("mated",)),
     _release("耳套不受夹指支撑"),
     Rule("bud_grip", INSPECT, "holding_bud", "至少一臂的两指同时夹持耳机本体", "指", FINAL,
          _bud_gripped, ("mated",)),
     _num("lift_mm", INSPECT, "耳套随耳机抬高 > 6 mm", "mm", lambda x: x > 6, ("mated",)),
     _bit("no_external_contact", INSPECT, "耳套及两侧卡齿均未接触耳机以外的物体",
          FINAL, ("mated", "released")),
     _num("hold_s", INSPECT, "自首个合格点起，悬提且无外物接触连续 ≥ 0.24 s",
          "s", lambda t: t >= .24, ("mated", "released", "bud_grip", "no_external_contact"),
          "主动提起后连续保持"))


# The thirteen domestic.py scenes. Several latches here reset on withdrawal,
# so describe them as events of the current attempt, not lifetime milestones.
for _usb in (True, False):
    _add("laptop-usbc" if _usb else "laptop-power",
         _bit("lifted", INSERT, "夹起插头并离桌，高度 > 6 mm" if _usb else
              "接触插头并提离桌面，高度 > 7 mm", "拿起时"),
         _bit("loaded", DIAG, "插入后接通两侧弹片且最小压缩量曾 > 0.023 mm" if _usb else
              "插入后接通弹片且压缩量曾 > 0.08 mm", "送入时"),
         _bit("seated", INSERT,
              "插深在 (5.465, 5.915) mm，端部轴偏 < 0.15 mm，倾角 < 2.05°，滚转 < 1.85°，"
              "基部偏移 < 0.19 mm，两触点接通且压缩量在 (0.021, 0.23) mm" if _usb else
              "插深在 (8.2, 9.385) mm，端部轴偏 < 0.22 mm，倾角 < 2.6°，基部偏移 < 0.3 mm，"
              "触点接通且压缩量在 (0.065, 0.75) mm", requires=("lifted",)),
         _bit("damaged", SAFETY, "弹片压缩量从未超过 0.26 mm" if _usb else "弹片压缩量从未超过 0.91 mm",
              THROUGHOUT, wanted=False),
         _release("夹指不接触插头"),
         _dwell(.25, "插头就位、离桌且松手，线速度 < 11 mm/s，角速度 < 0.55 rad/s",
                ("seated",), legacy_veto="damaged"))

_add("keycap",
     _bit("lifted", DIAG, "夹起键帽至高度 > 4 mm", "拿起时"),
     _bit("seated", MOUNT, "横向 < 0.15 mm，轴向误差 < 0.19 mm，扭角 < 3°，倾角 < 2.5°，"
          "至少两处与轴接触，张开量绝对值 < 0.15 mm"),
     _bit("pressed", INSPECT, "夹持就位的键帽将按键压下 > 2 mm", "主动按压时"),
     _release("已松开键帽"),
     _bit("returned", INSPECT, "松手后键程绝对值 < 0.18 mm", requires=("pressed", "released")),
     _bit("grounded", QUALITY, "键盘仍与桌面接触"),
     _dwell(.18, "键帽在位、已松手回弹、键盘着桌，线速度 < 5 mm/s，角速度 < 0.15 rad/s", ("pressed",)))

_add("remote",
     _num("lifted", DIAG, "两节不同的电池均被夹起至高度 > 11 mm", "节", lambda x: x == 2,
          window="拿起时"),
     Rule("cells", MOUNT, "seated_cells", "两槽各装一节不同的电池，极性正确且两端接触，"
          "弹簧压缩在 (0.48, 2.35) mm", "节, mm", FINAL, _cells),
     _bit("on_desk", QUALITY, "电池仓仍接触桌面，竖直方向余弦 > 0.97"),
     _release("夹指不再接触电池和电池仓"),
     _dwell(.20, "电池均在位，松手并着桌，线速度 < 4 mm/s，角速度 < 0.2 rad/s", ("cells",)))

_add("ear-tip",
     _bit("entered", DIAG, "本次从导向段进入，未退至深度 < −1.8 mm", "本次送入至终态"),
     _bit("seated", INSERT, "深度在 (3.43, 4.24) mm，倾角 < 8°，偏移 < 0.56 mm，扭角 < 15°，"
          "两侧张开量绝对值 < 0.114 mm"),
     Rule("crossed", LOCK, "crossed", "在座耳套两侧均曾接触凸缘并张开超过 0.11 mm",
          "mm", "本次越过凸缘至终态", lambda m: _all_flags(m, "crossed", 2), ("seated",)),
     _bit("withdrawn", QUALITY, "已松开耳套且指尖距离 > 24 mm"),
     _dwell(.20, "双侧越缘后保持就位、离桌并撤手，线速度 < 9 mm/s，角速度 < 0.8 rad/s", ("crossed",)))

for _exchange in (False, True):
    _old = (
        _bit("withdrawn", REMOVE, "夹持抽芯，尾端已从笔杆前端伸出 > 2 mm", "抽出时"),
        _bit("put_aside", REMOVE, "曾在桌上距笔杆 > 85 mm 处松手并放稳 ≥ 0.12 s", "置换期间", ("withdrawn",)),
        _num("spent_stable_s", REMOVE, "旧芯仍在桌面一旁，距笔杆 > 85 mm，松手后稳定 ≥ 0.12 s", "s",
             lambda x: x >= .12, ("put_aside",), "终态连续保持"),
    ) if _exchange else ()
    _add("change-refill" if _exchange else "refill", *_old,
         _bit("fed", INSERT, "本次从导向段送入，插深在 (35, 100) mm 时偏移 < 0.62 mm，倾角 < 2°",
              "本次送入至终态"),
         _bit("seated", INSERT, "插深 > 100 mm，前端位置误差 < 0.45 mm，偏移 < 0.43 mm，倾角 < 0.52°",
              requires=("fed",)),
         _release("夹指不再接触笔杆与新芯"),
         _dwell(.18, "新芯保持入座并松手，线速度 < 5 mm/s，角速度 < 0.2 rad/s", ("fed",)))

_add("door-key",
     _bit("seated", INSERT, "曾将钥匙插入 (25, 26.2) mm，轴偏 < 0.84 mm，倾角 < 5°，转角绝对值 < 10°",
          "插钥匙时"),
     _bit("unlocked", REMOVE, "钥匙曾驱动锁芯转过 1.15 rad，双栓各收回 > 7.05 mm", "转锁时", ("seated",)),
     _num("swing_deg", REMOVE, "柜门开角 > 0.128 rad", "°", lambda x: x > degrees(.128), ("unlocked",)),
     _bit("forced", SAFETY, "柜体保持直立，解锁前门开角未超过 0.034 rad", THROUGHOUT, wanted=False),
     _bit("door_held", DIAG, "夹指仍接触门或夹持到位的钥匙"),
     _dwell(.12, "正常解锁后柜体直立且门保持开启", ("unlocked",), legacy_veto="forced"))

_add("lockbox",
     _bit("inserted", INSERT, "钥匙曾插入 (9.35, 10.9) mm，轴偏 < 1 mm，倾角 < 9°，转角绝对值 < 11°",
          "插钥匙时"),
     _bit("unlocked", REMOVE, "钥匙转角在 (38, 119)° 时曾推动锁扣让位 > 0.098 rad", "转锁时", ("inserted",)),
     _num("lid_deg", REMOVE, "箱盖开角 > 0.29 rad", "°", lambda x: x > degrees(.29), ("unlocked",)),
     _bit("bypass", SAFETY, "解锁前箱盖开角未超过 0.082 rad", THROUGHOUT, wanted=False),
     _bit("lid_held", DIAG, "夹指仍接触箱盖", requires=("unlocked",)),
     _dwell(.12, "正常解锁后箱盖保持开启，箱体竖直方向余弦 > 0.91",
            ("unlocked",), exclusive=True, legacy_veto="bypass"))

_add("shirt-button",
     _bit("through", INSERT, "本次已将纽扣圆盘穿过扣眼，穿过时轴线竖直方向余弦 > 0.65", "本次穿入至终态"),
     _bit("retained", LOCK, "扣眼回弹且仍扣住纽扣，轴线竖直方向余弦 > 0.94，"
          "折角绝对值 < 0.45 rad，张开量 < 0.39 mm", requires=("through",)),
     Rule("damaged", SAFETY, "peak_spread_mm, fold_deg",
          "扣眼折角绝对值未超过 0.86 rad，张开量未超过 6.18 mm", "布尔", THROUGHOUT, _fabric_safe),
     _release("夹指不再夹持衣料"),
     _dwell(.20, "保持扣合，已松手，线速度 < 8 mm/s，角速度 < 0.2 rad/s", ("through",), legacy_veto="damaged"))

_add("zip-bag",
     _num("closed", LOCK, "17 处均已压合并保持双钩啮合，局部间隙在 (1.63, 2.008) mm",
          "处", lambda n: n == 17),
     _release("夹指不接触封口"),
     _dwell(.20, "全长扣合并撤手，袋体竖直方向余弦 > 0.96，线速度分量绝对值 < 18 mm/s"))

_add("bottle",
     _bit("engaged", MOUNT, "瓶盖抬起后曾在间隙 > 3.65 mm 处与螺纹接触，"
          "持续沿螺纹旋进，轴向进给与旋转偏差未超过 0.84 mm", "本次咬合至终态"),
     _num("clockwise_deg", LOCK, "本次沿螺纹净旋紧 ≥ 450°", "°", lambda x: x >= 450, ("engaged",)),
     _num("gap_mm", LOCK, "盖与瓶口间隙在 [−0.08, 0.14) mm", "mm", lambda x: -.08 <= x < .14, ("engaged",)),
     _num("lateral_mm", LOCK, "径向偏差 < 0.18 mm", "mm", lambda x: x < .18, ("engaged",)),
     _num("tilt_deg", LOCK, "倾角 < 0.95°", "°", lambda x: x < .95, ("engaged",)),
     _release("双手离开瓶盖和瓶体，指尖距离 > 62 mm"),
     _dwell(.20, "盖已旋稳并撤手，瓶身竖直方向余弦 > 0.996，线速度 < 3 mm/s，角速度 < 0.12 rad/s",
            ("engaged",)))

_add("yellow-leaf",
     _bit("detached", REMOVE, "目标叶柄已断开，断开前载荷 > 0.30 N 持续至少 0.006 s", "断开时"),
     _bit("grasped_at_rupture", DIAG, "断开时从两侧夹住黄叶，接触法向量内积 < −0.5", "断开时"),
     Rule("controlled_detachment", REMOVE, "controlled_detachment, grasped_at_rupture",
          "断开时对夹，或断开前后相邻 2 ms 内同一手对夹且断开时仍有一指接触",
          "布尔", "受载断开前后", _controlled_detachment, ("detached",)),
     _num("root_gap_mm", REMOVE, "叶根距原节点 > 35 mm", "mm", lambda x: x > 35, ("detached",)),
     _bit("damaged", SAFETY, "未伤绿叶，盆土和茎的竖直方向余弦分别不低于 0.90 和 0.60",
          THROUGHOUT, wanted=False),
     _dwell(.15, "仍夹住已摘下的黄叶，保持分离", ("controlled_detachment",),
            field="held_s", legacy_veto="damaged"))
