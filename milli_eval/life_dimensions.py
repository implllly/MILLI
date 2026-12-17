"""Supplementary Everyday capability checks on native report["metrics"].

The five names follow the industrial taxonomy. This crosswalk is local to the
report, with no policy, simulator or scorecard dependencies. Each predicate
uses a reported physical event or a subset of a scene's measure() conditions.
Historical milestones (e.g. mated) do not guarantee final retention. In
particular, success and strict are never substituted for missing evidence.
"""

from collections.abc import Mapping
from math import isfinite


def _and(*values):
    """One observed violation disproves a conjunction even with unknown terms."""
    if False in values:
        return False
    return None if None in values else True


def _flag(m, key, wanted=True):
    value = m.get(key)
    return (value is wanted) if type(value) is bool else None


def _number(value):
    return type(value) is int or (type(value) is float and isfinite(value))


def _test(m, key, predicate):
    value = m.get(key)
    return predicate(value) if _number(value) else None


def _vector(m, key, size, predicate):
    values = m.get(key)
    if not isinstance(values, (list, tuple)) or len(values) != size:
        return None
    return predicate(values)


def _all_flags(m, key, size):
    def check(values):
        return _and(*(v if type(v) is bool else None for v in values))

    return _vector(m, key, size, check)


def _event(key):
    return lambda m: _flag(m, key)


def _lens_seated(m):
    # photo.py, relative to the camera body.
    return _and(_flag(m, "lifted"), _test(m, "lateral_mm", lambda x: x < .88),
                _test(m, "height_mm", lambda x: abs(x) < .42),
                _test(m, "tilt_deg", lambda x: x < 1.2))


def _both_buds(m, check):
    return _and(*(check(m[side]) if isinstance(m.get(side), Mapping) else None
                  for side in ("L", "R")))


def _bud_placed(bud):
    # buds.py reports the geometry separately from the spring contacts.
    return _and(_flag(bud, "lifted"), _test(bud, "xy_mm", lambda x: x < .65),
                _test(bud, "z_mm", lambda x: abs(x) < .24),
                _test(bud, "yaw_deg", lambda x: abs((x + 180) % 360 - 180) < 12),
                _test(bud, "tilt_deg", lambda x: x < 4))


def _divider_seated(m):
    def low(values):
        return _and(*(v < 7.5 if _number(v) else None for v in values))

    return _and(_test(m, "n_holes", lambda n: n == 6),
                _vector(m, "heights_mm", 6, low))


def _rings_closed(m):
    # desk.py checks abs(hinge velocity) < .05 but doesn't report it.
    # Dwell can only accumulate while the rings meet both closure checks.
    if _test(m, "open_deg", lambda x: abs(x) >= 1.25):
        return False
    if _test(m, "stable_s", lambda x: x > 0):
        return True
    return None


def _zipper_closed(m):
    # zipper.py uses LIMIT - 1.4 = (30 + 17 * 5.20 + 12) - 1.4 mm.
    return _and(_flag(m, "moved_slider"), _test(m, "slider_mm", lambda x: x >= 129),
                _test(m, "n_closed", lambda n: n == 18))


def _cells_seated(m):
    def matched(slots):
        # remote.py emits a JSON null for an observed but unoccupied slot.
        if not all(v is None or type(v) is int for v in slots):
            return None
        return set(slots) == {1, 2}

    return _and(_test(m, "lifted", lambda n: n == 2),
                _vector(m, "seated_cells", 2, matched))


# Keep the short descriptions and the predicates next to one another.
# Keys match the life list and life expansion catalogs, including their prefix.
_RULES = {}


def _register(key, zh, en, **checks):
    _RULES["life/" + key] = (zh, en, checks)


_register("lens", "相机镜头", "Camera lens",
          mounting=("镜头已提起，横向误差小于 0.88 mm，高度误差小于 0.42 mm，倾角小于 1.2°",
                    _lens_seated),
          insertion=("镜头曾对准卡口标记并插入", _event("inserted")),
          locking=("镜头已旋至锁定位，锁销伸出超过 0.82 mm", _event("latched")))

_register("earbuds", "耳机入盒", "Dock AirPods Pro",
          mounting=("两只耳机均已提起，对应槽内的位置和朝向均达标",
                    lambda m: _both_buds(m, _bud_placed)),
          insertion=("两只耳机均已入槽且各自两侧弹片均已压入并受力",
                     lambda m: _both_buds(m, _event("engaged"))))

_register("binder", "六孔活页", "Six-ring binder",
          mounting=("六孔均套在立柱上，六处高度均低于 7.5 mm", _divider_seated),
          insertion=("曾在书环打开时将提起的活页穿过全部六根立柱", _event("threaded")),
          locking=("书环闭合且停稳。开角绝对值达到 1.25° 即失败，已开始稳定计时可确认闭合，"
                   "其余情况因缺少角速度而未知", _rings_closed))

_register("stapler", "订书机装钉", "Reload stapler",
          mounting=("曾将钉条提起并在仓盖打开时装入导轨", _event("loaded")),
          insertion=("仓盖开角绝对值小于 1.2°，钉条在导轨内且推块已将钉条送到前端",
                     lambda m: _and(_flag(m, "in_guide"), _flag(m, "in_feed_contact"),
                                    _test(m, "open_deg", lambda x: abs(x) < 1.2))))

_register("zipper", "夹克拉链", "Jacket zipper",
          insertion=("拉动前插销已入底盒，当前仍在位",
                     lambda m: _and(_flag(m, "seated_before_pull"), _flag(m, "inserted"))),
          locking=("拉头已按顺序拉动，行程至少 129 mm，18 个链齿全部扣合", _zipper_closed))

_register("lint-filter", "洗衣机绒毛滤网", "Washer lint filter",
          mounting=("滤网已提起，四角高度误差均小于 0.35 mm",
                    lambda m: _and(_flag(m, "lifted"), _flag(m, "flush"))),
          insertion=("两个底脚均已挂入卡槽", lambda m: _all_flags(m, "hooks", 2)),
          locking=("压下上缘后卡扣已弹回，滤网保持对位", _event("latched")))


# products.py caches successful mating events. A later release or timeout
# does not undo these milestones. Its four lock variants share a key test.
for _key, _zh, _en in (
    ("mac-mag", "MacBook Pro MagSafe 3 接口", "MacBook Pro MagSafe 3"),
    ("mac-usb", "MacBook Pro USB-C 接口", "MacBook Pro USB-C"),
    ("p52", "ThinkPad P52 方口", "ThinkPad P52 Slim Tip"),
    ("x230", "ThinkPad X230 圆口", "ThinkPad X230 barrel plug"),
):
    _register(_key, _zh, _en,
              insertion=("曾提起插头并达到该接口的插深、偏移和角度要求", _event("mated")))

_register("jotter", "Jotter 装芯", "Load Jotter refill",
          insertion=("曾夹持笔芯并使其在笔杆中对准入座", _event("mated")))

_register("jotter-change", "Jotter 换芯", "Replace Jotter refill",
          insertion=("旧芯移开后曾将新芯对准入座", _event("mated")),
          loosening=("曾抽出旧芯，移至距笔杆基准至少 85 mm 处并松手", _event("old_removed")))

for _key, _zh, _en in (
    ("cabinet", "钥匙开柜门", "Unlock cabinet"),
    ("cabinet-stocked", "钥匙开有物品的柜门", "Unlock stocked cabinet"),
    ("chest", "钥匙开箱盖", "Unlock chest"),
    ("chest-stocked", "钥匙开有物品的箱盖", "Unlock stocked chest"),
):
    _register(_key, _zh, _en,
              insertion=("曾提起钥匙并按规定深度和角度插入锁孔", _event("mated")),
              loosening=("钥匙到位时曾转动锁芯至少 80°，门或盖已打开至少 40°",
                         lambda m: _and(_flag(m, "turned"), _test(m, "open_deg", lambda x: x >= 40))))

_register("pods", "AirPods Pro 耳套", "AirPods Pro ear tip",
          locking=("耳套曾对位并使两侧卡齿回弹到位", _event("mated")),
          inspection=("提起耳机且不夹持耳套，连接连续保持至少 0.24 秒",
                      lambda m: _test(m, "hold_s", lambda x: x >= .24 - 1e-10)))


# domestic.py dispatches the remaining thirteen tasks to individual scenes.
for _key, _zh, _en in (
    ("laptop-usbc", "MNT Reform USB-C 接口", "MNT Reform USB-C"),
    ("laptop-power", "MNT Reform 圆头电源接口", "MNT Reform power jack"),
):
    _register(_key, _zh, _en,
              insertion=("插头已插入并加载弹片，仍在位且未过压",
                         lambda m: _and(_flag(m, "loaded"), _flag(m, "seated"),
                                        _flag(m, "damaged", False))))

_register("keycap", "安装键帽", "Fit keycap",
          mounting=("键帽已提起并在十字轴上对准入座",
                    lambda m: _and(_flag(m, "lifted"), _flag(m, "seated"))),
          inspection=("键帽压下超过 2 mm 后已松手，按键回弹到位",
                      lambda m: _and(_flag(m, "pressed"), _flag(m, "released"), _flag(m, "returned"))))

_register("remote", "遥控器装电池", "Load remote batteries",
          mounting=("两节电池均已提起，各自以正确极性入槽并接触两极", _cells_seated))

_register("ear-tip", "OpenEarable 耳套", "OpenEarable ear tip",
          insertion=("耳套曾对准出音嘴并进入导向段", _event("entered")),
          locking=("两侧均越过凸缘，耳套回扣入座",
                   lambda m: _and(_all_flags(m, "crossed", 2), _flag(m, "seated"))))

_refill = ("笔芯曾沿笔杆送入，末端已对准入座",
           lambda m: _and(_flag(m, "fed"), _flag(m, "seated")))
_register("refill", "直插笔芯", "Load straight refill", insertion=_refill)
_register("change-refill", "更换直插笔芯", "Replace straight refill",
          insertion=_refill,
          loosening=("旧芯已从笔杆抽出并曾在桌面一旁放稳",
                     lambda m: _and(_flag(m, "withdrawn"), _flag(m, "put_aside"))))

_register("door-key", "双栓柜门", "Twin-bolt cupboard",
          insertion=("钥匙已沿锁孔插入并曾到达规定深度", _event("seated")),
          loosening=("曾由钥匙驱动双栓解锁，未强开或倾倒柜体",
                     lambda m: _and(_flag(m, "unlocked"), _flag(m, "forced", False))))

_register("lockbox", "带锁收纳箱", "Latched lockbox",
          insertion=("钥匙已对准锁孔并曾插入到位", _event("inserted")),
          loosening=("曾由钥匙驱动弹性锁扣解锁，未绕过锁扣掀盖",
                     lambda m: _and(_flag(m, "unlocked"), _flag(m, "bypass", False))))

_register("shirt-button", "扣衬衫纽扣", "Fasten shirt button",
          insertion=("纽扣圆盘已完整穿过扣眼", _event("through")),
          locking=("扣眼回弹后仍扣住纽扣，衣料未超限变形",
                   lambda m: _and(_flag(m, "retained"), _flag(m, "damaged", False))))

_register("zip-bag", "压合自封袋", "Seal zipper bag",
          locking=("袋口 17 段双钩均已压合并保持啮合",
                   lambda m: _test(m, "closed", lambda n: n == 17)))

_register("bottle", "旋紧瓶盖", "Tighten bottle cap",
          mounting=("瓶盖已对准瓶口并咬合螺纹", _event("engaged")),
          locking=("沿螺纹累计旋紧至少 450°，盖与瓶口贴合", _event("seated")))

_register("yellow-leaf", "摘除黄叶", "Remove yellow leaf",
          loosening=("断开时夹住了黄叶，叶根已离开节点超过 35 mm，未损伤绿叶或倾倒植株",
                     lambda m: _and(_flag(m, "grasped_at_rupture"), _flag(m, "detached"),
                                    _test(m, "root_gap_mm", lambda x: x > 35),
                                    _flag(m, "damaged", False))))


TASKS = {task: (zh, en, {name: desc for name, (desc, _) in rules.items()})
         for task, (zh, en, rules) in _RULES.items()}


def evaluate(task, metrics):
    """Return only applicable checks. Unknown evidence is distinct from failure."""
    if task not in _RULES:
        return {}
    report = metrics if isinstance(metrics, Mapping) else {}
    return {name: check(report) for name, (_, check) in _RULES[task][2].items()}
