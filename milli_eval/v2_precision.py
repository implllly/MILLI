"""Industrial 01–09. Each native physical predicate has one scoring owner.

The mechanism-specific observers in ethernet/cert, usbbay/qualify, fastener/grade
and throughhole/audit measure contacts at the integration rate. Never substitute
a rounded final pose, a single frame or a native task verdict for their windows.
"""
from collections.abc import Mapping
from math import isfinite

from .v2_rules import BLOCKED, Rule


def _flag(metrics, name, diagnostic=False):
    # M3 stage names are literal keys containing dots, not nested dictionaries.
    checks = metrics["detail"]["checks"]
    if not isinstance(checks, Mapping):
        return None
    if name.startswith("store.") and checks.get("store") is False:
        # A cycle can run out of time exactly at the end of the undo stage.
        return BLOCKED
    detail = metrics["detail"]
    if diagnostic:
        checks = detail.get("diagnostics", checks)
        if not isinstance(checks, Mapping):
            return None
    value = checks.get(name)
    if not diagnostic and name not in checks:
        return _legacy_lift_or_drive(detail, checks, name)
    return value if type(value) is bool else None


def _legacy_lift_or_drive(detail, checks, name):
    # Older conjunctions are sufficient, never necessary, for these checks.
    if name == "pickup":
        if checks.get("carry") is True:
            return True
        height = detail.get("vertical_lift_mm")
        if not _number(height):
            return None
        if "duration_gripped_s" in detail:
            elapsed = detail["duration_gripped_s"]
            if _number(elapsed) and elapsed >= 0:
                return elapsed > 0 and height > 4.
        else:
            elapsed = detail.get("duration_carried_s")
            missing = detail.get("unsupported_ticks")
            if _number(elapsed) and elapsed >= 0:
                if height <= 9. or elapsed == 0:
                    return False
                # Only a nonempty start:stop interval can have missing samples.
                if type(missing) is int and missing > 0:
                    return True
    if name == "transport.pickup":
        if checks.get("transport.cap_clamp") is True and checks.get("transport.airlift") is True:
            return True
    if name in ("drive.tool_drive", "undo.tool_drive"):
        if checks.get(name.replace("tool_drive", "driven")) is True:
            return True
    return None


def _checks(items, *, prefix="", requires=()):
    def make(name, group, threshold, unit, window):
        key = prefix + name
        diagnostic = group == "diagnostic"
        source = "detail.checks." + key
        if diagnostic:
            source = "detail.diagnostics." + key + " / legacy " + source
        elif key == "pickup":
            source += " / legacy carry, vertical_lift_mm, duration, unsupported_ticks"
        elif key == "transport.pickup":
            source += " / legacy cap_clamp, airlift"
        elif name == "tool_drive":
            source += " / legacy " + prefix + "driven"
        return Rule(key, group, source, threshold, unit, window,
                    lambda m: _flag(m, key, diagnostic), requires)
    return [make(*row) for row in items]


def _number(value):
    return type(value) is int or (type(value) is float and isfinite(value))


def _lift(m):
    # _finish initializes feed_lift=False even on an early exit with elapsed
    # time. A recorded terminal pose distinguishes a measured negative.
    value = m.get("feed_lift")
    if type(value) is bool and m.get("final_pose_mm_deg"):
        return value
    if value is True and _number(m.get("elapsed_s")) and m["elapsed_s"] > 0:
        return True
    return None


def _audit_depth(m):
    # _finish checks the unrounded end pose. The presence of the resulting
    # witness resolves the one uncertain value at the printed boundary.
    checks = m["detail"].get("checks") if isinstance(m.get("detail"), Mapping) else None
    if isinstance(checks, Mapping) and any(type(checks.get(k)) is bool for k in ("pins", "released", "lock")):
        return True
    depth = m["final_pose_mm_deg"][0]
    if _number(depth) and depth < 11.69:
        return False
    return None


def _seat(m, latch):
    detail = m["detail"]
    if "seating" in detail:
        z = detail["seating"]
        if latch:
            peak, low = z["tab_abs_deg"], z["tab_min_deg"]
            if _number(peak) and _number(low):
                return 0 <= peak < .8 and low < -2.
        else:
            lo, hi = z["min_depth_mm"], z["max_depth_mm"]
            if _number(lo) and _number(hi):
                return 11.705 < lo <= hi <= 12.90
        return None

    # In historical archives lock = depth_ok AND latch_ok. A positive result
    # proves both, whereas a negative result alone cannot locate the defect.
    if not latch:
        x = detail.get("final_x")
        if _number(x) and not 11.705 < x <= 12.90:
            return False
    return True if _flag(m, "lock") is True else None


def _solver(m, pull):
    detail = m["detail"]
    limit = detail.get("solver_limit")
    peak = detail.get("pull_solver" if pull else "solver")
    if "solver_limit" in detail or (not pull and "solver_warning" in detail):
        if type(limit) is not int or limit <= 0 or not _number(peak):
            return None
        if peak >= limit or (not pull and detail.get("solver_warning") is True):
            return False
        return True if pull or detail.get("solver_warning") is False else None
    # Both historical checks include a solver prerequisite. A rejected
    # assembly alone is never evidence of an invalid simulation.
    return True if _flag(m, "pull" if pull else "quality") is True else None


def _quality(m):
    d = m["detail"]
    if ((_number(d.get("peak_um")) and d["peak_um"] > 40.) or
            (_number(d.get("mate_um")) and d["mate_um"] > 20.)):
        return False
    if _solver(m, False) is True:
        return _flag(m, "quality")
    return None


def _pull_overlap(m):
    depth = m["detail"].get("pull_peak_um")
    if _number(depth):
        return depth <= 20.
    return True if _flag(m, "pull") is True else None


def _pull(m):
    """Test mechanical retention and connectivity independently of the solver."""
    d = m["detail"]
    limits = dict(service_min_x=lambda x: x > 11.70, service_min_pin=lambda x: x > .01,
                  pull_x=lambda x: x >= 11.70, pull_min_pin=lambda x: x > .01,
                  pull_catch=lambda x: x > .1, pull_wrong_max=lambda x: x < .01)
    if any(_number(d.get(k)) and not test(d[k]) for k, test in limits.items()):
        return False
    if all(_number(d.get(k)) for k in limits):
        return True
    # Legacy service_x is only the last sample. It can disprove retention,
    # but passing the old, stricter conjunction is needed to prove it.
    if _number(d.get("service_x")) and d["service_x"] <= 11.70:
        return False
    if "service_min_x" not in d and "pull_wrong_max" not in d and _flag(m, "pull") is True:
        return True
    return None


def _control(m):
    detail = m["detail"]
    result = _flag(m, "control", diagnostic=True)
    if "grip_samples" in detail:
        return result
    # A legacy pass proves uninterrupted contact. Its minimum force alone
    # cannot distinguish a recoverable single step from a sustained loss.
    return True if result is True else None


def _rj45():
    gate = ("audit_depth",)
    return [
        Rule("feed_lift", "quality", "feed_lift", "抬高 > 8，双指各 > 0.01，夹具接触 < 0.05，累计 ≥ 10",
             "mm, N, ms", "供料区 x < −25 mm 且 z > −32 mm", _lift),
        Rule("audit_depth", "insertion", "final_pose_mm_deg[0], detail.checks",
             "末位插深达到 11.69，进入物理验收", "mm", "策略结束时", _audit_depth, ("feed_lift",)),
        Rule("depth", "insertion", "detail.seating.{min_depth_mm,max_depth_mm} / legacy detail.checks.lock",
             "11.705 < 插深 ≤ 12.90", "mm", "末 100 ms 全程", lambda m: _seat(m, False), gate),
        Rule("latch", "locking", "detail.seating.{tab_min_deg,tab_abs_deg} / legacy detail.checks.lock",
             "锁舌曾压至 < −2，回弹后绝对角 < 0.8", "deg", "推进期最小角与末 100 ms 最大绝对角",
             lambda m: _seat(m, True), gate),
        Rule("solver", "validity", "detail.{solver,solver_limit,solver_warning} / legacy detail.checks.quality",
             "迭代峰值 < 模型上限且无求解警告", "次", "全程", lambda m: _solver(m, False), gate),
        Rule("pull_solver", "validity", "detail.{pull_solver,solver_limit} / legacy detail.checks.pull",
             "迭代峰值 < 模型上限", "次", "外部回拉全程", lambda m: _solver(m, True), gate),
        Rule("control", "diagnostic", "detail.{diagnostics.control,grip_samples,grip_recovered,grip_longest_ms,grip_loss_ms}",
             "有样本且双指各 > 0.01，允许单指短时失力，单次 ≤ 0.025、累计 ≤ 0.25，"
             "前后一步均在窗内双指夹持且插深不回退", "N, ms", "推进深度 [0, 11.65) mm", _control, gate),
        Rule("quality", "simulation", "detail.{peak_um,mate_um,checks.quality}",
             "配合穿透 ≤ 20，全局穿透 ≤ 40", "μm", "全程", _quality, gate),
        Rule("pull_overlap", "simulation", "detail.pull_peak_um / legacy detail.checks.pull",
             "回拉配合穿透 ≤ 20", "μm", "外部回拉全程", _pull_overlap, gate),
        Rule("pull", "verification", "detail.{service_min_x,service_min_pin,pull_x,pull_min_pin,"
             "pull_catch,pull_wrong_max} / legacy detail.{service_x,checks.pull}",
             "初段插深 > 11.70，末段 ≥ 11.70 且卡耳 > 0.1，两段各触点 > 0.01，全程错接 < 0.01", "mm, N",
             "策略结束后模拟器施加 2→5 N，前 160 ms 和末 50 ms", _pull, gate),
    ] + _checks([
        ("pins", "insertion", "8 路触点各 > 0.01，错接 ≤ 0.01", "N", "末 100 ms，错接查全程"),
        ("released", "quality", "残余接触 < 0.01，指距 > 17，工具离件 > 15", "N, mm", "末 100 ms 与终位"),
        ("free", "safety", "臂与环境、自碰、邻件及夹具接触峰值各 < 0.05", "N", "全程，夹具仅查推进期"),
    ], requires=gate)


def _usb(type_c):
    return _checks([
        ("pickup", "quality", "首次足深且压止挡前双指夹起离座，最大抬高 >9", "mm", "取料至入位"),
        ("carry", "diagnostic", "双指各 > 0.005，抬高 > 9，夹持累计 ≥ 250，入位前无脱手", "N, mm, ms", "自供料至止挡"),
        ("depth", "insertion", "扣除背托位移后的深度绝对误差 < 0.040", "mm", "末 200 ms"),
        ("alignment", "insertion", "横向误差 < 0.18，姿态差 < 1.5", "mm, deg", "末 200 ms"),
        ("contacts", "insertion", "每路接触 > 0.005，错接峰值 < 0.0005", "N", "末 200 ms，错接查全程"),
        ("retained", "locking", "止挡受力 > 0.02，两侧卡点各 > 0.01", "N", "末 200 ms"),
        ("stationary", "locking", "保持窗完整且各轴位移极差 < 20", "μm", "末 200 ms"),
        ("released", "quality", "工具离件 > 20，夹爪残力 < 0.0001", "mm, N", "终位与末 200 ms"),
        ("no_strike", "safety", "非预期机械臂及夹具接触力 < 0.001", "N", "全程"),
        ("force", "safety", f"止挡峰值 < {20 if type_c else 35}，夹爪峰值 < 60", "N", "全程"),
        ("travel", "safety", "背托行程绝对值 < 0.19", "mm", "全程"),
        ("resolution", "simulation", "内部穿透 ≤ 40，触点穿透 < 25，全局穿透 < 100", "μm", "全程"),
        ("solver", "validity", "求解器迭代次数低于模型上限", "次", "全程"),
    ] + ([
        ("isolated", "safety", "屏蔽壳与导电区接触 < 0.0001", "N", "全程"),
        ("backed", "locking", "后排四处支承弹片受力各 > 0.005", "N", "末 200 ms"),
    ] if type_c else []))


def _header():
    return _checks([
        ("pickup", "quality", "双指夹起离座，最大抬高 >4", "mm", "取料至入位"),
        ("carry", "diagnostic", "抬高 > 4，夹持 > 0.25 且无脱手", "mm, s", "供料至入位"),
        ("complete", "quality", "六根针全部存在", "根", "模型几何"),
        ("through_all", "insertion", "六针截面均通过各自孔位且每针穿出 0.80–1.02", "mm", "末 200 ms"),
        ("tilt", "mounting", "最大倾角 < 1.5", "deg", "末 200 ms"),
        ("flush", "mounting", "底座下表面相对焊盘高度在 [−0.015, 0.040]", "mm", "末 200 ms"),
        ("stable", "mounting", "保持窗完整且各轴位移极差 < 12", "μm", "末 200 ms"),
        ("supported", "mounting", "支承力 > 0.0015", "N", "末 200 ms"),
        ("release", "quality", "夹爪残余力 < 0.00001 且工具撤离 > 10", "N, mm", "末 200 ms 与终位"),
        ("no_incident", "safety", "非预期碰撞峰值 < 0.001", "N", "全程"),
        ("peak_pin", "simulation", "针脚穿透 ≤ 12", "μm", "全程"),
        ("all_contacts", "simulation", "全局穿透 < 45", "μm", "全程"),
        ("load", "safety", "六根针法向力合计峰值 < 0.8", "N", "全程"),
        ("solver", "validity", "求解器迭代次数低于模型上限", "次", "全程"),
    ])


def _safety():
    return _checks([
        ("no_incident", "safety", "无非预期碰撞事件", "布尔", "全程"),
        ("solver", "validity", "求解器迭代次数低于模型上限", "次", "全程"),
        ("jaw_penetration", "simulation", "夹持区穿透 < 100", "μm", "全程"),
        ("socket", "simulation", "工具与内六角孔穿透 ≤ 20", "μm", "全程"),
        ("thread", "simulation", "螺纹穿透 ≤ 20", "μm", "全程"),
        ("guide", "simulation", "导向区穿透 ≤ 14", "μm", "全程"),
        ("head", "simulation", "螺钉头穿透 ≤ 50", "μm", "全程"),
        ("feeder", "simulation", "供料座穿透 ≤ 50", "μm", "全程"),
        ("speed", "safety", "最大速度比 ≤ 1", "比值", "全程"),
        ("effort", "safety", "最大驱动力比 ≤ 1 + 10⁻⁹", "比值", "全程"),
        ("travel", "safety", "最大关节行程越界量 < 10⁻⁸", "rad, m", "全程"),
    ])


def _transport():
    return _checks([
        ("pocket", "quality", "未夹持，供料支承 > 0.004，偏心 < 0.8，深度误差 < 0.25",
         "N, mm", "初始连续 60 ms"),
        ("pickup", "quality", "在供料位夹住螺帽，随后夹持抬起至相对深度 <−5 并脱离支承", "mm", "供料至入孔"),
        ("cap_clamp", "diagnostic", "双指各 > 0.05，供料偏心 < 0.8", "N, mm", "取料连续 38 ms"),
        ("airlift", "diagnostic", "夹持抬升至相对深度 < −5，供料支承 < 10⁻⁵", "mm, N", "离座连续 180 ms"),
        ("arrived", "diagnostic", "夹持抵孔，相对深度 < −0.6，偏心 < 5.5", "mm", "抵孔连续 40 ms"),
        ("engaged", "insertion", "触及入口且偏心 < 0.35", "mm", "入孔后至少一个物理步"),
        ("held_across", "diagnostic", "夹持至入孔，空中连续失夹 < 1", "ms", "离座至孔缘"),
        ("controlled_entry", "diagnostic", "导入连续失夹 < 10，夹持深度 > 4.9，尖端偏心 < 0.22",
         "ms, mm", "孔缘至连续入孔 38 ms"),
        ("unsupported_by_gripper", "insertion", "深度 5.97–6.50，倾角 < 1.5，尖端偏心 < 0.095，"
         "松爪后由孔支承 0.5–1.5 倍自重", "mm, deg", "入孔后连续 200 ms"),
    ], prefix="transport.")


def _rotary(kind, requires=()):
    drive = kind == "drive"
    axis = "locking" if drive else "loosening"
    position = "6，误差 < 0.55" if drive else "12，误差 < 0.10"
    depth = "12.00 ± 0.05" if drive else "6.00 ± 0.15"
    bearing = "头部承载 > 10⁻⁵" if drive else "孔支承 > 0.001，轴向支承为自重的 0.5–1.5 倍"
    return _checks([
        ("angle", axis, ("正转" if drive else "反转") + " 11.6–12.4 圈", "圈", "阶段净转角"),
        ("pitch", axis, "拟合螺距 0.500 ± 0.003，取样 > 100 ms 且跨度 > 1 圈", "mm/圈", "第 1–11.5 圈"),
        ("tool_engaged", axis, "扳手插深 > 0.45，偏心 < 180", "mm, μm", "连续 20 ms"),
        ("grasp_motion", "diagnostic", "双指均 > 0.05 N 时的转动量占比 > 90%", "%", "阶段有效方向转动"),
        ("tool_drive", axis, "扳手与内六角孔承力的正向转动占比 >80%，覆盖至少 45 个四分之一圈区间", "%, 区间",
         "阶段目标方向转动"),
        ("driven", "diagnostic", "夹持且承力的转动量占比 > 80%，覆盖至少 45 个四分之一圈区间", "%, 区间",
         "阶段有效方向转动"),
        ("starts_near_target", axis, f"起始深度目标 {position}，尖端偏心 < 0.18", "mm", "阶段初始"),
        ("depth", axis, f"保持窗完整且深度 {depth}", "mm", "阶段末 200 ms"),
        ("tilt", axis, "螺钉倾角 < 1.5", "deg", "阶段末 200 ms"),
        ("drift", axis, "插深极差 < 10", "μm", "阶段末 200 ms"),
        ("bearing", axis, bearing, "N", "阶段末 200 ms"),
        ("key_removed", "quality", "扳手退出 ≥ 2 且无内六角接触", "mm", "阶段末 200 ms"),
    ] + ([
        ("tool_lift", "quality", "扳手先在架 40 ms，再夹持提起 > 4", "mm", "扳手入孔前"),
    ] if drive else []), prefix=kind + ".", requires=requires)


def _store(requires=()):
    return _checks([
        ("start_on_fixture", "quality", "螺钉偏心 < 0.8，深度距 6 的偏差 < 0.35", "mm", "归还阶段起点"),
        ("held_key_at_start", "diagnostic", "双指夹持扳手各 > 0.05", "N", "阶段初 20 ms"),
        ("stored_key", "mounting", "扳手双支承各 > 0.005，指接触 < 10⁻⁶", "N", "先连续 120 ms，末 200 ms 再验"),
        ("pocket_clearance", "quality", "螺钉离孔 > 5，进入供料上方时离孔 > 4 且供料偏心 < 0.75",
         "mm", "提起及到达"),
        ("carry", "diagnostic", "夹持中断 < 1", "ms", "持螺钉至放入供料座"),
        ("transfer", "mounting", "松爪后支承 > 0.005，偏心 < 0.8", "N, mm", "入座后连续 150 ms"),
        ("location", "mounting", "供料座偏心 < 0.8", "mm", "末 200 ms"),
        ("depth", "mounting", "供料座内深度 12 ± 0.05", "mm", "末 200 ms"),
        ("upright", "mounting", "螺钉倾角 < 2", "deg", "末 200 ms"),
        ("steady_key", "mounting", "扳手位移极差 < 15", "μm", "末 200 ms"),
        ("steady_bolt", "mounting", "螺钉位移极差 < 15", "μm", "末 200 ms"),
        ("loaded", "mounting", "供料座承载 > 0.005", "N", "末 200 ms"),
        ("free", "quality", "保持窗完整且指对螺钉残余力 < 10⁻⁶", "N", "末 200 ms"),
    ], prefix="store.", requires=requires)


def rules(key):
    if key == 1:
        return _rj45()
    if key in (2, 3):
        return _usb(key == 2)
    if key == 9:
        return _header()
    if key == 4:
        return _safety() + _transport() + _checks([
            ("half.maintained", "insertion", "持续满足半插自支承条件，插深 5.97–6.50", "mm", "末 200 ms"),
            ("half.part_still", "insertion", "插深极差 < 10", "μm", "末 200 ms"),
            ("half.tool_in_rack", "quality", "扳手仍在架且承载 > 0.005", "N", "末 200 ms"),
            ("half.no_full_insertion", "insertion", "尖端偏心 < 0.25 时插深 < 6.55", "mm", "全程"),
            ("withdrawn", "quality", "工具中心距螺钉 ≥ 14", "mm", "终位"),
        ])
    if key == 5:
        # A legacy handoff drive lacks transport evidence. Do not credit it.
        return _safety() + _transport() + _rotary("drive")
    if key == 6:
        return _safety() + _rotary("undo")
    if key == 7:
        return _safety() + _store()
    if key == 8:
        drive = ("fully_driven",)
        undo = ("back_at_thread_start",)
        return (_safety() + _transport() + _checks([
            ("fully_driven", "locking", "正转 > 11.6 圈，深度距 12 的偏差 < 0.05，头部承载且扳手已退出",
             "圈, mm", "连续 200 ms"),
        ]) + _rotary("drive", drive) + _checks([
            ("back_at_thread_start", "loosening", "反转 > 11.6 圈，深度 6 ± 0.15，孔内支承且扳手已退出",
             "圈, mm", "旋紧后连续 200 ms"),
        ], requires=drive) + _rotary("undo", undo) + _store(undo))
    raise KeyError(key)
