"""Protocol v4 rules for industrial stations 6–15 (tasks 10–33).

Each native witness belongs to one group. The constants below describe the
windows in the engine graders, not policy ticks. Wherever possible keep the
native event boolean: a peak, mean or rounded timestamp cannot reconstruct a
simultaneous contact, a continuous dwell, or the ordering of substeps.

All proof loads here come from the robot. flexlock measures the jaw force,
railmount and springwire require opposing reactions, spindlering requires a
regrasp, wirepath requires an unsupported lift and datumplate records actual
stylus visits. None of these is an externally imposed verification force.
"""
from collections.abc import Mapping
from math import isfinite

from .v2_rules import Rule

MOUNT, INSERT, LOCK = "mounting", "insertion", "locking"
UNLOCK, INSPECT, QUALITY, VALID = "loosening", "inspection", "quality", "validity"
SAFETY, DIAGNOSTIC, SIMULATION = "safety", "diagnostic", "simulation"
ALL = "全程逐物理步"
END = "末段 150 ms"
RATED = "各关节速度与额定值之比 ≤1，力矩或推力比 ≤1+1e-9，行程越界量 <1e-8"


def _detail(metrics):
    if not isinstance(metrics, Mapping):
        return {}
    detail = metrics.get("detail", metrics)
    return detail if isinstance(detail, Mapping) else {}


def _flag(detail, name):
    checks = detail.get("checks")
    value = checks.get(name) if isinstance(checks, Mapping) else None
    return value if type(value) is bool else None


def _diagnostic_flag(detail, name):
    if "diagnostics" not in detail:
        return _flag(detail, name)
    flags = detail["diagnostics"]
    value = flags.get(name) if isinstance(flags, Mapping) else None
    return value if type(value) is bool else None


def _diagnostic(name, condition, unit, window=ALL, *requires):
    return Rule(name, DIAGNOSTIC, "detail.diagnostics." + name + " / legacy detail.checks." + name,
                condition, unit, window, lambda m: _diagnostic_flag(_detail(m), name), requires)


def _pickup(condition):
    def test(metrics):
        detail = _detail(metrics)
        # An old uninterrupted carry proves pickup. A failed conjunction
        # cannot distinguish a missed pickup from a later regrasp.
        if "pickup" in detail.get("checks", {}):
            return _flag(detail, "pickup")
        return True if _flag(detail, "carry") is True else None

    return Rule("pickup", QUALITY, "detail.checks.pickup / legacy detail.checks.carry",
                condition, "mm", "取料至入位", test)


def _check(name, group, condition, unit, window=ALL, *requires):
    return Rule(name, group, "detail.checks." + name, condition, unit, window,
                lambda m: _flag(_detail(m), name), requires)


def _part(combined, name, group, field, condition, unit, predicate, window=ALL):
    """Split native conjunctions that mix physical safety and solver validity.

    A true conjunction proves each missing constituent. A false one cannot
    identify the cause. Do not reinterpret missing evidence as a solver error.
    """
    def test(metrics):
        detail = _detail(metrics)
        if field not in detail:
            return True if _flag(detail, combined) is True else None
        value = detail[field]
        if predicate is None:
            return value if type(value) is bool else None
        if field == "pin_depth_um":
            if not isinstance(value, (list, tuple)) or len(value) != 2:
                return None
            values = value
        else:
            values = [value]
        if not all(type(v) in (int, float) and isfinite(v) and v >= 0 for v in values):
            return None
        return all(predicate(v) for v in values)

    return Rule(name, group, f"detail.{field} (detail.checks.{combined}=true)", condition,
                unit, window, test)


def _solver(combined, field, limit):
    return _part(combined, "solver_ok", VALID, field, f"求解器单步迭代次数 <{limit}", "次",
                 None if field == "solver_ok" else lambda n: n < limit)


def _actuation():
    # precisionbench/actuation.py, metrology/acone.py
    return [
        _check("ac_speed", SAFETY, "各关节速度比 ≤1", "额定值之比"),
        _check("ac_effort", SAFETY, "各关节力矩或推力比 ≤1+1e-9", "额定值之比"),
        _check("ac_travel", SAFETY, "关节行程越界量 <1e-8", "rad、m"),
    ]


def _ffc():
    # flexlock/audit.py:grade and flexlock/bench.py:release_tests
    tail = "末段 100 ms"
    return [
        _check("start", QUALITY, "盖角绝对值 <3°，排线端 x <−2 mm", "°、mm", "初态"),
        _pickup("取料区双指夹持抬升 >0.64 mm，随后开盖送至止端"),
        _diagnostic("carry", "夹持抬高 >0.64 mm 累计 ≥120 ms，并持续夹持至送达", "mm、ms", "取料至送达"),
        _check("open", INSERT, "排线进入前先将翻盖抬至 >75°", "°", "末次进入前"),
        _diagnostic("level", "排线相对水平面的最大入射角 <1°", "°", "入口至首次抵达止端"),
        _check("depth", INSERT, "开盖时曾抵达止端，末段两角深度误差 <0.09 mm，侧偏 <0.065 mm，转角 <1.5°", "mm、°", "送入及末段 100 ms"),
        _check("correct", INSERT, "末段 12 个触点各 >0.005 N，异位与基材接触全程 <0.001 N", "N", "全程及末段 100 ms"),
        _check("paddle", QUALITY, "翻盖低于 75° 时拨片力曾 >0.005 N，全程峰值 <3 N", "N"),
        _check("locked", LOCK, "翻盖角绝对值 <3°，凸轮力 >0.005 N", "°、N", tail),
        _check("proof", INSPECT, "送到底后闭盖，保持触点与夹持，夹爪回拉 ≥0.20 N 连续 ≥20 ms", "N、ms", "末次进入并送到底后"),
        _check("loaded_proof", INSPECT, "夹爪回拉 ≥0.20 N 时压紧、导通且深度误差 <0.09 mm 连续 ≥20 ms", "N、mm、ms", "夹持送达后"),
        _diagnostic("continuity", "起运至带载复查结束，双侧夹持力持续 >0.005 N", "N", "起运至复查结束", "loaded_proof"),
        _check("release", QUALITY, "夹持与拨片力均 <0.0001 N", "N", tail),
        _check("stable", QUALITY, "记录满 100 ms，排线端最大轴向漂移 <15 µm", "µm", tail),
        _check("tools", SAFETY, "非预期工具、夹碰和障碍接触力 <0.001 N", "N"),
        _check("flex", SAFETY, "弯曲角 <28°，扭转角 <25°", "°"),
        _check("no_tool_overload", SAFETY, "最大夹持力 <8 N", "N"),
        _part("numeric", "overlap", SIMULATION, "peak_um", "最大穿透量 ≤20 µm", "µm", lambda x: x <= 20),
        _part("numeric", "crown_overlap", SIMULATION, "crowns_um", "触点穿透量 <8 µm", "µm", lambda x: x < 8),
        _solver("numeric", "iterations", 70),
    ]


def _board():
    # edgekey/grade.py:measures. The native depth gate includes tail error.
    # It belongs only to insertion. Mounting uses alignment and actual support.
    tail = "末段 100 ms"
    return [
        _check("feed", QUALITY, "起始凸轮角绝对值 <1°，料位误差 <0.15 mm，托架承力曾 >0.01 N", "°、mm、N", "初态至拾取"),
        _pickup("四垫夹持抬升 >2 mm，随后进入槽口"),
        _diagnostic("carry", "抬高 >2 mm 后至少搬运 90 ms，四垫至锁止或放平全程夹持", "mm、ms", "拾取至锁止或放平"),
        _diagnostic("angle", "首次进槽俯仰角在 [20°,30°]", "°", "首次进槽"),
        _check("depth", INSERT, "前端 x 在 [−0.21,0.025] mm，尾端平面误差 ≤0.25 mm", "mm", tail),
        _check("contacts", INSERT, "67 个触点各 >0.010 N，异配峰值与末段绝缘体接触 <0.001 N", "N", "全程及末段 100 ms"),
        _check("alignment", MOUNT, "三轴角误差 ≤0.25°，横向和高度误差分别 ≤0.085 mm", "°、mm", tail),
        _check("support", MOUNT, "立柱支承 >0.008 N，压紧件载荷 >0.02 N", "N", tail),
        _check("order", LOCK, "依次进槽、斜向接合、压平承重、转动尾扣、锁定", "事件顺序", "末次进槽至锁定"),
        _check("cam", LOCK, "凸轮末段转角在 [106°,112°]，拨柱峰值力在 (0.005,2) N", "°、N", "全程及末段 100 ms"),
        _check("key", SAFETY, "轴部与防呆键峰值力均 <0.7 N", "N"),
        _check("released", QUALITY, "夹持与拨柱力 <0.0001 N", "N", tail),
        _check("steady", QUALITY, "满 100 ms，模块两端漂移均 ≤15 µm", "µm", tail),
        _check("loads", SAFETY, "壳体 <8 N、夹垫 <9 N、误触 <0.001 N，簧片行程在 [−0.09,0.49] mm", "N、mm"),
        _part("numeric", "overlap", SIMULATION, "overlap_um", "最大穿透量 <25 µm", "µm", lambda x: x < 25),
        _part("numeric", "signal_overlap", SIMULATION, "signal_um", "信号触点穿透量 <12 µm", "µm", lambda x: x < 12),
        _solver("numeric", "solver", 60),
    ]


def _relay():
    # railmount/grade.py:judge, ethernet/mechanics.py:Structure
    tail = "末段 120 ms"
    return [
        _check("from_rack", QUALITY, "料架内夹住后抬升 >9 mm，起始料架力 <5.2 N", "mm、N", "取料"),
        _check("tilted_entry", MOUNT, "抬升后倾斜挂入，俯仰在 (6°,19.5°)，槽位偏差 <2.4 mm，随后压弯卡舌", "°、mm", "抬升至卡舌偏转"),
        _check("row", MOUNT, "相对指定槽位沿轨偏差 ≤0.55 mm", "mm", tail),
        _check("pose", MOUNT, "高度误差 <0.072 mm，横向误差 <0.70 mm，滚转、俯仰、偏航分别 ≤0.19°、0.20°、0.25°", "mm、°", tail),
        _check("bearing", MOUNT, "承重偏差 <0.064 N，轨面反力和 >0.12 N，料架力 <0.001 N", "N", tail),
        _check("snap", LOCK, "卡舌偏转后回弹 >0.28 mm 并卡入导轨", "mm", "卡舌压弯至锁止"),
        _check("both_undercuts", LOCK, "两侧均扣住导轨，卡舌保持啮合且承力 >0.006 N", "N", tail),
        _check("two_sided_pull", INSPECT, "夹持回拉 ≥1.55 N，双侧反力各 ≥0.17 N，姿态合格连续 ≥30 ms", "N、ms", "首次扣入后"),
        _diagnostic("continuous_grip", "保持夹持至回拉结束，最大失夹时长 <0.41 ms", "ms", "抬升至回拉结束"),
        _check("unload", QUALITY, "回拉后卸载并保持至少 120 ms，末段夹垫力 <0.003 N", "ms、N", "回拉后至末段 120 ms"),
        _check("withdraw", QUALITY, "所有夹垫最低点高出基准 >92 mm", "mm", tail),
        _check("settled", QUALITY, "位置波动 <0.021 mm，卡舌波动 <0.011 mm，俯仰波动 <0.06°", "mm、°", tail),
        _check("no_interference", SAFETY, "干涉、相邻接触与额外碰撞的峰值分别 <0.11、0.02、0.04 N", "N"),
        _check("forces", SAFETY, "夹垫峰值 ≤9.5 N，法向峰值 <25 N，拉压力在 (−19,16) N", "N"),
        _check("overlap", SIMULATION, "全局穿透 <66 µm，钩唇穿透 <31 µm", "µm"),
        _part("numerics", "actuator_margin", SAFETY, "saturated", "执行器饱和步数为 0", "步", lambda x: x == 0),
        _solver("numerics", "iterations", 58),
    ]


def _terminal_hold(metrics):
    detail = _detail(metrics)
    held = _diagnostic_flag(detail, "hold")
    if "hold_rule" in detail:
        return held if detail["hold_rule"] == "single_face_v1" else None
    # Only a zero-length loss proves every face was loaded in an old recording.
    drop = detail.get("drop_ms")
    return True if held and type(drop) in (int, float) and drop == 0 else None


def _terminal(service):
    # springwire/grade.py:judge. 'hold' measures continuity of the robot grip.
    # Only 'withdraw' verifies the unsupported lead is carried by the terminal.
    installed = "重抓前最后一次独立承重的末 120 ms" if service else "末段 120 ms"
    tests = [
        _check("take", QUALITY, "夹住料架中的管形端头并抬高 >16 mm", "mm", "取料"),
        _check("seat", INSERT, "抬升后进孔 >4 mm，末端达到压接深度并贴合，偏心 <0.55 mm，倾角 <1.65°", "mm、°", "抬升至夹紧"),
        _check("correct_port", INSERT, "非目标端口峰值力 <0.01 N，邻孔动作位移 <0.076 mm", "N、mm"),
        _check("withdraw", LOCK, "撤手后夹面力各 >0.32 N，端子独立承重，重力误差 <0.0035 N，持续 ≥120 ms", "N、ms", installed),
        _check("pull", INSPECT, "保持夹持回拉 ≥0.8 N，金属夹面反力 ≥0.71 N，受力平衡连续 ≥40 ms", "N、ms", "夹紧后"),
        Rule("hold", DIAGNOSTIC, "detail.diagnostics.hold / legacy detail.checks.hold (detail.hold_rule, detail.drop_ms)",
             "四面各 >0.13 N。首次插深 >4 mm 前只允许单面降力，前后恢复，每次 ≤0.60 ms、累计 ≤1.20 ms。"
             "跨界及此后每次失夹 <0.41 ms", "N、mm、ms", "抬升至回拉结束", _terminal_hold),
        _check("released", QUALITY, "回拉后先卸载，夹持和按钮接触力 <0.002 N，再撤离", "N", "回拉后至独立承重前"),
        _check("settled", QUALITY, "端头位置波动 <0.025 mm，倾角波动 <0.07°", "mm、°", installed),
        _check("no_insulation_pinch", SAFETY, "绝缘层受夹力 <0.006 N", "N"),
        _check("clearance", SAFETY, "意外接触 <0.095 N，避让区接触 <0.02 N", "N"),
        _check("grip_limit", SAFETY, "夹持力 <7 N，轴向力在 (−8.1,4.8) N", "N"),
        _check("part_limit", SAFETY, "按钮、夹面、导向、料架峰值分别 <7.1、12、8、7.5 N", "N"),
        _check("overlap", SIMULATION, "总体、弹片、导向穿透分别 <75、38、42 µm", "µm"),
        _check("tail", SAFETY, "线尾弯曲角 <0.72 rad", "rad"),
        _part("numerics", "actuator_margin", SAFETY, "saturated", "执行器饱和步数为 0", "步", lambda x: x == 0),
        _solver("numerics", "iterations", 62),
    ]
    if service:
        tests += [
            _check("regrip", UNLOCK, "端子独立承重 ≥120 ms 后重新夹持在位端头", "ms", "首次安装后"),
            _check("unlock", UNLOCK, "按键行程 >0.552 mm，脱扣区持续打开 >6 ms，夹面卸载至 <0.055 N", "mm、ms、N", "重抓至脱出"),
            _diagnostic("return_grip", "拔出和归还期间四面连续夹持", "布尔", "重抓至归还"),
            _check("extract", UNLOCK, "端头拔出孔口 >4.2 mm，送回料架再松手", "mm", "重抓至归还"),
            _check("return_seat", QUALITY, "料架独立承重误差 <0.0035 N，倾角 <1.8°，按钮与工具均已释放", "N、°", "末段 120 ms"),
            _check("return_still", QUALITY, "归还后静置 ≥120 ms，位置波动 <0.025 mm，倾角波动 <0.07°", "ms、mm、°", "归还后及末段 120 ms"),
        ]
    return tests


def _bearing_support(metrics):
    detail = _detail(metrics)
    # The historical support fraction cannot bound individual gaps or prove clearance.
    if detail.get("support_rule") == "single_pad_v1":
        return _diagnostic_flag(detail, "uninterrupted_support")
    return None


def _bearing(number):
    # spindlering/grade.py:judge
    tests = [
        _check("take", QUALITY, "夹力 >0.52 N 持续 ≥32 ms 后提离料位 >9 mm", "N、ms、mm", "取轴承"),
        _check("bore", INSERT, "先悬停于轴上方，再沿轴导入，入口偏心 <0.41 mm、倾角 <0.55°，压至轴肩", "mm、°", "抬升至轴肩"),
        _diagnostic("delivery", "搬运中最长失夹 <0.45 ms", "ms", "抬升至接触轴肩", "bore"),
        _check("seat", MOUNT, "移开夹具，三支点独立支承 ≥105 ms", "ms", "轴肩接触后", "bore"),
        _check("weight", MOUNT, "轴向误差 <0.020 mm，偏心 <0.038 mm，倾角 <0.111°，支承合力偏差 <0.048 N", "mm、°、N", END),
        _check("stable", QUALITY, "轴承位置波动 <0.012 mm，倾角波动 <0.035°", "mm、°", END),
        _check("accidental", SAFETY, "误碰峰值 <0.122 N", "N"),
        _check("bearing_load", SAFETY, "轴与挡圈峰值分别 <16、29 N，料架与支点各 <9.7 N", "N"),
        _check("fingers", SAFETY, "指垫载荷 <13.8 N，轴向力在 (−8.4,11) N", "N"),
        _check("overlap", SIMULATION, "总体、轴孔、挡圈槽穿透分别 <33、21、22 µm", "µm"),
        _part("numerics", "actuator_margin", SAFETY, "fraction", "执行器载荷比 <0.999999", "比值", lambda x: x < .999999),
        _solver("numerics", "iterations", 65),
    ]
    if number != 16:
        tests += [
            _check("pins", LOCK, "两工具销对准耳孔，平面误差 <0.171 mm，高差 <0.295 mm，随后撑开挡圈", "mm", "轴承落座后", "seat"),
            _check("ring_lift", LOCK, "保持张开并将挡圈抬高 >5.4 mm，移至轴端上方", "mm", "挡圈撑开后", "pins"),
            _check("installation", LOCK, "撑开越过轴端，移至槽内后回扣，径向载荷 >28 N", "N", "轴端至入槽", "ring_lift"),
            _diagnostic("transport", "挡圈搬运中最长失撑 <0.42 ms", "ms", "挡圈抬升至槽位", "ring_lift"),
            _check("groove", QUALITY, "槽两侧真实挡肩半径均比槽底半径大 >0.238 mm", "mm", "编译后的挡肩几何"),
            _check("release_ring", QUALITY, "挡圈入槽后退工具 >22 mm，轴承与挡圈共同保持 ≥120 ms", "mm、ms", "入槽后", "installation"),
            _check("final_clip", LOCK, "挡圈留槽，倾角 <0.272°、径向载荷 >28 N、至少 4 处支承，工具离开", "°、N、点", END),
            _check("settled", QUALITY, "挡圈位置波动 <0.020 mm，倾角波动 <0.046°", "mm、°", END),
            _check("ring_load", SAFETY, "工具销、辅助工具、槽、挡肩与接触面峰值分别 <149、15、365、32、16 N", "N"),
            _check("equal_pins", SAFETY, "销载荷绝对值 <146 N，张距 <11.76 mm", "N、mm"),
            Rule("uninterrupted_support", DIAGNOSTIC, "detail.diagnostics.uninterrupted_support / legacy detail.checks.uninterrupted_support (detail.support_rule)",
                 "三点各 >0.075 N，首 105 ms 后只允许单点降力，前后恢复，每次 ≤0.10 ms、累计 ≤0.20 ms。"
                 "全段合力偏差 <0.048 N、轴向误差 <20 µm、偏心 <38 µm、倾角 <0.111°，保持夹具避让、料架与轴卸载",
                 "N、ms、µm、°", "轴承松手至挡圈工具撤离", _bearing_support, ("seat",)),
        ]
    if number == 15:
        tests += [
            _check("regrasp", INSPECT, "挡圈工具撤离后重新夹持轴承，夹力 >0.52 N 持续 ≥32 ms", "N、ms", "挡圈安装后", "release_ring"),
            _check("proof", INSPECT, "主动上拉 ≥1.62 N，挡圈反力 ≥0.9 N，抬升在 (0.043,0.29) mm 连续 ≥50 ms", "N、mm、ms", "重抓后", "regrasp"),
            _check("retained", LOCK, "挡圈全程保持回扣且工具离开", "状态", "挡圈工具撤离至结束", "release_ring"),
            _diagnostic("proof_grip", "重抓后至回座最长失夹 <0.51 ms", "ms", "重抓至回座", "regrasp"),
            _check("reseat", INSPECT, "拉验后放回支承，退离并独立承重 ≥150 ms", "ms", "回拉后", "regrasp"),
            _check("upper_travel", INSPECT, "轴承最大上移 <0.30 mm", "mm", "挡圈工具撤离至结束", "release_ring"),
        ]
    return tests


def _attempt_check(name, group, condition, unit, window=ALL, *requires):
    """An older negative composite cannot disprove a successful retry."""
    def test(metrics):
        detail = _detail(metrics)
        value = _flag(detail, name)
        if "outcome_rule" in detail:
            return value if detail["outcome_rule"] == "final_attempt_v1" else None
        if value is not False:
            return value
        # The earlier gauge grader conjoined the final pose with continuous
        # grip. Even its longest stable run may be too short for the goal.
        if name == "waiting":
            duration = detail.get("phase1_held_ms")
            if type(duration) in (float, int) and 0 <= duration < 80:
                return False
        return None

    return Rule(name, group, f"detail.checks.{name} (detail.outcome_rule)",
                condition, unit, window, test, requires)


def _seal(transfer_only):
    # pistongland/grade.py:judge. The cone-only task specifically forbids pressing.
    tests = [
        _check("feed", QUALITY, "两侧夹持力各 >4% 自重，随后提离料架 >3.5 mm", "自重比、mm", "取圈"),
        _diagnostic("transport", "越过锥顶并进入中心 8 mm 范围，最长失夹 <0.81 ms", "mm、ms", "抬升至锥顶"),
        _check("transfer", MOUNT, "导锥独立接圈 ≥42 ms，轴向误差 <0.85 mm，偏心 <0.78 mm", "ms、mm", "到达锥顶后"),
        _check("held_then_released", QUALITY, "导锥接圈后料架、指垫和压套末段作用力均 <1e-6 N", "N", END, "transfer"),
        _check("tools_clear", QUALITY, "双指及压套距离 >47 mm，工具接触力 <1e-5 N", "mm、N", END),
        _check("unassisted", QUALITY, "持续 ≥150 ms，非预期外力 <1e-5 N", "ms、N", END),
        _check("duration", QUALITY, "总时长在 [0.15,15] s，计时容差 1e-8 s", "s", "整条轨迹"),
        _check("quiet", QUALITY, "速度 <5 mm/s，中心位置波动 <0.032 mm", "mm/s、mm", END),
        _check("no_collision", SAFETY, "三类非预期接触分别 <0.034、0.011、0.025 N", "N"),
        _check("overlap", SIMULATION, "全程穿透 <250 µm，末段 <28 µm", "µm", "全程及末段 150 ms"),
        _check("material", SAFETY, "各段伸长比在 (0.83,1.29)，方向余弦 >0.10，速度 <19 m/s", "比值、m/s"),
        _check("force", SAFETY, "接触、压套、工具载荷分别 <23、18、52 N，夹持力 <2.5 N", "N"),
        _check("iterations", VALID, "求解器单步迭代次数低于模型上限 35", "次"),
        _check("speeds_and_effort", SAFETY, "关节速度比 ≤1，手指速度 ≤53 mm/s，载荷比 ≤1+1e-9，行程越界量 <1e-8", "比值、mm/s、rad、m"),
        _check("gravity", MOUNT, "平均竖直支承力与圈重之差 <11% 自重", "自重比", END),
    ]
    if transfer_only:
        return tests + [
            _check("guide", MOUNT, "脱手后保持在导锥上，偏心 <0.78 mm，完整落座", "mm", END, "transfer"),
            _check("no_press", QUALITY, "压套、槽底及附加工具接触力各 <1e-5 N", "N"),
        ]
    return tests + [
        _check("press", MOUNT, "从导锥向下推压，载荷 >0.035 N，最小伸长比 >1.089", "N、比值", "锥上落座至扩张", "transfer"),
        _check("pass_shoulder", MOUNT, "扩张越肩后槽底法向力 >0.02 N，至少半数扇区入槽", "N、扇区数", "扩张至槽底", "press"),
        _attempt_check("snap", MOUNT, "越肩后整圈回缩，脱离工具并连续入槽 ≥150 ms", "ms", "越肩后", "pass_shoulder"),
        _check("compression", MOUNT, "槽深 >1.5 mm 且小于线径减 0.03 mm，挡肩余量 ≥−0.014 mm，径向贴合", "mm", "槽几何与末段 150 ms"),
        _check("all_sectors", MOUNT, "全部扇区在槽底，法向力 >0.15 N，导锥作用力 <1e-5 N", "扇区数、N", END),
        _check("winding", MOUNT, "绕数误差 <1e-7，最小扇区角 >1°，末段翻转角 <20°", "圈、°", END),
        _check("continuous_support", MOUNT, "整圈脱离工具保持入槽，最小伸长比 >1.002", "比值", END),
    ]


def _lens(retain):
    # opticalseat/grade.py:judge. A tool stop is part of the common motion
    # gate; only the actual iteration limit invalidates the integration here.
    tests = [
        _check("start", QUALITY, "开始 50 ms 内供料台承重 >10% 镜片自重，平面偏差 <1.2 mm", "ms、mm", "初始 50 ms"),
        _check("lift", QUALITY, "双侧夹持镜片并离开料台 >3 mm", "mm", "取片"),
        _diagnostic("carry", "运至镜座上方，最长失夹 <0.81 ms", "ms", "提起至镜座上方", "lift"),
        _check("seated_without_drive", MOUNT, "镜片无压圈、夹爪辅助而独立落座 ≥40 ms", "ms", "到达镜座后"),
        _check("final_seat", MOUNT, "偏心 ≤50 µm，高差 <12 µm，倾角 <0.08°，三个落点各承受 >6% 镜片自重", "µm、°、自重比", END),
        _check("face_up", MOUNT, "镜面朝上，法向与竖直方向余弦 >0.80", "方向余弦"),
        _check("clear_zone", SAFETY, "五类接触距光轴均不小于该镜片的净孔半径", "mm"),
        _check("edge_loading", SAFETY, "违规接触 <1e-6 N，镜片载荷 <3 N", "N"),
        _check("glass_balance", MOUNT, "平均竖向接触合力偏差 <4% 镜片自重", "自重比", END),
        _check("glass_quiet", QUALITY, "镜片漂移 <4 µm，速度 <0.5 mm/s，角速度 <0.024 rad/s", "µm、mm/s、rad/s", END),
        _check("free", QUALITY, "工具退离 >40 mm，无夹持、压圈驱动或额外接触 ≥1e-6 N", "mm、N", END),
        _check("settled", QUALITY, "有效记录时长 ≥150 ms", "ms", "整条轨迹"),
        _check("rated", SAFETY, RATED, "比值、rad、m"),
        _check("impact", SAFETY, "冲击 <0.02 N，接触峰值 <9 N，工具作用力 <5 N", "N"),
        _check("penetration", SIMULATION, "全程穿透 <45 µm、末段 <12 µm，簧垫穿透 <3 µm", "µm", "全程及末段 150 ms"),
        _solver("integration", "max_iterations", 36),
    ]
    if not retain:
        return tests + [
            _check("no_clamp", QUALITY, "镜片未受压圈、驱动或螺纹接触力 ≥1e-6 N", "N"),
            _check("parked", QUALITY, "压圈保持在料位，偏差 <0.15 mm，平均载荷偏差 <4% 自重，镜片独立落座", "mm、自重比", END),
        ]
    return tests + [
        _check("ring_supply", QUALITY, "开始 50 ms 内压圈在料位，随后夹起 >3 mm 并移至镜筒口", "ms、mm", "起始至筒口"),
        _diagnostic("ring_transfer", "压圈搬运中最长失夹 <0.81 ms，抵达筒口后才啮合", "ms", "取压圈至啮合"),
        _attempt_check("order", LOCK, "镜片独立静置满 40 ms，压圈到达筒口后啮合，本次落座至啮合前预压力 <0.0001 N", "ms、N", "啮合前", "seated_without_drive"),
        _attempt_check("turned", LOCK, "旋紧 ≥360°，进给 >0.45 mm，相邻物理步转角 <1°", "°、mm", "螺纹啮合后"),
        _attempt_check("driven", LOCK, "工具带载顺时针旋转 >300°，驱动功 >1e-4 mJ", "°、mJ", "螺纹啮合后"),
        _attempt_check("helix", LOCK, "以本次啮合首个受力牙面跟踪进给，间隙超差 <0.024 mm，承载 >0.6 s", "mm、s", "有效啮合至结束"),
        _attempt_check("pressure", LOCK, "释放后持续压紧 ≥150 ms，末段预载在 (0.10,0.50) N，峰值 <0.75 N", "ms、N", "全程及末段 150 ms"),
        _check("six_tips", LOCK, "六个触头各 >0.005 N，压缩行程离两端均 >2 µm", "N、µm", END),
        _check("threaded", LOCK, "螺纹承载 >0.07 N，接触角跨度 ≥180°，反侧力 <1e-5 N", "N、°", END),
        _check("ring_balance", QUALITY, "压圈竖直合力偏差 <4% 自重，料位反力 <1e-6 N", "自重比、N", END),
        _check("ring_pose", LOCK, "压圈偏心 <0.075 mm，倾角 <0.16°，漂移 <4 µm", "mm、°、µm", END),
        _check("ring_quiet", QUALITY, "压圈速度 <0.5 mm/s，角速度 <0.024 rad/s", "mm/s、rad/s", END),
    ]


def _wire(number):
    # wirepath/grade.py:passage, judge. Elastic restoring forces come from
    # the material law. K3's proof requires the gripper to raise the free end.
    tests = [
        _check("feed", QUALITY, "包胶端初始位置误差 <0.71 mm，供料支承在 50 ms 内建立", "mm、ms", "初始 50 ms"),
        _check("grip", QUALITY, "在料位附近双指夹持力各 >0.011 N", "N", "取件"),
        _check("lift", QUALITY, "保持夹持并抬高 >7 mm，料架反力 <1e-6 N", "mm、N", "取件后", "grip"),
        _diagnostic("transfer", "运至目标行上方，期间无持续 ≥1.8 ms 的失夹", "ms", "抬升至目标行", "lift"),
        _check("routed", MOUNT, "线缆沿指定侧绕过导向柱和模块，净距容差 0.05 mm", "mm", END),
        _check("arc_order", MOUNT, "三扣处线缆弧长坐标递增，间隔 >扣距的 85%", "间距比", END),
        _check("all_housed", MOUNT, "三扣内线缆均正向入槽，横向偏差 <0.853 mm，低于扣唇 >0.54 mm", "mm", END),
        _check("locked", LOCK, "三处扣唇完整，开口小于线径减 0.083 mm，中心偏差 <0.712 mm，均持续扣住线缆", "mm", END),
        _check("retreat", QUALITY, "两手卸载至 <1e-6 N，工具按几何边界退离", "N", END),
        _check("terminal", MOUNT, "三扣已容纳线缆，包胶端脱手停稳 ≥150 ms，平面误差 <5 mm，高差 <0.52 mm", "ms、mm", "布线后及末段 150 ms"),
        _check("free_time", QUALITY, "有效记录时长 ≥150 ms", "ms", "整条轨迹"),
        _check("settled", QUALITY, "线速 <1.55 mm/s，包胶端漂移 <0.083 mm、速度 <1.2 mm/s、角速度 <0.04 rad/s", "mm、mm/s、rad/s", END),
        _check("no_snag", SAFETY, "非预期挂碰 <0.001 N，导向接触 <1 N", "N"),
        _check("tools", SAFETY, "误触 <0.001 N，夹爪与压钩载荷分别 <9、2.5 N", "N"),
        _check("forces", SAFETY, "接触 <5 N，停放支承 <4 N，扣耳转角在 (−0.019,0.266) rad", "N、rad"),
        _check("motion_radius", SAFETY, "最小弯曲半径 ≥36 mm", "mm"),
        _check("final_radius", QUALITY, "末段最小弯曲半径 ≥18 mm", "mm", END),
        _check("rated", SAFETY, RATED, "比值、rad、m"),
        _part("numerical", "overlap", SIMULATION, "max_overlap_um", "最大穿透量 <110 µm", "µm", lambda x: x < 110),
        _part("numerical", "end_overlap", SIMULATION, "final_overlap_um", "末段穿透量 <40 µm", "µm", lambda x: x < 40, END),
        _solver("numerical", "solver_ok", 40),
    ]
    if number != 24:
        tests += [
            _check("opening", LOCK, "三处扣耳均受力张开 >0.19°，线缆穿越唇口", "°", "各扣入槽时"),
            _attempt_check("passage", LOCK, "按每处最后一次从扣唇上方入槽的时刻依次通过 K1、K2、K3，三扣均有回扣记录", "事件顺序", "三次穿越", "opening"),
            _check("reclosure", LOCK, "每处穿越后重新扣住线缆 ≥12 ms", "ms", "各扣穿越后", "opening"),
        ]
    if number == 23:
        tests += [
            _check("placed_before_pull", INSPECT, "夹持端先落入停放位，三扣内均有线缆，持续 ≥21 ms", "ms", "拉验前"),
            _check("lift_challenge", INSPECT, "夹爪主动提起包胶端 ≥12 mm，另一只手不接触，连续 ≥85 ms", "mm、ms", "放到停放位后", "placed_before_pull"),
            _check("loaded_clip", INSPECT, "上提时三扣内均有线缆，K3 保持力 >0.020 N 连续 ≥85 ms", "N、ms", "主动拉验期间", "lift_challenge"),
            _attempt_check("return_after_test", INSPECT, "完成带载拉验后归位并松手 ≥150 ms，本次放下至结束全程保持扣合", "事件顺序", "有效放下至末态", "loaded_clip"),
        ]
    return tests


def _slide(number):
    # microstage/grade.py:evaluate and microstage/handover.py:grade.
    # judge2 keeps the overlap gate but drops the peak and iteration count.
    tests = [
        _check("feed", QUALITY, "开始 60 ms 内出现连续 ≥23 ms 的无夹持料架支承", "ms", "取片前"),
        _attempt_check("label_at_pick", QUALITY, "取指定编号玻片，取片时偏航绝对值 <1°", "°", "有效夹持"),
        _check("extracted", MOUNT if number == 27 else QUALITY, "夹持水平退出限位唇，横向偏差 <0.69 mm，偏航 <1°", "mm、°", "取片出槽"),
        _check("lifted", MOUNT if number == 27 else QUALITY, "脱离料架 >10 mm，倾角 <1°、偏航 <4°，保持 ≥55 ms", "mm、°、ms", "退出限位唇后", "extracted"),
        _diagnostic("held_together", "先与料架共同承载 ≥10 ms，至抬升无持续 ≥1 ms 的失夹", "ms", "取片至抬升"),
        _check("only_target", SAFETY, "邻片夹持力 ≤0.0001 N、位移指标 ≤0.116 mm，目标片额外接触 <0.001 N", "N、mm"),
        _check("protected_area", SAFETY, "玻片保护区受力 <0.0001 N", "N"),
        _check("edge_only", SAFETY, "玻片表面非边缘接触力 <0.0001 N", "N"),
        _check("tool_clear", SAFETY, "工具意外接触力 <0.001 N", "N"),
        _check("off_base", SAFETY, "玻片与底座接触力 <0.001 N", "N"),
        _check("travel_limit", SAFETY, "压夹行程在 (−0.006,0.285) rad，罩壳接触力 <0.012 N", "rad、N"),
        _check("loading", SAFETY, "接触、夹爪、扳片、滚轮、料架、基准峰值分别 <2.6、3.25、2.10、0.6、3.65、1.20 N", "N"),
        _check("joint_limits", SAFETY, RATED, "比值、rad、m"),
        _part("numerical", "overlap_ok", SIMULATION, "overlap_ok", "全程穿透 <45 µm，末段穿透 <8 µm", "µm", None, "全程及末段 150 ms"),
        _solver("numerical", "solver_ok", 42),
    ]
    if number == 27:
        return tests + [
            _check("still_holding", MOUNT, "保持夹持，玻片仍高于料架 >10 mm 且姿态达标，持续 ≥95 ms", "mm、ms", "末段 95 ms"),
            _check("clear_of_source", MOUNT, "玻片位于源槽上方，平面偏差分别 <20、10 mm", "mm", "末态"),
        ]
    tests += [
        _diagnostic("transfer", "从共同承载到移至载台上方无持续 ≥1 ms 的失夹", "ms", "取片至载台上方"),
        _check("arrival", MOUNT, "夹持玻片移入载台，平面误差各 <6、5 mm，高度在 (−0.17,2.35) mm", "mm", "运抵载台", "lifted"),
        _diagnostic("stage_overlap", "载台与夹爪共同承重 ≥10 ms，载台承力 >50% 自重，距松手 ≤2 ms", "ms、自重比", "安装松手前 100 ms"),
        _diagnostic("gripped_to_seat", "至载台分担载荷结束无持续 ≥1 ms 的失夹", "ms", "离槽至载台交接"),
        _check("let_go", QUALITY, "载台附近双指接触力均降至 <0.00002 N", "N", "到达载台后", "arrival"),
        _check("spring_and_rail", LOCK, "弹簧滚轮力 >0.022 N，双侧基准力均 >0.004 N", "N", "松手后", "let_go"),
        _check("aligned", MOUNT, "夹稳时三轴误差分别 <0.15、0.125、0.027 mm，偏航 <0.18°、倾角 <0.16°", "mm、°", "载台上至少一次"),
        _check("supported", MOUNT, "脱手静止时载台承重在 (65%,143%) 自重，至少三个支点各 >0.0015 N", "自重比、N", "载台上至少一次"),
        _check("held_free", LOCK, "无辅助对齐承重，滚轮力在 (0.03,0.315) N、基准力各 >0.006 N，持续 ≥150 ms", "N、ms", "弹簧和导轨接触后", "spring_and_rail"),
    ]
    if number != 26:
        tests.append(_check("end_installed", LOCK, "持续独立承重、静止、对准及夹紧，工具离开 ≥150 ms", "ms", END))
    if number in (26, 29):
        tests += [
            _attempt_check("lever_first", INSERT, "有效导入前先操纵扳片，开口 >3.1 mm 连续 ≥25 ms", "mm、ms", "进片前"),
            _check("guide_entry", INSERT, "开口 >3.1 mm，夹持玻片从横向偏移 >1.01 mm 处导入", "mm", "导入起点"),
            _check("guided", INSERT, "开口下推进到横向偏移 <0.77 mm，纵向误差 <0.42 mm", "mm", "导入后", "guide_entry"),
            _attempt_check("sequence", INSERT, "先导入，再松手，最后由滚轮和导轨承力", "事件顺序", "导入至夹紧", "guided"),
        ]
    if number == 26:
        tests += [
            _check("open_again", UNLOCK, "安装稳定后再次驱动扳片，开口 >3.1 mm 连续 ≥31 ms", "mm、ms", "稳定夹紧后", "held_free"),
            _check("pick_again", UNLOCK, "维持打开，双指重新夹持玻片，各 >0.018 N", "N", "再次打开后", "open_again"),
            _check("remove", UNLOCK, "保持夹持将玻片提离载台，进入抬升区", "事件", "再夹持后", "pick_again"),
            _check("aligned_return", MOUNT, "归还至限位唇外，纵向位置 <13 mm，偏航 <1°", "mm、°", "移出载台后", "remove"),
            _check("under_lips", INSERT, "夹持水平滑入原料槽限位唇下", "事件", "对准原槽后", "aligned_return"),
            _diagnostic("rack_overlap", "料架与夹爪共同承重 ≥10 ms，料架承力 >50% 自重，距松手 ≤2 ms", "ms、自重比", "归还松手前 100 ms", "under_lips"),
            _diagnostic("gripped_to_rack", "返回交接期间无持续 ≥1 ms 的失夹", "ms", "再抬升至料架交接", "remove"),
            _check("returned", MOUNT, "脱手后原槽内静置 ≥150 ms，三轴误差分别 <0.33、0.152、0.031 mm，倾角 <0.19°，偏航 <0.25°", "mm、°、ms", END, "under_lips"),
        ]
    return tests


def _bridge(number):
    # datumplate/grade.py:evaluate, straight, support and inspection
    tests = [
        _check("source", QUALITY, "初始 60 ms 内四点承托合力 >65% 自重，无夹持连续 ≥20 ms", "ms、自重比", "取件前"),
        _check("proper_face", QUALITY, "桥板正面朝上，倾角 <2°", "°", "初态"),
        _attempt_check("took", QUALITY, "料盘支承 >42% 自重时双指各 >0.080 N", "自重比、N", "取件"),
        _check("lifted", MOUNT if number == 31 else QUALITY, "水平提离支承 >12 mm，夹持 ≥52 ms", "mm、ms", "取件后", "took"),
        _diagnostic("held_out", "从夹住至抬升，最长失夹 <1 ms", "ms", "取件至抬升", "lifted"),
        _check("tool_clear", SAFETY, "工具非预期接触 <0.001 N", "N"),
        _check("joint_limits", SAFETY, RATED, "比值、rad、m"),
        _check("stroke", SAFETY, "测头行程在 (−0.32,3.46) mm", "mm"),
        _check("loads", SAFETY, "夹爪、销、载荷、法向力和测头峰值分别 <9、28、42、17、1 N", "N"),
        _part("numerical", "overlap", SIMULATION, "depth_um", "最大穿透量 <25 µm", "µm", lambda x: x < 25),
        _part("numerical", "pin_overlap", SIMULATION, "pin_depth_um", "两销穿透量均 <1.25 µm", "µm", lambda x: x < 1.25),
        _solver("numerical", "solver", 65),
    ]
    if number == 31:
        return tests + [
            _attempt_check("held", MOUNT, "末段双指各 >0.080 N 并悬停 ≥80 ms，速度 <0.36 mm/s，角速度 <0.006 rad/s", "N、ms、mm/s、rad/s", "末段 80 ms", "lifted"),
        ]
    tests += [
        _check("primary", INSERT, "长销进入直段 >0.34 mm、偏心 <0.19 mm，短销留空 >0.25 mm，持续 ≥5 ms", "mm、ms", "抬升后", "lifted"),
        _diagnostic("carried", "由拾取至套入长销最长失夹 <1 ms", "ms", "拾取至长销接合", "primary"),
    ]
    if number == 32:
        return tests + [
            _attempt_check("waiting", INSERT, "末段双指各 >0.080 N 且仅长销接合 ≥80 ms，速度 <0.36 mm/s，角速度 <0.006 rad/s", "N、ms、mm/s、rad/s", "末段 80 ms", "primary"),
        ]
    tests += [
        _check("both_locators", INSERT, "长销进入直段 >1 mm、短销进入 >1 mm，两销偏心各 <0.16、1.48 mm，持续 ≥6 ms", "mm、ms", "长销先导后", "primary"),
        _check("in_tolerance", INSERT, "两销直段分别 >9.2、2.1 mm，最小包容间隙 ≥−0.25 µm", "mm、µm", END),
        _diagnostic("handover", "松手前夹爪与支点共同承载 ≥20 ms，支点合力 >50% 自重", "ms、自重比", "双销接合至松手", "both_locators"),
        _diagnostic("supported_to_open", "交接后维持对准，无持续 ≥1 ms 的失夹或支承低于 40% 自重", "ms、自重比", "夹持交接至松手", "handover"),
        _check("let_go", QUALITY, "双销接合后双指接触力 <0.0001 N 持续 ≥3 ms", "N、ms", "最终松手", "both_locators"),
        _check("settled", MOUNT, "三点支承、定位与包容均合格，无夹持或探头干预，静置 ≥150 ms，末段仍保持", "ms", "松手后及末段 150 ms", "let_go"),
        _check("three_rests", MOUNT, "三支点各 >5% 自重，合力在 (86%,114%) 自重", "自重比", END),
        _check("datum", MOUNT, "各支点高差 <25 µm，高度误差 <17 µm，平面误差 <0.12 mm，偏航 <0.106°、倾斜 <0.052°", "µm、mm、°", END),
    ]
    if number == 30:
        def probe_check(name, condition, unit, window):
            def test(metrics):
                detail = _detail(metrics)
                gauge = detail.get("gauge", {})
                if not isinstance(gauge, Mapping):
                    return None
                # Old four-visit checks failed on count alone. Neither peak force nor
                # a sequence proves every visit met the simultaneous dwell conditions.
                if "recheck_limit" in gauge:
                    if type(gauge["recheck_limit"]) is not int or gauge["recheck_limit"] != 1:
                        return None
                elif gauge.get("count") == 4 or any(
                        isinstance(value, (tuple, list)) and len(value) == 4
                        for value in (gauge.get("sequence"), gauge.get("visits"))):
                    return None
                return _flag(detail, name)

            return Rule(name, INSPECT, f"detail.checks.{name} (detail.gauge.recheck_limit)",
                        condition, unit, window, test)

        tests += [
            _check("gauge_after_stability", INSPECT, "先独立静置满 150 ms，此前不得有 >0.018 N 的测头接触", "ms、N", "开始至首次稳定"),
            probe_check("gauge_addresses", "触测 3 或 4 次，覆盖全部三点，每次径向误差 ≤0.25 mm，升离 >4.5 mm 才分次", "点、mm", "全部测头接触"),
            probe_check("ordered", "按 0、1、2 顺序触测，全程允许立即复测同一点一次，仅接受 012、0012、0112、0122", "事件顺序", "全部触测"),
            probe_check("gauge_settled", "含复测在内，每次触测力均在 (0.30,0.56) N、弹簧平衡误差 <0.006 N、对应支点承重 >28% 自重，稳定 ≥80 ms", "N、ms、自重比", "每次连续触测"),
            _check("stylus_force", SAFETY, "测头力峰值 <0.665 N", "N"),
            _check("gauge_retracted", INSPECT, "抬起测头 >4.5 mm，保持无接触 ≥80 ms，自由位置均值误差 <0.8 µm", "mm、ms、µm", "末段 80 ms"),
        ]
    return tests


def rules(key):
    if key == 10:
        return _ffc() + _actuation()
    if key == 11:
        return _board() + _actuation()
    if key == 12:
        return _relay() + _actuation()
    if key in (13, 14):
        return _terminal(key == 14) + _actuation()
    if key in (15, 16, 17):
        return _bearing(key) + _actuation()
    if key in (18, 19, 20):
        return _seal(key == 19)
    if key in (21, 22):
        return _lens(key == 21)
    if key in (23, 24, 25):
        return _wire(key)
    if key in (26, 27, 28, 29):
        return _slide(key)
    if key in (30, 31, 32, 33):
        return _bridge(key)
    raise ValueError(f"Not an industrial assembly task: {key}")
