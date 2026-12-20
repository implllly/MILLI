"""A self-contained, read-only projection of Protocol v4 scores and evidence.

The ledger owns every verdict and denominator. Evidence adapters only select
observations, including boolean witnesses for events measured by the engine.
"""
from collections import Counter
import hashlib
import json
from math import isfinite

from . import dimensions, measure_assembly, measure_everyday, measure_precision, protocol_v2
from .common import local, require
from .v2_rules import BLOCKED, FAIL, GATES, INVALID, NA, PASS, UNKNOWN

LEGACY = "milli.evaluation/1"
FORMAT = "milli.evaluation/4"
FILENAME = "evaluation.json"
STATES = {
    PASS: "通过", FAIL: "未满足要求", BLOCKED: "未到达，计入端到端失败",
    NA: "不适用，不参与计分", UNKNOWN: "证据不足或尚未执行", INVALID: "记录无效",
}
UNSCORED = {"pending": "回合尚未执行", "interrupted": "执行中断，缺少完整记录",
            "error": "回合执行出错", "invalid": "原始记录无效"}


def _clean(value):
    # Some historical observers use non-finite sentinels. Do not turn them into
    # zeroes, or serialize non-standard JSON. Preserve real zeroes and false.
    if isinstance(value, float) and not isfinite(value):
        return None
    if isinstance(value, (list, tuple)):
        return [_clean(x) for x in value]
    if isinstance(value, dict):
        return {k: _clean(v) for k, v in value.items()}
    return value


def _reason(rule, state, blocked, row, actual):
    if state in (PASS, NA):
        return None
    if row["score_status"] != "scored":
        return UNSCORED.get(row["score_status"], "没有有效记录")
    if blocked:
        return "前置判据未通过或缺少证据（" + "、".join(blocked) + "）"
    if state == BLOCKED:
        return "执行提前终止或未进入该阶段"
    if state == UNKNOWN:
        return "记录不足，无法判断是否满足要求"
    if state == INVALID:
        return "该项证据无效"
    why = "未满足要求「" + rule.requirement + "」"
    if actual:
        values = [f"{k}={v}" for k, v in actual.items() if type(v) in (int, float, str) and v != ""]
        if values:
            why += "，记录值为 " + "、".join(values)
    return why


def _outcome(row, result):
    if row["score_status"] != "scored":
        return UNSCORED.get(row["score_status"], "没有有效记录")
    if result["functional"] == INVALID:
        causes = "、".join(result["invalid"])
        return "本回合无效，无法判定策略成败" + (f"（{causes}）" if causes else "")
    if result["functional"] == UNKNOWN:
        return "缺少判断任务是否完成的证据"
    if result["failed"]:
        return "未通过判据 " + "、".join(result["failed"])
    if result["functional"] == BLOCKED:
        return "未到达所需阶段"
    return None


def episode(row, metrics):
    """Combine the frozen requirements and measured fields with existing decisions."""
    task = row["task"]
    result = protocol_v2.public_result(task, row["v2"])
    spec = protocol_v2.catalog()[task]
    adapter = (measure_everyday if spec["domain"] == "everyday" else
               measure_precision if spec["native_id"] < 10 else measure_assembly)
    metrics = metrics if row["score_status"] == "scored" else {}
    checks = {}
    for key, rule in protocol_v2.public_rules(task).items():
        status = result["checks"][key]
        blocked = [p for p in rule.requires if result["checks"][p] not in (PASS, NA)
                   and row["score_status"] == "scored"]
        if key == "motion_safe":
            values = {}
            if status in (PASS, FAIL):
                values["motion_stopped"] = protocol_v2.motion_ok(metrics) is False
                geometry = metrics.get("geometry")
                if spec["domain"] == "everyday" and isinstance(geometry, dict):
                    if type(geometry.get("self_contact_steps")) is int:
                        values["self_contact_steps"] = geometry["self_contact_steps"]
        else:
            values = adapter.measurements(task, rule, metrics)
        actual = _clean(values) or None
        reason = _reason(rule, status, blocked, row, actual)
        checks[key] = dict(status=status, group=rule.group, requirement=rule.requirement,
                           unit=rule.unit, window=rule.window, actual=actual, reason=reason,
                           source=rule.source, requires=list(rule.requires), blocked_by=blocked)

    identity = {k: row.get(k) for k in ("variant", "robot", "arm", "seed", "track", "budget",
                                       "checkpoint", "checkpoint_sha256", "layout_sha256", "end_reason")}
    # A partial legacy import can contain only the task and layout. Its
    # aggregate denominator may be known even when its controller is not.
    if row["score_status"] != "scored" and not row["declared"].get("agent"):
        method = protocol = config = None
    else:
        method = row["declared"].get("agent", row.get("method"))
        protocol, config = dimensions._protocol(row)
    # Build the flat measurement index from the same public evidence as the
    # per-check view. Raw integration and solver data stay in records/.
    readings = {k: v for c in checks.values() for k, v in (c["actual"] or {}).items()}
    return dict(task=task, task_zh=spec["zh"], task_en=spec["en"], domain=spec["domain"],
                **identity, method=method,
                protocol=protocol, config_sha256=config, score_status=row["score_status"],
                functional=result["functional"],
                outcome_reason=_outcome(row, result),
                dimensions={k: result["groups"][k] for k in dimensions.AXES},
                gates={k: result["groups"][k] for k in GATES},
                failure_reasons={k: checks[k]["reason"] for k in result["failed"]},
                invalid=result["invalid"], unknown=result["unknown"], not_reached=result["not_reached"],
                checks=checks, measurements=readings)


def _metrics(root, row):
    if row["score_status"] != "scored":
        return {}
    from .evidence import v2_metrics
    raw = local(root, row["raw"])
    data = local(raw, "report.json").read_bytes()
    require(hashlib.sha256(data).hexdigest() == row["files"]["report.json"],
            "changed report for " + row["episode_id"])
    return v2_metrics(raw, row["files"], row["task"], json.loads(data)["metrics"])


def build(root, rows, summary, *, legacy=False):
    """Use the existing task-macro groups, never pool different protocols."""
    digests = {r.get("rules_sha256", protocol_v2.digest()) for r in rows}
    require(digests == {protocol_v2.digest()}, "incompatible evaluation rules")
    report = summary["milli"]
    require(report["version"] == protocol_v2.VERSION, "expected Protocol v4")
    episodes = {row["episode_id"]: episode(row, _metrics(root, row)) for row in rows}
    states = Counter(e["functional"] for e in episodes.values())
    totals = dict(tasks=len({r["task"] for r in rows}), planned=summary["planned"],
                  scored=summary["scored_rollouts"], evaluation_complete=summary["evaluation_complete"],
                  full_budget=summary["full_budget"], functional_counts={s: states[s] for s in STATES},
                  aggregation=report["aggregation"], excluded=report["excluded"], groups=report["groups"])
    if not legacy:
        from .points import build as scorecard
        totals["scorecard"] = scorecard(rows, episodes, report)
    return dict(schema_version=LEGACY if legacy else FORMAT, protocol=report["version"], run_id=summary["run_id"],
                rules_sha256=digests.pop(), summary=totals, states=STATES, episodes=episodes)
