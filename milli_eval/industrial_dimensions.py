"""Industrial capability results derived from the published per-task check lists.

The native evaluator owns every physical threshold. Several measurements can refer
to the same check and a check can support more than one capability. For example,
RJ45 lock covers insertion depth as well as latch engagement. Checks outside
the tables still affect strict, so a rollout can pass every listed dimension
and fail the native task.
"""
import csv
from collections.abc import Mapping
from math import isfinite
from pathlib import Path


_DATA = Path(__file__).resolve().parents[1] / "runner" / "data"
_DIMENSIONS = ("mounting", "insertion", "locking", "loosening", "inspection")


def _catalog():
    # Read the two small tables directly so offline reports need no simulator.
    tasks, rules = {}, {}
    with (_DATA / "dimensions.csv").open(encoding="utf-8-sig", newline="") as stream:
        for row in csv.DictReader(stream):
            number = int(row["task_number"])
            rules[number] = {d: [] for d in _DIMENSIONS if row[d] == "1"}
            tasks[number] = (f'{row["workcell_zh"]} · {row["task_zh"]}',
                             f'{row["workcell"]} · {row["task"]}', {})

    with (_DATA / "metrics.csv").open(encoding="utf-8-sig", newline="") as stream:
        for row in csv.DictReader(stream):
            names = rules[int(row["task_number"])][row["dimension"].lower()]
            if row["check"] not in names:
                names.append(row["check"])

    for number, dimensions in rules.items():
        for dimension, names in dimensions.items():
            if not names or not all(names):
                raise ValueError(f"Missing industrial checks for {number} {dimension}")
            tasks[number][2][dimension] = "、".join(names)
    return tasks, rules


TASKS, _RULES = _catalog()


def _mapping(value):
    return value if isinstance(value, Mapping) else {}


def _check(checks, name):
    # fastener/grade.py emits literal dotted keys. Also accept nested stage maps.
    if name in checks:
        return checks[name]
    value = checks
    for part in name.split("."):
        value = _mapping(value).get(part)
    return value


def _number(value):
    return type(value) is int or (type(value) is float and isfinite(value))


def _rj45_stopped_before_audit(metrics):
    # precisionbench/ethernet.py assigns default false flags even on a solver
    # fault or empty trace. Only use an actual measured, fault-free endpoint.
    if metrics.get("fault") != "" or metrics.get("inserted_and_retained") is True:
        return False
    pose = metrics.get("final_pose_mm_deg")
    x = pose[0] if isinstance(pose, (list, tuple)) and pose else None
    has_depth = _number(x)
    elapsed = metrics.get("elapsed_s")
    measured = has_depth or (_number(elapsed) and elapsed > 0)
    return (measured and metrics.get("feed_lift") is False) or (has_depth and x < 11.69)


def evaluate(number, metrics):
    """Return applicable dimension flags for report["metrics"], preserving its strict verdict.

    A dimension requires all its catalog checks. Missing or non-boolean evidence
    gives None, except when the engine explicitly failed a prerequisite and
    therefore skipped the downstream tests.
    """
    rules = _RULES.get(number, {})
    metrics = _mapping(metrics)
    detail = _mapping(metrics.get("detail"))
    checks = _mapping(detail.get("checks", metrics.get("checks", metrics.get("observed_checks"))))
    if number == 1 and not checks and _rj45_stopped_before_audit(metrics):
        return dict.fromkeys(rules, False)

    result = {}
    for dimension, names in rules.items():
        values = [_check(checks, name) for name in names]
        result[dimension] = all(values) if all(type(v) is bool for v in values) else None

    # fastener/grade.py only creates drive.*, undo.* and store.* once each
    # corresponding stage of a cycle has been reached. A handoff drive (5)
    # omits transport entirely, leaving its insertion dimension unmeasured.
    if number == 8:
        if checks.get("fully_driven") is False:
            result.update(locking=False, loosening=False, mounting=False)
        elif checks.get("back_at_thread_start") is False:
            result.update(loosening=False, mounting=False)
        elif checks.get("store") is False:
            result["mounting"] = False
    return result
