"""Versioned process scores for v2. Strict verdicts are read-only inputs."""
from collections import defaultdict
from math import isfinite
from statistics import mean

from .common import require
from .dimensions import AXES, _protocol
from .v2_rules import BLOCKED, FAIL, INVALID, NA, PASS, UNKNOWN

VERSION = "milli.points/1"
SKILL_WEIGHT = .8
MAX_PARTIAL = .95
IDENTITY = ("variant", "robot", "method", "protocol", "config_sha256")

# Positive action evidence. A correctly oriented part, a quiet solver or open
# gripper at reset cannot earn progress by themselves. Each line is an OR.
_START = {
    "rj45": "feed_lift",
    "usb-c usb-a icsp": "carry",
    "m3-insert m3-drive m3-cycle": "transport.airlift transport.engaged",
    "m3-loosen": "undo.tool_engaged undo.driven",
    "m3-return": "store.carry store.transfer",
    "ffc": "open carry",
    "m2": "carry",
    "din-rail": "from_rack",
    "terminal terminal-release": "take seat",
    "bearing-lock bearing-seat circlip": "take bore",
    "seal seal-transfer seal-offset": "feed transport transfer",
    "lens-preload lens-seat": "lift carry",
    "wire-pull wire-clips wire-ordered": "grip lift",
    "slide-cycle slide-extract slide-seat slide-guide": "label_at_pick extracted lifted",
    "gauge-inspect gauge-lift gauge-first gauge-seat": "took lifted",
    "lens lint-filter keycap remote": "lifted",
    "earbuds": "bud_fit",
    "binder": "threaded",
    "stapler laptop-usbc laptop-power": "loaded",
    "zipper": "seated_before_pull",
    "mac-mag mac-usb p52 x230 jotter cabinet cabinet-stocked chest chest-stocked pods": "mated",
    "jotter-change": "old_pulled",
    "ear-tip": "entered",
    "refill": "fed",
    "change-refill": "withdrawn",
    "door-key": "seated",
    "lockbox": "inserted",
    "shirt-button": "through",
    "zip-bag": "closed",
    "bottle": "engaged",
    "yellow-leaf": "detached grasped_at_rupture",
}
MILESTONES = {task: keys.split() for tasks, keys in _START.items() for task in tasks.split()}


def _credit(task, check, adapter, key):
    status = check["status"]
    if check["group"] == "validity" or key == "motion_safe":
        return None, "gate", None
    if status == PASS:
        return 100., "pass", None
    if status == BLOCKED:
        return 0., "not_reached", None
    if status != FAIL:
        return None, "unavailable", None
    partial = adapter.partial(task, key, check["actual"] or {})
    if partial is None:
        return 0., "failed", None
    fraction, formula = partial
    require(isfinite(fraction) and 0 <= fraction <= 1 and formula, "invalid partial credit "+key)
    return 100 * min(MAX_PARTIAL, fraction), "measured", formula


def _mix(skill, operations):
    return skill if operations is None else SKILL_WEIGHT * skill + (1 - SKILL_WEIGHT) * operations


def assess(e):
    """Add credit breakdowns without changing any rule status or observation."""
    from . import credit_assembly, credit_everyday, credit_precision, protocol_v2
    task = e["task"]
    native = protocol_v2.catalog()[task]["native_id"]
    adapter = credit_everyday if isinstance(native, str) else credit_precision if native < 10 else credit_assembly
    buckets = defaultdict(list)
    for key, check in e["checks"].items():
        if e["score_status"] != "scored" or e["strict"] == INVALID:
            value, basis, formula = None, "unavailable", None
        else:
            value, basis, formula = _credit(task, check, adapter, key)
        check.update(points=value, credit_basis=basis, formula=formula)
        if value is not None:
            group = check["group"]
            buckets[group if group in AXES else "operations"].append(value)

    milestone = max(e["checks"][k]["points"] or 0. for k in MILESTONES[task])
    reason = None
    if e["score_status"] != "scored" or e["strict"] in (UNKNOWN, INVALID, NA) or e["unknown"]:
        reason = "insufficient_evidence"
    elif e["checks"]["motion_safe"]["status"] == FAIL:
        reason = "motion_stop"
    elif milestone == 0:
        reason = "no_milestone"
    elif milestone < 100:
        reason = "partial_milestone"

    def component(k):
        if reason == "insufficient_evidence" or not buckets[k]:
            return None
        return 0. if reason == "motion_stop" else min(milestone, mean(buckets[k]))

    axes = {a: component(a) for a in AXES}
    applicable = [v for v in axes.values() if v is not None]
    skill = mean(applicable) if applicable else None
    operations = component("operations")
    score = _mix(skill, operations) if skill is not None else None
    if score is not None:
        require(0 <= score <= 100 and (score == 100) == (e["strict"] == PASS),
                "inconsistent episode score for " + task)
    e.update(episode_score=score, dimension_scores=axes, skill_score=skill,
             operation_score=operations, score_reason=reason, milestones=MILESTONES[task],
             milestone_cap=None if reason == "insufficient_evidence" else milestone)


def _average(values):
    data = list(values)
    return mean(data) if data and None not in data else None


def _task(items):
    n = len(items)
    passed = sum(e["strict"] == PASS for e in items)
    known = sum(e["strict"] in (PASS, FAIL, BLOCKED) for e in items)
    graded = sum(e["episode_score"] is not None for e in items)
    axes = {a: _average(e["dimension_scores"][a] for e in items if e["dimensions"][a] != NA)
            for a in AXES}
    return dict(planned=n, graded=graded, passed=passed, strict_rate=passed/n if known == n else None,
                task_score=_average(e["episode_score"] for e in items), dimension_scores=axes,
                operation_score=_average(e["operation_score"] for e in items))


def _aggregate(items, *, mixed=False, unresolved=False):
    tasks = defaultdict(list)
    for e in items:
        tasks[e["task"]].append(e)
    by_task = {t: _task(batch) for t, batch in tasks.items()}
    if unresolved:
        for t in by_task.values():
            t.update(strict_rate=None, task_score=None, operation_score=None, dimension_scores=dict.fromkeys(AXES))
    # Each applicable task has one vote per dimension, even with unequal seeds.
    axes = {a: _average(by_task[t]["dimension_scores"][a] for t, batch in tasks.items()
                        if batch[0]["dimensions"][a] != NA) for a in AXES}
    graded = sum(t["graded"] for t in by_task.values())
    complete = bool(items) and graded == len(items) and not unresolved
    full = all(e["budget"] == "full-budget" for e in items)
    active = [v for v in axes.values() if v is not None]
    # Use the same 80/20 mix within each applicable dimension. A task with no
    # operation checks assigns its entire weight to capabilities.
    composite = []
    for a in AXES:
        parts = [_mix(t["dimension_scores"][a], t["operation_score"])
                 for t in by_task.values() if t["dimension_scores"][a] is not None]
        if parts:
            composite.append(mean(parts))
    score = mean(composite) if complete and active else None
    return dict(planned=len(items), graded=graded, passed=sum(t["passed"] for t in by_task.values()),
                strict_rate=_average(t["strict_rate"] for t in by_task.values()) if not unresolved else None,
                dimension_scores=axes, milli_score=score, by_task=by_task, tasks=len(tasks),
                coverage=len(active), mixed=mixed, full_budget=full, complete=complete, unresolved_protocol=unresolved,
                comparable=complete and full and not mixed, full_five=complete and full and not mixed and len(active)==5)


def build(rows, episodes, report):
    """Match the v2 denominator, exposing mixed runs only as a labelled preview."""
    groups = report["groups"]
    batches = [[] for g in groups]
    lookup = {tuple(g[k] for k in IDENTITY): i for i, g in enumerate(groups)}
    by_scope = defaultdict(list)
    for i, g in enumerate(groups):
        by_scope[g["variant"], g["robot"]].append(i)
    included, same = [], set()
    for row in rows:
        e = episodes[row["episode_id"]]
        assess(e)
        decl = row["declared"]
        e.update(stride=decl.get("stride", row.get("input_protocol", {}).get("stride")),
                 group_index=None)
        if row.get("split") == "fault" or decl.get("split") == "fault" or row.get("budget") == "example":
            e.update(episode_score=None, score_reason="excluded", skill_score=None, operation_score=None,
                     dimension_scores=dict.fromkeys(AXES), milestone_cap=None)
            for check in e["checks"].values():
                check.update(points=None, credit_basis="excluded", formula=None)
            continue
        same.add((e["variant"], e["robot"], e["method"], e["budget"],
                  _protocol(dict(row, declared=dict(decl, stride=1)))))
        i = lookup.get(tuple(e[k] for k in IDENTITY))
        if i is None and e["method"] is None:
            options = by_scope[e["variant"], e["robot"]]
            i = options[0] if len(options) == 1 else lookup.get((e["variant"], e["robot"], None, "unknown", ""))
        require(i is not None, "unmatched score group for "+row["episode_id"])
        e.update(group_index=i)
        batches[i].append(e)
        included.append(e)
    out = []
    for g, batch in zip(groups, batches):
        require(len(batch) == g["planned"], "inconsistent score group size")
        strides = {e["stride"] for e in batch}
        result = _aggregate(batch, unresolved=g.get("unresolved_protocol", False))
        require(result["strict_rate"] == g["overall"]["rate"], "strict rate drift")
        out.append(dict(**{k: g[k] for k in IDENTITY}, stride=next(iter(strides)) if len(strides)==1 else None,
                        **result))
    # A pooled diagnostic is useful for multiple sampling settings on one
    # policy. Never combine distinct policies, robots, checkpoints or budgets.
    preview = _aggregate(included, mixed=True) if len(out)>1 and len(same)==1 and all(
        not g["unresolved_protocol"] for g in out) else None
    return dict(version=VERSION, weights=dict(capabilities=SKILL_WEIGHT, operations=.2),
                failed_check_cap=MAX_PARTIAL*100, groups=out, mixed_preview=preview)
