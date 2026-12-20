"""Protocol v4 scores use only observed task outcomes."""
from collections import defaultdict
from math import isfinite
from statistics import mean

from .common import require
from .dimensions import AXES, _protocol
from .outcomes import EVIDENCE, score_axis
from .v2_rules import BLOCKED, FAIL, INVALID, NA, PASS

VERSION = "milli.points/3"
MAX_PARTIAL = .95
IDENTITY = ("variant", "robot", "method", "protocol", "config_sha256")


def _credit(task, check, adapter, key):
    status = check["status"]
    if check["score_axis"] is None:
        basis = "diagnostic" if check["group"] == "diagnostic" else "gate"
        return None, basis, None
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


def assess(e):
    """Each directly observed result stands on its own, even on unsafe runs."""
    from . import credit_assembly, credit_everyday, credit_precision, protocol_v2
    task = e["task"]
    native = protocol_v2.catalog()[task]["native_id"]
    adapter = credit_everyday if isinstance(native, str) else credit_precision if native < 10 else credit_assembly
    available = e["score_status"] == "scored" and e["functional"] not in (INVALID, NA)
    checks = e["checks"]
    for key, check in checks.items():
        check["score_axis"] = score_axis(task, key, check["group"])
        value, basis, formula = (_credit(task, check, adapter, key) if available
                                 else (None, "unavailable", None))
        check.update(points=value, credit_basis=basis, formula=formula)

    # No passive credit for remaining stationary at reset. Never cap real
    # insertion, retention, removal or inspection by an earlier attempt.
    def observed(keys):
        return any((checks[k]["points"] or 0.) > 0 for k in keys)

    def condition(check, keys):
        if check["points"] and not observed(keys):
            unknown = any(checks[k]["points"] is None for k in keys)
            check.update(points=None if unknown else 0.,
                         credit_basis="unavailable" if unknown else "no_result", formula=None)

    primary = defaultdict(list)
    for key, check in checks.items():
        if check["group"] in AXES:
            primary[check["group"]].append(key)
            evidence = EVIDENCE.get((task, key))
            if evidence:
                condition(check, evidence)

    buckets = defaultdict(list)
    for key, check in checks.items():
        axis = check["score_axis"]
        if axis:
            if check["group"] != axis:
                condition(check, primary[axis])
            buckets[axis].append(check["points"])
    axes = {axis: _average(buckets[axis]) for axis in AXES}
    score = _average(axes[axis] for axis in primary)
    reason = ("insufficient_evidence" if score is None else
              "motion_stop" if e["functional"] == BLOCKED and not score else None)
    if score is not None:
        require(0 <= score <= 100 and (e["functional"] != PASS or score == 100),
                "inconsistent episode score for " + task)
    e.update(episode_score=score, dimension_scores=axes, skill_score=score, score_reason=reason)


def _average(values):
    data = list(values)
    return mean(data) if data and None not in data else None


def _rate(states):
    return _average(1. if state == PASS else 0. if state in (FAIL, BLOCKED) else None
                    for state in states)


def _task(items):
    axes = {a: _average(e["dimension_scores"][a] for e in items if e["dimensions"][a] != NA)
            for a in AXES}
    return dict(planned=len(items), graded=sum(e["episode_score"] is not None for e in items),
                passed=sum(e["functional"] == PASS for e in items),
                task_score=_average(e["episode_score"] for e in items), dimension_scores=axes,
                functional_rate=_rate(e["functional"] for e in items),
                safety_rate=_rate(e["gates"]["safety"] for e in items))


def _aggregate(items, *, mixed=False, unresolved=False):
    tasks = defaultdict(list)
    for e in items:
        tasks[e["task"]].append(e)
    by_task = {t: _task(batch) for t, batch in tasks.items()}
    if unresolved:
        for t in by_task.values():
            t.update(safety_rate=None, task_score=None, functional_rate=None, dimension_scores=dict.fromkeys(AXES))
    # Each applicable task has one vote per dimension, even with unequal seeds.
    axes = {a: _average(by_task[t]["dimension_scores"][a] for t, batch in tasks.items()
                        if batch[0]["dimensions"][a] != NA) for a in AXES}
    graded = sum(t["graded"] for t in by_task.values())
    complete = (bool(items) and graded == len(items) and not unresolved
                and all(e["functional"] in (PASS, FAIL, BLOCKED) and not e["unknown"] and not e["invalid"]
                        for e in items))
    full = all(e["budget"] == "full-budget" for e in items)
    active = [v for v in axes.values() if v is not None]
    score = mean(active) if complete and active else None
    return dict(planned=len(items), graded=graded, passed=sum(t["passed"] for t in by_task.values()),
                functional_rate=_average(t["functional_rate"] for t in by_task.values()),
                safety_rate=_average(t["safety_rate"] for t in by_task.values()),
                dimension_scores=axes, milli_score=score, by_task=by_task, tasks=len(tasks),
                coverage=len(active), mixed=mixed, full_budget=full, complete=complete, unresolved_protocol=unresolved,
                comparable=complete and full and not mixed, full_five=complete and full and not mixed and len(active)==5)


def build(rows, episodes, report):
    """Match the functional denominator, exposing mixed runs only as a labelled preview."""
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
            e.update(episode_score=None, score_reason="excluded", skill_score=None,
                     dimension_scores=dict.fromkeys(AXES))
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
        require(result["functional_rate"] == g["overall"]["rate"], "functional rate drift")
        require(result["safety_rate"] == g["gates"]["safety"]["rate"], "safety rate drift")
        out.append(dict(**{k: g[k] for k in IDENTITY}, stride=next(iter(strides)) if len(strides)==1 else None,
                        **result))
    # A pooled diagnostic is useful for multiple sampling settings on one
    # policy. Never combine distinct policies, robots, checkpoints or budgets.
    preview = _aggregate(included, mixed=True) if len(out)>1 and len(same)==1 and all(
        not g["unresolved_protocol"] for g in out) else None
    return dict(version=VERSION, weights=dict(capabilities=1., operations=0.),
                failed_check_cap=MAX_PARTIAL*100, groups=out, mixed_preview=preview)
