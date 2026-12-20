"""MILLI Evaluation Protocol v4. A single task contract drives both outcomes and attribution."""
from collections import Counter
from functools import lru_cache
from pathlib import Path
from statistics import mean
from math import isfinite

from . import dimensions as v1
from .common import fingerprint, require
from .dimensions import AXES
from .outcomes import EVIDENCE, score_axis
from .v2_rules import (Rule, FUNCTION, GATES, PUBLIC, PASS, FAIL, BLOCKED, INVALID, NA, UNKNOWN,
                       evaluate, flag, validate)

VERSION = "milli-63-v4"


def _solver_fault(fault):
    return fault.startswith("prefix_") or any(s in fault for s in ("solver", "numerical", "integrat", "nonfinite"))


def _runtime_ok(metrics):
    fault = metrics.get("fault", "")
    return not _solver_fault(fault) if isinstance(fault, str) else None


def motion_ok(metrics):
    fault = metrics.get("fault", "")
    return (not fault or _solver_fault(fault)) if isinstance(fault, str) else None


def _mesh_ok(mesh, ticks):
    """Reject incomplete evidence, even when a producer supplied valid=True."""
    if not isinstance(mesh, dict):
        return None
    if mesh.get("valid") is False or mesh.get("violation") is not None:
        return False
    depth, hz = mesh.get("max_depth_mm"), mesh.get("hz")
    if type(depth) not in (int, float) or not isfinite(depth) or depth < 0:
        return None
    if depth > 1.0:
        return False
    if (mesh.get("valid") is not True or "violation" not in mesh or
            type(mesh.get("limit_mm")) not in (int, float) or mesh["limit_mm"] != 1.0 or
            type(hz) not in (int, float) or not isfinite(hz) or not 50 <= hz <= 2000 or
            type(mesh.get("frames")) is not int or (mesh["frames"] - 1) * 2000 != ticks * hz or
            not isinstance(mesh.get("hits"), list)):
        return None
    for key in ("robot_parts", "scene_parts"):
        if type(mesh.get(key)) is not int or mesh[key] <= 0:
            return None
    crossings = mesh.get("open_crossings")
    if type(crossings) is not int or crossings < 0:
        return None
    if crossings:
        return False
    for hit in mesh["hits"]:
        if not isinstance(hit, dict):
            return None
        if (hit.get("violation") is True or hit.get("kind") in ("self", "excluded") or
                hit.get("crossing") is True):
            return False
        value = hit.get("depth_mm")
        if (hit.get("kind") not in ("scene", "jaw") or hit.get("violation") is not False or
                type(value) not in (int, float) or not isfinite(value) or value < 0):
            return None
        if value > 1.0:
            return False
        if value > depth:
            return None
    return True


def _everyday_motion_ok(metrics):
    ok = motion_ok(metrics)
    if ok is not True:
        return ok
    g = metrics.get("geometry")
    if not isinstance(g, dict):
        return None
    if g.get("valid") is False or g.get("first_violation") is not None:
        return False
    if type(g.get("self_contact_steps")) is int and g["self_contact_steps"] > 0:
        return False
    for key in ("max_depth_mm", "max_visual_mm"):
        value = g.get(key)
        if type(value) not in (int, float) or not isfinite(value) or value < 0:
            return None
        if value > 1.0:
            return False
    # Legacy records without complete substep evidence cannot certify safe motion.
    if (g.get("valid") is not True or "first_violation" not in g or
            type(g.get("limit_mm")) not in (int, float) or g["limit_mm"] != 1.0 or
            type(g.get("self_contact_steps")) is not int or g["self_contact_steps"] != 0 or
            type(g.get("steps")) is not int or type(metrics.get("ticks")) is not int or
            g["steps"] <= 0 or g["steps"] != metrics["ticks"]):
        return None
    return _mesh_ok(g.get("mesh"), g["steps"])


def _self_contact(metrics):
    motion = motion_ok(metrics)
    if motion is not True:
        return motion
    geometry = metrics.get("geometry")
    steps = geometry.get("self_contact_steps") if isinstance(geometry, dict) else None
    return steps == 0 if type(steps) is int and steps >= 0 else None


@lru_cache(maxsize=None)
def rules(task):
    from . import v2_assembly, v2_everyday, v2_precision
    key = v1.catalog()[task]["native_id"]
    source = v2_everyday if isinstance(key, str) else v2_precision if key < 10 else v2_assembly
    base = [Rule("runtime_valid", "validity", "fault", "无求解器异常或无效的预置交接",
                 "bool", "全程", _runtime_ok)]
    if isinstance(key, str):
        base.extend([
            Rule("motion_safe", "safety", "fault,geometry.self_contact_steps",
                 "无不可达指令或受力自碰撞", "bool", "全程", _self_contact),
            Rule("motion_geometry", "simulation", "fault,geometry,ticks",
                 "无网格自交及开放面横穿，机器人、夹指和场景穿入均 ≤ 1 mm",
                 "bool", "逐物理步监测接触，至少 50 Hz 核查网格", _everyday_motion_ok),
        ])
    else:
        base.append(Rule("motion_safe", "safety", "fault", "无不可达指令、碰撞或超限停机",
                         "bool", "全程", motion_ok))
    return validate([*base, *source.rules(key)])


@lru_cache(maxsize=None)
def public_rules(task):
    return {k: r for k, r in rules(task).items() if r.group in PUBLIC}


def public_result(task, result):
    """The public ledger contains task evidence and a separate safety readout."""
    contract = public_rules(task)
    checks = {k: result["checks"][k] for k in contract}

    def keys(state):
        return [k for k, v in checks.items() if v == state and contract[k].group in FUNCTION]

    return dict(functional=result["functional"], groups={k: result["groups"][k] for k in PUBLIC},
                checks=checks, failed=keys(FAIL), invalid=keys(INVALID), unknown=keys(UNKNOWN),
                not_reached=keys(BLOCKED))


@lru_cache(maxsize=1)
def catalog():
    result = {}
    for task, prior in v1.catalog().items():
        checks = list(public_rules(task).values())
        criteria = {g: "、".join(r.key for r in checks if r.group == g)
                    for g in AXES if any(r.group == g for r in checks)}
        result[task] = dict(prior, criteria=criteria, rules=[
            dict(r.spec(), score_axis=score_axis(task, r.key, r.group),
                 credit_evidence=list(EVIDENCE.get((task, r.key), ()))) for r in checks])
    return result


@lru_cache(maxsize=1)
def digest():
    # Bind executable predicates as well as their descriptions, independent of CRLF.
    files = ("protocol_v2", "v2_rules", "v2_assembly", "v2_everyday", "v2_precision",
             "life_dimensions", "dimensions", "capture", "evidence", "outcomes", "points",
             "credit_assembly", "credit_everyday", "credit_precision",
             "measure_assembly", "measure_everyday", "measure_precision")
    sources = {k: Path(__file__).with_name(k+".py").read_text(encoding="utf-8-sig") for k in files}
    return fingerprint([VERSION, catalog(), sources])


def listing():
    tasks = list(catalog().values())
    return dict(version=VERSION, rules_sha256=digest(), tasks=len(tasks),
                robot_tasks=sum(len(t["robots"]) for t in tasks),
                by_domain=dict(Counter(t["domain"] for t in tasks)),
                by_dimension={a: sum(a in t["criteria"] for t in tasks) for a in AXES},
                entries=tasks)


def assess(task, metrics, *, missing=None):
    """Retain the private replay audit alongside independently scored outcomes."""
    if not isinstance(metrics, dict) or not metrics:
        missing = missing or UNKNOWN
        metrics = {}
    contract = rules(task)
    # A policy stop may prevent the native grader from running at all. If a
    # report exists, preserve its actual measurements and any missing fields.
    skipped = ()
    if metrics.get("fault") == "unreachable_pose" and metrics.get("ticks") == 0:
        # The first command failed before any physics or task measurements.
        skipped = set(contract) - {"runtime_valid", "motion_safe"}
    elif v1.catalog()[task]["domain"] == "industrial":
        if "fault" not in metrics:
            metrics = dict(metrics, fault=None)
        if (motion_ok(metrics) is False and "detail" not in metrics and
                (task in ("rj45", "usb-a", "usb-c", "icsp", "ffc") or metrics.get("ticks") == 0)):
            skipped = set(contract) - {"runtime_valid", "motion_safe"}
    return evaluate(contract, metrics, missing=missing, skipped=skipped)


def project(row, metrics=None, *, missing=None):
    result = assess(row["task"], metrics, missing=missing)
    row["v2"] = result
    row["strict"] = flag(result["strict"])
    row["dimensions"] = {g: flag(result["groups"][g]) for g in AXES if result["groups"][g] != NA}
    row["functional"] = flag(result["functional"])
    visible = public_result(row["task"], result)
    row["checks"] = visible["checks"]
    row["failed_checks"] = visible["failed"]


def _metric(items):
    pairs = [(name, state) for name, state in items if state != NA]
    out = v1._metric((name, flag(state)) for name, state in pairs)
    reached = [(name, state == PASS) for name, state in pairs if state in (PASS, FAIL)]
    observed = v1._metric(reached)
    frequencies = Counter(s for _, s in pairs)
    out.update(not_reached=frequencies[BLOCKED], unknown=frequencies[UNKNOWN], invalid=frequencies[INVALID],
               reached=len(reached), reached_tasks=observed["eligible"], reached_rate=observed["rate"])
    return out


def complete(row):
    return (row["score_status"] == "scored" and flag(row["v2"]["functional"]) is not None
            and not any(r.group in FUNCTION and row["v2"]["checks"][k] in (UNKNOWN, INVALID)
                        for k, r in public_rules(row["task"]).items()))


def _scores(rows):
    def group(g):
        return _metric((r["task"], r["v2"]["groups"][g]) for r in rows)

    dims = {g: group(g) for g in AXES}
    functional = _metric((r["task"], r["v2"]["functional"]) for r in rows)
    full = all(r.get("budget") == "full-budget" for r in rows)
    ready = all(complete(r) for r in rows)
    rates = [d["rate"] for d in dims.values()]
    score = 100 * mean(rates) if full and ready and None not in rates else None
    return dict(task_count=len({r["task"] for r in rows}), planned=len(rows),
                scored=functional["planned"] - functional["missing"],
                overall=functional, functional=functional,
                dimensions=dims, gates={g: group(g) for g in GATES},
                dimension_pass_score=score, evidence_complete=ready)


def summarize(rows):
    require(all(r["dimensions_version"] == VERSION for r in rows), "mixed evaluation protocols")
    return v1.summarize(rows, scoring=_scores, version=VERSION)
