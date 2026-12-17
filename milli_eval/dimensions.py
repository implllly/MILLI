"""One five-capability registry and task-balanced scoring for both environment families."""
from collections import Counter, defaultdict
from functools import lru_cache
from statistics import mean

from . import industrial_dimensions as industrial, life_dimensions as life
from .common import TASKS, fingerprint, require

VERSION = "milli-63-v1"
AXES = ("mounting", "insertion", "locking", "loosening", "inspection")
ROBOTS = ("ac", "piper", "l5", "panda", "dual_piper", "tianji")


@lru_cache(maxsize=1)
def catalog():
    """Keys are portable episode slugs. Preserve the native IDs for execution."""
    result = {}
    for domain, tasks in (("industrial", industrial.TASKS), ("everyday", life.TASKS)):
        for key, (zh, en, checks) in tasks.items():
            if domain == "industrial":
                name = TASKS[key]
                robots = ROBOTS[:4] if key in (1, 2, 3, 9) else ("ac",)
            else:
                name = key.removeprefix("life/")
                robots = ROBOTS
            require(name not in result and checks and set(checks) <= set(AXES), "invalid task "+name)
            result[name] = dict(task=name, domain=domain, native_id=key, zh=zh, en=en,
                                robots=list(robots), criteria={a: checks[a] for a in AXES if a in checks})
    require(len(result) == 63 and len(industrial.TASKS) == 33, "unexpected MILLI catalog")
    return result


def listing():
    tasks = list(catalog().values())
    return dict(version=VERSION, tasks=len(tasks), robot_tasks=sum(len(t["robots"]) for t in tasks),
                by_domain=dict(Counter(t["domain"] for t in tasks)),
                by_dimension={a: sum(a in t["criteria"] for t in tasks) for a in AXES},
                entries=tasks)


def assess(task, metrics):
    spec = catalog()[task]
    module = industrial if spec["domain"] == "industrial" else life
    flags = module.evaluate(spec["native_id"], metrics)
    require(flags.keys() == spec["criteria"].keys() and
            all(v is None or type(v) is bool for v in flags.values()), "invalid checks for "+task)
    return flags


def _metric(items):
    """Each tuple holds one task and an observed boolean (or missing evidence)."""
    tasks = defaultdict(list)
    for task, flag in items:
        tasks[task].append(flag)
    n = sum(map(len, tasks.values()))
    passed = sum(v is True for values in tasks.values() for v in values)
    missing = sum(v is None for values in tasks.values() for v in values)
    # Avoid implicitly reweighting the tasks when a seed or a measurement is missing.
    lower = mean(sum(v is True for v in values)/len(values) for values in tasks.values()) if n else None
    upper = mean(sum(v is not False for v in values)/len(values) for values in tasks.values()) if n else None
    return dict(rate=None if missing else lower, eligible=len(tasks), planned=n,
                passed=passed, failed=n-missing-passed, missing=missing, lower=lower, upper=upper)


def _scores(rows):
    def present(r):
        return r["score_status"] == "scored"

    return dict(
        task_count=len({r["task"] for r in rows}), planned=len(rows), scored=sum(map(present, rows)),
        overall=_metric((r["task"], r["strict"] if present(r) else None) for r in rows),
        dimensions={axis: _metric((r["task"], r["dimensions"][axis] if present(r) else None)
                                  for r in rows if axis in r["dimensions"]) for axis in AXES},
    )


def _protocol(row):
    # Prefer the frozen declaration, so missing episodes remain in their denominator.
    d = row["declared"]
    mode = ("fixed/"+str(d.get("split", row.get("split"))) if row["track"] == "fixed"
            else "ready" if d.get("posture", row.get("posture")) == "ready" else "seeded")
    observation = d.get("observation", row.get("observation", "rgb_proprio"))
    hz = d.get("hz", row.get("control_hz", 20))
    action = d.get("action", row.get("action", "joint"))
    budget = "diagnostic" if d.get("frames") else row.get("budget", "full-budget")
    label = f"{mode} · {budget} · {observation} · {action} · {hz} Hz"
    visual = d.get("visual_profile", row.get("visual_profile") or "legacy")
    if observation.startswith("rgb"):
        label += " · "+visual
    settings = {**row.get("input_protocol", {}), **d}
    options = {k: settings.get(k, default) for k, default in (
        ("width", 320), ("stride", 1), ("samples", 4), ("language", "zh"), ("chunk", 12),
        ("hand", "auto"), ("views", "mounted"), ("on_demand", False), ("frames", 0),
        ("input_cameras", None), ("original", False))}
    return label, fingerprint([options, row.get("checkpoint_sha256"), row.get("checkpoint")])


def summarize(rows, *, scoring=_scores, version=VERSION):
    groups = defaultdict(list)
    ignored = Counter()
    undeclared = []
    for row in rows:
        if row.get("split") == "fault" or row.get("declared", {}).get("split") == "fault":
            ignored["fault"] += 1
            continue
        if row.get("budget") == "example":
            ignored["example"] += 1
            continue
        if row["score_status"] != "scored" and not row["declared"].get("agent"):
            undeclared.append(row)
            continue
        protocol, config = _protocol(row)
        key = (row["variant"], row["robot"], row["declared"].get("agent", row.get("method")),
               protocol, config)
        groups[key].append(row)
    # Imported partial archives may have no protocol for missing episodes.
    # A unique source can be identified, otherwise suppress misleading rates.
    uncertain = set()
    for row in undeclared:
        scope = row["variant"], row["robot"]
        matches = [key for key in groups if key[:2] == scope]
        if len(matches) == 1:
            groups[matches[0]].append(row)
        else:
            if matches:
                uncertain.add(scope)
            groups[(*scope, None, "unknown", "")].append(row)
    out = []
    for (variant, robot, method, protocol, config), batch in groups.items():
        tasks, domains = defaultdict(list), defaultdict(list)
        for r in batch:
            tasks[r["task"]].append(r)
            domains[r["domain"]].append(r)
        out.append(dict(variant=variant, robot=robot, method=method, protocol=protocol,
                        config_sha256=config, **scoring(batch),
                        by_task={t: scoring(v) for t, v in tasks.items()},
                        by_domain={d: scoring(v) for d, v in domains.items()}))
        if (variant, robot) in uncertain:
            group = out[-1]
            group["unresolved_protocol"] = True
            for subset in [group, *group["by_task"].values(), *group["by_domain"].values()]:
                metrics = [subset["overall"], *subset["dimensions"].values()]
                if "milli_score" in subset:
                    subset.update(milli_score=None, evidence_complete=False)
                    metrics.extend([subset["native_overall"], *subset["gates"].values()])
                for metric in metrics:
                    metric.update(rate=None, lower=None, upper=None)
                    if "reached_rate" in metric:
                        metric["reached_rate"] = None
    return dict(version=version, aggregation="task_macro", excluded=dict(ignored), groups=out)
