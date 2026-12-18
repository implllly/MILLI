"""Seeded cross-domain plans. Keep the v1.3 industrial registry byte-for-byte intact."""
from collections import Counter
from hashlib import sha256

from milli_eval.common import TASKS, fingerprint, require, sha
from milli_eval import dimensions as legacy, protocol_v2
from milli_eval.dimensions import AXES, ROBOTS, catalog
from scorecard.schedule import ACTIONS, DEFAULTS, MODES, canonical, csv_bytes, load, table, write

FORMAT = "milli.unified/2"
FORMATS = {legacy.VERSION: "milli.unified/1", protocol_v2.VERSION: FORMAT}


def matches(path):
    return load(path/"plan.json" if path.is_dir() else path).get("format") in FORMATS.values()


def _task(key):
    if key.isdecimal():
        require(1 <= int(key) < len(TASKS), "expected industrial number 1..33")
        return TASKS[int(key)]
    name = key.removeprefix("life/")
    require(name in catalog() and (key == name or catalog()[name]["domain"] == "everyday"),
            "unknown task "+key)
    return name


def _rule_rows(rows):
    for name in dict.fromkeys(row["task"] for row in rows):
        task = protocol_v2.catalog()[name]
        for spec in task["rules"]:
            yield dict(task=name, task_zh=task["zh"], domain=task["domain"],
                       **{**spec, "requires": ",".join(spec["requires"])})


def build(selection, protocol, visual_profile=None, *, version=protocol_v2.VERSION):
    require(version in FORMATS, "unsupported scoring version")
    index = protocol_v2.catalog() if version == protocol_v2.VERSION else catalog()
    robot, start, count = (selection[k] for k in ("arm", "seed", "episodes"))
    domain, capability = selection["domain"], selection["capability"]
    require(robot in ROBOTS and domain in (None, "industrial", "everyday") and
            capability in (*AXES, None), "bad task filter")
    require(type(start) is int and type(count) is int and 0 <= start < start+count <= 2**32,
            "expected positive episode count and uint32 seeds")
    require(isinstance(selection["tasks"], list) and all(isinstance(k, str) for k in selection["tasks"]),
            "expected a list of task IDs")
    requested = {_task(k) for k in selection["tasks"]}
    tasks = [t for name, t in index.items() if (not requested or name in requested)
             and (not domain or domain == t["domain"]) and robot in t["robots"]
             and (not capability or capability in t["criteria"])]
    require(tasks and (not requested or len(tasks) == len(requested)),
            "no matching tasks or incompatible task, domain, capability or robot")
    require(protocol.keys() == DEFAULTS.keys() and
            all(type(protocol[k]) is type(v) for k, v in DEFAULTS.items()), "bad protocol")
    p = protocol
    require(p["command"] in ACTIONS and p["observation"] in MODES and p["language"] in ("en","zh")
            and p["hand"] == "auto" and p["revision"] == DEFAULTS["revision"]
            and p["render_threads"] == 1, "use the default hand, current instructions and standard sensors")
    require(p["hz"] in (5, 10, 20, 25, 40, 50, 100, 200, 500)
            and (p["hz"] <= 50 or all(t["task"] != "rj45" for t in tasks))
            and (p["hz"] <= 200 or all(t["domain"] == "everyday" for t in tasks)),
            "unsupported frequency for selected tasks")
    require(1 <= p["maximum_chunk"] <= 64 and 1 <= p["stride"] <= 15*p["hz"]
            and 96 <= p["width"] <= 2048 and p["width"] % 16 == 0
            and 1 <= p["samples"] <= 512, "invalid action or camera settings")
    cases, rows = [], []
    for t in tasks:
        key = t["native_id"]
        if t["domain"] == "industrial":
            case = dict(track="random", number=key, render_threads=1,
                        posture="handoff" if key in (6, 7) else "home")
        else:
            case = dict(track="life", task=key, threads=1)
        for seed in range(start, start+count):
            cases.append(dict(**case, seed=seed, arm=robot))
            rows.append(dict(task=t["task"], domain=t["domain"], arm=robot, seed=seed,
                             start=case.get("posture", "home"), task_zh=t["zh"], task_en=t["en"],
                             **{axis: t["criteria"].get(axis, "") for axis in AXES}))
    defaults = {k:p[k] for k in ("hz", "language", "observation", "width", "stride", "samples")}
    defaults.update(action=p["command"], chunk=p["maximum_chunk"])
    coverage = dict(tasks=len(tasks), episodes=len(rows), by_domain=dict(Counter(t["domain"] for t in tasks)),
                    by_dimension={a: sum(a in t["criteria"] for t in tasks) for a in AXES})
    plan = dict(format=FORMATS[version], version=version, selection=selection, protocol=protocol,
                coverage=coverage, defaults=defaults, cases=cases, budget="full-budget",
                catalog_sha256=fingerprint(index), cases_sha256=sha256(csv_bytes(rows)).hexdigest())
    if version == protocol_v2.VERSION:
        plan["rules_sha256"] = protocol_v2.digest()
        plan["rules_csv_sha256"] = sha256(csv_bytes(list(_rule_rows(rows)))).hexdigest()
    if p["observation"].startswith("rgb"):
        if visual_profile is None:
            from engine.visual_profile import stamp
            visual_profile = stamp() or "legacy"
        require(isinstance(visual_profile, str) and visual_profile, "invalid visual profile")
        plan["visual_profile"] = visual_profile
    plan["plan_sha256"] = fingerprint(plan)
    return plan, rows


def describe(plan):
    return {k: plan[k] for k in ("version", "coverage", "selection", "protocol", "plan_sha256")}


def save_plan(args, protocol):
    require(not args.profile, "--profile is a registered industrial filter")
    selection = dict(arm=args.arm or "ac", tasks=args.task or [], domain=args.domain,
                     capability=args.capability, seed=0 if args.seed is None else args.seed,
                     episodes=1 if args.episodes is None else args.episodes)
    plan, rows = build(selection, protocol)
    args.output.mkdir(parents=True, exist_ok=False)
    write(args.output/"plan.json", plan)
    table(args.output/"cases.csv", rows)
    table(args.output/"rules.csv", list(_rule_rows(rows)))
    return describe(plan)


def open_plan(path):
    root = path if path.is_dir() else path.parent
    plan = load(root/"plan.json" if path.is_dir() else path)
    require(0 < plan["selection"]["episodes"] <= len(plan["cases"]), "invalid episode count")
    rebuilt, _ = build(plan["selection"], plan["protocol"], plan.get("visual_profile"), version=plan["version"])
    if plan["version"] == protocol_v2.VERSION and plan.get("rules_sha256") != rebuilt["rules_sha256"]:
        from milli_eval.registry_compat import accepts_rules
        require(accepts_rules(plan.get("rules_sha256")), "changed evaluation rules")
        rebuilt["rules_sha256"] = plan["rules_sha256"]
        del rebuilt["plan_sha256"]
        rebuilt["plan_sha256"] = fingerprint(rebuilt)
    require(canonical(plan) == canonical(rebuilt) and sha(root/"cases.csv") == plan["cases_sha256"],
            "unified plan, rules or case table changed")
    if "rules_csv_sha256" in plan:
        require(sha(root/"rules.csv") == plan["rules_csv_sha256"], "changed physical rule table")
    return rebuilt


def _read_bundle(root, plan, complete):
    """Rebuild evidence and bind every declared entry to the exact plan in order."""
    from milli_eval.bundle import plan_at
    from milli_eval.cli import entry
    from milli_eval.verify import verify

    jobs = plan_at(root)["cases"]
    require(len(jobs) == len(plan["cases"]), "wrong episode count")
    agent = jobs[0]["declared"].get("agent")
    require(isinstance(agent, str) and agent, "missing method")
    cameras = jobs[0]["declared"].get("input_cameras")
    for job, case in zip(jobs, plan["cases"]):
        opts = dict(plan["defaults"], **case, agent=agent)
        if cameras is not None:
            opts["input_cameras"] = cameras
        expected = entry(opts.pop("track"), opts)
        expected.update(dimensions_version=plan["version"], unified_plan_sha256=plan["plan_sha256"])
        if "rules_sha256" in plan:
            expected["rules_sha256"] = plan["rules_sha256"]
        if "visual_profile" in plan:
            expected["declared"]["visual_profile"] = plan["visual_profile"]
        require(canonical(job) == canonical(expected), "episode differs from unified plan: "+job["episode_id"])
    verify(root, allow_incomplete=True)
    summary = load(root/"summary.json")
    episodes = load(root/"records/manifest.json")["episodes"]
    scored = {key: row for key, row in episodes.items() if row["score_status"] == "scored"}
    require(all(r["budget"] == "full-budget" for r in scored.values()), "diagnostic in unified scorecard")
    groups = summary["milli"]["groups"]
    require(len(groups) == 1 and groups[0]["planned"] == len(jobs), "mixed or excluded runs")
    group = groups[0]
    if "scorecard" in summary:
        points = summary["scorecard"]
        group = dict(group, scorecard=dict(version=points["version"], **points["groups"][0]))
    require(not complete or (summary["evaluation_complete"] and summary["full_budget"] and
            group.get("evidence_complete", True) and group["overall"]["missing"] == 0 and
            all(d["missing"] == 0 for d in group["dimensions"].values())), "incomplete unified submission")
    return dict(run_id=summary["run_id"], manifest_sha256=summary["manifest_sha256"],
                layouts={k: v["layout_sha256"] for k, v in scored.items()},
                evaluation_complete=summary["evaluation_complete"], video_complete=summary["video_complete"],
                **group)


def report(args):
    require(not args.require_receipts, "audit receipts only apply to the registered industrial protocol")
    plan = open_plan(args.plan)
    methods = {"A": _read_bundle(args.runs, plan, args.require_complete)}
    if args.compare is not None:
        other = _read_bundle(args.compare, plan, args.require_complete)
        first = methods["A"]
        require(first["config_sha256"] == other["config_sha256"] and
                first["protocol"] == other["protocol"], "different evaluation settings")
        require(first["manifest_sha256"] != other["manifest_sha256"], "duplicate submission")
        common = first["layouts"].keys() & other["layouts"].keys()
        require(all(first["layouts"][k] == other["layouts"][k] for k in common),
                "paired layouts differ")
        methods["B"] = other
    card = dict(**describe(plan), evidence="verified local evaluation bundle", physics_replayed=False,
                aggregation="task_macro", methods=methods)
    args.output.mkdir(parents=True, exist_ok=False)
    write(args.output/"report.json", card)
    scores = []
    for name, group in methods.items():
        for scope, target in [("overall", group), *group["by_domain"].items(), *group["by_task"].items()]:
            metrics = {"strict": target["overall"], **target["dimensions"], **target.get("gates", {})}
            for dimension, result in metrics.items():
                extra = {"milli_score": target["milli_score"],
                         "native_strict_rate": target["native_overall"]["rate"],
                         "changed_strict": target["changed_strict"]} if "milli_score" in target else {}
                if "scorecard" in group:
                    card = group["scorecard"]
                    progress = card if scope == "overall" else card["by_task"].get(scope, {})
                    extra.update(process_score=progress.get("milli_score", progress.get("task_score")),
                                 dimension_score=progress.get("dimension_scores", {}).get(dimension))
                scores.append(dict(method=name, scope=scope, dimension=dimension, **result, **extra))
    table(args.output/"scores.csv", scores)
    return dict(plan_sha256=plan["plan_sha256"], methods={
        k: {field: m[field] for field in ("method", "planned", "scored", "overall", "dimensions",
                                         "milli_score", "scorecard", "changed_strict", "evidence_complete") if field in m}
        for k, m in methods.items()})
