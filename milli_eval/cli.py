"""Shared options and official evaluation entry points. All paths are resolved before engine entry."""
import argparse
from copy import copy
from functools import lru_cache
import json
import os
from pathlib import Path
import secrets
import subprocess
import sys

from .common import ROOT, TASKS, load, local, require, require_names, save, slug, token


def parse_views(text):
    return require_names(text.split(",") if text != "none" else [])


def render_threads(value):
    """Use one limit for industrial CLI arguments and JSON plans."""
    if isinstance(value, str) and value.isascii() and value.isdecimal():
        value = int(value)
    if type(value) is not int or not 1 <= value <= 64:
        raise argparse.ArgumentTypeError("render_threads must be an integer from 1 to 64")
    return value


def add_render_threads(p):
    p.add_argument("--on-demand", action="store_true",
                   help="render scheduled industrial RGB on first read and record sparse observations")
    p.add_argument("--render-threads", type=render_threads, default=1, metavar="N",
                   help="CPU threads for policy cameras, 1–64 (default 1, required for fixed scorecards)")


def add_media(p, *, single_run=True):
    if single_run:
        g = p.add_mutually_exclusive_group()
        g.add_argument("--videos", action="store_true", help="also make an evaluation bundle for a diagnostic")
        g.add_argument("--raw-only", action="store_true", help="legacy raw directory, no report or MP4")
        g.add_argument("--capture-states", action="store_true", help=argparse.SUPPRESS)
    p.add_argument("--input-cameras", type=parse_views, metavar="HEAD,WRIST",
                   help="deliver only these camera IDs to the policy, comma-separated (default: all available)")
    p.add_argument("--video-width", type=int, default=1280, help="global video width, multiple of 16")
    p.add_argument("--video-fps", type=int, default=25, help="maximum global frame rate, 1–60")
    p.add_argument("--video-renderer", choices=("auto", "mujoco", "cycles"), default="auto",
                   help="review only, never affects the policy's renderer")
    p.add_argument("--video-samples", type=int, default=4, help="review Cycles samples per pixel")
    p.add_argument("--video-threads", type=int, default=2, help="review CPU threads, 1–16")


def settings(args):
    cfg = {k: getattr(args, "video_"+k) for k in ("width", "fps", "renderer", "samples", "threads")}
    require(128 <= cfg["width"] <= 3840 and cfg["width"] % 16 == 0,
            "video width must be a multiple of 16 in [128,3840]")
    require(1 <= cfg["fps"] <= 60 and 1 <= cfg["threads"] <= 16 and 1 <= cfg["samples"] <= 512,
            "invalid frame rate, thread or sample count")
    from .video import preflight
    preflight()
    return cfg


@lru_cache(maxsize=1)
def registry():
    from runner import milli
    return milli.catalog()[1]


def identify(kind, item):
    if kind == "fixed":
        key = item["key"]
        if key not in registry():
            key = "base/"+key
        require(key in registry() and not registry()[key]["exclusion"], "unknown or excluded registered case")
        item["key"] = key
        row = registry()[key]
        return TASKS[int(row["number"])], slug(key), row["arm"]
    if item.get("seed") is None:
        item["seed"] = secrets.randbits(32)
    seed = item["seed"]
    require(type(seed) is int and 0 <= seed < 2**32, "expected uint32 seed")
    if kind == "random":
        n = item["number"]
        require(type(n) is int and 1 <= n < len(TASKS), "unknown task number")
        name = TASKS[n]
    else:
        require(kind == "life", "track must be fixed, random or life")
        name = slug(token(item["task"].removeprefix("life/")))
    return name, f"seed-{seed}", token(item.get("arm", "ac"))


def entry(kind, item, *, prefix="", variant="default", repeat=1):
    name, case, arm = identify(kind, item)
    declared = {k: v for k, v in item.items() if k in {
        "agent", "label", "hand", "posture", "views", "input_cameras", "observation", "action", "hz",
        "language", "frames", "width", "samples", "chunk", "stride", "original", "threads"
    } and v is not None}
    if kind != "life":
        # Bundle evidence checks declared.threads against the native render_threads field.
        declared["threads"] = render_threads(item.get("render_threads", 1))
        require(type(item.get("on_demand", False)) is bool, "on_demand must be a boolean")
        if item.get("on_demand"):
            declared["on_demand"] = True
    if kind == "fixed":
        declared["split"] = registry()[item["key"]]["split"]
    require(type(repeat) is int and repeat >= 1, "invalid repeat")
    stem = token(prefix + case + (f"-rep-{repeat}" if repeat > 1 else ""))
    raw = f"records/raw/{token(variant)}/{name}-{stem}"
    return dict(episode_id=name+"/"+stem, variant=variant, task=name, track=kind, robot=arm,
                seed=item.get("seed"), repeat=repeat, raw=raw, declared=declared,
                **({"case_key": item["key"]} if kind == "fixed" else {}))


def initialize(root, plan, cfg):
    require(plan, "empty evaluation plan")
    from . import dimensions, protocol_v2
    for job in plan:
        require(job["task"] in dimensions.catalog(), "unknown task: "+job["task"])
        version = job.setdefault("dimensions_version", protocol_v2.VERSION)
        require(version in (protocol_v2.VERSION, dimensions.VERSION), "unknown capability version")
        if version == protocol_v2.VERSION:
            from .registry_compat import accepts_rules
            digest = job.setdefault("rules_sha256", protocol_v2.digest())
            require(accepts_rules(digest), "rules do not match this build")
    ids = [e["episode_id"].casefold() for e in plan]
    require(len(set(ids)) == len(ids), "duplicate case, set a distinct repeat or variant")
    require(not root.exists(), f"output exists: {root}")
    import shutil
    anchor = next(p for p in root.parents if p.is_dir())
    require(shutil.disk_usage(anchor).free > 64*1024**2, "not enough space for an evaluation bundle")
    root.mkdir(parents=True)
    for part in ("global", "inputs"):
        (root/"videos"/part).mkdir(parents=True)
    frozen = dict(format="milli.eval.plan/1", video=cfg, cases=plan)
    if plan[0]["dimensions_version"] == protocol_v2.VERSION:
        from .evaluation import FORMAT
        frozen["evaluation_format"] = FORMAT
    save(root/"records"/"plan.json", frozen)


def single(args, kind, evaluate):
    """Keep historical probes and demos lightweight. Formal runs always produce video."""
    args = copy(args)
    if getattr(args, "on_demand", False):
        require(kind in ("fixed", "random") and args.observation in ("rgb", "rgb_proprio"),
                "--on-demand requires an industrial RGB observation")
        args.record = True
    diagnostic = bool(getattr(args, "frames", 0)) or getattr(args, "operation", "") == "demo"
    if args.raw_only or (diagnostic and not (args.videos or args.capture_states)):
        require(args.input_cameras is None, "--input-cameras requires a bundle; use --videos")
        return evaluate(args)
    args.record = True
    if args.capture_states:
        return evaluate(args)
    cfg = settings(args)
    dest = "output" if kind == "fixed" else "directory"
    root = getattr(args, dest).resolve()
    job = entry(kind, vars(args))
    initialize(root, [job], cfg)
    setattr(args, dest, local(root, job["raw"]))
    args.capture_states = True
    cwd = Path.cwd()
    # Some native backends select a headless GL driver at import time. Keep the
    # detached renderer on the caller's original environment and device limits.
    review_environment = os.environ.copy()
    try:
        result = evaluate(args)
    except Exception as exc:
        os.chdir(cwd)
        failure(root, job, exc)
        from .bundle import publish
        publish(root, environment=review_environment)
        raise
    finally:
        os.chdir(cwd)
    from .bundle import publish
    summary = publish(root, environment=review_environment)
    result["directory"] = str(root)
    result["bundle"] = links(root, summary)
    # The archive retains its native verdict. The user-facing result follows
    # the same v2 verdict as the bundle, including unknown or invalid outcomes.
    episode = load(root/"records/manifest.json")["episodes"][job["episode_id"]]
    if "v2" in episode:
        result.update(strict=episode["strict"], native_strict=episode.get("native_strict"),
                      dimensions_version=episode["dimensions_version"], v2=episode["v2"])
    if not summary["evaluation_complete"]:
        raise RuntimeError(f"Evaluation evidence is incomplete. See {root/'report.html'}")
    if not summary["video_complete"]:
        raise RuntimeError(f"Scores saved. Video incomplete. See {root/'report.html'}")
    return result


def links(root, summary):
    extra = {}
    if "milli" in summary:
        from . import evaluation, protocol_v2
        milli = summary["milli"]
        if milli["version"] == protocol_v2.VERSION:
            extra["evaluation"] = str(root / evaluation.FILENAME)
        groups = [{k: v for k, v in g.items() if k not in ("by_task", "by_domain")}
                  for g in milli["groups"]]
        extra["milli"] = dict(milli, groups=groups)
    if "scorecard" in summary:
        card = summary["scorecard"]
        extra["scorecard"] = dict(version=card["version"], groups=[
            {k: g[k] for k in ("method", "config_sha256", "stride", "milli_score", "strict_rate",
                               "dimension_scores", "coverage", "comparable")} for g in card["groups"]])
    return dict(**extra, report=str(root/"report.html"), summary=str(root/"summary.json"),
                episodes=str(root/"episodes.csv"), video_complete=summary["video_complete"],
                evaluation_complete=summary["evaluation_complete"], media=summary["media"],
                groups=summary["groups"],
                repair=None if summary["video_complete"] else ["milli", "export", "--resume", str(root)])


def failure(root, job, exc):
    path = local(root, job["raw"] + "/error.json")
    save(path, dict(error=type(exc).__name__, stage="rollout"))


def worker_args(kind, opts, path):
    """Translate only whitelisted fields. No shell strings and no arbitrary switches from plans."""
    if kind == "random":
        op = [ROOT/"tools/random_eval.py", "test", str(opts["number"])]
    elif kind == "fixed":
        tool = ("tools/registered_visual.py" if os.environ.get("MILLI_VISUAL_PROFILE", "legacy") != "legacy"
                else "runner/milli.py")
        op = [ROOT/tool, "run", opts["key"]]
    elif kind == "life":
        op = [ROOT/"tools/life.py", "test", opts["task"]]
    else:
        raise ValueError("unknown track")
    original = kind == "fixed" and opts.pop("original", False)
    demand = opts.pop("on_demand", False)
    require(type(demand) is bool and (not demand or kind != "life"),
            "on_demand is a boolean for industrial tasks")
    require(type(original) is bool, "original must be a boolean")
    if opts.get("frames") and str(opts.get("observation", "")).startswith("rgb"):
        require(opts.get("stride", 1) <= opts["frames"], "RGB stride exceeds the diagnostic frame count")
    fields = {"agent", "plugins", "observation", "action", "hz", "chunk", "language", "width",
              "samples", "stride", "input_cameras", "frames"}
    if kind != "fixed":
        fields.update(("seed", "arm"))
    if kind != "life":
        fields.update(("label", "hand", "render_threads"))
    if kind == "random":
        fields.update(("views", "posture"))
    if kind == "life":
        fields.update(("threads", "contact_profile"))
    invalid = set(opts) - fields - {"fixed": {"key"}, "random": {"number"}, "life": {"task"}}[kind]
    require(not invalid, f"unknown or incompatible evaluation fields: {sorted(invalid)}")
    require(opts.get("agent"), "agent is required")
    cmd = [sys.executable, *map(str, op), str(path), "--capture-states", "--record"]
    if demand:
        cmd.append("--on-demand")
    if original:
        cmd.append("--original")
    for name in sorted(fields & opts.keys()):
        value = opts[name]
        if name == "input_cameras" and not isinstance(value, str):
            value = ",".join(require_names(value)) or "none"
        require(type(value) in (int, str), "invalid option "+name)
        cmd.append("--"+name.replace("_", "-")+"="+str(value))
    return cmd


def read_plan(path):
    doc = load(path/"plan.json" if path.is_dir() else path)
    if doc.get("format") in ("milli.unified/1", "milli.unified/2"):
        from scorecard.unified import open_plan
        plan = open_plan(path)
        if "visual_profile" in plan:
            from engine.visual_profile import stamp
            require((stamp() or "legacy") == plan["visual_profile"], "visual settings differ from plan")
        return plan
    if str(doc.get("format", "")).startswith("milli-scorecard-"):
        from scorecard.schedule import open_plan, RELEASE
        source, rows = open_plan(path)
        require(source["release_sha256"] == RELEASE, "recreate a current plan before running new evaluations")
        options = dict(source["protocol"])
        options["action"] = options.pop("command")
        options["chunk"] = options.pop("maximum_chunk")
        options["original"] = options.pop("revision") == "original"
        require(options["render_threads"] == 1, "unsupported registered sensor settings")
        doc = dict(defaults=options, cases=[dict(track="fixed", key=r["key"]) for r in rows])
    require(set(doc) <= {"defaults", "cases", "checkpoint", "checkpoint_sha256", "name"},
            "unrecognized plan fields")
    return doc


def batch(args):
    doc = read_plan(args.plan)
    if getattr(args, "policy", None) == "lerobot":
        from milli_lerobot.launch import configure
        configure(args, doc)
    elif getattr(args, "checkpoint", None) or getattr(args, "lerobot_python", None):
        raise ValueError("--checkpoint and --lerobot-python require --policy lerobot")
    root = args.out.resolve()
    defaults = doc.get("defaults", {})
    require(isinstance(defaults, dict) and isinstance(doc["cases"], list), "invalid suite plan")
    pending, jobs = [], []
    raw = [{**defaults, **case} for case in doc["cases"]]
    multi = len({c.get("variant", "default").lower() for c in raw}) > 1
    distinct_arms = len({row.get("arm", "ac") for row in raw}) > 1
    for case in raw:
        kind = case.pop("track", "random")
        variant = token(case.pop("variant", "default"))
        rep = case.pop("repeat", 1)
        if args.agent:
            case["agent"] = args.agent
        if args.plugins:
            case["plugins"] = str(args.plugins.resolve(strict=True))
        if args.input_cameras is not None:
            case["input_cameras"] = args.input_cameras
        task, stem, robot = identify(kind, case)
        hands = case.get("hand", "auto")
        label = variant + "-" if multi or variant != "default" else ""
        if distinct_arms:
            label += robot + "-"
        if hands != "auto":
            label += token(hands)+"-"
        job = entry(kind, case, prefix=label, variant=variant, repeat=rep)
        if "plan_sha256" in doc:
            job["unified_plan_sha256"] = doc["plan_sha256"]
            job["dimensions_version"] = doc["version"]
            if "rules_sha256" in doc:
                job["rules_sha256"] = doc["rules_sha256"]
            if "visual_profile" in doc:
                job["declared"]["visual_profile"] = doc["visual_profile"]
        if doc.get("checkpoint"):
            job["checkpoint"] = token(doc["checkpoint"])
        if doc.get("checkpoint_sha256"):
            import re
            require(bool(re.fullmatch("[a-f0-9]{64}", doc["checkpoint_sha256"])), "invalid checkpoint SHA-256")
            job["checkpoint_sha256"] = doc["checkpoint_sha256"]
        path = local(root, job["raw"])
        cmd = worker_args(kind, case, path) + ["--video-renderer", args.video_renderer]
        jobs.append(job)
        pending.append((job, cmd))
    initialize(root, jobs, settings(args))
    from .bundle import publish
    for i, (job, cmd) in enumerate(pending, 1):
        print(f"[{i}/{len(jobs)}] {job['episode_id']}", file=sys.stderr, flush=True)
        log = root/"records"/"logs"/(job["episode_id"]+".log")
        log.parent.mkdir(parents=True, exist_ok=True)
        with log.open("xb") as f:
            proc = subprocess.run(cmd, stdout=f, stderr=subprocess.STDOUT)
        if proc.returncode:
            failure(root, job, subprocess.CalledProcessError(proc.returncode, "MILLI worker"))
        # Keep live video and ledger updates, but only serialize the full rule
        # and measurement report once per batch, including failed rollouts.
        summary = publish(root, changed=job["episode_id"], final=i == len(pending))
    return root, summary


def main():
    p = argparse.ArgumentParser(prog="milli")
    subs = p.add_subparsers(dest="command", required=True)
    a = subs.add_parser("eval", help="evaluate a declared suite and write a self-contained report",
                        description="Write evaluation.json (Protocol v2), report.html and videos under --out.")
    a.add_argument("--plan", type=Path, required=True)
    a.add_argument("--out", type=Path, required=True)
    policy = a.add_mutually_exclusive_group()
    policy.add_argument("--agent")
    policy.add_argument("--policy", choices=["lerobot"], help="Use a LeRobot ACT checkpoint")
    a.add_argument("--checkpoint", type=Path, help="ACT pretrained_model directory")
    a.add_argument("--lerobot-python", type=Path, help="Python executable in the LeRobot environment")
    a.add_argument("--plugins", type=Path)
    add_media(a, single_run=False)
    a = subs.add_parser("export", help="import existing runs, or rebuild media without a policy")
    mode = a.add_mutually_exclusive_group(required=True)
    mode.add_argument("--resume", type=Path)
    mode.add_argument("--source", action="append", metavar="VARIANT=DIR")
    a.add_argument("--out", type=Path)
    a.add_argument("--only", choices=["missing-media", "report"], default="missing-media")
    add_media(a, single_run=False)
    a = subs.add_parser("verify-export", help="check evidence, media timings, files and report")
    a.add_argument("directory", type=Path)
    a.add_argument("--allow-incomplete", action="store_true")
    args = p.parse_args()
    if args.command == "eval":
        root, summary = batch(args)
    elif args.command == "export":
        from .bundle import import_existing, publish
        if args.resume:
            require(not args.out and args.input_cameras is None, "resume uses the frozen plan")
            root = args.resume.resolve(strict=True)
        else:
            require(args.out and args.only != "report", "use --source with --out")
            root = args.out.resolve()
            import_existing(root, args.source, settings(args), args.input_cameras)
        summary = publish(root, report_only=args.only == "report")
    else:
        from .verify import verify
        summary = verify(args.directory.resolve(), allow_incomplete=args.allow_incomplete)
        print(json.dumps(summary, indent=2))
        return
    print(json.dumps(links(root, summary), indent=2, ensure_ascii=False))
    if not (summary["video_complete"] and summary["evaluation_complete"]):
        raise SystemExit(2)


if __name__ == "__main__":
    main()
