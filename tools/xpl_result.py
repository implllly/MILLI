"""Compact XPolicyLab views of a verified MILLI evidence bundle."""
from collections import Counter
import csv
import io
from pathlib import Path

from milli_eval.common import atomic, load, require, save
from milli_eval.verify import verify


def _rates(score):
    metric = score.get("functional", score["overall"])
    counts = {k: metric[k] for k in ("planned", "passed", "failed", "missing", "lower", "upper")}
    if "functional" in score:
        return dict(counts, functional_rate=metric["rate"], safety_rate=score["gates"]["safety"]["rate"])
    return dict(counts, strict_rate=metric["rate"])


def _group(g, points=None):
    fields = ("variant", "robot", "method", "protocol", "task_count", "config_sha256")
    result = {**{k: g[k] for k in fields}, **_rates(g),
              "by_task": {name: _rates(s) for name, s in g["by_task"].items()},
              "by_domain": {name: _rates(s) for name, s in g["by_domain"].items()}}
    if points is None:
        result["milli_score"] = g.get("milli_score")
    else:
        result.update(milli_score=points["milli_score"], dimension_scores=points["dimension_scores"])
        for name, task in result["by_task"].items():
            detail = points["by_task"][name]
            task.update(task_score=detail["task_score"], dimension_scores=detail["dimension_scores"])
    return result


def _view(path):
    path = Path(path).resolve(strict=True)
    root = path / "eval" if (path / "eval/records/plan.json").is_file() else path
    require((root / "records/manifest.json").is_file(), f"no MILLI evidence bundle at {path}")
    receipt = verify(root, allow_incomplete=True)
    summary = load(root / "summary.json")
    records = load(root / "records/manifest.json")
    require(summary["run_id"] == records["run_id"] == receipt["run_id"], "run changed during verification")
    rows = list(records["episodes"].values())
    provenance = root.parent / "provenance.json"
    meta = load(provenance) if root.name == "eval" and provenance.is_file() else {}
    # Some immutable scorecards omit checkpoints. Keep the service declaration
    # separate from the exact digest attached to the native episode records.
    verified = meta.get("checkpoint_verified") is True
    if verified:
        for row in rows:
            if row.get("checkpoint_sha256"):
                require(row["checkpoint_sha256"] == meta.get("checkpoint_sha256"),
                        "run metadata refers to a different checkpoint")
            else:
                verified = False
    native = summary["milli"]
    current = "v2" in rows[0]
    points = summary.get("scorecard", {}).get("groups")
    if points is None:
        points = [None] * len(native["groups"])
    groups = [_group(g, card) for g, card in zip(native["groups"], points, strict=True)]
    # Never pool different protocols or present a short run as a full benchmark.
    one = groups[0] if len(groups) == 1 and groups[0]["planned"] == len(rows) else None
    if current:
        states = Counter(r["v2"]["functional"] for r in rows)
        rate_key = "functional_rate"
    else:
        states = Counter("PASS" if r["strict"] is True else "FAIL" if r["strict"] is False else "UNKNOWN"
                         for r in rows)
        rate_key = "strict_rate"
    rate = one[rate_key] if one and summary["evaluation_complete"] else None
    diagnostic = all(r.get("budget") == "diagnostic" for r in rows)
    prefix = "eval/" if root.name == "eval" else ""
    artifacts = {key: prefix + name for key, name in (
        ("report", "report.html"), ("ledger", "episodes.csv"), ("evaluation", "evaluation.json"),
        ("summary", "summary.json"), ("manifest", "records/manifest.json")) if (root / name).is_file()}
    result = dict(schema_version="milli.xpl.results/2" if current else "milli.xpl.results/1",
                  bench_name="MILLI", run_id=summary["run_id"],
                  policy_name=meta.get("policy"), checkpoint=meta.get("checkpoint", meta.get("declared_checkpoint")),
                  checkpoint_verified=verified,
                  checkpoint_sha256=meta.get("checkpoint_sha256"), split=meta.get("split"),
                  env_cfg_type=meta.get("env_cfg_type"), action_type=meta.get("action_type", meta.get("action")),
                  protocol=meta.get("protocol"), eval_batch=meta.get("eval_batch", meta.get("batch")),
                  seed=meta.get("seed"), task_count=len({r["task"] for r in rows}),
                  planned=summary["planned"], scored=summary["scored_rollouts"],
                  passed=sum(g["passed"] for g in groups), failed=sum(g["failed"] for g in groups),
                  missing=summary["planned"] - summary["scored_rollouts"],
                  evaluation_complete=summary["evaluation_complete"], video_complete=summary["video_complete"],
                  full_budget=summary["full_budget"], success_rate=rate if summary["full_budget"] else None,
                  diagnostic_rate=rate if diagnostic else None,
                  aggregation=native["aggregation"], scoring=native["version"], groups=groups,
                  excluded=native["excluded"], verification=receipt, artifacts=artifacts)
    result["functional_counts" if current else "strict_counts"] = dict(states)
    return result, rows


def summarize(path: Path) -> dict:
    """Accept a run directory or a native bundle, including verified partial runs."""
    return _view(path)[0]


def publish(out: Path) -> dict:
    """Write outside eval/ so the native evidence index stays valid."""
    out = Path(out)
    summary, rows = _view(out)
    current = summary["schema_version"] == "milli.xpl.results/2"
    outcomes = ("functional_status", "functional", "safety") if current else ("strict_status", "strict")
    columns = ("run_id", "policy_name", "checkpoint", "env_cfg_type", "eval_batch", "episode_id",
               "task", "domain", "robot", "arm", "seed", "variant", "repeat", "budget", "score_status",
               *outcomes, "steps", "end_reason", "duration_s", "control_hz", "queries",
               "video_status", "global_video", "input_dir", "raw", "layout_sha256")
    csv_text = io.StringIO(newline="")
    writer = csv.DictWriter(csv_text, fieldnames=columns, lineterminator="\n")
    writer.writeheader()
    for row in rows:
        data = {k: row.get(k) for k in columns}
        for k in ("run_id", "policy_name", "checkpoint", "env_cfg_type", "eval_batch"):
            data[k] = summary[k]
        if current:
            data["functional_status"] = row["v2"]["functional"]
            data["safety"] = row["v2"]["groups"]["safety"]
        key = "functional" if current else "strict"
        if data[key] is not None:
            data[key] = str(data[key]).lower()
        for k in ("raw", "global_video", "input_dir"):
            if data[k]:
                data[k] = "eval/" + data[k]
        writer.writerow(data)
    atomic(out / "episodes.csv", csv_text.getvalue())
    save(out / "summary.json", summary)
    return summary
