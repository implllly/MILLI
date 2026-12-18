"""Evaluation bundles. One recorder/renderer at a time, with atomic per-episode commits."""
import os
from pathlib import Path
import subprocess
import sys
import traceback

from . import SCHEMA, evaluation, protocol_v2
from .common import ROOT, atomic, fingerprint, load, local, require, save, sha, token
from .evidence import evidence_files, native
from .ledger import finish, initial, scored, summarize, table


def plan_at(root):
    plan = load(local(root, "records/plan.json"))
    require(plan["format"] == "milli.eval.plan/1" and plan["cases"], "invalid evaluation plan")
    cfg = plan["video"]
    require(128 <= cfg["width"] <= 3840 and cfg["width"] % 16 == 0 and 1 <= cfg["fps"] <= 60 and
            1 <= cfg["samples"] <= 512 and 1 <= cfg["threads"] <= 16 and
            cfg["renderer"] in ("auto", "cycles", "mujoco"), "invalid video plan")
    require(len({j.get("dimensions_version") for j in plan["cases"]}) == 1, "mixed capability versions")
    if "evaluation_format" in plan:
        require(plan["evaluation_format"] in (evaluation.LEGACY, evaluation.FORMAT) and
                plan["cases"][0].get("dimensions_version") == protocol_v2.VERSION,
                "unsupported evaluation report format")
    ids, folders = set(), set()
    for job in plan["cases"]:
        task, stem = job["episode_id"].split("/")
        require(task == token(job["task"]) and job["track"] in ("random", "fixed", "life"),
                "invalid task or track")
        token(stem)
        token(job["robot"])
        expected = f"records/raw/{token(job['variant'])}/{task}-{stem}"
        require(job["raw"] == expected and expected.casefold() not in folders
                and job["episode_id"].casefold() not in ids, "invalid or duplicate episode path")
        ids.add(job["episode_id"].casefold())
        folders.add(expected.casefold())
    return plan


def read_episode(root, job, cfg, mode="make"):
    row = initial(job)
    raw = local(root, job["raw"])
    if not raw.exists():
        return finish(row)
    source = None
    try:
        files = evidence_files(raw)
        row["files"] = files
        if "error.json" in files or "result.json" not in files:
            row.update(score_status="interrupted" if "partial.json" in files else "error",
                       end_reason="interrupted" if "partial.json" in files else "rollout_error")
            row["media"]["missing"] = [row["end_reason"]]
            if "partial.json" not in files:
                return finish(row)
        else:
            source = native(raw, job, files)
            scored(row, raw, source)
            if not source[0].get("recording") or "observations.h5" not in files:
                views = job.get("legacy_cameras")
                if views is not None:
                    require(set(views) <= set(source[0]["cameras"]), "unknown declared camera")
                    row.update(input_count=len(views), input_cameras=views, boundary="declared_legacy")
                row["media"]["missing"] = ["no_recording" if not source[0].get("recording")
                                            else "missing_observations"]
                if "states.h5" not in files:
                    row["media"]["missing"].append("no_recorded_state")
                return finish(row)
    except Exception:
        if mode == "verify":
            raise
        traceback.print_exc()
        row.update(score_status="invalid", strict=None, end_reason="invalid_record")
        row["media"]["missing"] = ["invalid_record"]
        return finish(row)
    try:
        from .media import collect
        row["media"] = collect(root, job, cfg, files, raw, mode, source)
    except Exception:
        if mode == "verify":
            raise
        traceback.print_exc()
        row["media"]["missing"] = ["invalid_or_unavailable_media"]
    return finish(row)


def _worker(root, job, mode, environment):
    eid = job["episode_id"]
    output = local(root, f"records/traces/{eid}/entry.json")
    log = local(root, f"records/logs/{eid}.export.log")
    log.parent.mkdir(parents=True, exist_ok=True)
    env = dict(environment, PYTHONPATH=os.pathsep.join(str(ROOT/p) for p in ("", "runner", "link")))
    if sys.platform.startswith("linux") and not env.get("DISPLAY"):
        env.setdefault("MUJOCO_GL", "egl")
    with log.open("ab") as f:
        proc = subprocess.run([sys.executable, "-B", "-m", "milli_eval.bundle", str(root), eid, mode],
                              cwd=ROOT, env=env, stdout=f, stderr=subprocess.STDOUT)
    if not proc.returncode and output.is_file():
        return load(output)
    # A failing GL/codec process must not destroy a verdict or abort the suite.
    print(f"{eid} export failed (exit {proc.returncode}), see {log}", file=sys.stderr)
    row = initial(job)
    try:
        raw = local(root, job["raw"])
        row["files"] = evidence_files(raw)
        scored(row, raw, native(raw, job, row["files"]))
    except Exception:
        row.update(score_status="error", strict=None)
    row["media"]["missing"] = ["export_worker_failed"]
    return finish(row)


def manifest_for(root, plan, rows):
    run_id = fingerprint(plan)
    return dict(schema_version=SCHEMA, run_id=run_id, raw_evidence_included=True,
                plan="records/plan.json", plan_sha256=sha(local(root, "records/plan.json")),
                video=plan["video"], episodes={r["episode_id"]: r for r in rows})


def publish(root, changed=None, report_only=False, environment=None, *, final=True):
    root = root.resolve(strict=True)
    plan = plan_at(root)
    manifest_path = local(root, "records/manifest.json")
    previous = {}
    if manifest_path.is_file():
        old = load(manifest_path)
        require(old["run_id"] == fingerprint(plan) and old["plan_sha256"] == sha(local(root, "records/plan.json")),
                "the frozen plan changed, choose another output directory")
        previous = old["episodes"]
    rows = []
    for job in plan["cases"]:
        eid = job["episode_id"]
        prior = previous.get(eid)
        if changed and changed != eid:
            row = prior or finish(initial(job))
        elif not local(root, job["raw"]).exists():
            row = finish(initial(job))
        else:
            if prior and prior.get("files") and prior["files"] != evidence_files(local(root, job["raw"])):
                raise ValueError(f"{eid} evidence changed since export")
            if report_only or not any(local(root, job["raw"]+"/"+name).exists()
                                      for name in ("observations.h5", "observations.h5.partial")):
                row = read_episode(root, job, plan["video"], "report" if report_only else "make")
            else:
                row = _worker(root, job, "make", environment or os.environ)
            if prior and prior.get("files") and prior["files"] != row.get("files"):
                raise ValueError(f"{eid} evidence changed since export")
            if row["media"]["missing"]:
                print(f"{eid} missing {row['media']['missing']}. See records/logs/{eid}.export.log",
                      file=sys.stderr, flush=True)
        rows.append(row)
    manifest = manifest_for(root, plan, rows)
    summary = summarize(rows, manifest["run_id"])
    save(manifest_path, manifest)
    summary["manifest_sha256"] = sha(manifest_path)
    return write_reports(root, rows, summary, final=final)


def write_reports(root, rows, summary, *, final=True):
    """Publish all reader-facing files from one set of scores."""
    from .report import html
    detail = None
    if final and "v2" in rows[0]:
        detail = evaluation.build(root, rows, summary)
        summary = dict(summary, scorecard=detail["summary"]["scorecard"])
    save(local(root, "summary.json"), summary)
    atomic(local(root, "episodes.csv"), table(rows, summary["run_id"], detail=detail))
    atomic(local(root, "report.html"), html(rows, summary, final=final, detail=detail))
    files = ["summary.json", "episodes.csv", "records/manifest.json", "report.html"]
    if detail is not None:
        save(local(root, evaluation.FILENAME), detail)
        files.append(evaluation.FILENAME)
    save(local(root, "records/index.json"), {name: sha(local(root, name)) for name in files})
    return summary


def import_existing(root, sources, cfg, cameras):
    from .legacy import import_runs
    import_runs(root, sources, cfg, cameras)


if __name__ == "__main__":
    directory, episode, operation = sys.argv[1:]
    directory = Path(directory).resolve(strict=True)
    plan = plan_at(directory)
    job = next(j for j in plan["cases"] if j["episode_id"] == episode)
    require(operation in ("report", "make"), "internal worker only")
    row = read_episode(directory, job, plan["video"], operation)
    save(local(directory, f"records/traces/{episode}/entry.json"), row)
