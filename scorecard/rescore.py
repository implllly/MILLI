"""Read-only protocol comparison. Original archives remain byte-for-byte unchanged."""
from pathlib import Path

from milli_eval import dimensions as v1, protocol_v2 as current
from milli_eval.common import fingerprint, local, require, save
from milli_eval.v2_rules import NA, PASS, FAIL, BLOCKED, UNKNOWN, INVALID
from scorecard.schedule import table


def _inputs(source):
    if (source/"records/plan.json").is_file():
        from milli_eval.bundle import plan_at
        from milli_eval.verify import verify
        verify(source, allow_incomplete=True)
        for job in plan_at(source)["cases"]:
            yield job, local(source, job["raw"])
    else:
        from milli_eval.legacy import _cases, _source_job
        for folder, case in _cases(source):
            require(not folder.is_symlink(), "symlinked episode")
            yield _source_job(folder, case, "archive", None), folder


def compare(source: Path, output: Path):
    """Recheck native evidence without policy execution, rendering or media repair."""
    from milli_eval.evidence import evidence_files, native, v2_metrics

    source, output = source.resolve(strict=True), output.resolve()
    require(source.is_dir() and not output.exists() and source not in output.parents,
            "choose a new output directory outside the source archive")
    rows, checks = [], []
    for job, folder in _inputs(source):
        name = job["task"]
        files = evidence_files(folder) if folder.is_dir() else {}
        legacy = dict.fromkeys(v1.catalog()[name]["criteria"])
        strict, budget = None, None
        if "result.json" in files and "error.json" not in files:
            result, report, _ = native(folder, job, files)
            strict, budget = result["strict"], result["budget"]
            metrics = report["metrics"]
            legacy = v1.assess(name, metrics)
            assessment = current.assess(name, v2_metrics(folder, files, name, metrics))
        else:
            assessment = current.assess(name, None, missing=UNKNOWN)
        new = assessment["strict"]
        row = dict(episode_id=job["episode_id"], task=name, robot=job["robot"], budget=budget,
                   evidence_sha256=fingerprint(files), native_strict=strict, strict_v4=new,
                   functional_v4=assessment["functional"],
                   changed_strict=(strict != (new == PASS)) if strict is not None and new in (PASS, FAIL, BLOCKED) else None)
        for g in v1.AXES:
            row["v1_"+g] = NA if g not in legacy else UNKNOWN if legacy[g] is None else PASS if legacy[g] else FAIL
            row["v4_"+g] = assessment["groups"][g]
        row.update({g: assessment["groups"][g] for g in current.GATES})
        row["changed_axes"] = ",".join(g for g in v1.AXES if row["v1_"+g] != row["v4_"+g])
        for key in ("failed", "not_reached", "unknown", "invalid"):
            row[key] = ",".join(assessment[key])
        rows.append(row)
        checks.append(dict(episode_id=job["episode_id"], task=name, **assessment))
    require(rows, "empty archive")
    summary = dict(version=current.VERSION, rules_sha256=current.digest(), episodes=len(rows),
                   changed_strict=sum(r["changed_strict"] is True for r in rows),
                   changed_axes=sum(bool(r["changed_axes"]) for r in rows),
                   unknown=sum(r["strict_v4"] == UNKNOWN for r in rows),
                   invalid=sum(r["strict_v4"] == INVALID for r in rows),
                   physics_replayed=False, diagnostic_comparison=True)
    output.mkdir(parents=True, exist_ok=False)
    table(output/"comparison.csv", rows)
    save(output/"comparison.json", dict(**summary, rows=rows, evidence=checks))
    return summary
