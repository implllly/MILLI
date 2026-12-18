"""Independent read-only reconstruction of the ledger and media index."""
import json

from . import evaluation, protocol_v2
from .bundle import manifest_for, plan_at, read_episode
from .common import dumps, load, local, require, sha
from .ledger import summarize, table


def verify(root, *, allow_incomplete=False):
    from .report import payload_for
    root = root.resolve(strict=True)
    plan = plan_at(root)
    index = load(local(root, "records/index.json"))
    files = {"summary.json", "episodes.csv", "records/manifest.json", "report.html"}
    # Earlier v2 plans lack the marker. Re-exporting their reports adds an
    # indexed evaluation.json without changing the original plan or run ID.
    text = local(root, "report.html").read_text(encoding="utf8")
    advertised = 'href="evaluation.json"' in text or evaluation.FILENAME in index
    # The CLI commits the detailed report once, after the last scheduled job.
    # Only an explicitly incomplete, still-pending batch may lack that file.
    live = "evaluation_format" in plan and allow_incomplete and not advertised
    detailed = not live and ("evaluation_format" in plan or (
        advertised and plan["cases"][0].get("dimensions_version") == protocol_v2.VERSION))
    if detailed:
        files.add(evaluation.FILENAME)
    expected = (files - {"records/manifest.json"}) | {"videos", "records"}
    require({p.name for p in root.iterdir() if not p.name.startswith(".")} == expected, "unexpected root layout")
    require({p.name for p in local(root, "videos").iterdir()} == {"global", "inputs"}, "unexpected video groups")
    manifest = local(root, "records/manifest.json")
    rows = [read_episode(root, job, plan["video"], "verify") for job in plan["cases"]]
    require(not live or any(r["score_status"] == "pending" for r in rows),
            "missing final evaluation.json")
    doc = manifest_for(root, plan, rows)
    require(load(manifest) == doc, "manifest does not match raw evidence")
    summary = summarize(rows, doc["run_id"])
    summary["manifest_sha256"] = sha(manifest)
    detail = None
    actual = load(local(root, evaluation.FILENAME)) if detailed else None
    if detailed:
        legacy = (plan.get("evaluation_format") != evaluation.FORMAT and
                  actual.get("schema_version") == evaluation.LEGACY)
        expected_report = evaluation.build(root, rows, summary, legacy=legacy)
        if not legacy:
            detail = expected_report
            summary["scorecard"] = detail["summary"]["scorecard"]
    require(load(local(root, "summary.json")) == summary, "summary mismatch")
    require(local(root, "episodes.csv").read_bytes() == table(rows, doc["run_id"], detail=detail).encode(),
            "CSV mismatch")
    # A later checkout can have different CSS. Validate the committed HTML bytes
    # against the writer's receipt and its embedded data against the rebuilt ledger.
    require(index == {name: sha(local(root, name)) for name in files},
            "changed report files")
    if detailed:
        require(dumps(actual) == dumps(expected_report), "evaluation.json mismatch")
    prefix = '<script type="application/json" id="data">'
    require(text.count(prefix) == 1 and json.loads(text.split(prefix)[1].split("</script>")[0]) ==
            payload_for(rows, summary, detail), "offline report mismatch")
    videos = set()
    count = states = 0
    for row in rows:
        media = row["media"]
        for item in [media["global_video"], *media["inputs"].values()]:
            if item:
                videos.add(item["path"])
                count += item["frames"]
                states += item.get("verified_states", 0)
    found = set()
    for p in local(root, "videos").rglob("*"):
        require(not p.is_symlink(), "symlink in video directory")
        if p.is_file() and not p.name.endswith(".partial"):
            found.add(p.relative_to(root).as_posix())
    require(found == videos, "missing, stale or unexpected video")
    complete = summary["evaluation_complete"] and summary["video_complete"]
    require(complete or allow_incomplete, "incomplete bundle, see report.html")
    return dict(verified=True, complete=complete, run_id=doc["run_id"], episodes=len(rows),
                scored=summary["scored_rollouts"], videos=len(videos), decoded_frames=count, verified_states=states)
