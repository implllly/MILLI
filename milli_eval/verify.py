"""Independent read-only reconstruction of the ledger and media index."""
import json

from .bundle import manifest_for, plan_at, read_episode
from .common import load, local, require, sha
from .ledger import summarize, table


def verify(root, *, allow_incomplete=False):
    from .report import payload_for
    root = root.resolve(strict=True)
    plan = plan_at(root)
    expected = {"summary.json", "episodes.csv", "report.html", "videos", "records"}
    require({p.name for p in root.iterdir() if not p.name.startswith(".")} == expected, "unexpected root layout")
    require({p.name for p in local(root, "videos").iterdir()} == {"global", "inputs"}, "unexpected video groups")
    manifest = local(root, "records/manifest.json")
    rows = [read_episode(root, job, plan["video"], "verify") for job in plan["cases"]]
    doc = manifest_for(root, plan, rows)
    require(load(manifest) == doc, "manifest does not match raw evidence")
    summary = summarize(rows, doc["run_id"])
    summary["manifest_sha256"] = sha(manifest)
    require(load(local(root, "summary.json")) == summary, "summary mismatch")
    require(local(root, "episodes.csv").read_bytes() == table(rows, doc["run_id"]).encode(), "CSV mismatch")
    # A later checkout can have different CSS. Validate the committed HTML bytes
    # against the writer's receipt and its embedded data against the rebuilt ledger.
    index = load(local(root, "records/index.json"))
    require(index == {name: sha(local(root, name)) for name in
                      ("summary.json", "episodes.csv", "records/manifest.json", "report.html")},
            "changed report files")
    text = local(root, "report.html").read_text(encoding="utf8")
    prefix = '<script type="application/json" id="data">'
    require(text.count(prefix) == 1 and json.loads(text.split(prefix)[1].split("</script>")[0]) ==
            payload_for(rows, summary), "offline report mismatch")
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
