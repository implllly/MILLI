"""A portable offline report. Only reviewed fields are embedded in the page."""
import csv
from pathlib import Path
from .common import ROOT, TASKS, dumps

WEB = Path(__file__).with_name("web")


def payload_for(rows, summary, detail=None):
    public = []
    for row in rows:
        media = row["media"]
        data = {k: v for k, v in row.items() if k not in
                ("media", "files", "instruction", "protocol_sha256", "layout_id", "observation_chain",
                 "action_sha256", "label")}
        data["inputs"] = {k: dict(path=v["path"], offset=v["offset_us"]) for k, v in media["inputs"].items()}
        data["requests"] = media.get("queries", [])
        data["terminal"] = (media["global_video"] or {}).get("terminal")
        data["renderer"] = (media["global_video"] or {}).get("renderer")
        data["timeline"] = media.get("timeline")
        if detail:
            e = detail["episodes"][row["episode_id"]]
            data["points"] = {k: e[k] for k in ("episode_score", "dimension_scores", "skill_score",
                              "operation_score", "score_reason", "group_index", "stride", "outcome_reason",
                              "milestones", "milestone_cap")}
            data["points"]["checks"] = {key: {k: c[k] for k in ("actual", "points", "formula", "reason",
                                             "credit_basis", "blocked_by")} for key, c in e["checks"].items()}
        public.append(data)
    with (ROOT/"runner/data/dimensions.csv").open(encoding="utf-8-sig", newline="") as f:
        titles = {TASKS[int(r["task_number"])]: [r["task"], r["task_zh"]] for r in csv.DictReader(f)}
    if "milli" in summary:
        from .dimensions import catalog
        titles.update({key: [t["en"], t["zh"]] for key, t in catalog().items()})
    payload = dict(summary=summary, episodes=public, titles=titles)
    if rows and "v2" in rows[0]:
        from .protocol_v2 import catalog
        payload["rules"] = {t: catalog()[t]["rules"] for t in sorted({r["task"] for r in rows})}
    return payload


def html(rows, summary, *, final=True, detail=None):
    payload = dumps(payload_for(rows, summary, detail)).replace("<", "\\u003c").replace(">", "\\u003e")
    template = (WEB/"index.html").read_text(encoding="utf8")
    link = ('<a href="evaluation.json" download data-t="Evaluation JSON|评测明细 JSON"></a>'
            if final and rows and "v2" in rows[0] else "")
    return (template.replace("__STYLE__", (WEB/"style.css").read_text(encoding="utf8"))
            .replace("__POINTS_CSS__", (WEB/"points.css").read_text(encoding="utf8"))
            .replace("__POINTS_JS__", (WEB/"points.js").read_text(encoding="utf8"))
            .replace("__EVALUATION__", link)
            .replace("__APP__", (WEB/"app.js").read_text(encoding="utf8")).replace("__DATA__", payload))
