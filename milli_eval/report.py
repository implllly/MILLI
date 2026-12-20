"""A portable offline report. Only reviewed fields are embedded in the page."""
from base64 import b64encode
import csv
from functools import lru_cache
from pathlib import Path
from .common import ROOT, TASKS, dumps, load

WEB = Path(__file__).with_name("web")
BRAND = WEB/"brand"


@lru_cache(maxsize=1)
def _brand():
    """Bundle the project's wordmark and Latin fonts without network requests."""
    faces = []
    for family, font, weight in (("Instrument", "instrument-sans-latin-wght-normal", "400 700"),
                                 ("Plex", "ibm-plex-mono-latin-500-normal", "500"),
                                 ("Newsreader", "newsreader-latin-wght-normal", "200 800")):
        data = b64encode((BRAND/(font+".woff2")).read_bytes()).decode("ascii")
        faces.append(f"@font-face{{font-family:{family};font-weight:{weight};font-display:swap;"
                     f"src:url(data:font/woff2;base64,{data}) format('woff2')}}")
    licenses = [p.read_text(encoding="utf8") for p in sorted(BRAND.glob("*-OFL.txt"))]
    return ("\n".join(faces)+"\n/*\n"+"\n".join(licenses)+"\n*/",
            (BRAND/"wordmark-small.svg").read_text(encoding="utf8"),
            b64encode((BRAND/"mark.svg").read_bytes()).decode("ascii"))


@lru_cache(maxsize=1)
def _terms():
    return {key: value for name in ("assembly", "everyday", "precision")
            for key, value in load(WEB/f"rules-{name}.json").items()}


def _script_json(obj):
    return dumps(obj).replace("<", "\\u003c").replace(">", "\\u003e")


def payload_for(rows, summary, detail=None):
    public = []
    for row in rows:
        media = row["media"]
        data = {k: v for k, v in row.items() if k not in
                ("media", "files", "instruction", "protocol_sha256", "layout_id", "observation_chain",
                 "action_sha256", "label")}
        if "v2" in row:
            from .protocol_v2 import public_result
            for field in ("strict", "native_strict", "native_checks", "fault", "feed_lift",
                          "inserted_and_retained"):
                data.pop(field, None)
            data["v2"] = public_result(row["task"], row["v2"])
        data["inputs"] = {k: dict(path=v["path"], offset=v["offset_us"]) for k, v in media["inputs"].items()}
        data["requests"] = media.get("queries", [])
        data["terminal"] = (media["global_video"] or {}).get("terminal")
        data["renderer"] = (media["global_video"] or {}).get("renderer")
        data["timeline"] = media.get("timeline")
        if detail:
            e = detail["episodes"][row["episode_id"]]
            data["points"] = {k: e[k] for k in ("episode_score", "dimension_scores", "skill_score",
                              "score_reason", "group_index", "stride", "outcome_reason",
                              "functional")}
            data["points"]["checks"] = {key: {k: c[k] for k in ("actual", "points", "formula", "reason",
                                             "credit_basis", "blocked_by", "score_axis")} for key, c in e["checks"].items()}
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
    data = payload_for(rows, summary, detail)
    terms = _terms()
    translated = {r[k]: terms[r[k]] for specs in data.get("rules", {}).values()
                  for r in specs for k in ("requirement", "window", "unit") if r[k] in terms}
    locale = dict(labels=load(WEB/"labels.json"), tasks=load(WEB/"tasks.json"), terms=translated,
                  formulas=load(WEB/"formulas.json") if detail else {})
    fonts, wordmark, mark = _brand()
    template = (WEB/"index.html").read_text(encoding="utf8")
    link = ('<a href="evaluation.json" download>JSON</a>'
            if final and rows and "v2" in rows[0] else "")
    return (template.replace("__STYLE__", fonts+"\n"+(WEB/"style.css").read_text(encoding="utf8"))
            .replace("__WORDMARK__", wordmark).replace("__FAVICON__", mark)
            .replace("__LOCALE__", _script_json(locale))
            .replace("__LANG_JS__", (WEB/"language.js").read_text(encoding="utf8"))
            .replace("__POINTS_CSS__", (WEB/"points.css").read_text(encoding="utf8"))
            .replace("__POINTS_JS__", (WEB/"points.js").read_text(encoding="utf8"))
            .replace("__EVALUATION__", link)
            .replace("__APP__", (WEB/"app.js").read_text(encoding="utf8")).replace("__DATA__", _script_json(data)))
