"""The public ledger is a projection of the frozen plan, including failed and missing attempts."""
from collections import defaultdict
import csv
import io

from . import SCHEMA, dimensions, protocol_v2
from .common import dumps, fingerprint, load

COLUMNS = (
    "episode_id task variant seed robot arm start layout_sha256 score_status strict fault feed_lift "
    "inserted_and_retained steps duration_s queries input_count video_status global_video input_dir "
    "run_id track case_key protocol repeat split posture budget observation action method visual_profile "
    "end_reason failed_checks wall_s policy_ms_median policy_ms_p95 control_hz global_origin "
    "input_cameras missing_media boundary raw"
).split()


def initial(job):
    declared = job.get("declared", {})
    extra = {}
    if "dimensions_version" in job:
        if job["dimensions_version"] == protocol_v2.VERSION:
            if job.get("rules_sha256") != protocol_v2.digest():
                raise ValueError("v2 evaluation rules differ from frozen plan")
            spec = protocol_v2.catalog()[job["task"]]
        elif job["dimensions_version"] == dimensions.VERSION:
            spec = dimensions.catalog()[job["task"]]
        else:
            raise ValueError("unknown capability version")
        if (job["track"] == "life") != (spec["domain"] == "everyday"):
            raise ValueError("task domain mismatch")
        extra = dict(domain=spec["domain"], dimensions=dict.fromkeys(spec["criteria"]))
    return dict(**job, **extra, split=declared.get("split"), method=declared.get("agent"),
                score_status="pending", strict=None, video_status="missing",
                media=dict(inputs={}, global_video=None, missing=["not_started"]))


def scored(row, raw, native):
    r, p, _ = native
    c = r["case"]
    opt = r["options"]
    layout = load(raw/"layout.json") if "layout_sha" in r else {}
    visual = r.get("visual_profile", "legacy" if r["cameras"] else None)
    protocol = r.get("track", r.get("runner", "fixed"))
    stamp = dict(protocol=protocol, budget=r["budget"], method=r["method"], label=r.get("label"),
                 revision=r.get("revision"), release=r.get("release"), render=visual,
                 options=opt, views=r.get("views"))
    if "exposure_mode" in r:
        stamp["exposure_mode"] = row["exposure_mode"] = r["exposure_mode"]
    row.update(score_status="scored", strict=r["strict"], case_key=c["key"], task_id=c.get("task", c["key"]),
               layout_sha256=r.get("layout_sha"), placement=layout.get("placement"), protocol=protocol,
               protocol_sha256=fingerprint(stamp), arm=r.get("control_hand"), start=c.get("start", layout.get("start")),
               split=c.get("split"), profile=c.get("profile"), posture=r.get("posture"),
               seed=r.get("seed", p["seed"]), budget=r["budget"], method=r["method"], label=r.get("label"),
               observation=opt["observation"], action=opt["command"], control_hz=opt["hz"],
               instruction=r.get("instruction"), visual_profile=visual, fault=r.get("fault") or "",
               feed_lift=r.get("feed_lift"), inserted_and_retained=r.get("inserted_and_retained"),
               checks=r.get("observed_checks", {}), failed_checks=r.get("failed", []),
               privileged=bool(r.get("privileged") or opt["observation"] == "state"),
               steps=p["steps"], duration_s=r.get("recorded_seconds"), queries=p["queries"],
               wall_s=r.get("elapsed"), policy_ms_median=p.get("policy_ms_median"),
               policy_ms_p95=p.get("policy_ms_p95"), action_sha256=p["action_sha256"],
               observation_chain=p["observation_chain"], end_reason="unknown")
    if "dimensions" in row:
        if row["dimensions_version"] == protocol_v2.VERSION:
            from .evidence import v2_metrics
            row["native_strict"] = row["strict"]
            row["native_checks"] = row["checks"]
            metrics = v2_metrics(raw, row["files"], row["task"], p["metrics"])
            protocol_v2.project(row, metrics)
        else:
            row["dimensions"] = dimensions.assess(row["task"], p["metrics"])
        row["input_protocol"] = {k: opt[k] for k in ("width", "stride", "samples", "language") if k in opt}
        row["input_protocol"].update(chunk=opt.get("maximum_chunk", 12), hand=r.get("hand", "auto"),
                                     views=r.get("views", "mounted"),
                                     on_demand=bool(r.get("exposure_mode")))
    fixed_layout = p["config"].get("options", {}).get("layout")
    row["layout_id"] = row["layout_sha256"] or fingerprint(
        [row["robot"], fixed_layout] if fixed_layout is not None else [row["protocol"], row["case_key"]])
    if not r["cameras"]:
        row.update(input_count=0, input_cameras=[])


def _success(row):
    return row["functional"] if "v2" in row else row["strict"]


def finish(row):
    if "dimensions" in row and row["score_status"] != "scored":
        row["dimensions"] = dict.fromkeys(row["dimensions"])
        if row["dimensions_version"] == protocol_v2.VERSION:
            row["native_strict"] = None
            protocol_v2.project(row, missing="INVALID" if row["score_status"] == "invalid" else "UNKNOWN")
    media = row["media"]
    video = media["global_video"]
    if media.get("boundary"):
        row.update(boundary=media["boundary"], input_cameras=media["input_cameras"],
                   input_count=None if media["input_cameras"] is None else len(media["input_cameras"]),
                   duration_s=media["duration_us"]/1e6, end_reason=media["terminal_reason"])
        if row["end_reason"] == "truncated" and row.get("budget") == "full-budget" and _success(row) is False:
            row["end_reason"] = "timeout"
    row.update(video_status="complete" if not media["missing"] and video else
               "partial" if video or media["inputs"] else "missing",
               global_video=video["path"] if video else None, global_origin=video["origin"] if video else None,
               input_dir="videos/inputs/"+row["episode_id"]+"/" if media["inputs"] else None,
               missing_media=media["missing"])
    return row


def counts(rows, *, comparable=True):
    field = "functional" if rows and "v2" in rows[0] else "strict"
    known = [r for r in rows if r["score_status"] == "scored" and r[field] is not None]
    n, k = len(rows), len(known)
    negative = [r for r in known if r.get("split") == "fault"]
    valid = [r for r in known if r.get("split") != "fault"]
    passed = sum(r[field] for r in valid)
    ordinary = bool(n and comparable and not any(r.get("split") == "fault" for r in rows))
    rates = {field + "_rate": passed/n if ordinary and n == k else None}
    if field == "functional":
        safety = [protocol_v2.flag(r["v2"]["groups"]["safety"]) for r in rows]
        rates["safety_rate"] = sum(safety)/n if ordinary and None not in safety else None
    else:
        rates["faults"] = sum(bool(r.get("fault")) for r in known)
    return dict(planned=n, scored=k, missing=n-k, passed=passed, failed=len(valid)-passed,
                invalid_accepted=sum(r[field] for r in negative),
                invalid_rejected=sum(not r[field] for r in negative),
                timeouts=sum(r.get("end_reason") == "timeout" for r in known),
                lower=passed/n if ordinary else None, upper=(passed+n-k)/n if ordinary else None, **rates)


def summarize(rows, run_id):
    variants, groups = defaultdict(list), defaultdict(list)
    keys = ("variant", "track", "protocol", "method", "task", "robot", "arm", "split",
            "profile", "posture", "budget", "observation", "visual_profile", "protocol_sha256")
    for r in rows:
        variants[r["variant"]].append(r)
        groups[tuple(r.get(key) for key in keys)].append(r)
    grouped = [dict(**dict(zip(keys, key)), **counts(batch)) for key, batch in groups.items()]
    by_variant = {}
    for variant, batch in variants.items():
        protocols = {(r["track"], r["robot"], r.get("method"), r.get("budget"), r.get("observation"),
                      r.get("visual_profile"), r.get("action"), r.get("control_hz"), r.get("split"),
                      r.get("exposure_mode"))
                     for r in batch if r["score_status"] == "scored"}
        by_variant[variant] = counts(batch, comparable=len(protocols) <= 1)
    media = dict(expected_global=len(rows), included_global=sum(bool(r.get("global_video")) for r in rows),
                 accepted_global=sum(r.get("global_origin") == "recorded_integration"
                                     and r["score_status"] == "scored" for r in rows),
                 expected_inputs=sum(r.get("input_count") or 0 for r in rows),
                 unknown_inputs=sum(r.get("input_count") is None for r in rows),
                 included_inputs=sum(len(r["media"]["inputs"]) for r in rows))
    scored_count = sum(r["score_status"] == "scored" and _success(r) is not None
                       for r in rows)
    ready = scored_count == len(rows)
    extra = {}
    if rows and "v2" in rows[0]:
        extra["executed_rollouts"] = sum(r["score_status"] == "scored" for r in rows)
        ready = all(protocol_v2.complete(r) for r in rows)
    if any("dimensions" in r for r in rows):
        module = protocol_v2 if rows[0].get("dimensions_version") == protocol_v2.VERSION else dimensions
        extra["milli"] = module.summarize(rows)
    return dict(**extra, schema_version=SCHEMA, run_id=run_id, planned=len(rows), scored_rollouts=scored_count,
                unique_layouts=len({r["layout_id"] for r in rows if r.get("layout_id")}),
                evaluation_complete=ready,
                video_complete=all(r["video_status"] == "complete" for r in rows),
                full_budget=all(r.get("budget") == "full-budget" for r in rows),
                publication_ready=False, publication_note="Local evidence. Track audit and disclosure review separate.",
                by_variant=by_variant, groups=grouped, media=media)


def _cell(v):
    if v is None:
        return ""
    if type(v) is bool:
        return "true" if v else "false"
    if isinstance(v, (list, dict)):
        return dumps(v)
    if isinstance(v, str) and (v.lstrip().startswith(("=", "+", "-", "@")) or v.startswith(("\t", "\r", "\n"))):
        return "'"+v
    return v


def table(rows, run_id, *, detail=None):
    buf = io.StringIO(newline="")
    buf.write("\ufeff")
    writer = csv.writer(buf)
    axes = dimensions.AXES if any("dimensions" in r for r in rows) else ()
    v2 = bool(rows and "v2" in rows[0])
    columns = COLUMNS
    if v2:
        columns = ["functional" if k == "strict" else k for k in COLUMNS
                   if k not in ("fault", "feed_lift", "inserted_and_retained")]
    more = (["dimensions_version", "functional_status", *protocol_v2.GATES, "not_reached",
             "unknown_checks", "invalid_checks", "checks"] if v2 else [])
    if detail:
        more.extend(["episode_score", "task_score", "milli_score", *[a+"_score" for a in axes]])
    writer.writerow(columns + (["domain", *axes] if axes else []) + more)
    for row in rows:
        values = [_cell(run_id if k == "run_id" else row.get(k)) for k in columns]
        if axes:
            values.append(row["domain"])
            if v2:
                result = protocol_v2.public_result(row["task"], row["v2"])
                values.extend(result["groups"][k] for k in axes)
                values.extend([row["dimensions_version"], result["functional"],
                               *(result["groups"][k] for k in protocol_v2.GATES),
                               _cell(result["not_reached"]), _cell(result["unknown"]),
                               _cell(result["invalid"]), _cell(result["checks"])])
            else:
                flags = row["dimensions"]
                values.extend("N/A" if k not in flags else "unknown" if flags[k] is None
                              else _cell(flags[k]) for k in axes)
        if detail:
            e = detail["episodes"][row["episode_id"]]
            group = (detail["summary"]["scorecard"]["groups"][e["group_index"]]
                     if e["group_index"] is not None else {})
            task = group.get("by_task", {}).get(e["task"], {})
            values.extend([e["episode_score"], task.get("task_score"), group.get("milli_score"),
                           *[e["dimension_scores"][a] for a in axes]])
        writer.writerow(values)
    return buf.getvalue()
