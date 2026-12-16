"""One read-only episode at a time. Cache only committed, source-bound assets."""
import sys
import traceback

from .common import fingerprint, load, local, require, save, sha
from .evidence import Evidence, Scene, frame_ticks
from .video import encode, presentation_tail, rgb_hash, verify_file


def compact(info):
    return {k: v for k, v in info.items() if k not in ("pts_us", "source_rgb_sha256", "ticks")}


def paths(root, eid):
    return local(root, "records/traces/"+eid), "videos/global/"+eid+".mp4", "videos/inputs/"+eid+"/"


def check_clock(info, pts, end):
    require(info["offset_us"] == pts[0] and info["pts_us"] == [v-pts[0] for v in pts]
            and info.get("display_tail_us", 0) == presentation_tail(pts, end)
            and info["duration_us"] == end-pts[0]+presentation_tail(pts, end), "media timeline mismatch")


def assemble(root, job, cfg, ev, files, mode):
    """make may encode. report and verify never run a renderer or change a video."""
    from .view import camera, render, review_backend
    eid = job["episode_id"]
    folder, panorama, inputs = paths(root, eid)
    terminal = f"records/traces/{eid}/terminal.png"
    last = local(root, terminal)
    binding = fingerprint(dict(format="milli.media/1", episode=job, evidence=files, config=cfg))
    entries, errors, states = {}, [], []
    cache = local(folder, "assets.json")
    old = {}
    if cache.is_file():
        try:
            doc = load(cache)
            require(doc["binding"] == binding, "original evidence or settings changed")
            old = doc["assets"]
        except (KeyError, ValueError):
            if mode != "make":
                raise

    def get(key, path, build, validate):
        nonlocal states
        target = local(root, path)
        try:
            if key in old:
                try:
                    item = old[key]
                    require(item["path"] == path, "misplaced video")
                    verify_file(target, item, decode=mode == "verify")
                    validate(item)
                    entries[key] = item
                    return compact(item)
                except (OSError, KeyError, ValueError):
                    if mode != "make":
                        raise
            if mode == "make":
                item = build(target)
                item["path"] = path
                entries[key] = item
                save(cache, dict(binding=binding, assets={**old, **entries}))
                return compact(item)
        except Exception:
            if mode == "verify":
                raise
            traceback.print_exc(file=sys.stderr)
        errors.append(key)
        return None

    def panorama_build(path):
        nonlocal states
        info, states = render(ev, job, cfg, path, last)
        info.update(terminal=terminal)
        return info

    def panorama_check(info):
        nonlocal states
        ticks = frame_ticks(ev.times, cfg["fps"])
        scene = Scene(ev)
        states = scene.validate()
        require(info["role"] == "review_only" and info["origin"] == "recorded_integration" and
                info["verified_states"] == len(states) and info["ticks"] == ticks and
                info["model_sha256"] == ev.states.attrs["model_sha256"] and
                info["renderer"] == review_backend(ev, cfg) and
                info["mujoco"] == ev.states.attrs["mujoco"] and
                info["camera"] == camera(scene, job["robot"], cfg["width"]) and
                [info["active_width"], info["active_height"]] == info["camera"]["resolution"] and
                info["terminal"] == terminal and sha(last) == info["terminal_sha256"],
                "review evidence mismatch")
        check_clock(info, [ev.times[i] for i in ticks], ev.duration)

    review = None
    if ev.states is not None:
        review = get("global", panorama, panorama_build, panorama_check)
    else:
        errors.append("no_recorded_state")
    views = {}
    for name, requests in ev.frames.items():
        pts = [q["time_us"] for q in requests]

        def make_input(path):
            info = encode(path, pts, ev.duration, ev.images(name), threads=cfg["threads"])
            info.update(role="policy_input", camera=name, origin=ev.boundary)
            return info

        def check_input(info):
            check_clock(info, pts, ev.duration)
            require(info["role"] == "policy_input" and info["camera"] == name and
                    info["origin"] == ev.boundary, "input binding mismatch")
            if mode == "verify":
                require(info["source_rgb_sha256"] == [rgb_hash(rgb) for rgb in ev.images(name)],
                        "source image mismatch")
        data = get("input_"+name, inputs+name+".mp4", make_input, check_input)
        if data:
            views[name] = data

    if ev.boundary == "unknown":
        errors.append("unknown_inputs")
    if ev.ended == "interrupted":
        errors.append("interrupted")
    if mode == "make":
        save(cache, dict(binding=binding, assets=entries))
    timeline = dict(format="milli.timeline/1", episode_id=eid, binding=binding,
                    duration_us=ev.duration, queries=ev.queries, states=states)
    tpath = local(folder, "timeline.json")
    if mode == "verify":
        require(load(tpath) == timeline and set(entries) == set(old), "inconsistent frame evidence")
    else:
        save(tpath, timeline)
    return dict(global_video=review, inputs=views, missing=errors, boundary=ev.boundary,
                available_cameras=list(ev.available), allowed_cameras=list(ev.allowed),
                input_cameras=list(ev.frames) if ev.boundary != "unknown" else None,
                terminal_reason=ev.ended, duration_us=ev.duration, timeline=tpath.relative_to(root).as_posix(),
                timeline_sha256=sha(tpath), assets=cache.relative_to(root).as_posix() if cache.exists() else None,
                assets_sha256=sha(cache) if cache.exists() else None,
                queries=[[q["time_us"], q["tick"], q.get("exposure_us"), q["cameras"]] for q in ev.queries])


def collect(root, job, cfg, files, raw, mode, native=None):
    with Evidence() as ev:
        if native is None:
            ev.partial(raw, files)
        else:
            ev.read(raw, *native, files, job.get("legacy_cameras"))
            expected = job.get("declared", {}).get("input_cameras")
            if expected is not None:
                if isinstance(expected, str):
                    expected = expected.split(",") if expected != "none" else []
                require(ev.allowed == tuple(expected), "declared input cameras differ from delivery boundary")
        return assemble(root, job, cfg, ev, files, mode)
