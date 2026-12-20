"""Read-only evidence checks. A video cannot change the native verdict."""
from contextlib import ExitStack
import hashlib
import json

import h5py
import numpy as np

from engine.milli_robots import robot_digest
from engine.milli_robots.protocol import INTERFACE_VERSION
from runner import milli
from runner.capture import DENSE_FORMAT, ON_DEMAND, SPARSE_FORMAT, sparse_layout, verify_sparse

from . import STATE_FORMAT
from .capture import METER_TASKS, integration, poses
from .common import TASKS, load, local, require, require_names, sha, task_name
from .video import micros, rgb_hash, SECOND


def evidence_files(raw):
    require(raw.is_dir(), "missing raw episode")
    files = {}
    for path in sorted(raw.iterdir()):
        if path.name == "frames" and path.is_dir() and not path.is_symlink():
            continue  # Optional PNGs from 'milli frames' are derived, never an input.
        if path.name == "audit.json" and path.is_file() and not path.is_symlink():
            continue  # Native score checks this optional, separately supplied receipt.
        require(not path.is_symlink() and path.is_file(), "unsupported evidence path")
        files[path.name] = sha(path)
    return files


def v2_metrics(raw, files, task, metrics):
    """Add only registered, hash-bound terminal readings to a private scoring copy."""
    if task not in METER_TASKS or "states.h5" not in files:
        return metrics
    result = load(local(raw, "result.json"))
    rec = result.get("recording", {})
    meta = rec.get("states", {})
    if not meta:
        return metrics
    require(meta["file"] == "states.h5" and meta["format"] == STATE_FORMAT and
            files["states.h5"] == meta["sha256"], "meter state checksum mismatch")
    with h5py.File(local(raw, "states.h5"), "r") as stream:
        a = stream.attrs
        if "meter_v2" not in a:
            return metrics
        require(task_name(result["case"]) == task and a["format"] == STATE_FORMAT and a["complete"] and
                a["episode_sha256"] == result["archive"] == files["episode.npz"] and
                a["observation_sha256"] == rec["sha256"] == files["observations.h5"] and
                a["model_sha256"] == meta["model_sha256"] and a["count"] == meta["count"],
                "unbound supplementary meter")
        data = json.loads(a["meter_v2"])
    detail = metrics.get("detail", {})
    extra = data["detail"]
    require(data["task"] == task and isinstance(extra, dict) and not detail.keys() & extra.keys(),
            "wrong or conflicting supplementary meter")
    if task == "rj45":
        fields = {"min_depth_mm", "max_depth_mm", "tab_abs_deg", "tab_min_deg"}
        # Legacy tapes lack the two pull extrema. Solver telemetry is optional
        # and does not establish either seating or retention.
        pull = {"service_min_x", "pull_wrong_max"}
        seating = extra.get("seating")
        flags = {"solver_warning"}
        require(set(extra) <= {"seating", "solver_limit"} | flags | pull and
                isinstance(seating, dict) and set(seating) == fields and
                all(type(x) in (int, float) and np.isfinite(x) for x in seating.values()) and
                (not pull.intersection(extra) or pull <= extra.keys() and
                 all(type(extra[k]) in (int, float) and np.isfinite(extra[k]) for k in pull)),
                "invalid RJ45 meter")
        if "solver_limit" in extra and (type(extra["solver_limit"]) is not int or extra["solver_limit"] <= 0):
            extra["solver_limit"] = None
    else:
        flags = {"solver_ok", "overlap_ok"} if task in TASKS[26:30] else {"solver_ok"}
        require(set(extra) <= flags, "invalid solver meter")
    # Keep malformed telemetry unknown in the private projection. The
    # original values remain available in the hash-bound state archive.
    for key in flags.intersection(extra):
        if type(extra[key]) is not bool:
            extra[key] = None
    return {**metrics, "detail": {**detail, **extra}}


def native(raw, job, files):
    r = load(local(raw, "result.json"))
    p = load(local(raw, "report.json"))
    case = r["case"]
    kind = "life" if case["key"].startswith("life/") else "random" if "layout_sha" in r else "fixed"
    require(kind == job["track"] and job["task"] == task_name(case)
            and case["arm"] == job["robot"], "plan and case disagree")
    if kind == "fixed":
        require(job["case_key"] == case["key"], "incorrect registered case")
    else:
        require(r["seed"] == job["seed"] == p["seed"], "incorrect seed")
        layout = load(local(raw, "layout.json"))
        require(layout.get("seed", r["seed"]) == r["seed"] and layout.get("arm", case["arm"]) == case["arm"],
                "layout and launch disagree")
        if kind == "random":
            require(layout["number"] == case["number"] and layout["posture"] == r["posture"],
                    "layout and task disagree")
    declared = job.get("declared", {})
    if "unified_plan_sha256" in job:
        require(r["budget"] == "full-budget", "unified plan requires full budget")
    if "visual_profile" in declared:
        require(r.get("visual_profile", "legacy") == declared["visual_profile"],
                "visual profile differs from frozen plan")
    mode = r.get("exposure_mode")
    require(mode in (None, ON_DEMAND) and
            declared.get("on_demand", False) is (mode == ON_DEMAND),
            "declared exposure mode mismatch")
    for key, actual in (("agent", r["method"]), ("label", r.get("label")), ("hand", r.get("hand")),
                        ("posture", r.get("posture")), ("views", r.get("views")), ("split", case.get("split"))):
        if key in declared:
            require(declared[key] == actual, "declared "+key+" mismatch")
    for key in ("action", "hz", "language", "width", "samples", "chunk", "stride", "threads", "observation"):
        if key in declared:
            field = {"action": "command", "chunk": "maximum_chunk", "threads": "render_threads"}.get(key, key)
            require(declared[key] == r["options"][field], "declared "+key+" mismatch")
    if declared.get("frames"):
        require(r["options"]["horizon"] == declared["frames"] and r["budget"] == "diagnostic",
                "declared diagnostic budget mismatch")
    require(r["launch_sha"] == files["launch.json"] and r["interface_sha"] == files["interface.json"]
            and r["archive"] == files["episode.npz"], "raw evidence checksum mismatch")
    for field, name in (("trace_sha", "trace.npz"), ("layout_sha", "layout.json")):
        if field in r:
            require(r[field] == files[name], "modified "+name)
    if r.get("forces"):
        require(r["forces"]["sha"] == files["forces.npz"] and
                r["forces"]["profile_sha"] == files["profile.json"], "force data mismatch")
    tag = load(local(raw, "launch.json"))
    require(all(r[k] == v for k, v in tag.items()), "launch and result disagree")
    interface = load(local(raw, "interface.json"))
    require(interface["version"] == tag["revision"] == INTERFACE_VERSION and
            interface["arm"] == job["robot"] and interface["task_id"] == job["task"] and
            interface["calibration"]["robot_sha256"] == robot_digest(job["robot"]) and
            interface["control_hand"] == tag["control_hand"] and interface["cameras"] == r["cameras"],
            "robot interface or installed model differs from launch")
    require(tag["runner"] == milli.CORE_VERSION and tag["build"] == milli.BUILD
            and tag["release"] == milli.sha(milli.HERE / "inventory.json"), "different runner release")
    require(mode == tag.get("exposure_mode") == p.get("config", {}).get("exposure_mode"),
            "inconsistent exposure mode")
    if mode == ON_DEMAND:
        rec = r["recording"]
        require(tag["capture"] is True and rec["file"] == "observations.h5" and
                files["observations.h5"] == rec["sha256"], "missing or changed sparse recording")
    with np.load(local(raw, "episode.npz"), allow_pickle=False) as archive:
        require(json.loads(str(archive["report"])) == p, "report and archived report disagree")
        require(len(archive["actions"]) == r["steps"] == p["steps"] == len(archive["observations"])-1,
                "action count mismatch")
        require(len(archive["rewards"]) == r["steps"] and
                archive["rewards"][-1] == r["terminal_reward"], "reward mismatch")
        actions = np.ascontiguousarray(archive["actions"])
        h = hashlib.sha256(str((actions.shape, actions.dtype.str)).encode())
        h.update(actions.tobytes())
        require(h.hexdigest() == p["action_sha256"], "action digest mismatch")
        observations = archive["observations"].tolist()
        require(hashlib.sha256(json.dumps(observations).encode()).hexdigest() == p["observation_chain"],
                "observation chain mismatch")
        events = json.loads(str(archive["events"]))
        require(all(0 <= event["tick"] < len(actions) and observations[event["tick"]] == event["hash"]
                    for event in events), "policy query changed")
        require(len(events) == p["queries"], "request count mismatch")
    m = p["metrics"]
    verdict = m["strict"]
    require(type(verdict) is bool and r["strict"] is verdict, "incorrect native verdict")
    fault = m.get("fault") or ""
    require(r["action_sha256"] == p["action_sha256"] and r["observation_chain"] == p["observation_chain"]
            and r["fault"] == fault, "result and report disagree")
    if kind == "life":
        stop = r["steps"]-int(m["fault"] == "unreachable_pose")
        hz = r["options"]["hz"]
        require(m["success"] is verdict and not (verdict and m["fault"]) and
                m["elapsed_s"] == r["recorded_seconds"] == stop/hz and
                m["ticks"] == stop*round(1./(hz*m["dt"])),
                "inconsistent Everyday episode")
        with np.load(local(raw, "trace.npz"), allow_pickle=False) as trace:
            require(str(trace["fault"]) == m["fault"] and np.array_equal(actions, trace["actions"]) and
                    np.array_equal(trace["time"], np.minimum(np.arange(r["steps"]+1), stop)/hz),
                    "trace and actions disagree")
            if m["fault"]:
                states = trace["qpos"]
                require(m["fault"] == "unreachable_pose" and r["terminal_reward"] == -1 and
                        np.array_equal(states[-1], states[-2]) and
                        (mode == ON_DEMAND or observations[-1] == observations[-2]),
                        "unreachable command changed final state")
    else:
        checks = (m.get("detail") or {}).get("checks") or {}
        require(r.get("observed_checks", {}) == checks and
                r["failed"] == [k for k, v in checks.items() if not v] and
                all(r.get(k) == m.get(k) for k in ("feed_lift", "inserted_and_retained")),
                "inconsistent task checks")
    return r, p, events


def check_times(times):
    # An unreachable command may terminate without advancing physics. Only the
    # final (post-command) timestamp can coincide with a previous observation.
    require(len(times) >= 2 and times[0] == 0 and times[-1] >= times[-2] and
            all(a < b for a, b in zip(times, times[1:-1])), "invalid simulation clock")


def frame_ticks(times, fps):
    """All times are integer microseconds. Do not interpolate or invent a terminal interval."""
    check_times(times)
    require(1 <= fps <= 60, "invalid frame rate")
    if times[-1] == 0:
        return [0]
    ticks = []
    i = 0
    for k in range((times[-1]*fps + SECOND-1)//SECOND):
        target = round(k * SECOND / fps)
        while i+1 < len(times)-1 and times[i+1] <= target:
            i += 1
        if not ticks or i != ticks[-1]:
            ticks.append(i)
    return ticks


class Evidence(ExitStack):
    """Open validated HDF5 sidecars without importing a policy or resetting any environment."""

    on_demand = False

    def read(self, raw, r, p, events, files, old_views=None):
        rec = r["recording"]
        require(rec["file"] == "observations.h5" and files["observations.h5"] == rec["sha256"],
                "observations checksum mismatch")
        f = self.enter_context(h5py.File(local(raw, rec["file"]), "r"))
        self.on_demand = r.get("exposure_mode") == ON_DEMAND
        expected_format = SPARSE_FORMAT if self.on_demand else DENSE_FORMAT
        require(f.attrs["format"] == expected_format and f.attrs["complete"] and
                f["audit"].attrs["episode_sha256"] == r["archive"] and
                bool(f["audit"].attrs["strict"]) == r["strict"] and
                json.loads(f["audit/report"][()]) == p and json.loads(f["meta/events"][()]) == events,
                "observation archive mismatch")
        launch = load(local(raw, "launch.json"))
        require(json.loads(f["meta/launch"][()]) == launch, "launch binding mismatch")
        with np.load(local(raw, "episode.npz"), allow_pickle=False) as archive:
            require(np.array_equal(archive["actions"], f["data/actions"][:]) and
                    np.array_equal(archive["rewards"], f["data/rewards"][:]) and
                    np.array_equal(archive["observations"].astype("S64"), f["audit/observation_digests"][:]),
                    "sensor stream and trajectory disagree")
            if self.on_demand:
                verify_sparse(f, r, launch, p, events, archive["observations"])
        self.data = data = f["data"]
        self.states = None
        self.clock = data["observations/time_s"][:, 0]
        self.times = [micros(t-self.clock[0]) for t in self.clock]
        n = len(self.times)
        require(n == r["steps"]+1 == rec["observation_count"] and
                data["query_tick"][:].tolist() == [v["tick"] for v in events],
                "observation/request coverage mismatch")
        check_times(self.times)
        self.duration = self.times[-1]
        self.available = require_names(rec["cameras"])
        require(set(self.available) == set(data["images"]) == set(r["cameras"]), "camera list mismatch")
        if self.on_demand:
            recorded = [dict(tick=v["tick"], deliveries=v["deliveries"]) for v in events]
        if "states" in rec:
            meta = rec["states"]
            require(meta["file"] == "states.h5" and meta["format"] == STATE_FORMAT and
                    files["states.h5"] == meta["sha256"], "state checksum mismatch")
            self.states = s = self.enter_context(h5py.File(local(raw, meta["file"]), "r"))
            a = s.attrs
            require(a["format"] == STATE_FORMAT and a["complete"] and
                    a["episode_sha256"] == r["archive"] and a["observation_sha256"] == rec["sha256"] and
                    n == a["count"] == meta["count"] == len(s["state"]) == len(s["sha256"])
                    == len(s["poses_sha256"]) and a["model_sha256"] == meta["model_sha256"] and
                    np.array_equal(self.clock, s["time_s"][:]), "unbound state trace")
            self.allowed = require_names(json.loads(a["allowed"]))
            calls = json.loads(s["requests"][()])
            if self.on_demand:
                require(calls == recorded, "policy delivery history mismatch")
            self.boundary = "policy_api"
        elif self.on_demand:
            self.allowed = self.available
            self.boundary = "policy_api"
            calls = recorded
        else:
            self.allowed = require_names(old_views or [])
            self.boundary = ("declared_legacy" if old_views is not None else
                             "unknown" if self.available else "no_rgb")
            index = data["image_index"][:]
            calls = [dict(tick=v["tick"], deliveries=[dict(
                role="declared", cameras=list(self.allowed) if index[v["tick"]] >= 0 else [])])
                for v in events]
        self.requests(calls)
        self.ended = "terminated" if data["terminated"][-1] else "truncated" if data["truncated"][-1] else None
        require(self.ended, "missing terminal marker")
        return self

    def partial(self, raw, files):
        meta = load(local(raw, "partial.json"))
        require(meta["states"] == files["states.h5.partial"] and
                meta["observations"] == files["observations.h5.partial"], "modified interrupted episode")
        self.states = s = self.enter_context(h5py.File(local(raw, "states.h5.partial"), "r"))
        f = self.enter_context(h5py.File(local(raw, "observations.h5.partial"), "r"))
        self.data = f["data"]
        require(f.attrs["format"] in (DENSE_FORMAT, SPARSE_FORMAT) and not f.attrs["complete"],
                "invalid interrupted stream")
        self.on_demand = f.attrs["format"] == SPARSE_FORMAT
        if self.on_demand:
            sparse_layout(f)
        self.available = require_names(meta["cameras"])
        require(set(self.available) == set(self.data["images"]), "partial camera mismatch")
        self.allowed = require_names(json.loads(s.attrs["allowed"]))
        self.boundary = "policy_api"
        self.clock = self.data["observations/time_s"][:, 0]
        require(not s.attrs["complete"] and len(self.clock) == meta["count"] == len(s["state"])
                and np.array_equal(self.clock, s["time_s"][:]), "partial clocks disagree")
        self.times = [micros(t-self.clock[0]) for t in self.clock]
        self.duration = self.times[-1]
        self.requests([c for c in json.loads(s["partial_requests"][()]) if c["tick"] < meta["count"]-1])
        self.ended = "interrupted"
        return self

    def requests(self, calls):
        d = self.data
        require(set(self.allowed) <= set(self.available) and
                [c["tick"] for c in calls] == d["query_tick"][:].tolist(), "input boundary mismatch")
        self.queries, self.frames = [], {}
        indices = d["image_index"][:]
        ticks = d["image_tick"][:]
        exposure = d["observations/exposure_s"][:, 0] if self.available else None
        require(len(indices) == len(self.times) and all(len(d["images"][k]) == len(ticks)
                for k in self.available), "missing RGB exposure")
        last = -1
        seen = {}
        receipts = self.on_demand or (
            self.states is not None and self.states.attrs.get("receipts") == "rgb-sha256/1")
        for q, call in enumerate(calls):
            t = call["tick"]
            require(type(t) is int and last < t < len(self.times)-1 and call["deliveries"], "invalid query tick")
            last = t
            used = []
            for delivery in call["deliveries"]:
                names = require_names(delivery["cameras"])
                require(set(names) <= set(self.allowed), "unapproved camera")
                if self.on_demand:
                    require(set(delivery["rgb_sha256"]) == set(names), "camera receipt set mismatch")
                used.extend(k for k in names if k not in used)
            request = dict(query_id=q, tick=t, time_us=self.times[t], deliveries=call["deliveries"],
                           cameras=used, model_enabled=None)
            if used:
                frame = int(indices[t])
                require(0 <= frame < len(ticks), "requested image missing")
                source = int(ticks[frame])
                require(0 <= source <= t and (self.on_demand or indices[source] == frame)
                        and exposure[t] == exposure[source]
                        and (frame+1 == len(ticks) or ticks[frame+1] > t), "bad exposure index")
                request.update(source_tick=source, frame_ref=frame, exposure_us=micros(exposure[t]-self.clock[0]))
                for name in used:
                    if receipts:
                        if (name, frame) not in seen:
                            seen[name, frame] = rgb_hash(d["images"][name][frame])
                        for delivery in call["deliveries"]:
                            if name in delivery["cameras"]:
                                require(delivery["rgb_sha256"][name] == seen[name, frame],
                                        "camera receipt does not match original RGB")
                    self.frames.setdefault(name, []).append(request)
            self.queries.append(request)

    def images(self, camera):
        ds = self.data["images"][camera]
        for req in self.frames[camera]:
            yield ds[req["frame_ref"]]


class Scene:
    """Restore each snapshot independently. Never integrate, call a policy or apply actions."""
    def __init__(self, evidence):
        import mujoco as mj
        self.mj = mj
        self.s = s = evidence.states
        require(s is not None and s.attrs["mujoco"] == mj.__version__, "MuJoCo build mismatch")
        self.mask = int(mj.mjtState.mjSTATE_INTEGRATION)
        require(int(s.attrs["mask"]) == self.mask, "incomplete state specification")
        model = s["model"][:].tobytes()
        require(hashlib.sha256(model).hexdigest() == s.attrs["model_sha256"], "incorrect model bytes")
        self.m = m = mj.MjModel.from_binary_path("model.mjb", assets={"model.mjb": model})
        self.d = mj.MjData(m)
        self.base_sizes = m.geom_size.copy()
        self.geometry = s.get("geometry")
        require(s["state"].shape[1] == mj.mj_stateSize(m, self.mask), "state width mismatch")
        self.records = []
        self.times = evidence.times

    def restore(self, i, *, for_view=False):
        m, d = self.m, self.d
        extra = {}
        if self.geometry is not None:
            m.geom_size[:] = self.base_sizes
            if str(i) in self.geometry:
                patch = self.geometry[str(i)][:]
                idx = patch["index"]
                require(np.all((idx >= 0) & (idx < m.ngeom)) and np.all(np.diff(idx) > 0)
                        and np.isfinite(patch["size"]).all(), "invalid geometry patch")
                m.geom_size[idx] = patch["size"]
            extra["geom_size_sha256"] = hashlib.sha256(m.geom_size.tobytes()).hexdigest()
            if "size_sha256" in self.s:
                require(extra["geom_size_sha256"] == self.s["size_sha256"][i].decode(),
                        f"geometry mismatch at tick {i}")
        state = self.s["state"][i]
        h = hashlib.sha256(state.tobytes()).hexdigest()
        require(h == self.s["sha256"][i].decode(), f"state digest mismatch at tick {i}")
        pose = poses(m, d, state, self.mask)
        require(pose == self.s["poses_sha256"][i].decode() and
                integration(m, d, self.mask).tobytes() == state.tobytes(), f"pose mismatch at tick {i}")
        if for_view:
            self.mj.mj_fwdPosition(m, d)
            digest = hashlib.sha256(d.xpos.tobytes())
            digest.update(d.xquat.tobytes())
            require(digest.hexdigest() == pose and integration(m, d, self.mask).tobytes() == state.tobytes(),
                    f"view changed physical state at tick {i}")
        return dict(tick=i, time_us=self.times[i], physics_time_s=float(d.time), state_sha256=h,
                    poses_sha256=pose, **extra)

    def validate(self):
        self.records = [self.restore(i) for i in range(len(self.times))]
        return self.records
