"""Read-only structural, metadata and recording verification for a collection."""
import json
from pathlib import Path

from milli_eval.common import local, require, sha
from . import STATUSES
from .core import (
    EPISODE_FORMAT,
    EPISODE_KEYS,
    artifact_manifest,
    case_doc,
    collection_sha,
    dataset_doc,
    episode_row,
    index_doc,
    load_collection,
    policy_base,
    read_json,
    task_doc,
)

CAPTURE_FILES = frozenset(("observations.h5",))
EFFECTIVE_KEYS = frozenset((
    "posture", "control_hand", "active_sides", "mounted_sides", "cameras",
    "start", "action_dim", "resolution", "observation_hz", "image_stride",
    "image_hz", "horizon",
))
COUNT_KEYS = frozenset(("steps", "observations", "actions", "image_sets", "cameras"))


def _hex_digest(value):
    return isinstance(value, str) and len(value) == 64 and all(
        char in "0123456789abcdef" for char in value
    )


def _verify_error(folder, document):
    require((folder / "error.json").is_file(), "episode is missing error.json")
    error = read_json(folder / "error.json", "error.json")
    require(error.get("format") == "milli.collect.error/1", "error.json format mismatch")
    for key in ("type", "stage", "message"):
        require(isinstance(error.get(key), str), f"error.json {key} is invalid")
    require(error.get("traceback") is None or isinstance(error.get("traceback"), str),
            "error.json traceback is invalid")
    require(isinstance(document["error"], dict), "episode error metadata is missing")
    require(set(document["error"]) == {"type", "stage", "message"},
            "episode error summary fields are invalid")
    for key in ("type", "stage", "message"):
        require(document["error"][key] == error[key],
                f"episode/error.json mismatch for {key}")
    return error


def _verify_completed(folder, collection, task, case, episode, document):
    require(document["strict"] in (True, False), "completed episode needs a boolean strict flag")
    require(isinstance(document["fault"], str), "completed episode fault must be a string")
    require(type(document["steps"]) is int and document["steps"] > 0,
            "completed episode must contain at least one step")
    require(document["effective"] is not None, "completed episode needs effective metadata")
    effective = document["effective"]
    require(isinstance(effective, dict) and set(effective) == set(EFFECTIVE_KEYS),
            "effective metadata fields are invalid")
    require(isinstance(effective["posture"], str)
            and isinstance(effective["control_hand"], str)
            and isinstance(effective["start"], str),
            "effective posture, control hand and start must be strings")
    for key in ("active_sides", "mounted_sides", "cameras"):
        require(isinstance(effective[key], list)
                and all(isinstance(value, str) for value in effective[key]),
                f"effective {key} must be a list of strings")
    require(type(effective["action_dim"]) is int and effective["action_dim"] > 0,
            "effective action_dim must be positive")
    protocol = case["protocol"]
    if protocol["observation"] in ("rgb", "rgb_proprio"):
        require(effective["resolution"] == [protocol["width"], protocol["width"] * 3 // 4],
                "effective RGB resolution mismatch")
        require(effective["cameras"], "RGB episode must expose cameras")
        require(isinstance(effective["image_hz"], (int, float))
                and effective["image_hz"] == protocol["hz"] / protocol["stride"],
                "effective image_hz mismatch")
    else:
        require(effective["resolution"] is None, "non-RGB episode cannot have a resolution")
        require(effective["cameras"] == [], "non-RGB episode cannot expose cameras")
        require(effective["image_hz"] is None, "non-RGB episode cannot have image_hz")
    require(effective["observation_hz"] == protocol["hz"], "effective observation_hz mismatch")
    require(effective["image_stride"] == protocol["stride"], "effective image stride mismatch")
    require(type(effective["horizon"]) is int and effective["horizon"] >= 1,
            "effective horizon must be positive")
    if protocol["horizon"] is not None:
        require(effective["horizon"] == protocol["horizon"],
                "effective horizon differs from the frozen protocol")
    require(document["counts"]["steps"] == document["steps"],
            "episode count steps mismatch")
    verify_recording(folder, collection, task, case, episode, document)
    return document


def verify_recording(folder, collection, task, case, episode, document):
    """Validate the self-contained observations.h5 against episode metadata."""
    folder = Path(folder)
    path = folder / "observations.h5"
    require(path.is_file(), "episode is missing observations.h5")
    from runner.capture import (
        DENSE_FORMAT,
        ON_DEMAND,
        SPARSE_FORMAT,
        _array_hash,
        _fingerprint,
        packet,
        verify_sparse,
    )
    import h5py
    import numpy as np

    protocol = case["protocol"]
    effective = document["effective"]
    policy = document["policy"]
    require(effective is not None, "completed episode needs effective metadata")
    with h5py.File(path, "r", locking="best-effort") as f:
        fmt = f.attrs.get("format")
        require(fmt in (DENSE_FORMAT, SPARSE_FORMAT), "unsupported capture format")
        require(bool(f.attrs.get("complete")) is True, "capture is incomplete")
        require("data" in f, "capture is missing data group")
        data = f["data"]
        for name in ("observations", "images", "image_tick", "image_index", "query_tick",
                     "actions", "rewards", "terminated", "truncated"):
            require(name in data, f"capture is missing data/{name}")
        for prefix, names in (
            ("meta", ("launch", "interface", "events")),
            ("audit", ("report", "observation_digests")),
        ):
            require(prefix in f and all(name in f[prefix] for name in names),
                    f"capture is missing {prefix} metadata")
        require("strict" in f["audit"].attrs, "capture is missing strict metadata")

        actions = np.asarray(data["actions"][:])
        rewards = np.asarray(data["rewards"][:])
        n = len(actions)
        require(document["steps"] == n and n > 0, "capture steps mismatch")
        require(actions.shape[1:] == (effective["action_dim"],), "action shape mismatch")
        require(rewards.shape == (n,), "reward shape mismatch")
        require(actions.dtype.kind in "fiu" and np.isfinite(actions).all(),
                "non-finite action")
        require(rewards.dtype.kind in "fiu" and np.isfinite(rewards).all(),
                "non-finite reward")
        launch = json.loads(f["meta/launch"].asstr()[()])
        interface = json.loads(f["meta/interface"].asstr()[()])
        report = json.loads(f["audit/report"].asstr()[()])
        events = json.loads(f["meta/events"].asstr()[()])
        require(isinstance(launch, dict) and isinstance(interface, dict)
                and isinstance(report, dict) and isinstance(events, list),
                "capture metadata has an invalid type")
        digests = np.asarray(f["audit/observation_digests"][:]).astype("U64")
        require(len(digests) == n + 1, "observation digest count mismatch")
        require(bool(f["audit"].attrs["strict"]) is document["strict"],
                "capture strict mismatch")
        frames = int(len(data["image_tick"]))
        require(document["counts"]["steps"] == n, "episode count steps mismatch")
        require(document["counts"]["observations"] == n + 1, "observation count mismatch")
        require(document["counts"]["actions"] == n, "action count mismatch")
        require(document["counts"]["image_sets"] == frames, "image set count mismatch")
        require(document["counts"]["cameras"] == len(effective["cameras"]),
                "count cameras mismatch")

        require(interface.get("version") == collection["interface_version"],
                "interface version mismatch")
        require(interface.get("task_id") == task["catalog_id"]
                and interface.get("robot") == case["robot"],
                "interface task or robot mismatch")
        require(interface.get("profile") == protocol["observation"]
                and interface.get("action") == protocol["action"]
                and interface.get("hz") == protocol["hz"]
                and interface.get("chunk") == protocol["chunk"],
                "interface protocol mismatch")
        require(interface.get("horizon") == effective["horizon"], "interface horizon mismatch")
        require(interface.get("cameras") == effective["cameras"], "interface cameras mismatch")
        require(interface.get("control_hand") == effective["control_hand"]
                and interface.get("active_sides") == effective["active_sides"]
                and interface.get("mounted_sides") == effective["mounted_sides"]
                and interface.get("start") == effective["start"],
                "interface posture or arm metadata mismatch")
        require(isinstance(interface.get("low"), list) and isinstance(interface.get("high"), list)
                and len(interface["low"]) == len(interface["high"]) == effective["action_dim"],
                "interface action dimension mismatch")

        require(launch.get("seed") == episode["seed"], "launch seed mismatch")
        require(launch.get("revision") == collection["interface_version"],
                "launch interface revision mismatch")
        require(launch.get("capture") is True, "launch must record captures")
        require(launch.get("options") == protocol,
                "launch options differ from the frozen protocol")
        require(launch.get("control_hand") == interface["control_hand"],
                "launch control_hand mismatch")
        require(launch.get("posture") == effective["posture"], "launch posture mismatch")
        require(launch.get("method") == policy["agent"]
                and launch.get("label") == policy["label"]
                and launch.get("driver_sha256") == policy["driver_sha256"],
                "launch policy metadata mismatch")
        require(isinstance(launch.get("case"), dict)
                and launch["case"].get("task") == task["task_id"]
                and launch["case"].get("catalog_id") == task["catalog_id"]
                and launch["case"].get("domain") == task["domain"]
                and launch["case"].get("robot") == case["robot"],
                "launch case identity mismatch")

        require(report.get("seed") == episode["seed"], "report seed mismatch")
        require(report.get("steps") == document["steps"], "report steps mismatch")
        metrics = report.get("metrics")
        require(isinstance(metrics, dict) and metrics.get("strict") is document["strict"],
                "report strict mismatch")
        require((metrics.get("fault") or "") == document["fault"],
                "report fault mismatch")
        config = report.get("config")
        require(isinstance(config, dict), "report config is missing")
        layout = config.get("random_layout")
        require(isinstance(layout, dict) and layout.get("seed") == episode["seed"],
                "report layout seed mismatch")
        require(layout.get("posture", protocol["posture"]) == effective["posture"],
                "report layout posture mismatch")
        if isinstance(config.get("protocol"), dict):
            protocol_report = config["protocol"]
            require(protocol_report.get("observation") == protocol["observation"]
                    and protocol_report.get("command") == protocol["action"]
                    and protocol_report.get("hz") == protocol["hz"]
                    and protocol_report.get("maximum_chunk") == protocol["chunk"]
                    and protocol_report.get("stride") == protocol["stride"]
                    and protocol_report.get("samples") == protocol["samples"],
                    "report protocol mismatch")
        require(_array_hash(actions) == report.get("action_sha256"),
                "report action digest mismatch")
        require(_fingerprint(digests.tolist()) == report.get("observation_chain"),
                "report observation chain mismatch")
        require(data["query_tick"][:].tolist() == [event["tick"] for event in events],
                "query history mismatch")
        require(len(events) == report.get("queries"), "query count mismatch")

        require(set(effective["cameras"]) == set(data["images"]), "sensor set mismatch")
        require(len(data["image_index"]) == n + 1, "observation index length mismatch")
        require(all(len(values) == n + 1 for values in data["observations"].values()),
                "observation count mismatch")
        for name, values in data["observations"].items():
            if values.dtype.kind in "fc":
                require(np.isfinite(values[:]).all(),
                        f"non-finite observation: {name}")
        require(all(len(values) == frames for values in data["images"].values()),
                "inconsistent cameras")
        if fmt == SPARSE_FORMAT:
            require(f.attrs.get("stride") == protocol["stride"], "capture stride mismatch")
            require(launch.get("exposure_mode") == ON_DEMAND
                    and report.get("config", {}).get("exposure_mode") == ON_DEMAND,
                    "exposure mode mismatch")
            result_view = {
                "exposure_mode": ON_DEMAND,
                "steps": n,
                "cameras": list(effective["cameras"]),
                "recording": {
                    "action_count": n,
                    "observation_count": n + 1,
                    "image_sets": frames,
                    "cameras": list(effective["cameras"]),
                    "file": "observations.h5",
                },
                "action_sha256": report.get("action_sha256"),
                "observation_chain": report.get("observation_chain"),
            }
            verify_sparse(f, result_view, launch, report, events, digests)
        else:
            require("exposure_mode" not in launch
                    and "exposure_mode" not in report.get("config", {}),
                    "unexpected exposure mode")
            terminated = data["terminated"][:]
            truncated = data["truncated"][:]
            require(len(terminated) == len(truncated) == n
                    and terminated.dtype == truncated.dtype == np.dtype(bool)
                    and not terminated[:-1].any() and not truncated[:-1].any()
                    and bool(terminated[-1] or truncated[-1]),
                    "episode boundary")
            index = data["image_index"][:]
            if frames:
                require("exposure_s" in data["observations"], "missing exposure clock")
                times = data["observations"]["exposure_s"][:, 0]
                starts = np.flatnonzero(np.r_[True, np.diff(times) > 0])
                require(np.array_equal(starts, data["image_tick"][:])
                        and np.array_equal(
                            np.searchsorted(starts, np.arange(n + 1), side="right") - 1,
                            index,
                        ), "alignment")
                require(np.array_equal(times, times[starts][index]), "stale image")
            else:
                require(np.all(index == -1), "unexpected image")
            for i in range(n + 1):
                require(_fingerprint(packet(f, i)) == str(digests[i]),
                        "sensor readback " + str(i))
        if frames:
            resolution = effective["resolution"]
            require(isinstance(resolution, list) and len(resolution) == 2,
                    "effective RGB resolution is invalid")
            for name, values in data["images"].items():
                require(values.dtype == np.uint8 and values.ndim == 4
                        and values.shape[3] == 3 and len(values) == frames
                        and values.shape[1:3] == (resolution[1], resolution[0]),
                        f"invalid RGB exposures for {name}")
    return document


def _verify_episode(folder, collection, task, case, episode):
    document = read_json(folder / "episode.json", "episode.json")
    require(set(document) == set(EPISODE_KEYS), "episode.json fields are invalid")
    require(document["format"] == EPISODE_FORMAT, "episode.json format mismatch")
    expected = {
        "collection_sha256": collection_sha(collection),
        "task_id": task["task_id"],
        "catalog_id": task["catalog_id"],
        "domain": task["domain"],
        "task_catalog_version": collection["task_catalog_version"],
        "interface_version": collection["interface_version"],
        "robot": case["robot"],
        "case_id": case["case_id"],
        "case_sha256": case["case_sha256"],
        "episode_index": episode["index"],
        "directory": episode["directory"],
        "seed": episode["seed"],
        "protocol": case["protocol"],
    }
    for key, value in expected.items():
        require(document[key] == value, f"episode metadata mismatch for {key}")
    require(document["status"] in STATUSES, "unknown episode status")
    require(isinstance(document["policy"], dict)
            and set(document["policy"]) == set(policy_base(collection["policy"])) | {"driver_sha256"},
            "episode policy fields are invalid")
    for key, value in policy_base(collection["policy"]).items():
        require(document["policy"][key] == value, f"episode policy mismatch for {key}")
    driver = document["policy"]["driver_sha256"]
    require(driver is None or _hex_digest(driver), "invalid policy driver digest")
    require(isinstance(document["counts"], dict)
            and set(document["counts"]) == set(COUNT_KEYS)
            and all(type(value) is int and value >= 0 for value in document["counts"].values()),
            "episode counts are invalid")
    require(isinstance(document["artifacts"], list), "episode artifacts must be a list")
    for artifact in document["artifacts"]:
        require(isinstance(artifact, dict)
                and set(artifact) == {"path", "sha256", "bytes"}
                and isinstance(artifact["path"], str)
                and _hex_digest(artifact["sha256"])
                and type(artifact["bytes"]) is int and artifact["bytes"] >= 0,
                "episode artifact entry is invalid")

    actual_artifacts = artifact_manifest(folder)
    require(document["artifacts"] == actual_artifacts,
            "episode artifacts do not match their hashes or file list")
    paths = {entry["path"] for entry in actual_artifacts}

    if document["status"] == "completed":
        require("error.json" not in paths, "completed episode cannot contain error.json")
        require(paths == CAPTURE_FILES, "completed episode files are incomplete or unexpected")
        require(document["error"] is None, "completed episode cannot contain an error")
        _verify_completed(folder, collection, task, case, episode, document)
    else:
        require(paths >= {"error.json"}, "incomplete episode is missing error.json")
        require(document["strict"] is None and document["fault"] is None,
                "incomplete episode cannot claim a verdict")
        require(document["steps"] == 0, "incomplete episode steps must be zero")
        require(all(value == 0 for value in document["counts"].values()),
                "incomplete episode counts must be zero")
        error = _verify_error(folder, document)
        if document["status"] == "no_layout":
            require(error["type"] == "NoLayout", "no_layout episode must record NoLayout")
            require(paths == {"error.json"}, "no_layout episode should only contain error metadata")
            require(document["effective"] is None, "no_layout episode has no effective interface")
        else:
            require(document["effective"] is None, "incomplete episode cannot claim effective metadata")
    return document


def verify_dataset(root, *, allow_incomplete=False):
    root = Path(root).resolve(strict=True)
    collection = load_collection(root)
    require({path.name for path in root.iterdir() if not path.name.startswith(".")}
            == {"collection.json", "dataset.json", "tasks"},
            "unexpected dataset root layout")
    expected_task_names = {task["slug"] for task in collection["tasks"]}
    tasks_dir = local(root, "tasks")
    require(tasks_dir.is_dir() and not tasks_dir.is_symlink(), "missing tasks directory")
    require({path.name for path in tasks_dir.iterdir()} == expected_task_names,
            "unexpected task directories")

    indexes = {}
    counts = {key: 0 for key in ("planned", *STATUSES, "pending")}
    verified = []
    for task in collection["tasks"]:
        task_dir = local(root, f"tasks/{task['slug']}")
        require({path.name for path in task_dir.iterdir()} == {"task.json", "cases"},
                f"unexpected task layout: {task['slug']}")
        require(read_json(task_dir / "task.json", "task.json") == task_doc(collection, task),
                f"task.json mismatch: {task['slug']}")
        cases_dir = task_dir / "cases"
        require({path.name for path in cases_dir.iterdir()}
                == {case["slug"] for case in task["cases"]},
                f"unexpected case directories: {task['slug']}")
        for case in task["cases"]:
            case_dir = cases_dir / case["slug"]
            require({path.name for path in case_dir.iterdir()}
                    == {"case.json", "index.json", "episodes"},
                    f"unexpected case layout: {case['case_id']}")
            require(read_json(case_dir / "case.json", "case.json")
                    == case_doc(collection, task, case),
                    f"case.json mismatch: {case['case_id']}")
            episodes_dir = case_dir / "episodes"
            require(episodes_dir.is_dir() and not episodes_dir.is_symlink(),
                    f"missing episodes directory: {case['case_id']}")
            require(not (episodes_dir / ".staging").exists(),
                    f"stale staging directory remains: {case['case_id']}")
            planned_dirs = {episode["directory"] for episode in case["episodes"]}
            present = {path.name for path in episodes_dir.iterdir()}
            require(present <= planned_dirs, f"unexpected episode entries: {case['case_id']}")
            rows = []
            for episode in case["episodes"]:
                folder = episodes_dir / episode["directory"]
                if folder.exists():
                    require(folder.is_dir() and not folder.is_symlink(),
                            f"episode is not a directory: {folder}")
                    document = _verify_episode(folder, collection, task, case, episode)
                    rows.append(episode_row(
                        episode, document, sha(folder / "episode.json"),
                    ))
                    verified.append({
                        "task_id": task["task_id"],
                        "robot": case["robot"],
                        "episode_index": episode["index"],
                        "seed": episode["seed"],
                        "status": document["status"],
                    })
                else:
                    from .core import pending_row
                    rows.append(pending_row(episode))
            index = index_doc(collection, task, case, rows)
            require(read_json(case_dir / "index.json", "index.json") == index,
                    f"index.json mismatch: {case['case_id']}")
            indexes[(task["task_id"], case["robot"])] = index
            for key in counts:
                counts[key] += index["counts"][key]
    document = dataset_doc(collection, indexes)
    require(read_json(root / "dataset.json", "dataset.json") == document,
            "dataset.json mismatch")
    require({key: document["counts"][key] for key in counts} == counts,
            "dataset count totals mismatch")
    complete = counts["pending"] == 0
    require(complete or allow_incomplete,
            f"incomplete dataset: {counts['pending']} pending episode(s)")
    return {
        "verified": True,
        "complete": complete,
        "all_completed": counts["completed"] == counts["planned"],
        "collection_sha256": collection_sha(collection),
        "counts": counts,
        "episodes": verified,
    }
