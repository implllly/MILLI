"""Schemas, canonical names and derived indexes shared by collect commands."""
from contextlib import contextmanager
import csv
from functools import lru_cache
import hashlib
import json
import os
from pathlib import Path
import re

from milli_eval.common import ROOT, dumps, fingerprint, load, local, require, save, sha
from . import (
    CASE_FORMAT,
    DATASET_FORMAT,
    EPISODE_FORMAT,
    ERROR_FORMAT,
    INDEX_FORMAT,
    PLAN_FORMAT,
    STATUSES,
    TASK_FORMAT,
)

UINT32_MAX = 2**32 - 1
MAX_EPISODES = 100_000
MAX_WORKERS = 64

PROTOCOL_FIELDS = (
    "observation", "action", "hz", "horizon", "width", "samples", "stride",
    "chunk", "language", "views", "hand", "posture", "render_threads", "on_demand",
)

DEFAULT_PROTOCOL = {
    "observation": "rgb_proprio",
    "action": "joint",
    "hz": 20,
    "horizon": None,
    "width": 320,
    "samples": 4,
    "stride": 1,
    "chunk": 12,
    "language": "zh",
    "views": "mounted",
    "hand": "auto",
    "posture": None,
    "render_threads": 1,
    "on_demand": False,
}

POLICY_FIELDS = (
    "agent", "label", "plugins", "checkpoint", "checkpoint_sha256",
)

DEFAULT_POLICY = {
    "agent": None,
    "label": None,
    "plugins": None,
    "checkpoint": None,
    "checkpoint_sha256": None,
}

EPISODE_KEYS = (
    "format", "collection_sha256", "task_id", "catalog_id", "domain",
    "task_catalog_version", "interface_version", "robot", "case_id", "case_sha256",
    "episode_index", "directory", "seed", "status", "error", "strict", "fault", "steps",
    "protocol", "effective", "policy", "counts", "artifacts",
)
RETRY_BACKUP_PREFIX = ".retry-"


def _uint32(value, label):
    require(type(value) is int and 0 <= value <= UINT32_MAX,
            f"{label} must be an integer from 0 to {UINT32_MAX}")
    return value


def _positive_int(value, label, maximum=None):
    require(type(value) is int and value >= 1 and (maximum is None or value <= maximum),
            f"{label} must be a positive integer" +
            (f" no greater than {maximum}" if maximum is not None else ""))
    return value


@lru_cache(maxsize=1)
def task_catalog():
    """Map both canonical full IDs and public catalog IDs to one descriptor."""
    from milli_eval import dimensions

    full_by_number = {}
    path = ROOT / "runner/data/dimensions.csv"
    with path.open(encoding="utf-8-sig", newline="") as stream:
        for row in csv.DictReader(stream):
            full_by_number[int(row["task_number"])] = row["task_id"]

    result = {}
    for catalog_id, spec in dimensions.catalog().items():
        if spec["domain"] == "industrial":
            full_id = full_by_number[int(spec["native_id"])]
        else:
            full_id = str(spec["native_id"])
        result[catalog_id] = {
            "task_id": full_id,
            "catalog_id": catalog_id,
            "domain": spec["domain"],
            "robots": tuple(spec["robots"]),
        }
    return result


@lru_cache(maxsize=1)
def _industrial_task_metadata():
    stations = {}
    path = ROOT / "runner/data/dimensions.csv"
    with path.open(encoding="utf-8-sig", newline="") as stream:
        for row in csv.DictReader(stream):
            stations[row["task_id"]] = int(row["station"])
    starts = {}
    path = ROOT / "runner/data/index.csv"
    with path.open(encoding="utf-8-sig", newline="") as stream:
        for row in csv.DictReader(stream):
            starts.setdefault(row["task"], row["start"])
    return stations, starts


@lru_cache(maxsize=None)
def robot_sha256(robot):
    from engine.milli_robots import robot_digest

    return robot_digest(robot)


def resolve_task(name):
    require(isinstance(name, str) and name.strip() == name and name,
            "task must be a canonical full ID or catalog ID")
    for spec in task_catalog().values():
        if name in (spec["task_id"], spec["catalog_id"]):
            return dict(spec, robots=list(spec["robots"]))
    raise ValueError(f"unknown task: {name!r}")


def _slug(text, limit=48):
    clean = re.sub("[^a-z0-9]+", "-", text.lower()).strip("-")[:limit].rstrip("-")
    return (clean or "item") + "-" + hashlib.sha256(text.encode("utf-8")).hexdigest()[:10]


def task_slug(task):
    return _slug(task["task_id"])


def task_digest(task):
    return fingerprint({
        "task_id": task["task_id"],
        "catalog_id": task["catalog_id"],
        "domain": task["domain"],
    })


def case_digest(task, case):
    return fingerprint({
        "task_id": task["task_id"],
        "catalog_id": task["catalog_id"],
        "domain": task["domain"],
        "robot": case["robot"],
        "robot_sha256": case["robot_sha256"],
        "protocol": case["protocol"],
    })


def validate_agent(agent):
    require(isinstance(agent, str) and agent, "policy.agent must be a non-empty string")
    if agent in ("hold", "route"):
        return agent
    module, sep, name = agent.partition(":")
    require(bool(sep) and all(part.isidentifier() for part in [*module.split("."), name]),
            "policy.agent must be hold, route, or module:factory")
    return agent


def normalize_policy(raw, base_dir=None, *, require_plugins=True):
    require(isinstance(raw, dict), "policy must be a JSON object")
    unknown = set(raw) - set(POLICY_FIELDS)
    require(not unknown, f"unknown policy fields: {sorted(unknown)}")
    out = dict(DEFAULT_POLICY)
    out.update({key: raw[key] for key in POLICY_FIELDS if key in raw})
    validate_agent(out["agent"])
    if out["label"] is None:
        out["label"] = out["agent"]
    require(isinstance(out["label"], str) and 0 < len(out["label"]) <= 200,
            "policy.label must be a non-empty string of at most 200 characters")
    if out["plugins"] is not None:
        require(isinstance(out["plugins"], str) and out["plugins"],
                "policy.plugins must be a path string")
        path = Path(out["plugins"]).expanduser()
        if not path.is_absolute() and base_dir is not None:
            path = Path(base_dir) / path
        path = path.resolve()
        if require_plugins:
            require(path.is_dir(), f"policy plugins directory does not exist: {path}")
            out["plugins"] = str(path)
        else:
            require(isinstance(out["plugins"], str) and Path(out["plugins"]).is_absolute(),
                    "collection policy plugins path must be absolute")
    if out["checkpoint"] is not None:
        require(isinstance(out["checkpoint"], str) and out["checkpoint"],
                "policy.checkpoint must be a non-empty string")
    if out["checkpoint_sha256"] is not None:
        require(isinstance(out["checkpoint_sha256"], str)
                and bool(re.fullmatch("[a-f0-9]{64}", out["checkpoint_sha256"])),
                "policy.checkpoint_sha256 must be 64 lowercase hexadecimal characters")
    return out


def _validate_protocol_value(name, value):
    from engine.milli_robots.protocol import COMMANDS, CONTROL_HZ, OBSERVATIONS

    if name == "observation":
        require(value in OBSERVATIONS, f"protocol.observation must be one of {OBSERVATIONS}")
    elif name == "action":
        require(value in COMMANDS, f"protocol.action must be one of {COMMANDS}")
    elif name == "hz":
        require(type(value) is int and value in CONTROL_HZ,
                f"protocol.hz must be one of {CONTROL_HZ}")
    elif name == "horizon":
        require(value is None or (type(value) is int and value >= 1),
                "protocol.horizon must be null or a positive integer")
    elif name == "width":
        require(type(value) is int and 96 <= value <= 2048 and value % 16 == 0,
                "protocol.width must be a multiple of 16 from 96 to 2048")
    elif name == "samples":
        require(type(value) is int and 1 <= value <= 512,
                "protocol.samples must be an integer from 1 to 512")
    elif name == "stride":
        require(type(value) is int and value >= 1, "protocol.stride must be a positive integer")
    elif name == "chunk":
        require(type(value) is int and 1 <= value <= 64,
                "protocol.chunk must be an integer from 1 to 64")
    elif name == "language":
        require(value in ("zh", "en"), "protocol.language must be zh or en")
    elif name == "views":
        require(value in ("mounted", "active"), "protocol.views must be mounted or active")
    elif name == "hand":
        require(value in ("auto", "left", "right"), "protocol.hand must be auto, left or right")
    elif name == "posture":
        require(value in (None, "home", "ready", "handoff"),
                "protocol.posture must be null, home, ready or handoff")
    elif name == "render_threads":
        require(type(value) is int and 1 <= value <= 64,
                "protocol.render_threads must be an integer from 1 to 64")
    elif name == "on_demand":
        require(type(value) is bool, "protocol.on_demand must be a boolean")
    else:
        raise ValueError(f"unknown protocol field: {name}")
    return value


def merge_protocol(base, override):
    require(isinstance(override, dict), "protocol options must be a JSON object")
    unknown = set(override) - set(PROTOCOL_FIELDS)
    require(not unknown, f"unknown protocol fields: {sorted(unknown)}")
    result = dict(base)
    for key, value in override.items():
        result[key] = _validate_protocol_value(key, value)
    validate_protocol(result)
    return result


def validate_protocol(protocol, domain=None):
    require(isinstance(protocol, dict) and set(protocol) == set(PROTOCOL_FIELDS),
            "protocol must contain exactly the supported fields")
    for key in PROTOCOL_FIELDS:
        _validate_protocol_value(key, protocol[key])
    if protocol["on_demand"]:
        require(protocol["observation"] in ("rgb", "rgb_proprio"),
                "protocol.on_demand requires an RGB observation")
    if domain == "everyday":
        require(protocol["hand"] == "auto", "Everyday collection requires protocol.hand=auto")
        require(protocol["posture"] in (None, "home"),
                "Everyday collection requires protocol.posture=null or home")
    return protocol


def validate_task_protocol(task, robot, protocol):
    """Apply constraints that depend on the task and robot, not only the domain."""
    if task["domain"] != "industrial":
        return protocol
    stations, starts = _industrial_task_metadata()
    station = stations[task["task_id"]]
    start = starts[task["task_id"]]
    hand = protocol["hand"]
    if robot != "ac":
        require(hand == "auto", "only AC-One supports an explicit control hand")
    elif station > 5:
        require(hand == "auto",
                f"{task['task_id']} has no matching single-hand action interface")
    elif station == 4:
        require(hand in ("auto", "right"),
                f"{task['task_id']} only supports auto or right hand")
    postures = (None, "handoff") if start == "handoff" else (None, "home", "ready")
    require(protocol["posture"] in postures,
            f"allowed postures for {task['task_id']}: {postures}")
    return protocol


def base_protocol():
    return validate_protocol(dict(DEFAULT_PROTOCOL))


def collection_sha(collection):
    return fingerprint(collection)


def task_doc(collection, task):
    return {
        "format": TASK_FORMAT,
        "collection_sha256": collection_sha(collection),
        "task_id": task["task_id"],
        "catalog_id": task["catalog_id"],
        "domain": task["domain"],
        "slug": task["slug"],
        "task_sha256": task["task_sha256"],
        "cases": [
            {
                "case_id": case["case_id"],
                "robot": case["robot"],
                "slug": case["slug"],
                "case_sha256": case["case_sha256"],
                "path": f"cases/{case['slug']}",
            }
            for case in task["cases"]
        ],
    }


def case_doc(collection, task, case):
    return {
        "format": CASE_FORMAT,
        "collection_sha256": collection_sha(collection),
        "task_id": task["task_id"],
        "catalog_id": task["catalog_id"],
        "domain": task["domain"],
        "robot": case["robot"],
        "robot_sha256": case["robot_sha256"],
        "case_id": case["case_id"],
        "case_sha256": case["case_sha256"],
        "protocol": case["protocol"],
        "planned": len(case["episodes"]),
    }


def pending_row(episode):
    return {
        "index": episode["index"],
        "directory": episode["directory"],
        "seed": episode["seed"],
        "status": "pending",
        "episode_sha256": None,
        "strict": None,
        "fault": None,
        "steps": None,
        "error": None,
    }


def episode_row(episode, document, episode_sha):
    return {
        "index": episode["index"],
        "directory": episode["directory"],
        "seed": episode["seed"],
        "status": document["status"],
        "episode_sha256": episode_sha,
        "strict": document["strict"],
        "fault": document["fault"],
        "steps": document["steps"],
        "error": document["error"],
    }


def _counts(rows):
    counts = {"planned": len(rows)}
    for status in (*STATUSES, "pending"):
        counts[status] = sum(row["status"] == status for row in rows)
    return counts


def index_doc(collection, task, case, rows):
    require(len(rows) == len(case["episodes"]), "episode row count does not match plan")
    return {
        "format": INDEX_FORMAT,
        "collection_sha256": collection_sha(collection),
        "task_id": task["task_id"],
        "catalog_id": task["catalog_id"],
        "domain": task["domain"],
        "robot": case["robot"],
        "case_id": case["case_id"],
        "case_sha256": case["case_sha256"],
        "counts": _counts(rows),
        "episodes": rows,
    }


def dataset_doc(collection, indexes):
    tasks = []
    totals = {"tasks": len(collection["tasks"]), "cases": 0, "planned": 0}
    for status in (*STATUSES, "pending"):
        totals[status] = 0
    for task in collection["tasks"]:
        cases = []
        for case in task["cases"]:
            index = indexes[(task["task_id"], case["robot"])]
            cases.append({
                "case_id": case["case_id"],
                "robot": case["robot"],
                "slug": case["slug"],
                "case_sha256": case["case_sha256"],
                "path": f"tasks/{task['slug']}/cases/{case['slug']}",
                "index": f"tasks/{task['slug']}/cases/{case['slug']}/index.json",
                "counts": index["counts"],
            })
            totals["cases"] += 1
            for key in totals:
                if key in index["counts"]:
                    totals[key] += index["counts"][key]
        tasks.append({
            "task_id": task["task_id"],
            "catalog_id": task["catalog_id"],
            "domain": task["domain"],
            "slug": task["slug"],
            "task_sha256": task["task_sha256"],
            "path": f"tasks/{task['slug']}",
            "cases": cases,
        })
    return {
        "format": DATASET_FORMAT,
        "collection_sha256": collection_sha(collection),
        "name": collection["name"],
        "interface_version": collection["interface_version"],
        "task_catalog_version": collection["task_catalog_version"],
        "policy": collection["policy"],
        "counts": totals,
        "tasks": tasks,
    }


def find_task(collection, slug):
    matches = [task for task in collection["tasks"] if task["slug"] == slug]
    require(len(matches) == 1, f"unknown task slug in collection: {slug!r}")
    return matches[0]


def find_case(task, robot):
    matches = [case for case in task["cases"] if case["robot"] == robot]
    require(len(matches) == 1, f"unknown robot for task: {robot!r}")
    return matches[0]


def find_episode(case, index):
    matches = [episode for episode in case["episodes"] if episode["index"] == index]
    require(len(matches) == 1, f"unknown episode index: {index}")
    return matches[0]


def episode_relpath(task, case, episode):
    return (f"tasks/{task['slug']}/cases/{case['slug']}/episodes/"
            f"{episode['directory']}")


def retry_backup_path(final, pid, token):
    final = Path(final)
    return final.parent / f"{RETRY_BACKUP_PREFIX}{final.name}-{pid}-{token}"


def retry_backup_target(path):
    path = Path(path)
    if not path.name.startswith(RETRY_BACKUP_PREFIX):
        return None
    target, separator, _ = path.name[len(RETRY_BACKUP_PREFIX):].partition("-")
    require(separator and len(target) == 6 and target.isdigit(),
            f"invalid retry backup name: {path.name}")
    return target


def staging_relpath(task, case):
    return f"tasks/{task['slug']}/cases/{case['slug']}/episodes/.staging"


def require_exact_keys(document, keys, label):
    require(isinstance(document, dict) and set(document) == set(keys),
            f"{label} has unexpected or missing fields")


def policy_base(policy):
    return {key: policy.get(key) for key in POLICY_FIELDS}


def episode_document(collection, task, case, episode, *, status, policy, error=None,
                     strict=None, fault=None, steps=0, effective=None, counts=None,
                     artifacts=None):
    require(status in STATUSES, f"unknown episode status: {status!r}")
    require(error is None or isinstance(error, dict), "episode error must be an object or null")
    policy_value = dict(policy_base(collection["policy"]), driver_sha256=policy.get("driver_sha256"))
    require(set(policy_value) == set(POLICY_FIELDS) | {"driver_sha256"},
            "invalid episode policy metadata")
    zero = {"steps": 0, "observations": 0, "actions": 0, "image_sets": 0, "cameras": 0}
    return {
        "format": EPISODE_FORMAT,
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
        "status": status,
        "error": error,
        "strict": strict,
        "fault": fault,
        "steps": steps,
        "protocol": dict(case["protocol"]),
        "effective": effective,
        "policy": policy_value,
        "counts": dict(zero if counts is None else counts),
        "artifacts": list(artifacts or []),
    }


def artifact_manifest(folder):
    folder = Path(folder)
    result = []
    for path in sorted(folder.iterdir(), key=lambda item: item.name):
        if path.name == "episode.json":
            continue
        require(not path.is_symlink(), f"symlink in episode directory: {path.name}")
        require(path.is_file(), f"episode directory contains a nested entry: {path.name}")
        require(path.name not in (".attempt.json",) and not path.name.endswith(".partial"),
                f"unfinalized worker file remains: {path.name}")
        result.append({
            "path": path.name,
            "sha256": sha(path),
            "bytes": path.stat().st_size,
        })
    return result


def error_document(exc_type, stage, message, traceback_text=None):
    return {
        "format": ERROR_FORMAT,
        "type": str(exc_type),
        "stage": str(stage),
        "message": str(message)[:2000],
        "traceback": None if traceback_text is None else str(traceback_text)[-16000:],
    }


def save_episode(folder, document):
    require(set(document) == set(EPISODE_KEYS) or document.get("format") == EPISODE_FORMAT,
            "invalid episode document")
    save(Path(folder) / "episode.json", document)


def load_collection(root):
    document = load(local(root, "collection.json"))
    require(isinstance(document, dict) and document.get("format") == PLAN_FORMAT,
            "collection.json has an unsupported format")
    validate_collection(document)
    return document


def validate_collection(collection):
    require(isinstance(collection, dict) and set(collection) == {
        "format", "name", "interface_version", "task_catalog_version",
        "policy", "counts", "tasks",
    }, "collection.json fields are invalid")
    require(collection["format"] == PLAN_FORMAT, "collection.json format mismatch")
    require(isinstance(collection["name"], str) and collection["name"],
            "collection name must be non-empty")
    from engine.milli_robots.protocol import INTERFACE_VERSION
    from milli_eval import dimensions
    require(collection["interface_version"] == INTERFACE_VERSION,
            "collection interface version does not match this build")
    require(collection["task_catalog_version"] == dimensions.VERSION,
            "collection task catalog version does not match this build")
    policy = normalize_policy({
        key: collection["policy"].get(key) for key in POLICY_FIELDS
        if collection["policy"].get(key) is not None
    }, require_plugins=False)
    require(policy == collection["policy"], "collection policy metadata is invalid")
    require(isinstance(collection["tasks"], list) and collection["tasks"],
            "collection must contain at least one task")
    seen_tasks = set()
    seen_cases = set()
    seen_seeds = set()
    task_count = case_count = episode_count = 0
    for task in collection["tasks"]:
        require(isinstance(task, dict) and set(task) == {
            "task_id", "catalog_id", "domain", "slug", "task_sha256", "cases",
        }, "task entry fields are invalid")
        expected_task = resolve_task(task["task_id"])
        require(task["catalog_id"] == expected_task["catalog_id"]
                and task["domain"] == expected_task["domain"],
                f"task identity mismatch: {task['task_id']}")
        require(task["slug"] == task_slug(expected_task), "task slug mismatch")
        require(task["task_sha256"] == task_digest(expected_task), "task digest mismatch")
        require(task["task_id"] not in seen_tasks, f"duplicate task: {task['task_id']}")
        seen_tasks.add(task["task_id"])
        require(isinstance(task["cases"], list) and task["cases"],
                f"task has no cases: {task['task_id']}")
        task_count += 1
        for case in task["cases"]:
            require(isinstance(case, dict) and set(case) == {
                "case_id", "robot", "robot_sha256", "slug", "case_sha256", "protocol", "episodes",
            }, "case entry fields are invalid")
            require(case["robot"] in expected_task["robots"],
                    f"robot {case['robot']!r} is not registered for {task['task_id']}")
            require(case["slug"] == case["robot"], "case directory must equal the robot ID")
            require(case["case_id"] == f"{task['catalog_id']}/{case['robot']}",
                    "case ID mismatch")
            validate_protocol(case["protocol"], task["domain"])
            validate_task_protocol(expected_task, case["robot"], case["protocol"])
            require(case["robot_sha256"] == robot_sha256(case["robot"]),
                    f"robot digest mismatch for {case['robot']}")
            require(case["case_sha256"] == case_digest(expected_task, case),
                    "case digest mismatch")
            key = (task["task_id"], case["robot"])
            require(key not in seen_cases, f"duplicate case: {key}")
            seen_cases.add(key)
            require(isinstance(case["episodes"], list) and case["episodes"],
                    f"case has no episodes: {case['case_id']}")
            case_count += 1
            for expected_index, episode in enumerate(case["episodes"]):
                require(isinstance(episode, dict) and set(episode) == {
                    "index", "directory", "seed",
                }, "episode entry fields are invalid")
                require(episode["index"] == expected_index, "episode indexes are not contiguous")
                require(episode["directory"] == f"{expected_index:06d}",
                        "episode directory must be a six-digit index")
                seed = _uint32(episode["seed"], "episode seed")
                require(seed not in seen_seeds, f"duplicate seed: {seed}")
                seen_seeds.add(seed)
                episode_count += 1
    expected = {"tasks": task_count, "cases": case_count, "episodes": episode_count}
    require(collection["counts"] == expected, "collection counts do not match the plan")


@contextmanager
def dataset_lock(path):
    """Exclusive advisory lock held for the whole mutating collect command."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    handle = path.open("a+b")
    try:
        if os.name == "nt":
            import msvcrt
            handle.seek(0, os.SEEK_END)
            if handle.tell() == 0:
                handle.write(b"\0")
                handle.flush()
            handle.seek(0)
            try:
                msvcrt.locking(handle.fileno(), msvcrt.LK_NBLCK, 1)
            except OSError as exc:
                raise ValueError(f"another collect process holds the dataset lock: {path}") from exc
        else:
            import fcntl
            try:
                fcntl.flock(handle.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
            except OSError as exc:
                raise ValueError(f"another collect process holds the dataset lock: {path}") from exc
        yield
    finally:
        try:
            if os.name == "nt":
                import msvcrt
                handle.seek(0)
                msvcrt.locking(handle.fileno(), msvcrt.LK_UNLCK, 1)
            else:
                import fcntl
                fcntl.flock(handle.fileno(), fcntl.LOCK_UN)
        finally:
            handle.close()


def cleanup_partials(folder):
    folder = Path(folder)
    for path in folder.iterdir():
        if path.name.endswith(".partial") or path.name == ".attempt.json":
            require(path.is_file() and not path.is_symlink(),
                    f"unsafe temporary entry: {path.name}")
            path.unlink()


def remove_empty_staging(case_dir):
    staging = Path(case_dir) / "episodes/.staging"
    try:
        staging.rmdir()
    except OSError:
        pass


def read_json(path, label):
    try:
        value = load(path)
    except (OSError, ValueError) as exc:
        raise ValueError(f"invalid {label}: {exc}") from exc
    require(isinstance(value, dict), f"{label} must be a JSON object")
    return value


def write_json(path, value, label):
    try:
        save(path, value)
    except (OSError, ValueError) as exc:
        raise ValueError(f"cannot write {label}: {exc}") from exc


__all__ = [
    "CASE_FORMAT", "DATASET_FORMAT", "DEFAULT_POLICY", "DEFAULT_PROTOCOL",
    "EPISODE_FORMAT", "EPISODE_KEYS", "INDEX_FORMAT", "MAX_EPISODES", "MAX_WORKERS",
    "PLAN_FORMAT", "POLICY_FIELDS", "PROTOCOL_FIELDS", "TASK_FORMAT", "UINT32_MAX",
    "artifact_manifest", "base_protocol", "case_digest", "case_doc", "cleanup_partials",
    "collection_sha", "dataset_doc", "dataset_lock", "episode_document",
    "episode_relpath", "episode_row", "error_document", "find_case", "find_episode",
    "find_task", "index_doc", "load_collection", "merge_protocol", "normalize_policy",
    "pending_row", "policy_base", "read_json", "remove_empty_staging", "require_exact_keys",
    "resolve_task", "retry_backup_path", "retry_backup_target", "robot_sha256",
    "save_episode", "staging_relpath", "task_catalog", "task_digest",
    "task_doc", "task_slug", "validate_agent", "validate_collection", "validate_protocol",
    "validate_task_protocol", "write_json",
]
