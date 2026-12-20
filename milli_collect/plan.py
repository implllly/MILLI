"""Freeze a batch collection request into a deterministic task/case/episode plan."""
import os
from pathlib import Path
import secrets
import shutil
import tempfile

from milli_eval.common import load, require, save
from milli_eval import dimensions
from engine.milli_robots.protocol import INTERFACE_VERSION
from . import CONFIG_FORMAT, PLAN_FORMAT, STATUSES
from .core import (
    MAX_EPISODES,
    UINT32_MAX,
    base_protocol,
    case_digest,
    case_doc,
    collection_sha,
    dataset_doc,
    index_doc,
    merge_protocol,
    normalize_policy,
    pending_row,
    robot_sha256,
    resolve_task,
    task_digest,
    task_doc,
    task_slug,
    validate_collection,
    validate_protocol,
    validate_task_protocol,
)


def _slots(case_config):
    require(isinstance(case_config, dict), "each case must be a JSON object")
    unknown = set(case_config) - {"robot", "episodes", "seeds", "seed_start", "options"}
    require(not unknown, f"unknown case fields: {sorted(unknown)}")
    robot = case_config.get("robot")
    require(isinstance(robot, str) and robot, "case.robot must be a non-empty string")
    seeds = case_config.get("seeds")
    start = case_config.get("seed_start")
    count = case_config.get("episodes")
    if seeds is not None:
        require(start is None, "case.seeds and case.seed_start are mutually exclusive")
        require(isinstance(seeds, list) and 1 <= len(seeds) <= MAX_EPISODES,
                "case.seeds must be a non-empty list of uint32 values")
        if count is not None:
            require(type(count) is int and count == len(seeds),
                    "case.episodes must equal len(case.seeds)")
        return robot, list(seeds)
    if start is not None:
        require(type(start) is int and 0 <= start <= UINT32_MAX,
                f"case.seed_start must be an integer from 0 to {UINT32_MAX}")
        if count is None:
            count = 1
        require(type(count) is int and 1 <= count <= MAX_EPISODES,
                f"case.episodes must be an integer from 1 to {MAX_EPISODES}")
        require(start + count - 1 <= UINT32_MAX, "case.seed_start range exceeds uint32")
        return robot, list(range(start, start + count))
    if count is None:
        count = 1
    require(type(count) is int and 1 <= count <= MAX_EPISODES,
            f"case.episodes must be an integer from 1 to {MAX_EPISODES}")
    return robot, [None] * count


def build_collection(config, config_path, *, default_name="MILLI collection"):
    require(isinstance(config, dict), "collection config must be a JSON object")
    if "format" in config:
        require(config["format"] == CONFIG_FORMAT,
                f"collection config format must be {CONFIG_FORMAT}")
    allowed = {"format", "name", "policy", "defaults", "tasks"}
    unknown = set(config) - allowed
    require(not unknown, f"unknown collection config fields: {sorted(unknown)}")
    name = config.get("name", default_name)
    require(isinstance(name, str) and 0 < len(name) <= 160,
            "collection name must be a non-empty string of at most 160 characters")
    require("policy" in config, "collection config requires a policy object")
    policy = normalize_policy(config["policy"], Path(config_path).resolve().parent)
    defaults = merge_protocol(base_protocol(), config.get("defaults", {}))
    require(isinstance(config.get("tasks"), list) and config["tasks"],
            "collection config must contain at least one task")

    task_order = []
    tasks_by_id = {}
    for task_config in config["tasks"]:
        require(isinstance(task_config, dict), "each task must be a JSON object")
        unknown = set(task_config) - {"task", "options", "cases"}
        require(not unknown, f"unknown task fields: {sorted(unknown)}")
        spec = resolve_task(task_config.get("task"))
        task_options = merge_protocol(defaults, task_config.get("options", {}))
        cases_config = task_config.get("cases")
        require(isinstance(cases_config, list) and cases_config,
                f"task {spec['task_id']} must contain at least one case")
        if spec["task_id"] not in tasks_by_id:
            task_order.append(spec["task_id"])
            tasks_by_id[spec["task_id"]] = {"spec": spec, "cases": {}}
        task_record = tasks_by_id[spec["task_id"]]
        for case_config in cases_config:
            robot, slots = _slots(case_config)
            require(robot in spec["robots"],
                    f"robot {robot!r} is not registered for task {spec['task_id']}")
            protocol = merge_protocol(task_options, case_config.get("options", {}))
            validate_protocol(protocol, spec["domain"])
            validate_task_protocol(spec, robot, protocol)
            existing = task_record["cases"].get(robot)
            if existing is not None:
                require(existing["protocol"] == protocol,
                        f"incompatible protocol/options for {spec['catalog_id']}/{robot}")
                existing["slots"].extend(slots)
            else:
                task_record["cases"][robot] = {"protocol": protocol, "slots": slots}

    reserved = set()
    for task_id in task_order:
        for record in tasks_by_id[task_id]["cases"].values():
            for slot in record["slots"]:
                if slot is None:
                    continue
                require(type(slot) is int and 0 <= slot <= UINT32_MAX,
                        f"seed must be an integer from 0 to {UINT32_MAX}")
                require(slot not in reserved, f"duplicate seed: {slot}")
                reserved.add(slot)

    for task_id in task_order:
        for record in tasks_by_id[task_id]["cases"].values():
            resolved = []
            for slot in record["slots"]:
                if slot is None:
                    while True:
                        candidate = secrets.randbits(32)
                        if candidate not in reserved:
                            break
                    reserved.add(candidate)
                    resolved.append(candidate)
                else:
                    resolved.append(slot)
            record["seeds"] = resolved

    tasks = []
    for task_id in task_order:
        record = tasks_by_id[task_id]
        spec = record["spec"]
        task = {
            "task_id": spec["task_id"],
            "catalog_id": spec["catalog_id"],
            "domain": spec["domain"],
            "slug": task_slug(spec),
        }
        task["task_sha256"] = task_digest(task)
        cases = []
        for robot, case_record in record["cases"].items():
            protocol = case_record["protocol"]
            case = {
                "case_id": f"{spec['catalog_id']}/{robot}",
                "robot": robot,
                "robot_sha256": robot_sha256(robot),
                "slug": robot,
                "protocol": protocol,
            }
            case["case_sha256"] = case_digest(task, case)
            case["episodes"] = [
                {"index": index, "directory": f"{index:06d}", "seed": seed}
                for index, seed in enumerate(case_record["seeds"])
            ]
            cases.append(case)
        task["cases"] = cases
        tasks.append(task)

    episodes = sum(len(case["episodes"]) for task in tasks for case in task["cases"])
    collection = {
        "format": PLAN_FORMAT,
        "name": name,
        "interface_version": INTERFACE_VERSION,
        "task_catalog_version": dimensions.VERSION,
        "policy": policy,
        "counts": {
            "tasks": len(tasks),
            "cases": sum(len(task["cases"]) for task in tasks),
            "episodes": episodes,
        },
        "tasks": tasks,
    }
    validate_collection(collection)
    return collection


def _write_skeleton(root, collection):
    save(root / "collection.json", collection)
    indexes = {}
    for task in collection["tasks"]:
        task_dir = root / "tasks" / task["slug"]
        task_dir.mkdir(parents=True)
        save(task_dir / "task.json", task_doc(collection, task))
        for case in task["cases"]:
            case_dir = task_dir / "cases" / case["slug"]
            episodes_dir = case_dir / "episodes"
            episodes_dir.mkdir(parents=True)
            save(case_dir / "case.json", case_doc(collection, task, case))
            rows = [pending_row(episode) for episode in case["episodes"]]
            index = index_doc(collection, task, case, rows)
            indexes[(task["task_id"], case["robot"])] = index
            save(case_dir / "index.json", index)
    save(root / "dataset.json", dataset_doc(collection, indexes))


def plan_dataset(config_path, dataset):
    config_path = Path(config_path).resolve(strict=True)
    dataset = Path(dataset).resolve()
    require(not dataset.exists(), f"dataset already exists: {dataset}")
    config = load(config_path)
    collection = build_collection(config, config_path, default_name=dataset.name)
    dataset.parent.mkdir(parents=True, exist_ok=True)
    temporary = Path(tempfile.mkdtemp(prefix=f".{dataset.name}.plan-", dir=dataset.parent))
    try:
        _write_skeleton(temporary, collection)
        try:
            os.replace(temporary, dataset)
        except FileExistsError as exc:
            raise ValueError(f"dataset already exists: {dataset}") from exc
        except OSError as exc:
            if dataset.exists():
                raise ValueError(f"dataset already exists: {dataset}") from exc
            raise
    finally:
        if temporary.exists():
            shutil.rmtree(temporary)
    return collection, dict(
        dataset=str(dataset),
        collection_sha256=collection_sha(collection),
        counts=collection["counts"],
    )
