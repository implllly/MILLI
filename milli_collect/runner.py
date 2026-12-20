"""Dataset execution, staging recovery, resume and retry orchestration."""
import os
from pathlib import Path
import secrets
import shutil
import subprocess
import sys
import time

from milli_eval.common import ROOT, load, local, require, save, sha
from . import RETRYABLE
from .core import (
    MAX_WORKERS,
    artifact_manifest,
    case_doc,
    collection_sha,
    dataset_doc,
    dataset_lock,
    episode_document,
    episode_relpath,
    episode_row,
    error_document,
    find_episode,
    find_task,
    index_doc,
    load_collection,
    pending_row,
    read_json,
    remove_empty_staging,
    save_episode,
    staging_relpath,
    task_doc,
    validate_collection,
)


def _case_dir(root, task, case):
    return local(root, f"tasks/{task['slug']}/cases/{case['slug']}")


def rebuild_indexes(root, collection):
    root = Path(root)
    indexes = {}
    for task in collection["tasks"]:
        task_dir = local(root, f"tasks/{task['slug']}")
        task_dir.mkdir(parents=True, exist_ok=True)
        save(task_dir / "task.json", task_doc(collection, task))
        for case in task["cases"]:
            case_dir = task_dir / "cases" / case["slug"]
            episodes_dir = case_dir / "episodes"
            episodes_dir.mkdir(parents=True, exist_ok=True)
            save(case_dir / "case.json", case_doc(collection, task, case))
            rows = []
            for episode in case["episodes"]:
                final = episodes_dir / episode["directory"]
                if final.exists():
                    require(final.is_dir() and not final.is_symlink(),
                            f"episode path is not a directory: {final}")
                    document = read_json(final / "episode.json", "episode.json")
                    require(document.get("format") == "milli.collect.episode/1",
                            f"episode metadata has an unsupported format: {final}")
                    rows.append(episode_row(episode, document, sha(final / "episode.json")))
                else:
                    rows.append(pending_row(episode))
            index = index_doc(collection, task, case, rows)
            save(case_dir / "index.json", index)
            indexes[(task["task_id"], case["robot"])] = index
    doc = dataset_doc(collection, indexes)
    save(root / "dataset.json", doc)
    return doc


def _iter_cases(collection):
    for task in collection["tasks"]:
        for case in task["cases"]:
            yield task, case


def _has_episode_state(root, collection):
    root = Path(root)
    for task, case in _iter_cases(collection):
        case_dir = _case_dir(root, task, case)
        episodes = case_dir / "episodes"
        if episodes.is_dir():
            for path in episodes.iterdir():
                if path.name == ".staging":
                    if path.is_dir() and any(path.iterdir()):
                        return True
                elif path.name != ".staging":
                    return True
    return False


def _staging_episode(staging_root, path, collection, task, case):
    attempt = path / ".attempt.json"
    if attempt.is_file():
        document = read_json(attempt, "worker attempt metadata")
        require(document.get("format") == "milli.collect.attempt/1",
                f"unsupported attempt metadata: {path}")
        require(document.get("collection_sha256") == collection_sha(collection),
                "staging collection digest mismatch")
        require(document.get("task_id") == task["task_id"]
                and document.get("robot") == case["robot"],
                "staging task or robot mismatch")
        index = document.get("episode_index")
        require(type(index) is int, "staging episode index is invalid")
        episode = find_episode(case, index)
        require(document.get("seed") == episode["seed"]
                and document.get("directory") == episode["directory"],
                "staging seed or directory mismatch")
    else:
        prefix, separator, _ = path.name.partition("-")
        require(separator and prefix.isdigit(), f"unrecognized staging entry: {path.name}")
        episode = find_episode(case, int(prefix))
    require(path.name.startswith(episode["directory"] + "-"),
            f"staging directory name disagrees with its episode: {path.name}")
    return episode


def _existing_error(path):
    if not (path / "error.json").is_file():
        return None
    try:
        value = load(path / "error.json")
    except (OSError, ValueError):
        return None
    if not isinstance(value, dict):
        return None
    return value


def _promote_interrupted(root, collection, task, case, episode, staging, *,
                         message, exit_code=None):
    from .core import cleanup_partials

    cleanup_partials(staging)
    existing = _existing_error(staging)
    if existing and existing.get("format") == "milli.collect.error/1" \
            and isinstance(existing.get("type"), str) \
            and isinstance(existing.get("stage"), str) \
            and isinstance(existing.get("message"), str):
        error = existing
    else:
        error = error_document("Interrupted", "worker",
                               message if exit_code is None else f"{message} (exit code {exit_code})")
        save(staging / "error.json", error)
    summary = {"type": error["type"], "stage": error["stage"], "message": error["message"]}
    document = episode_document(
        collection, task, case, episode,
        status="interrupted", policy={}, error=summary,
        strict=None, fault=None, steps=0, effective=None,
        artifacts=artifact_manifest(staging),
    )
    save_episode(staging, document)
    final = local(root, episode_relpath(task, case, episode))
    require(not final.exists(), f"episode directory already exists: {final}")
    final.parent.mkdir(parents=True, exist_ok=True)
    os.replace(staging, final)
    remove_empty_staging(_case_dir(root, task, case))
    return document


def _create_interrupted(root, collection, task, case, episode, *, message, exit_code=None):
    staging_root = local(root, staging_relpath(task, case))
    staging_root.mkdir(parents=True, exist_ok=True)
    staging = staging_root / (
        f"{episode['directory']}-{os.getpid()}-{secrets.token_hex(4)}"
    )
    staging.mkdir()
    error = error_document(
        "Interrupted", "worker",
        message if exit_code is None else f"{message} (exit code {exit_code})",
    )
    save(staging / "error.json", error)
    summary = {"type": error["type"], "stage": error["stage"], "message": error["message"]}
    document = episode_document(
        collection, task, case, episode,
        status="interrupted", policy={}, error=summary,
        strict=None, fault=None, steps=0, effective=None,
        artifacts=artifact_manifest(staging),
    )
    save_episode(staging, document)
    final = local(root, episode_relpath(task, case, episode))
    require(not final.exists(), f"episode directory already exists: {final}")
    os.replace(staging, final)
    remove_empty_staging(_case_dir(root, task, case))
    return document


def recover_staging(root, collection):
    """Promote every stale staging directory before any worker is launched."""
    root = Path(root)
    recovered = []
    for task, case in _iter_cases(collection):
        case_dir = _case_dir(root, task, case)
        staging_root = case_dir / "episodes/.staging"
        if not staging_root.exists():
            continue
        require(staging_root.is_dir() and not staging_root.is_symlink(),
                f"invalid staging path: {staging_root}")
        entries = sorted(staging_root.iterdir(), key=lambda item: item.name)
        if not entries:
            remove_empty_staging(case_dir)
            continue
        seen = set()
        for path in entries:
            require(path.is_dir() and not path.is_symlink(),
                    f"staging contains a non-directory entry: {path.name}")
            episode = _staging_episode(staging_root, path, collection, task, case)
            key = episode["index"]
            require(key not in seen, f"multiple staging directories for episode {key}")
            seen.add(key)
            final = local(root, episode_relpath(task, case, episode))
            if final.exists():
                raise ValueError(
                    f"stale staging conflicts with a published episode: {final}"
                )
            document = _promote_interrupted(
                root, collection, task, case, episode, path,
                message="stale staging recovered on resume",
            )
            recovered.append((task, case, episode, document["status"]))
    return recovered


def recover_episode(root, collection, task, case, episode, *, message, exit_code=None):
    """Recover just one finished worker, leaving other running workers untouched."""
    root = Path(root)
    final = local(root, episode_relpath(task, case, episode))
    if final.exists():
        return read_json(final / "episode.json", "episode.json")
    case_dir = _case_dir(root, task, case)
    staging_root = case_dir / "episodes/.staging"
    matches = []
    if staging_root.is_dir():
        for path in sorted(staging_root.iterdir(), key=lambda item: item.name):
            if not path.name.startswith(episode["directory"] + "-"):
                continue
            if path.is_symlink() or not path.is_dir():
                continue
            try:
                found = _staging_episode(staging_root, path, collection, task, case)
            except (OSError, ValueError):
                continue
            if found["index"] == episode["index"]:
                matches.append(path)
    require(len(matches) <= 1, f"multiple staging directories for episode {episode['index']}")
    if matches:
        return _promote_interrupted(
            root, collection, task, case, episode, matches[0],
            message=message, exit_code=exit_code,
        )
    return _create_interrupted(
        root, collection, task, case, episode,
        message=message, exit_code=exit_code,
    )


def plan_pending(root, collection, *, resume=False, retry_failed=False):
    require(type(resume) is bool, "resume must be a boolean")
    require(type(retry_failed) is bool, "retry_failed must be a boolean")
    if retry_failed:
        require(resume, "--retry-failed requires --resume")
    existing = _has_episode_state(root, collection)
    if existing and not resume:
        raise ValueError(
            "dataset already contains episodes or staging data; pass --resume to continue"
        )
    recovered = recover_staging(root, collection)
    rebuild_indexes(root, collection)
    if resume:
        from .verify import verify_dataset
        verify_dataset(root, allow_incomplete=True)
    retried = []
    if retry_failed:
        for task, case in _iter_cases(collection):
            for episode in case["episodes"]:
                final = local(root, episode_relpath(task, case, episode))
                if not final.exists():
                    continue
                document = read_json(final / "episode.json", "episode.json")
                if document["status"] in RETRYABLE:
                    shutil.rmtree(final)
                    retried.append((task, case, episode))
        if retried:
            rebuild_indexes(root, collection)
    pending = []
    for task, case in _iter_cases(collection):
        for episode in case["episodes"]:
            final = local(root, episode_relpath(task, case, episode))
            if not final.exists():
                pending.append((task, case, episode))
    return pending, recovered, retried


def worker_command(root, task, case, episode):
    return [
        sys.executable, "-m", "milli_collect.worker",
        "--dataset", str(root),
        "--task-slug", task["slug"],
        "--robot", case["robot"],
        "--episode", str(episode["index"]),
    ]


def _stop(process):
    if process.poll() is not None:
        return process.returncode
    process.terminate()
    try:
        return process.wait(timeout=15)
    except subprocess.TimeoutExpired:
        process.kill()
        return process.wait()


def execute_jobs(root, collection, jobs, *, workers=1, fail_fast=False):
    require(type(workers) is int and 1 <= workers <= MAX_WORKERS,
            f"workers must be an integer from 1 to {MAX_WORKERS}")
    require(type(fail_fast) is bool, "fail_fast must be a boolean")
    pending = list(jobs)
    running = {}
    processed = []
    total = len(pending)
    failures = 0
    aborted = False
    while pending or running:
        while pending and len(running) < workers and not aborted:
            task, case, episode = pending.pop(0)
            final = local(root, episode_relpath(task, case, episode))
            require(not final.exists(), f"episode already published: {final}")
            process = subprocess.Popen(
                worker_command(root, task, case, episode),
                cwd=ROOT,
                env=os.environ.copy(),
            )
            running[process] = (task, case, episode)
        finished = []
        for process, job in list(running.items()):
            code = process.poll()
            if code is None:
                continue
            task, case, episode = job
            final = local(root, episode_relpath(task, case, episode))
            if not final.exists():
                recover_episode(
                    root, collection, task, case, episode,
                    message="worker exited before publishing the episode",
                    exit_code=code,
                )
            document = read_json(final / "episode.json", "episode.json")
            status = document["status"]
            processed.append({
                "task_id": task["task_id"],
                "catalog_id": task["catalog_id"],
                "robot": case["robot"],
                "episode_index": episode["index"],
                "seed": episode["seed"],
                "status": status,
            })
            print(
                f"[{len(processed)}/{total}] {case['case_id']} "
                f"{episode['directory']} seed={episode['seed']} {status}",
                file=sys.stderr,
                flush=True,
            )
            if status != "completed":
                failures += 1
            finished.append(process)
            if fail_fast and status != "completed":
                aborted = True
        for process in finished:
            del running[process]
        if aborted:
            pending.clear()
            if running:
                for process, (task, case, episode) in list(running.items()):
                    code = _stop(process)
                    final = local(root, episode_relpath(task, case, episode))
                    if not final.exists():
                        recover_episode(
                            root, collection, task, case, episode,
                            message="worker stopped by --fail-fast",
                            exit_code=code,
                        )
                    document = read_json(final / "episode.json", "episode.json")
                    processed.append({
                        "task_id": task["task_id"],
                        "catalog_id": task["catalog_id"],
                        "robot": case["robot"],
                        "episode_index": episode["index"],
                        "seed": episode["seed"],
                        "status": document["status"],
                    })
                    failures += 1
                    print(
                        f"[{len(processed)}/{total}] {case['case_id']} "
                        f"{episode['directory']} seed={episode['seed']} "
                        f"{document['status']}",
                        file=sys.stderr,
                        flush=True,
                    )
                    del running[process]
        if pending or running:
            time.sleep(0.05)
    processed.sort(key=lambda row: (row["task_id"], row["robot"], row["episode_index"]))
    return {
        "processed": processed,
        "failures": failures,
        "aborted": aborted,
        "unstarted": total - len(processed),
    }


def run_dataset(dataset, *, workers=1, resume=False, retry_failed=False, fail_fast=False):
    root = Path(dataset).resolve(strict=True)
    collection = load_collection(root)
    with dataset_lock(root / ".collect.lock"):
        pending, recovered, retried = plan_pending(
            root, collection, resume=resume, retry_failed=retry_failed,
        )
        execution = execute_jobs(
            root, collection, pending, workers=workers, fail_fast=fail_fast,
        )
        document = rebuild_indexes(root, collection)
    return {
        "dataset": str(root),
        "collection_sha256": collection_sha(collection),
        "recovered": len(recovered),
        "retried": len(retried),
        **execution,
        "counts": document["counts"],
    }
