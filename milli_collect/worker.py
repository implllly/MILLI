"""Internal single-episode worker. Always launched as its own process."""
import argparse
import importlib
import inspect
import json
import os
from pathlib import Path
import secrets
import shutil
import sys
import traceback
from types import SimpleNamespace

from milli_eval.common import local, require, save, sha
from . import RETRYABLE
from .core import (
    artifact_manifest,
    cleanup_partials,
    collection_sha,
    episode_document,
    episode_relpath,
    error_document,
    find_case,
    find_episode,
    find_task,
    load_collection,
    policy_base,
    read_json,
    remove_empty_staging,
    retry_backup_path,
    save_episode,
    staging_relpath,
)


def _driver_sha(agent, maker):
    try:
        module_name, separator, name = agent.partition(":")
        target = None
        if separator:
            module = sys.modules.get(module_name) or importlib.import_module(module_name)
            target = getattr(module, name)
        source = None
        if target is not None:
            try:
                source = inspect.getsourcefile(target)
            except (TypeError, OSError):
                source = None
        if source is None:
            try:
                source = inspect.getsourcefile(maker)
            except (TypeError, OSError):
                source = None
        if source and Path(source).is_file():
            return sha(Path(source))
    except (ImportError, AttributeError, TypeError, OSError):
        pass
    return None


def _create_staging(root, collection, task, case, episode):
    staging_root = local(root, staging_relpath(task, case))
    staging_root.mkdir(parents=True, exist_ok=True)
    for _ in range(32):
        name = f"{episode['directory']}-{os.getpid()}-{secrets.token_hex(4)}"
        path = staging_root / name
        try:
            path.mkdir()
            break
        except FileExistsError:
            continue
    else:
        raise RuntimeError("could not allocate a unique staging directory")
    save(path / ".attempt.json", {
        "format": "milli.collect.attempt/1",
        "collection_sha256": collection_sha(collection),
        "task_id": task["task_id"],
        "catalog_id": task["catalog_id"],
        "robot": case["robot"],
        "episode_index": episode["index"],
        "directory": episode["directory"],
        "seed": episode["seed"],
        "pid": os.getpid(),
    })
    return path


def _effective(env, interface, layout, planned):
    protocol = env.protocol
    has_rgb = protocol.has_rgb
    resolution = [protocol.width, protocol.width * 3 // 4] if has_rgb else None
    return {
        "posture": layout.get("posture", planned["posture"]),
        "control_hand": interface.control_hand,
        "active_sides": list(interface.active_sides),
        "mounted_sides": list(interface.mounted_sides),
        "cameras": list(interface.cameras),
        "start": interface.start,
        "action_dim": int(env.action_space.shape[0]),
        "resolution": resolution,
        "observation_hz": protocol.hz,
        "image_stride": protocol.stride,
        "image_hz": (float(protocol.hz) / protocol.stride) if has_rgb else None,
        "horizon": protocol.horizon,
    }


def _rollout(collection, task, case, episode, staging, state):
    planned = case["protocol"]
    policy = collection["policy"]
    effective = None
    report = recording = outcome = None
    stream = None
    state["stage"] = "environment"
    import milli_sim
    with milli_sim.environment(
        task_id=task["catalog_id"],
        robot=case["robot"],
        observation=planned["observation"],
        command=planned["action"],
        hz=planned["hz"],
        width=planned["width"],
        samples=planned["samples"],
        stride=planned["stride"],
        render_threads=planned["render_threads"],
        horizon=planned["horizon"],
        posture=planned["posture"],
        views=planned["views"],
        hand=planned["hand"],
        language=planned["language"],
        maximum_chunk=planned["chunk"],
    ) as (environment_case, env):
        from precisionbench import Harness
        from precisionbench.evaluation import factory
        from runner import milli
        from runner.milli import result as rollout_result
        from capture import Stream
        from milli_eval.capture import attach, policy_interface, policy_session
        from engine import visual_profile
        from engine.milli_robots.signals import plain

        state["stage"] = "policy"
        if policy["plugins"]:
            sys.path.append(policy["plugins"])
        maker = factory(policy["agent"])
        state["driver_sha256"] = _driver_sha(policy["agent"], maker)

        state["stage"] = "prepare"
        seed = env.prepare(episode["seed"])
        require(type(seed) is int and seed == episode["seed"],
                "environment returned a different seed from the frozen plan")
        layout = plain(env.manifest)
        require(layout.get("seed") == seed, "layout seed disagrees with the plan")

        interface = env.interface()
        effective = _effective(env, interface, layout, planned)

        case_identity = {
            "key": f"collect/{case['case_id']}/{seed}",
            "task": task["task_id"],
            "catalog_id": task["catalog_id"],
            "task_id": interface.task_id,
            "domain": task["domain"],
            "arm": case["robot"],
            "robot": case["robot"],
            "start": interface.start,
        }
        if hasattr(environment_case, "number"):
            case_identity["number"] = environment_case.number
        options = dict(planned)
        tag = {
            "runner": milli.VERSION,
            "revision": interface.version,
            "build": milli.BUILD,
            "release": sha(milli.HERE / "inventory.json"),
            "case": case_identity,
            "track": layout.get("sampler", "everyday"),
            "seed": seed,
            "posture": layout.get("posture", planned["posture"]),
            "views": planned["views"],
            "hand": planned["hand"],
            "control_hand": interface.control_hand,
            "budget": "full-budget" if planned["horizon"] is None else "collection-horizon",
            "options": options,
            "method": policy["agent"],
            "label": policy["label"],
            "driver_sha256": state.get("driver_sha256"),
            "capture": True,
        }
        visual_profile.record(tag)
        if planned["on_demand"]:
            from demand import MODE
            tag["exposure_mode"] = MODE

        state["stage"] = "policy-create"
        policy_args = SimpleNamespace(input_cameras=None, capture_states=False)
        candidate = maker(policy_interface(interface, policy_args))
        fn, skills = candidate if isinstance(candidate, tuple) else (candidate, None)

        state["stage"] = "rollout"
        stream = Stream(env, staging, interface, tag)
        try:
            stream, fn, skills = attach(stream, fn, skills, interface, policy_args)
            if planned["on_demand"]:
                from demand import DemandHarness
                harness = DemandHarness(env, stream, fn, skills)
            else:
                harness = Harness(stream, fn, skills=skills)
            with policy_session(fn):
                report = harness.run(seed)
            outcome = rollout_result(report, harness.rewards[-1])
            require(set(harness.current.get("images", ())) == set(env.protocol.cameras),
                    "wrong cameras")
            require(set(harness.current) >= {"instruction"}, "missing instruction")
            import numpy as np
            tape = {
                "actions": np.stack(harness.actlog),
                "rewards": np.array(harness.rewards),
                "observations": np.array(harness.hashes),
                "events": json.dumps(harness.events, allow_nan=False),
                "report": json.dumps(report, allow_nan=False),
            }
            recording = stream.finish(staging, outcome["strict"], tape=tape)
        finally:
            if stream is not None:
                stream.close()

    state["stage"] = "metadata"
    require(report is not None and recording is not None and outcome is not None
            and effective is not None,
            "rollout did not complete")
    return {
        "strict": outcome["strict"],
        "fault": outcome["fault"],
        "steps": outcome["steps"],
        "effective": effective,
        "counts": {
            "steps": outcome["steps"],
            "observations": recording["observation_count"],
            "actions": recording["action_count"],
            "image_sets": recording["image_sets"],
            "cameras": len(recording["cameras"]),
        },
    }


def _policy_result(collection, state):
    value = policy_base(collection["policy"])
    value["driver_sha256"] = state.get("driver_sha256")
    return value


def _publish(staging, final, case_dir, *, replace=False):
    if final.exists():
        require(replace, f"episode directory already exists: {final}")
        backup = retry_backup_path(final, os.getpid(), secrets.token_hex(4))
        os.replace(final, backup)
        try:
            os.replace(staging, final)
        except BaseException:
            os.replace(backup, final)
            raise
        shutil.rmtree(backup)
    else:
        os.replace(staging, final)
    remove_empty_staging(case_dir)


def _failure_status(exc):
    sampling = (sys.modules.get("milli_layouts.sampling")
                or sys.modules.get("engine.milli_layouts.sampling"))
    no_layout = getattr(sampling, "NoLayout", None)
    return "no_layout" if no_layout is not None and isinstance(exc, no_layout) else "error"


def finalize_failure(root, collection, task, case, episode, staging, *, status, stage,
                     exc_type, message, traceback_text=None, state=None, replace=False):
    cleanup_partials(staging)
    error = error_document(exc_type, stage, message, traceback_text)
    save(staging / "error.json", error)
    summary = {"type": error["type"], "stage": error["stage"], "message": error["message"]}
    document = episode_document(
        collection, task, case, episode,
        status=status, policy=_policy_result(collection, state or {}),
        error=summary, strict=None, fault=None, steps=0,
        effective=None,
        counts=None,
        artifacts=artifact_manifest(staging),
    )
    save_episode(staging, document)
    final = local(root, episode_relpath(task, case, episode))
    _publish(staging, final, final.parents[1], replace=replace)
    return document


def finalize_completed(root, collection, task, case, episode, staging, rollout, state,
                       *, replace=False):
    cleanup_partials(staging)
    document = episode_document(
        collection, task, case, episode,
        status="completed", policy=_policy_result(collection, state),
        error=None, strict=rollout["strict"], fault=rollout["fault"],
        steps=rollout["steps"], effective=rollout["effective"],
        counts=rollout["counts"],
        artifacts=[],
    )
    from .verify import verify_recording
    verify_recording(staging, collection, task, case, episode, document)
    document["artifacts"] = artifact_manifest(staging)
    save_episode(staging, document)
    final = local(root, episode_relpath(task, case, episode))
    _publish(staging, final, final.parents[1], replace=replace)
    return document


def run_worker(dataset, task_slug, robot, episode_index, *, replace=False):
    root = Path(dataset).resolve(strict=True)
    collection = load_collection(root)
    task = find_task(collection, task_slug)
    case = find_case(task, robot)
    episode = find_episode(case, episode_index)
    final = local(root, episode_relpath(task, case, episode))
    if final.exists():
        require(replace, f"episode already exists: {final}")
        existing = read_json(final / "episode.json", "episode.json")
        require(existing.get("status") in RETRYABLE,
                f"only failed episodes may be retried: {final}")
    staging = _create_staging(root, collection, task, case, episode)
    state = {"driver_sha256": None, "stage": "worker"}
    try:
        rollout = _rollout(collection, task, case, episode, staging, state)
        finalize_completed(
            root, collection, task, case, episode, staging, rollout, state,
            replace=replace,
        )
    except Exception as exc:
        if not staging.exists() or (final.exists() and not replace):
            raise
        status = _failure_status(exc)
        stage = getattr(exc, "collect_stage", state.get("stage", "worker"))
        finalize_failure(
            root, collection, task, case, episode, staging,
            status=status, stage=stage, exc_type=type(exc).__name__, message=str(exc),
            traceback_text=traceback.format_exc(), state=state, replace=replace,
        )
        return 0
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(prog="milli collect worker")
    parser.add_argument("--dataset", required=True)
    parser.add_argument("--task-slug", required=True)
    parser.add_argument("--robot", required=True)
    parser.add_argument("--episode", required=True, type=int)
    parser.add_argument("--replace", action="store_true")
    args = parser.parse_args(argv)
    return run_worker(
        args.dataset, args.task_slug, args.robot, args.episode, replace=args.replace,
    )


if __name__ == "__main__":
    raise SystemExit(main())
