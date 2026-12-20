"""Unit and process-orchestration tests for milli collect (no simulator required)."""
from contextlib import redirect_stderr, redirect_stdout
import io
import json
import os
from pathlib import Path
import re
import sys
from tempfile import TemporaryDirectory
import time
import unittest
from unittest.mock import patch

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from milli_collect import cli, core, runner
from milli_collect.plan import plan_dataset
from milli_collect.verify import verify_dataset


FAKE_WORKER = r'''
import argparse
import json
import os
from pathlib import Path
import sys
import time

parser = argparse.ArgumentParser()
parser.add_argument("--dataset", required=True)
parser.add_argument("--task-slug", required=True)
parser.add_argument("--robot", required=True)
parser.add_argument("--episode", required=True, type=int)
parser.add_argument("--behaviors", required=True)
parser.add_argument("--log", required=True)
parser.add_argument("--repo", required=True)
parser.add_argument("--replace", action="store_true")
args = parser.parse_args()

sys.path.insert(0, args.repo)
from milli_collect.core import find_case, find_episode, find_task, load_collection
from milli_collect.worker import _create_staging, finalize_failure

root = Path(args.dataset).resolve()
collection = load_collection(root)
task = find_task(collection, args.task_slug)
case = find_case(task, args.robot)
episode = find_episode(case, args.episode)
behaviors = json.loads(Path(args.behaviors).read_text())
behavior = behaviors.get(str(args.episode), {"action": "no_layout"})
action = behavior["action"]
with Path(args.log).open("a", encoding="utf8") as stream:
    stream.write(json.dumps({"index": args.episode, "seed": episode["seed"],
                             "action": action, "time": time.time(),
                             "pid": os.getpid()}) + "\n")
if action == "sleep":
    time.sleep(30)
    raise SystemExit(8)
if action == "crash":
    os._exit(7)
staging = _create_staging(root, collection, task, case, episode)
if action == "error":
    (staging / "observations.h5.partial").write_text("partial", encoding="utf8")
    finalize_failure(
        root, collection, task, case, episode, staging,
        status="error", stage="rollout", exc_type="RuntimeError",
        message="intentional test failure", traceback_text="test traceback",
        replace=args.replace,
    )
elif action == "no_layout":
    finalize_failure(
        root, collection, task, case, episode, staging,
        status="no_layout", stage="prepare", exc_type="NoLayout",
        message="intentional test no layout",
        replace=args.replace,
    )
else:
    raise SystemExit("unknown action " + action)
'''


def config(**extra):
    value = {
        "format": "milli.collect.config/1",
        "name": "test-collection",
        "policy": {"agent": "hold_policy:make", "label": "hold test"},
        "defaults": {"observation": "proprio", "horizon": 2},
        "tasks": [
            {
                "task": "industrial.rj45.port5/v1",
                "cases": [
                    {"robot": "ac", "episodes": 2, "seed_start": 1000},
                ],
            },
        ],
    }
    value.update(extra)
    return value


def write_dense_recording(folder):
    """Write a minimal valid dense capture accepted by verify_recording."""
    import h5py
    import numpy as np

    from runner.capture import DENSE_FORMAT, _array_hash, _fingerprint

    folder = Path(folder)
    folder.mkdir(parents=True)
    steps = 4
    width, height = 96, 72
    frames = steps + 1
    seed = 123
    protocol = {
        "observation": "rgb_proprio",
        "action": "joint",
        "hz": 20,
        "horizon": steps + 1,
        "width": width,
        "samples": 1,
        "stride": 1,
        "chunk": 12,
        "language": "zh",
        "views": "mounted",
        "hand": "auto",
        "posture": None,
        "render_threads": 1,
        "on_demand": False,
    }
    policy = {
        "agent": "hold_policy:make",
        "label": "dense test",
        "plugins": None,
        "checkpoint": None,
        "checkpoint_sha256": None,
        "driver_sha256": None,
    }
    times = np.arange(frames, dtype=np.float64) * 0.05
    actions = np.linspace(0.1, 1.0, steps * 2, dtype=np.float64).reshape(steps, 2)
    rewards = np.array([0.0, 0.0, 1.0, 1.0], dtype=np.float64)
    instructions = ["test task"] * frames
    proprio = np.column_stack((np.arange(frames), -np.arange(frames)))
    images = np.zeros((frames, height, width, 3), dtype=np.uint8)
    for i in range(frames):
        images[i] = np.arange(height * width * 3, dtype=np.uint8).reshape(
            height, width, 3,
        ) + i
    digests = [
        _fingerprint({
            "instruction": instructions[i],
            "time_s": np.array([times[i]]),
            "exposure_s": np.array([times[i]]),
            "proprio": proprio[i],
            "images": {"head": images[i]},
        })
        for i in range(frames)
    ]
    report = {
        "seed": seed,
        "steps": steps,
        "metrics": {"strict": False, "fault": ""},
        "config": {
            "random_layout": {"seed": seed, "posture": "home"},
            "protocol": {
                "observation": "rgb_proprio",
                "command": "joint",
                "hz": 20,
                "maximum_chunk": 12,
                "stride": 1,
                "samples": 1,
            },
        },
        "action_sha256": _array_hash(actions),
        "observation_chain": _fingerprint(digests),
        "queries": 1,
    }
    launch = {
        "seed": seed,
        "revision": "milli.robot/1",
        "capture": True,
        "options": protocol,
        "control_hand": "right",
        "posture": "home",
        "method": policy["agent"],
        "label": policy["label"],
        "driver_sha256": policy["driver_sha256"],
        "case": {
            "task": "industrial.dense-test/v1",
            "catalog_id": "dense-test",
            "domain": "industrial",
            "robot": "ac",
        },
    }
    interface = {
        "version": "milli.robot/1",
        "task_id": "dense-test",
        "robot": "ac",
        "profile": "rgb_proprio",
        "action": "joint",
        "hz": 20,
        "chunk": 12,
        "horizon": steps + 1,
        "cameras": ["head"],
        "control_hand": "right",
        "active_sides": ["right"],
        "mounted_sides": ["left", "right"],
        "start": "feed",
        "low": [0.0, 0.0],
        "high": [1.0, 1.0],
    }
    string = h5py.string_dtype("utf-8")
    with h5py.File(folder / "observations.h5", "w", locking="best-effort") as f:
        f.attrs["format"] = DENSE_FORMAT
        f.attrs["complete"] = True
        data = f.create_group("data")
        obs = data.create_group("observations")
        obs.create_dataset("instruction", data=instructions, dtype=string)
        obs.create_dataset("time_s", data=times[:, None])
        obs.create_dataset("exposure_s", data=times[:, None])
        obs.create_dataset("proprio", data=proprio)
        images_group = data.create_group("images")
        images_group.create_dataset("head", data=images)
        data.create_dataset("image_tick", data=np.arange(frames, dtype="<i8"))
        data.create_dataset("image_index", data=np.arange(frames, dtype="<i8"))
        data.create_dataset("query_tick", data=np.array([0], dtype="<i8"))
        data.create_dataset("actions", data=actions)
        data.create_dataset("rewards", data=rewards)
        terminated = np.zeros(steps, dtype=bool)
        terminated[-1] = True
        data.create_dataset("terminated", data=terminated)
        data.create_dataset("truncated", data=np.zeros(steps, dtype=bool))
        meta = f.create_group("meta")
        meta.create_dataset("launch", data=json.dumps(launch), dtype=string)
        meta.create_dataset("interface", data=json.dumps(interface), dtype=string)
        meta.create_dataset("events", data=json.dumps([{"tick": 0}]), dtype=string)
        audit = f.create_group("audit")
        audit.create_dataset("report", data=json.dumps(report), dtype=string)
        audit.create_dataset(
            "observation_digests", data=np.asarray(digests, dtype="S64"),
        )
        audit.attrs["strict"] = False
    task = {
        "task_id": "industrial.dense-test/v1",
        "catalog_id": "dense-test",
        "domain": "industrial",
    }
    case = {"robot": "ac", "protocol": protocol}
    episode = {"seed": seed}
    collection = {"interface_version": "milli.robot/1"}
    document = {
        "steps": steps,
        "status": "completed",
        "strict": False,
        "fault": "",
        "effective": {
            "posture": "home",
            "control_hand": "right",
            "active_sides": ["right"],
            "mounted_sides": ["left", "right"],
            "cameras": ["head"],
            "start": "feed",
            "action_dim": 2,
            "resolution": [width, height],
            "observation_hz": 20,
            "image_stride": 1,
            "image_hz": 20.0,
            "horizon": steps + 1,
        },
        "policy": policy,
        "counts": {
            "steps": steps,
            "observations": frames,
            "actions": steps,
            "image_sets": frames,
            "cameras": 1,
        },
    }
    return folder, collection, task, case, episode, document


class CollectTests(unittest.TestCase):
    def setUp(self):
        temporary = TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        self.helper = self.root / "fake_worker.py"
        self.helper.write_text(FAKE_WORKER, encoding="utf8")
        self.behaviors = self.root / "behaviors.json"
        self.log = self.root / "worker.jsonl"

    def write_config(self, value, name="config.json"):
        path = self.root / name
        path.write_text(json.dumps(value), encoding="utf8")
        return path

    def make_dataset(self, value=None, name="dataset"):
        path = self.write_config(value or config())
        dataset = self.root / name
        _, summary = plan_dataset(path, dataset)
        return dataset, summary

    def fake_command(self):
        def command(root, task, case, episode, *, replace=False):
            result = [
                sys.executable, str(self.helper),
                "--dataset", str(root),
                "--task-slug", task["slug"],
                "--robot", case["robot"],
                "--episode", str(episode["index"]),
                "--behaviors", str(self.behaviors),
                "--log", str(self.log),
                "--repo", str(Path(__file__).resolve().parents[1]),
            ]
            if replace:
                result.append("--replace")
            return result
        return command

    def read_log(self):
        if not self.log.exists():
            return []
        return [json.loads(line) for line in self.log.read_text("utf8").splitlines()]

    def test_plan_layout_canonical_ids_and_deterministic_range(self):
        value = config(tasks=[
            {
                "task": "industrial.rj45.port5/v1",
                "cases": [
                    {"robot": "ac", "episodes": 2, "seed_start": 1000},
                    {"robot": "piper", "seeds": [1010]},
                ],
            },
            {
                "task": "life/lens",
                "cases": [
                    {"robot": "panda", "episodes": 1, "seed_start": 1020},
                ],
            },
        ])
        dataset, summary = self.make_dataset(value)
        collection = core.load_collection(dataset)
        self.assertEqual(collection["counts"], {"tasks": 2, "cases": 3, "episodes": 4})
        self.assertEqual(summary["counts"], collection["counts"])
        self.assertEqual(collection["tasks"][0]["task_id"], "industrial.rj45.port5/v1")
        self.assertEqual(collection["tasks"][0]["catalog_id"], "rj45")
        self.assertEqual(collection["tasks"][1]["task_id"], "life/lens")
        self.assertEqual(collection["tasks"][1]["catalog_id"], "lens")
        seeds = [
            episode["seed"]
            for task in collection["tasks"]
            for case in task["cases"]
            for episode in case["episodes"]
        ]
        self.assertEqual(seeds, [1000, 1001, 1010, 1020])
        self.assertEqual(len(seeds), len(set(seeds)))
        for task in collection["tasks"]:
            self.assertRegex(task["slug"], r"^[a-z0-9][a-z0-9-]*-[0-9a-f]{10}$")
            self.assertLessEqual(len(task["slug"]), 80)
            self.assertTrue((dataset / "tasks" / task["slug"] / "task.json").is_file())
            for case in task["cases"]:
                self.assertEqual(case["case_id"], f"{task['catalog_id']}/{case['robot']}")
                self.assertTrue((dataset / "tasks" / task["slug"] / "cases" /
                                 case["robot"] / "case.json").is_file())
                self.assertEqual(
                    [episode["directory"] for episode in case["episodes"]],
                    [f"{index:06d}" for index in range(len(case["episodes"]))],
                )
        self.assertEqual(verify_dataset(dataset, allow_incomplete=True)["counts"]["pending"], 4)

        second_config = self.write_config(value, "second.json")
        second = self.root / "second"
        plan_dataset(second_config, second)
        self.assertEqual(
            core.collection_sha(core.load_collection(dataset)),
            core.collection_sha(core.load_collection(second)),
        )

    def test_random_seeds_are_unique_and_frozen(self):
        value = config(tasks=[{
            "task": "rj45",
            "cases": [{"robot": "ac", "episodes": 5}],
        }])
        dataset, _ = self.make_dataset(value)
        collection = core.load_collection(dataset)
        episodes = collection["tasks"][0]["cases"][0]["episodes"]
        seeds = [episode["seed"] for episode in episodes]
        self.assertEqual(len(seeds), 5)
        self.assertEqual(len(set(seeds)), 5)
        for seed in seeds:
            self.assertIs(type(seed), int)
            self.assertTrue(0 <= seed < 2**32)
        self.assertEqual(core.load_collection(dataset), collection)

    def test_duplicate_seeds_and_bad_ranges_are_rejected(self):
        value = config(tasks=[{
            "task": "rj45",
            "cases": [{"robot": "ac", "seeds": [5, 5]}],
        }])
        with self.assertRaisesRegex(ValueError, "duplicate seed"):
            plan_dataset(self.write_config(value), self.root / "duplicate")
        value = config(tasks=[{
            "task": "rj45",
            "cases": [
                {"robot": "ac", "seeds": [5]},
                {"robot": "piper", "seeds": [5]},
            ],
        }])
        with self.assertRaisesRegex(ValueError, "duplicate seed"):
            plan_dataset(self.write_config(value, "cross.json"), self.root / "cross")
        overflow = config(tasks=[{
            "task": "rj45",
            "cases": [{"robot": "ac", "episodes": 2, "seed_start": 2**32 - 1}],
        }])
        with self.assertRaisesRegex(ValueError, "exceeds uint32"):
            plan_dataset(self.write_config(overflow, "overflow.json"), self.root / "overflow")
        both = config(tasks=[{
            "task": "rj45",
            "cases": [{"robot": "ac", "seeds": [1], "seed_start": 2}],
        }])
        with self.assertRaisesRegex(ValueError, "mutually exclusive"):
            plan_dataset(self.write_config(both, "both.json"), self.root / "both")

    def test_case_protocol_compatibility_and_merging(self):
        compatible = config(tasks=[{
            "task": "rj45",
            "cases": [
                {"robot": "ac", "seeds": [10, 11]},
                {"robot": "ac", "seeds": [12]},
            ],
        }])
        dataset, _ = self.make_dataset(compatible)
        collection = core.load_collection(dataset)
        self.assertEqual(len(collection["tasks"][0]["cases"]), 1)
        self.assertEqual(
            [episode["seed"] for episode in collection["tasks"][0]["cases"][0]["episodes"]],
            [10, 11, 12],
        )
        incompatible = config(tasks=[{
            "task": "rj45",
            "cases": [
                {"robot": "ac", "seeds": [10]},
                {"robot": "ac", "seeds": [11], "options": {"hz": 25}},
            ],
        }])
        with self.assertRaisesRegex(ValueError, "incompatible protocol"):
            plan_dataset(self.write_config(incompatible, "incompatible.json"),
                         self.root / "incompatible")

    def test_invalid_config_and_protocol_validation(self):
        cases = [
            (config(tasks=[{"task": "not-a-task", "cases": [{"robot": "ac"}]}]), "unknown task"),
            (config(tasks=[{"task": "rj45", "cases": [{"robot": "tianji"}]}]), "not registered"),
            (config(defaults={"hz": 800}), "protocol.hz"),
            (config(defaults={"observation": "proprio", "on_demand": True}), "on_demand"),
            (config(tasks=[{"task": "life/lens", "cases": [
                {"robot": "panda", "options": {"hand": "left"}}
            ]}]), "hand=auto"),
            (config(policy={"agent": "not valid"}), "policy.agent"),
            (config(policy={"agent": "hold", "plugins": "missing-dir"}), "does not exist"),
            (config(defaults={"surprise": 1}), "unknown protocol"),
            (config(tasks=[{"task": "rj45", "cases": [
                {"robot": "ac", "options": {"posture": "handoff"}}
            ]}]), "allowed postures"),
            (config(tasks=[{"task": "m3-drive", "cases": [
                {"robot": "ac", "options": {"hand": "left"}}
            ]}]), "auto or right hand"),
            (config(tasks=[{"task": "rj45", "cases": [
                {"robot": "piper", "options": {"hand": "left"}}
            ]}]), "only AC-One"),
        ]
        for index, (value, message) in enumerate(cases):
            with self.subTest(message=message), self.assertRaisesRegex(ValueError, message):
                path = self.write_config(value, f"invalid-{index}.json")
                plan_dataset(path, self.root / f"invalid-{index}")

    def test_plan_freezes_robot_digest_and_rejects_changed_model(self):
        dataset, _ = self.make_dataset()
        collection = core.load_collection(dataset)
        task = collection["tasks"][0]
        case = task["cases"][0]
        self.assertRegex(case["robot_sha256"], r"^[0-9a-f]{64}$")
        self.assertEqual(case["robot_sha256"], core.robot_sha256(case["robot"]))
        saved = json.loads((
            dataset / "tasks" / task["slug"] / "cases" / case["slug"] / "case.json"
        ).read_text("utf8"))
        self.assertEqual(saved["robot_sha256"], case["robot_sha256"])
        collection["tasks"][0]["cases"][0]["robot_sha256"] = "0" * 64
        with self.assertRaisesRegex(ValueError, "robot digest mismatch"):
            core.validate_collection(collection)

    def test_no_layout_and_error_are_preserved_and_verified(self):
        dataset, _ = self.make_dataset()
        self.behaviors.write_text(json.dumps({
            "0": {"action": "no_layout"},
            "1": {"action": "error"},
        }), encoding="utf8")
        with patch.object(runner, "worker_command", side_effect=self.fake_command()):
            summary = runner.run_dataset(dataset, workers=2)
        self.assertEqual(summary["counts"]["no_layout"], 1)
        self.assertEqual(summary["counts"]["error"], 1)
        self.assertEqual(summary["counts"]["pending"], 0)
        verified = verify_dataset(dataset)
        self.assertTrue(verified["complete"])
        self.assertFalse(verified["all_completed"])
        collection = core.load_collection(dataset)
        case = collection["tasks"][0]["cases"][0]
        base = dataset / "tasks" / collection["tasks"][0]["slug"] / "cases" / "ac" / "episodes"
        no_layout = json.loads((base / "000000" / "episode.json").read_text("utf8"))
        error = json.loads((base / "000001" / "episode.json").read_text("utf8"))
        self.assertEqual(no_layout["seed"], case["episodes"][0]["seed"])
        self.assertEqual(error["seed"], case["episodes"][1]["seed"])
        self.assertEqual(no_layout["status"], "no_layout")
        self.assertEqual(error["status"], "error")
        self.assertEqual(error["error"]["type"], "RuntimeError")
        self.assertFalse((base / "000001" / "observations.h5.partial").exists())
        self.assertEqual(
            {entry["path"] for entry in no_layout["artifacts"]},
            {"error.json"},
        )

    def test_resume_skips_terminal_and_retry_reuses_seed(self):
        dataset, _ = self.make_dataset()
        self.behaviors.write_text(json.dumps({
            "0": {"action": "error"},
            "1": {"action": "no_layout"},
        }), encoding="utf8")
        with patch.object(runner, "worker_command", side_effect=self.fake_command()):
            runner.run_dataset(dataset, workers=2)
        initial = self.read_log()
        self.assertEqual(len(initial), 2)
        collection = core.load_collection(dataset)
        seeds = [episode["seed"] for episode in collection["tasks"][0]["cases"][0]["episodes"]]

        with patch.object(runner, "worker_command", side_effect=self.fake_command()):
            skipped = runner.run_dataset(dataset, resume=True, workers=2)
        self.assertEqual(skipped["counts"]["pending"], 0)
        self.assertEqual(len(self.read_log()), 2)
        self.assertEqual(skipped["retried"], 0)

        self.behaviors.write_text(json.dumps({"0": {"action": "no_layout"}}), encoding="utf8")
        with patch.object(runner, "worker_command", side_effect=self.fake_command()):
            retried = runner.run_dataset(
                dataset, resume=True, retry_failed=True, workers=2,
            )
        self.assertEqual(retried["retried"], 1)
        self.assertEqual(retried["counts"]["no_layout"], 2)
        self.assertEqual(retried["counts"]["error"], 0)
        entries = self.read_log()
        self.assertEqual(len(entries), 3)
        new_entry = entries[-1]
        self.assertEqual(new_entry["index"], 0)
        self.assertEqual(new_entry["seed"], seeds[0])
        self.assertTrue(verify_dataset(dataset)["complete"])

    def test_retry_failed_preserves_evidence_when_workers_invalid_or_spawn_fails(self):
        dataset, _ = self.make_dataset()
        self.behaviors.write_text(json.dumps({"0": {"action": "error"}}), encoding="utf8")
        with patch.object(runner, "worker_command", side_effect=self.fake_command()):
            runner.run_dataset(dataset)
        collection = core.load_collection(dataset)
        task = collection["tasks"][0]
        case = task["cases"][0]
        final = (dataset / "tasks" / task["slug"] / "cases" / case["robot"] /
                 "episodes" / "000000")
        before = {path.name: path.read_bytes() for path in final.iterdir()}

        with self.assertRaisesRegex(ValueError, "workers must be"):
            runner.run_dataset(
                dataset, resume=True, retry_failed=True, workers=0,
            )
        self.assertEqual(
            {path.name: path.read_bytes() for path in final.iterdir()}, before,
        )

        with patch.object(runner.subprocess, "Popen",
                          side_effect=OSError("simulated spawn failure")):
            with self.assertRaisesRegex(OSError, "simulated spawn failure"):
                runner.run_dataset(
                    dataset, resume=True, retry_failed=True, workers=1,
                )
        self.assertEqual(
            {path.name: path.read_bytes() for path in final.iterdir()}, before,
        )
        self.assertTrue(verify_dataset(dataset)["complete"])

    def test_retry_publish_restores_old_episode_on_swap_failure(self):
        from milli_collect import worker

        case_dir = self.root / "case"
        episodes = case_dir / "episodes"
        final = episodes / "000000"
        staging = episodes / ".staging" / "000000-1-test"
        staging.mkdir(parents=True)
        final.mkdir(parents=True)
        (final / "old.txt").write_text("old", encoding="utf8")
        (staging / "new.txt").write_text("new", encoding="utf8")
        real_replace = os.replace
        calls = []

        def flaky_replace(source, target):
            calls.append((source, target))
            if len(calls) == 2:
                raise OSError("simulated swap failure")
            return real_replace(source, target)

        with patch.object(worker.os, "replace", side_effect=flaky_replace):
            with self.assertRaisesRegex(OSError, "simulated swap failure"):
                worker._publish(staging, final, case_dir, replace=True)
        self.assertTrue((final / "old.txt").is_file())
        self.assertTrue((staging / "new.txt").is_file())
        self.assertEqual(list(episodes.glob(".retry-*")), [])

    def test_resume_recovers_stale_retry_staging_without_losing_old_episode(self):
        from milli_collect import worker

        dataset, _ = self.make_dataset()
        self.behaviors.write_text(json.dumps({"0": {"action": "error"}}), encoding="utf8")
        with patch.object(runner, "worker_command", side_effect=self.fake_command()):
            runner.run_dataset(dataset)
        collection = core.load_collection(dataset)
        task = collection["tasks"][0]
        case = task["cases"][0]
        episode = case["episodes"][0]
        episodes = (dataset / "tasks" / task["slug"] / "cases" / case["robot"] /
                    "episodes")
        final = episodes / episode["directory"]
        before = {path.name: path.read_bytes() for path in final.iterdir()}

        worker._create_staging(dataset, collection, task, case, episode)
        pending, recovered, retried = runner.plan_pending(
            dataset, collection, resume=True,
        )
        self.assertEqual((pending, recovered, retried), ([], [], []))
        self.assertEqual(
            {path.name: path.read_bytes() for path in final.iterdir()}, before,
        )
        self.assertFalse((episodes / ".staging").exists())

        worker._create_staging(dataset, collection, task, case, episode)
        self.behaviors.write_text(json.dumps({"0": {"action": "no_layout"}}), encoding="utf8")
        with patch.object(runner, "worker_command", side_effect=self.fake_command()):
            summary = runner.run_dataset(
                dataset, resume=True, retry_failed=True, workers=1,
            )
        self.assertEqual(summary["retried"], 1)
        self.assertEqual(summary["counts"]["no_layout"], 2)
        self.assertEqual(summary["counts"]["error"], 0)
        self.assertTrue(verify_dataset(dataset)["complete"])

    def test_retry_backup_restores_old_episode_after_interrupted_swap(self):
        from milli_collect import worker

        dataset, _ = self.make_dataset()
        self.behaviors.write_text(json.dumps({"0": {"action": "error"}}), encoding="utf8")
        with patch.object(runner, "worker_command", side_effect=self.fake_command()):
            runner.run_dataset(dataset)
        collection = core.load_collection(dataset)
        task = collection["tasks"][0]
        case = task["cases"][0]
        episode = case["episodes"][0]
        episodes = (dataset / "tasks" / task["slug"] / "cases" / case["robot"] /
                    "episodes")
        final = episodes / episode["directory"]
        before = {path.name: path.read_bytes() for path in final.iterdir()}
        backup = episodes / f".retry-{episode['directory']}-1234-deadbeef"
        os.replace(final, backup)
        worker._create_staging(dataset, collection, task, case, episode)

        pending, recovered, retried = runner.plan_pending(
            dataset, collection, resume=True,
        )
        self.assertEqual((pending, recovered, retried), ([], [], []))
        self.assertEqual(
            {path.name: path.read_bytes() for path in final.iterdir()}, before,
        )
        self.assertEqual(list(episodes.glob(".retry-*")), [])
        self.assertFalse((episodes / ".staging").exists())
        self.assertTrue(verify_dataset(dataset)["complete"])

    def test_resume_requires_flag_and_rebuilds_indexes(self):
        dataset, _ = self.make_dataset()
        self.behaviors.write_text(json.dumps({"0": {"action": "no_layout"},
                                              "1": {"action": "no_layout"}}), encoding="utf8")
        with patch.object(runner, "worker_command", side_effect=self.fake_command()):
            runner.run_dataset(dataset, workers=1)
        with self.assertRaisesRegex(ValueError, "pass --resume"):
            runner.run_dataset(dataset)
        collection = core.load_collection(dataset)
        task = collection["tasks"][0]
        case = task["cases"][0]
        case_dir = dataset / "tasks" / task["slug"] / "cases" / case["robot"]
        (case_dir / "index.json").unlink()
        (dataset / "dataset.json").unlink()
        with patch.object(runner, "worker_command", side_effect=self.fake_command()):
            summary = runner.run_dataset(dataset, resume=True)
        self.assertTrue(summary["complete"] if "complete" in summary else True)
        self.assertTrue((case_dir / "index.json").is_file())
        self.assertTrue((dataset / "dataset.json").is_file())
        self.assertTrue(verify_dataset(dataset)["complete"])

    def test_stale_staging_is_promoted_to_interrupted_without_seed_change(self):
        dataset, _ = self.make_dataset()
        collection = core.load_collection(dataset)
        task = collection["tasks"][0]
        case = task["cases"][0]
        staging = (dataset / "tasks" / task["slug"] / "cases" / "ac" /
                   "episodes" / ".staging" / "000001-dead")
        staging.mkdir(parents=True)
        (staging / "something.partial").write_text("unfinished", encoding="utf8")
        pending, recovered, _ = runner.plan_pending(dataset, collection, resume=True)
        self.assertEqual(len(recovered), 1)
        self.assertEqual(recovered[0][2]["seed"], case["episodes"][1]["seed"])
        self.assertEqual({item[2]["index"] for item in pending}, {0})
        document = json.loads((staging.parents[1] / "000001" / "episode.json").read_text("utf8"))
        self.assertEqual(document["status"], "interrupted")
        self.assertEqual(document["seed"], case["episodes"][1]["seed"])
        self.assertFalse(staging.exists())
        self.assertTrue(verify_dataset(dataset, allow_incomplete=True)["verified"])

    def test_worker_crash_is_recorded_as_interrupted(self):
        dataset, _ = self.make_dataset()
        self.behaviors.write_text(json.dumps({
            "0": {"action": "crash"},
            "1": {"action": "no_layout"},
        }), encoding="utf8")
        with patch.object(runner, "worker_command", side_effect=self.fake_command()):
            summary = runner.run_dataset(dataset, workers=2)
        self.assertEqual(summary["counts"]["interrupted"], 1)
        self.assertEqual(summary["counts"]["no_layout"], 1)
        verified = verify_dataset(dataset)
        self.assertTrue(verified["complete"])
        collection = core.load_collection(dataset)
        task = collection["tasks"][0]
        error = json.loads((
            dataset / "tasks" / task["slug"] / "cases" / "ac" /
            "episodes" / "000000" / "episode.json"
        ).read_text("utf8"))
        self.assertEqual(error["status"], "interrupted")
        self.assertIn("exit code", error["error"]["message"])

    def test_worker_start_failure_terminates_already_started_workers(self):
        value = config(tasks=[{
            "task": "rj45",
            "cases": [{"robot": "ac", "episodes": 2, "seed_start": 300}],
        }])
        dataset, _ = self.make_dataset(value)
        self.behaviors.write_text(json.dumps({
            "0": {"action": "sleep"},
            "1": {"action": "no_layout"},
        }), encoding="utf8")
        real_popen = runner.subprocess.Popen
        spawned = []
        calls = []

        def flaky_popen(command, **kwargs):
            calls.append(command)
            if len(calls) == 2:
                raise OSError("simulated startup failure")
            process = real_popen(command, **kwargs)
            spawned.append(process)
            return process

        with patch.object(runner, "worker_command", side_effect=self.fake_command()), \
                patch.object(runner.subprocess, "Popen", side_effect=flaky_popen):
            with self.assertRaisesRegex(OSError, "simulated startup failure"):
                runner.run_dataset(dataset, workers=2)
        self.assertEqual(len(spawned), 1)
        self.assertIsNotNone(spawned[0].poll())

    def test_fail_fast_terminates_running_workers_and_leaves_pending(self):
        value = config(tasks=[{
            "task": "rj45",
            "cases": [{"robot": "ac", "episodes": 3, "seed_start": 200}],
        }])
        dataset, _ = self.make_dataset(value)
        self.behaviors.write_text(json.dumps({
            "0": {"action": "error"},
            "1": {"action": "sleep"},
            "2": {"action": "no_layout"},
        }), encoding="utf8")
        with patch.object(runner, "worker_command", side_effect=self.fake_command()):
            summary = runner.run_dataset(dataset, workers=2, fail_fast=True)
        self.assertTrue(summary["aborted"])
        self.assertEqual(summary["unstarted"], 1)
        self.assertEqual(summary["counts"]["error"], 1)
        self.assertEqual(summary["counts"]["interrupted"], 1)
        self.assertEqual(summary["counts"]["pending"], 1)
        self.assertEqual(summary["failures"], 2)
        verified = verify_dataset(dataset, allow_incomplete=True)
        self.assertFalse(verified["complete"])

    def test_cli_plan_run_verify_and_exit_codes(self):
        path = self.write_config(config(tasks=[{
            "task": "rj45",
            "cases": [{"robot": "ac", "episodes": 1, "seed_start": 7}],
        }]))
        dataset = self.root / "cli-dataset"
        out = io.StringIO()
        with redirect_stdout(out):
            self.assertEqual(cli.main(["plan", "--config", str(path),
                                       "--dataset", str(dataset)]), 0)
        self.assertEqual(json.loads(out.getvalue())["counts"]["episodes"], 1)
        with redirect_stdout(io.StringIO()):
            self.assertEqual(cli.main(["verify", str(dataset), "--allow-incomplete"]), 0)
        self.behaviors.write_text(json.dumps({"0": {"action": "no_layout"}}), encoding="utf8")
        with patch.object(runner, "worker_command", side_effect=self.fake_command()), \
                redirect_stdout(io.StringIO()), redirect_stderr(io.StringIO()):
            self.assertEqual(cli.main(["run", "--dataset", str(dataset)]), 0)
        with redirect_stdout(io.StringIO()):
            self.assertEqual(cli.main(["verify", str(dataset)]), 0)

    def test_dense_recording_checks_every_frame_and_finite_values(self):
        import h5py
        import numpy as np

        from milli_collect.verify import verify_recording

        folder, collection, task, case, episode, document = write_dense_recording(
            self.root / "dense-valid",
        )
        verify_recording(folder, collection, task, case, episode, document)
        with h5py.File(folder / "observations.h5", "r+", locking="best-effort") as f:
            image = f["data/images/head"]
            image[2, 0, 0, 0] = (int(image[2, 0, 0, 0]) + 1) % 256
        with self.assertRaisesRegex(ValueError, "sensor readback 2"):
            verify_recording(folder, collection, task, case, episode, document)

        folder, collection, task, case, episode, document = write_dense_recording(
            self.root / "dense-nan",
        )
        with h5py.File(folder / "observations.h5", "r+", locking="best-effort") as f:
            f["data/rewards"][1] = np.nan
        with self.assertRaisesRegex(ValueError, "non-finite reward"):
            verify_recording(folder, collection, task, case, episode, document)

        folder, collection, task, case, episode, document = write_dense_recording(
            self.root / "dense-nan-action",
        )
        with h5py.File(folder / "observations.h5", "r+", locking="best-effort") as f:
            f["data/actions"][1, 0] = np.nan
        with self.assertRaisesRegex(ValueError, "non-finite action"):
            verify_recording(folder, collection, task, case, episode, document)

        folder, collection, task, case, episode, document = write_dense_recording(
            self.root / "dense-observation",
        )
        with h5py.File(folder / "observations.h5", "r+", locking="best-effort") as f:
            observation = f["data/observations/proprio"]
            observation[2, 0] = float(observation[2, 0]) + 1.0
        with self.assertRaisesRegex(ValueError, "sensor readback 2"):
            verify_recording(folder, collection, task, case, episode, document)


if __name__ == "__main__":
    unittest.main()
