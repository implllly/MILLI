"""Unit and process-orchestration tests for milli collect (no simulator required)."""
from contextlib import redirect_stderr, redirect_stdout
import io
import json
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
    )
elif action == "no_layout":
    finalize_failure(
        root, collection, task, case, episode, staging,
        status="no_layout", stage="prepare", exc_type="NoLayout",
        message="intentional test no layout",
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
        def command(root, task, case, episode):
            return [
                sys.executable, str(self.helper),
                "--dataset", str(root),
                "--task-slug", task["slug"],
                "--robot", case["robot"],
                "--episode", str(episode["index"]),
                "--behaviors", str(self.behaviors),
                "--log", str(self.log),
                "--repo", str(Path(__file__).resolve().parents[1]),
            ]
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
        ]
        for index, (value, message) in enumerate(cases):
            with self.subTest(message=message), self.assertRaisesRegex(ValueError, message):
                path = self.write_config(value, f"invalid-{index}.json")
                plan_dataset(path, self.root / f"invalid-{index}")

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


if __name__ == "__main__":
    unittest.main()
