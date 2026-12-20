"""CPU-only discovery, split and partial-result checks for the MILLI XPolicyLab bridge."""
import csv
import os
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from milli_eval import bundle, cli, evaluation, ledger, points, protocol_v2
from milli_eval.common import load, save
from xpl_client import parse_args, plan
from xpl_result import publish, summarize
from xpl_tasks import task_listing


class TaskTests(unittest.TestCase):
    def args(self, *argv):
        with patch.object(sys, "argv", ["eval", "--policy_name", "demo_policy", *argv]):
            return parse_args()

    def test_registry_and_all_native_commands(self):
        info = task_listing(self.args())
        self.assertEqual(info["version"], protocol_v2.VERSION)
        self.assertEqual(info["by_domain"], {"industrial": 33, "everyday": 30})
        self.assertEqual(info["robot_tasks"], 435)
        self.assertEqual({t["task"] for t in info["entries"]}, set(protocol_v2.catalog()))
        pairs = set()
        for task in info["entries"]:
            for robot, cfg in task["env_cfg_by_robot"].items():
                args = self.args("--task_name", str(task["native_id"]), "--arm", robot,
                                 "--env_cfg_type", cfg, "--frames", "2")
                spec = plan(args)
                opts = {**spec["defaults"], **spec["cases"][0]}
                track = opts.pop("track")
                job = cli.entry(track, opts)
                self.assertEqual(job["task"], task["task"])
                self.assertEqual(job["robot"], robot)
                self.assertIn("--seed=0", cli.worker_args(track, opts, Path("probe")))
                pairs.add((job["task"], robot))
        self.assertEqual(len(pairs), info["robot_tasks"])

    def test_batches_and_native_environment(self):
        for cfg, count in (("single6", 39), ("single7", 34), ("dual6", 54), ("dual7", 30)):
            args = self.args("--tasks", "all", "--env_cfg_type", "milli_" + cfg, "--seeds", "0,7")
            spec = plan(args)
            self.assertEqual(len(spec["cases"]), 2 * count)
            self.assertEqual([c["seed"] for c in spec["cases"]], [0, 7] * count)
        with patch.dict(os.environ, MILLI_XPL_TASKS="life/lens,10", MILLI_XPL_SEEDS="9,10",
                        MILLI_XPL_FRAMES="2", MILLI_XPL_OUT="runs/example"):
            args = self.args()
            spec = plan(args)
            self.assertEqual(args.out, Path("runs/example"))
            self.assertEqual(spec["defaults"]["frames"], 2)
            self.assertEqual([c["track"] for c in spec["cases"]], ["life", "life", "random", "random"])
            self.assertEqual(spec["cases"][-1]["number"], 10)

    def test_reject_invalid_selections(self):
        for argv in (("--tasks", "1"), ("--tasks", "lens,life/lens"), ("--tasks", "life/ffc"),
                     ("--tasks", "lens", "--domain", "industrial"), ("--tasks", "999"),
                     ("--seeds", "2,2"), ("--seeds", "-1"), ("--seeds", "4294967296"),
                     ("--plan", "example.json", "--tasks", "all"), ("--tasks", "lens,"),
                     ("--frames", "0"), ("--frames", "99999"), ("--arm", "panda")):
            with self.subTest(argv=argv), self.assertRaises(ValueError):
                plan(self.args(*argv))

    def test_held_out(self):
        data = dict(task="lens", config="milli_dual6", frequency=10, episodes=[dict(seed=1, layout_id="a")],
                    held_out=[dict(seed=2, layout_id="b"), dict(seed=3, layout_id="c")])
        self.assertEqual(plan(self.args("--seeds", "3,2"), data)["cases"], [{"seed": 3}, {"seed": 2}])
        for argv in (("--seeds", "1"), ("--seeds", "8"), ("--tasks", "all"),
                     ("--episodes", "3"), ("--env_cfg_type", "milli_single6")):
            with self.subTest(argv=argv), self.assertRaises(ValueError):
                plan(self.args(*argv), data)

    def _publish_episode(self, row, metrics=None):
        with TemporaryDirectory() as folder:
            out = Path(folder)
            root = out / "eval"
            (root / "records").mkdir(parents=True)
            summary = ledger.summarize([row], "id")
            key = row["episode_id"]
            if metrics is not None:
                details = {key: evaluation.episode(row, metrics)}
                summary["scorecard"] = points.build([row], details, summary["milli"])
            save(root / "records/plan.json", {})
            save(root / "summary.json", summary)
            save(root / "records/manifest.json", dict(run_id="id", episodes={key: row}))
            with patch("xpl_result.verify", return_value=dict(run_id="id")):
                result = publish(out)
            with (out / "episodes.csv").open() as f:
                return result, next(csv.DictReader(f))

    def test_public_results_keep_safety_separate(self):
        from tools.test_protocol_v2 import episode, LENS

        metrics = dict(LENS, fault="unreachable_pose")
        result, case = self._publish_episode(episode("lens", metrics), metrics)
        rates = result["groups"][0]
        self.assertEqual(result["schema_version"], "milli.xpl.results/2")
        self.assertEqual(result["success_rate"], 1.)
        self.assertEqual(result["functional_counts"], {"PASS": 1})
        self.assertEqual((rates["functional_rate"], rates["safety_rate"]), (1., 0.))
        self.assertEqual(rates["by_domain"]["everyday"]["functional_rate"], 1.)
        self.assertEqual(rates["by_task"]["lens"]["task_score"], 100.)
        self.assertEqual((rates["milli_score"], rates["dimension_scores"]["insertion"]), (100., 100.))
        self.assertEqual((case["functional"], case["safety"]), ("true", "FAIL"))
        self.assertNotIn("strict", case)
        self.assertNotIn("strict_rate", rates)

    def test_legacy_results_keep_strict_verdict(self):
        from tools.test_unified import row

        result, case = self._publish_episode(row("lens", 0, False))
        self.assertEqual(result["schema_version"], "milli.xpl.results/1")
        self.assertEqual(result["success_rate"], 0.)
        self.assertEqual(result["strict_counts"], {"FAIL": 1})
        self.assertEqual(case["strict"], "false")
        self.assertNotIn("functional", case)

    def test_missing_rollouts_and_integrity(self):
        with TemporaryDirectory() as root:
            out = Path(root)
            evaluation = out / "eval"
            spec = plan(self.args("--tasks", "lens,ffc"))
            jobs = []
            for case in spec["cases"]:
                opts = {**spec["defaults"], **case}
                jobs.append(cli.entry(opts.pop("track"), opts))
            cli.initialize(evaluation, jobs, dict(width=320, fps=10, samples=1, threads=1, renderer="mujoco"))
            save(out / "provenance.json", dict(policy="demo_policy", checkpoint_verified=False))
            bundle.publish(evaluation, final=False)
            pending = publish(out)
            self.assertIsNone(pending["success_rate"])
            self.assertEqual(pending["missing"], 2)
            self.assertFalse(pending["verification"]["complete"])
            cli.failure(evaluation, jobs[0], RuntimeError("no model"))
            bundle.publish(evaluation)
            recorded = publish(out)
            self.assertEqual(recorded, summarize(evaluation))
            self.assertEqual(recorded["functional_counts"], {"UNKNOWN": 2})
            self.assertEqual(recorded["failed"], 0)
            self.assertIsNone(recorded["success_rate"])
            self.assertTrue((evaluation / "evaluation.json").is_file())
            with (out / "episodes.csv").open() as f:
                rows = list(csv.DictReader(f))
            self.assertEqual([r["score_status"] for r in rows], ["error", "pending"])
            self.assertEqual([r["functional"] for r in rows], ["", ""])
            self.assertEqual([r["functional_status"] for r in rows], ["UNKNOWN", "UNKNOWN"])
            self.assertNotIn("strict", rows[0])
            save(evaluation / "summary.json", dict(load(evaluation / "summary.json"), planned=1))
            with self.assertRaisesRegex(ValueError, "summary mismatch"):
                summarize(out)


if __name__ == "__main__":
    unittest.main()
