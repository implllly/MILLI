"""Exercise public policy settings independently of rendering and long rollouts."""
from dataclasses import asdict
from pathlib import Path
import json
import unittest

import numpy as np

import milli_sim
from engine.milli_robots.protocol import COMMANDS, CONTROL_HZ, INTERFACE_VERSION, OBSERVATIONS
from milli_eval.cli import entry, worker_args
from scorecard import unified
from scorecard.schedule import DEFAULTS


class RobotProtocol(unittest.TestCase):
    def test_report_snapshot(self):
        from engine.milli_robots.signals import plain

        values = np.array([1.25, 2.5])
        source = {"detail": {"solver": values[0], "checks": {"numeric": np.bool_(True)},
                             "loads": (np.int64(2), values)}}
        report = plain(source)
        detail = report["detail"]
        self.assertIs(type(detail["solver"]), float)
        self.assertIs(detail["checks"]["numeric"], True)
        self.assertIs(type(detail["loads"][0]), int)
        self.assertEqual(report, json.loads(json.dumps(report, allow_nan=False)))
        detail["loads"][1][0] = 0.
        self.assertEqual(values[0], 1.25)

    def test_shared_parameters(self):
        with milli_sim.session():
            from milli_layouts import task
            from milli_living import task as life
            industrial = task(1)
            everyday = life("life/lens")
            for hz in CONTROL_HZ:
                for command in COMMANDS:
                    with self.subTest(hz=hz, command=command):
                        options = dict(hz=hz, command=command, horizon=2, views="active", hand="auto")
                        random = industrial.open(**options)
                        home = everyday.open(**options)
                        try:
                            self.assertEqual(asdict(industrial.protocol(random.settings)), asdict(home.protocol))
                            self.assertEqual(home.protocol.render_threads, 1)
                        finally:
                            random.close()
                            home.close()

    def test_reject_before_allocation(self):
        with milli_sim.session() as wc:
            from milli_layouts import task
            from milli_living import task as life
            for case in (task(1), life("life/lens"), wc.index()["base/01-ac-n00"]):
                for options in (dict(hz=800), dict(hz=True), dict(horizon=0), dict(horizon=10**9),
                                dict(command="policy_local"), dict(observation="private"),
                                dict(views="review"), dict(maximum_chunk=65), dict(width=80),
                                dict(samples=513), dict(render_threads=65), dict(horizon=1, stride=2)):
                    with self.subTest(task=case.task, options=options), self.assertRaises(ValueError):
                        case.open(**options)

    def test_scorecard_and_cli_use_shared_options(self):
        selection = dict(arm="ac", domain=None, capability=None, tasks=["rj45", "lens"], seed=0, episodes=1)
        self.assertEqual(DEFAULTS["revision"], INTERFACE_VERSION)
        for observation in OBSERVATIONS:
            with self.subTest(observation=observation):
                plan, _ = unified.build(selection, dict(DEFAULTS, observation=observation, hz=1000))
                for case in plan["cases"]:
                    opts = dict(plan["defaults"], **case, agent="example:make", views="active", hand="auto")
                    kind = opts.pop("track")
                    declared = entry(kind, opts)["declared"]
                    cmd = worker_args(kind, opts, Path("out"))
                    self.assertEqual(declared["threads"], 1)
                    for arg in ("--hz=1000", "--render-threads=1", "--views=active", "--hand=auto"):
                        self.assertIn(arg, cmd)
        with self.assertRaises(ValueError):
            unified.build(selection, dict(DEFAULTS, hz=800))


if __name__ == "__main__":
    unittest.main()
