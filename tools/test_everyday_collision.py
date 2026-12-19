"""Regression tests for transient contacts and closed-world scoring evidence."""

import unittest

import numpy as np

from milli_eval.protocol_v2 import assess
from milli_sim import environment
from tools.test_protocol_v2 import LENS


class MotionEvidence(unittest.TestCase):
    def test_complete_task_is_insufficient(self):
        def score(**changes):
            return assess(
                "lens",
                dict(
                    LENS,
                    success=True,
                    strict=True,
                    geometry=dict(LENS["geometry"], **changes),
                ),
            )["strict"]

        self.assertEqual(score(max_depth_mm=1.0, max_visual_mm=1.0), "PASS")
        for changes in (
            dict(max_depth_mm=1.00001),
            dict(max_visual_mm=2.0),
            dict(valid=False),
            dict(self_contact_steps=1),
            dict(first_violation={"reason": "robot_self_contact"}),
        ):
            self.assertEqual(score(**changes), "FAIL")
        for changes in (
            dict(steps=39),
            dict(steps=True),
            dict(valid=1),
            dict(max_depth_mm=float("nan")),
            dict(limit_mm=2.0),
        ):
            self.assertEqual(score(**changes), "UNKNOWN")
        legacy = dict(LENS)
        legacy.pop("geometry")
        self.assertEqual(assess("lens", legacy)["strict"], "UNKNOWN")

    def test_support_and_latch(self):
        with environment(
            task_id="lens", robot="piper", observation="proprio", command="joint", hz=50
        ) as (_, e):
            e.reset(seed=4)
            monitor = e.collision
            support = monitor.support
            self.assertTrue(monitor.valid)
            self.assertTrue(support.fingers)
            i, vertices, _, _ = support.fingers[0]
            _, height, center, _, _ = max(support.planes, key=lambda v: v[1])
            old = e.d.geom_xpos[i].copy()
            low = (vertices @ e.d.geom_xmat[i].reshape(3, 3)[2]).min()
            # Isolate the independent visual check without changing physical contacts.
            e.d.geom_xpos[i] = np.r_[center + 10.0, height - low - 0.004]
            monitor.boundary(e.m, e.d)
            self.assertTrue(monitor.valid)
            e.d.geom_xpos[i, :2] = center
            monitor.boundary(e.m, e.d)
            e.d.geom_xpos[i] = old
            monitor.boundary(e.m, e.d)
            self.assertFalse(monitor.valid)
            self.assertAlmostEqual(monitor.report()["max_visual_mm"], 4.0)
            self.assertEqual(monitor.violation["reason"], "finger_through_support")
            e._metrics["success"] = True
            self.assertTrue(e.report()["task_complete"])
            self.assertFalse(e.report()["success"])
            self.assertFalse(e.report()["strict"])
            e.reset(seed=4)
            self.assertTrue(e.collision.valid)
            e.step(np.concatenate([a.read(e.d) for a in e.arms]))
            report = e.report()
            self.assertEqual(report["geometry"]["steps"], report["ticks"])
            self.assertEqual(report["ticks"], 40)
            self.assertTrue(report["geometry"]["valid"])


if __name__ == "__main__":
    unittest.main()
