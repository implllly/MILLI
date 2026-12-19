"""Synthetic native observer traces for tasks 13–15 and 17. Requires the engine environment."""

import json
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

import numpy as np

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import milli_sim
from milli_eval.protocol_v2 import assess
from milli_eval.v2_rules import FAIL, PASS

with milli_sim.session():
    from springwire import grade as wire
    from spindlering import grade as ring


def verdict(task, grade):
    checks = dict(grade["checks"], ac_speed=True, ac_effort=True, ac_travel=True)
    detail = json.loads(json.dumps(dict(grade, checks=checks), allow_nan=False))
    return assess(task, {"fault": "", "detail": detail})["strict"]


def trace(length, width, mass, **cell):
    opt = NS(timestep=20e-6, gravity=(0, 0, -10), iterations=60)
    model = NS(opt=opt, body=lambda _: NS(id=0), body_subtreemass=[mass])
    watch = NS(c=NS(at=np.zeros(3), R=np.eye(3), **cell), m=model, width=width)
    r = np.zeros((length, width))
    r[:, 0] = np.arange(length) * opt.timestep
    r[:, 4] = 1.0
    return watch, r


def terminal(service=False):
    w, r = trace(
        15000 if service else 8500,
        84,
        0.01,
        source=np.array([10.0, 0, 0]),
        hold=22.0,
        crimp=10.0,
        well=2.0,
        row=0,
        pos=0,
    )
    r[:200, 1], r[1, 34], r[2:200, 3] = 0.01, 0.1, 0.017
    r[170:200, 3], r[200:240, 3], r[240:, 3] = -0.004, -0.005, -0.012
    r[1:2241, 14:18], r[240:, 8], r[240:, 22:24] = 0.2, 0.2, 0.4
    r[241:2241, 18], r[241:2241, 28:30] = 0.82, -0.36  # exactly 40 ms
    r[2241:, 39], r[2241:, 52], r[2241:, 55], r[2241:, 59] = 0.1, 0.06, 0.01, 0.02
    if service:
        r[8500:8900, 14:18] = 0.2
        r[8501:8850, [19, 77, 9, 8, 23]] = [1.7, 1.36, 0.00056, 0.24, 0.01]
        r[8850:8870, 3], r[8850:, 22:24] = 0.005, 0
        r[8870:, 1:4], r[8870:, 34:36] = [0.01, 0, 0], 0.1
    return w, r


def bearing(proof=False):
    w, r = trace(
        25000 if proof else 16000,
        96,
        0.06,
        hub=np.zeros(3),
        upper=10.0,
        width_b=5.0,
        pickup=np.array([50.0, 0, 0]),
        ring_source=np.array([30.0, 0, 0]),
        shaft=10.0,
        groove=9.5,
        axial=1.0,
        gap_z=-0.5,
    )
    r[:, 11], r[:, 62], r[:, 65] = 1.0, 0.05, 0.05
    r[:1603, 1], r[:1602, 26], r[1602:1605, 3] = 0.05, 0.1, [0.010, 0.015, 0.005]
    r[:1606, 21:25], r[:1606, 66] = 0.3, 0.048
    r[1605:, 31], r[1606:, 28:31], r[1606:, 66] = 0.6, 0.2, 0.054
    r[:7003, 8], r[7000, 37], r[7002, 10] = 0.03, 0.05, 0.006
    r[7001:7006, 39:41], r[7001:7006, 73:75] = 32.0, [0.009, 0.1]
    r[7003:7006, 80:82], r[7003:7006, 82:84] = 10.1, [[11, 12], [1, 2], [-0.5, 0.5]]
    r[7006:, 80:84], r[7006:, 44], r[7006:, 87] = [9.5, 9.5, -0.5, 0.5], 29.0, 4
    if proof:
        r[13200:17400, 21:25], r[13200:17400, 66] = 0.3, 0.048
        r[14800:17300, [3, 25, 35]] = [0.0001, 1.65, 1.05]  # exactly 50 ms
        r[14800:17300, 28:32] = 0
    return w, r


class ContactWindows(unittest.TestCase):
    def test_carry_and_depth_boundary(self):
        for start, steps, ok in [
            (10, 30, True),
            (10, 31, False),
            (170, 30, True),
            (180, 21, False),
            (190, 20, True),
            (210, 21, False),
        ]:
            with self.subTest(start=start, steps=steps):
                w, r = terminal()
                r[start : start + steps, 14] = 0.13
                g = wire.judge(w, r)
                self.assertEqual(g["failed"], [])
                self.assertEqual(g["diagnostics"]["hold"], ok)
                self.assertEqual(verdict("terminal", g), PASS)
                self.assertAlmostEqual(g["drop_ms"], 0.02 * steps)
                self.assertAlmostEqual(g["strict_drop_ms"], 0.02 * steps if start + steps > 200 else 0)

    def test_crossing_also_counts_toward_carry(self):
        w, r = terminal()
        r[181:201, 14] = 0.13  # 19 carry steps, 20 steps subject to the strict limit
        g = wire.judge(w, r)
        self.assertTrue(g["passed"] and g["carry_single_face"])
        self.assertAlmostEqual(g["strict_drop_ms"], 0.4)
        self.assertAlmostEqual(g["carry_drop_total_ms"], 0.38)
        r[190, 15] = 0.13
        g = wire.judge(w, r)
        self.assertFalse(g["carry_single_face"])
        self.assertFalse(g["diagnostics"]["hold"])
        self.assertEqual(g["failed"], [])
        r[190, 15], r[10:40, 14], r[50:80, 15] = 0.2, 0.13, 0.13
        g = wire.judge(w, r)
        self.assertTrue(g["carry_single_face"])
        self.assertAlmostEqual(g["carry_drop_total_ms"], 1.58)
        self.assertFalse(g["diagnostics"]["hold"])
        self.assertEqual(verdict("terminal", g), PASS)

    def test_carry_budget_and_service(self):
        w, r = terminal(True)
        r[10:40, 14], r[50:80, 15] = 0.13, 0.13
        g = wire.judge(w, r, True)
        self.assertEqual(g["failed"], [])
        self.assertEqual(verdict("terminal-release", g), PASS)
        self.assertAlmostEqual(g["carry_drop_total_ms"], 1.2)
        for i, column, failure in [(90, 16, "hold"), (20, 15, "hold"), (8860, 16, "return_grip")]:
            r[i, column] = 0.13
            g = wire.judge(w, r, True)
            self.assertFalse(g["diagnostics"][failure])
            self.assertEqual(verdict("terminal-release", g), PASS)
            r[i, column] = 0.2
        r[241, 18] = 0.79
        self.assertIn("pull", wire.judge(w, r, True)["failed"])

    def test_support_duration_and_protections(self):
        for proof in (False, True):
            w, r = bearing(proof)
            mode = "complete" if proof else "install"
            # Stub only the groove geometry. All checks use the native observer columns.
            with patch.object(ring, "ledge", return_value=(10.0, 10.0)):
                r[6860:6865, 28:31] = [0.075, 0.25, 0.275]
                r[6865, 28:31] = [0.25, 0.075, 0.275]  # six consecutive, including a change of pad
                self.assertFalse(ring.judge(w, r, mode)["diagnostics"]["uninterrupted_support"])
                r[6865, 28:31] = 0.2
                r[6870:6875, 28:31] = [0.25, 0.075, 0.275]
                g = ring.judge(w, r, mode)
                self.assertEqual(g["failed"], [])
                self.assertEqual(verdict("bearing-lock" if proof else "circlip", g), PASS)
                self.assertAlmostEqual(g["support_drop_ms"], 0.1)
                self.assertAlmostEqual(g["support_drop_total_ms"], 0.2)
                for i, column, value in [
                    (6890, 28, 0.075),
                    (6860, 29, 0.075),
                    (7006, 28, 0.075),
                    (6890, 31, 0.5),
                    (6890, 21, 0.001),
                    (6890, 1, 0.00004),
                    (6890, 3, 0.000021),
                    (6890, 26, 0.002),
                    (6890, 33, 0.026),
                    (6890, 66, 0.053),
                    (6890, 62, 0.018),
                ]:
                    with self.subTest(mode=mode, tick=i, column=column):
                        old, r[i, column] = r[i, column], value
                        g = ring.judge(w, r, mode)
                        self.assertFalse(g["diagnostics"]["uninterrupted_support"])
                        self.assertEqual(g["failed"], [])
                        self.assertEqual(g["support_protected"], (i, column) == (6890, 28))
                        r[i, column] = old
                r[6890, 4:6] = np.cos(0.001), np.sin(0.001)
                self.assertFalse(ring.judge(w, r, mode)["diagnostics"]["uninterrupted_support"])
                r[6890, 4:6] = 1.0, 0.0
                if proof:
                    r[14800, 25] = 1.61
                    self.assertIn("proof", ring.judge(w, r, mode)["failed"])


if __name__ == "__main__":
    unittest.main()
