"""Synthetic sensor histories for the outcome-based industrial graders (18–33)."""
import json
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

import mujoco as mj
import numpy as np

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import milli_sim
from milli_eval.common import TASKS
from milli_eval.protocol_v2 import assess, rules
from milli_eval.v2_rules import FAIL, PASS, UNKNOWN

with milli_sim.session():
    from datumplate import grade as datum
    from datumplate.layout import Nest
    from microstage import handover
    from microstage.layout import Deck
    from opticalseat.grade import engagement
    from wirepath import grade as wire


def rates(tape):
    return dict(ticks=len(tape), speed=True, effort=True, travel=True,
                speed_ratio=.2, effort_ratio=.2)


def score(number, detail):
    metrics = json.loads(json.dumps(detail, default=lambda value: value.tolist()))
    return assess(TASKS[number], {"detail": metrics, "fault": ""})


def rig(config):
    return SimpleNamespace(c=config, m=SimpleNamespace(opt=SimpleNamespace(iterations=42)))


def glass_tape(number):
    c = Deck()
    rows = {26: 12800, 27: 3400, 28: 7900, 29: 7900}
    r = np.zeros((rows[number], 160))
    r[:, 0] = np.arange(len(r)) * c.dt
    r[:, 5] = .05
    r[:, 8] = .045
    w = c.mass * 9.81
    a = handover.pane(r, c.target_slot)
    stock = c.initial_slide(c.target_slot)
    a[:, 3] = a[:, 8] = 1
    a[:1150, :3] = stock * .001
    a[:1150, 13] = w
    a[600:4400, 11:13] = .13
    a[1150:1300, :3] = (stock + [9., 0., 0.]) * .001
    a[1300:, :3] = (stock + [9., 0., 14.]) * .001
    if number == 27:
        return rig(c), r, a

    # Clear the spring and enter laterally. Four supports carry the slide.
    a[2750:3300, :3] = (c.target + [0., 2., 28.]) * .001
    a[3300:3500, :3] = (c.target + [0., 2., .15]) * .001
    a[3500:, :3] = c.target * .001
    r[2850:4400, 1] = .16
    r[2850:4400, 11] = .023
    a[3700:, 14] = w
    a[3700:, 26:30] = w / 4
    a[4450:, 18] = .06
    a[4450:, 15:17] = .02
    if number == 26:
        r[7650:8430, 1] = .16
        r[7650:8430, 11] = .023
        a[7650:, 15:19] = 0
        a[7900:9350, 11:13] = .13
        a[8100:, 14] = 0
        a[8100:, 26:30] = 0
        a[8100:8500, :3] = (c.target + [0., 0., 28.]) * .001
        a[8500:8750, :3] = (stock + [9., 0., 0.]) * .001
        a[8750:, :3] = stock * .001
        a[8750:, 13] = w
    return rig(c), r, a


def plate_tape(number):
    c = Nest()
    x = rig(c)
    x.mass = .065
    w = x.mass * 9.81
    release = 4450
    rows = {30: 16550, 31: 3400, 32: 4700, 33: 7750}
    r = np.zeros((rows[number], 80))
    r[:, 0] = np.arange(len(r)) * c.dt
    r[:, 20] = r[:, 15] = 1
    r[:1400, 12:15] = c.initial * .001
    r[:1400, 28:32] = w / 4
    r[500:, 24:26] = .15
    r[1400:, 12:15] = (c.target + [0., 0., 30.]) * .001
    if number != 31:
        r[2700:, 12:15] = (c.target + [0., 0., 9.5]) * .001
    if number in (30, 33):
        r[3000:, 12:15] = c.target * .001
        r[3000:, 32:35] = w / 3
        r[release:, 24:26] = 0
    r[:, 5] = .035
    r[:, 8] = .040
    r[:, 10] = .016
    r[:, 69] = 1
    if number == 30:
        for i in range(3):
            start = release + 3300 + 1700 * i
            touch = r[start:start + 1600]
            touch[:, 6:9] = c.touch[i] * .001
            touch[:, 35] = .4
            touch[:, 62] = -.4
            touch[:, 32:35] = (w + .4) / 3
    r[:, 1] = (r[:, 35] - c.probe_mass * 9.81) / c.probe_stiffness
    return x, r


def wire_tape():
    c = SimpleNamespace(gates=np.array([[20, 40, 2], [60, 40, 2], [100, 40, 2]]),
                        rise=2.5, throat=2.8, lip=.4, diameter=3., spacing=40., r=1.5,
                        boot=np.array([0, 0, 2]), origin=np.array([0, 0, 2]),
                        terminal=np.array([180, 40, 2]), row=40., bridge=np.array([50, 0, 4]),
                        box=np.array([10, 10, 4]), dt=.000025)
    # The grader checks the physical presence of the six retaining lips.
    nibs = ''.join(f'<geom type="sphere" size=".001" name="ear{j}{i}nib"/>'
                   for i in (0, 1) for j in range(3))
    m = mj.MjModel.from_xml_string(f'<mujoco><worldbody>{nibs}</worldbody></mujoco>')
    r = np.zeros((23000, 128))
    r[:, 0] = np.arange(len(r)) * c.dt
    r[:, 7:10] = c.boot * .001
    r[:, 10] = r[:, 13] = 1
    r[:50, 93:95] = .1
    r[20:6000, 89:91] = .1
    r[50:200, 9] = .016
    r[165:200, 8] = .04
    r[200:, 7:10] = c.terminal * .001
    r[200:, 95] = .03
    # Release for 150 ms before the load test, grasp again, prove and return.
    r[12000:16000, 89:91] = .1
    r[12010:15990, 9] = .016
    r[12010:15990, 95] = 0
    r[12010:15990, 70] = -.03
    r[:, 21] = r[:, 73] = .03
    r[:, 76] = r[:, 81] = 1
    r[:, 78] = .007
    for j in range(3):
        s = r[:, 36 + 12*j:48 + 12*j]
        s[:, 0] = j * .04 + .01
        s[:, 6] = s[:, 3] = 1
        s[:, 1] = .04
        s[:, 2] = .002
        k = 1400 + j * 500
        s[:k, 2] = .006
        s[k:k + 3, 2] = .0045
        s[k:k + 3, 7:9] = .01
        r[k:k + 3, 24 + 2*j:26 + 2*j] = .12
    return SimpleNamespace(c=c, m=m), r


class OutcomeGrading(unittest.TestCase):
    def assert_accepted(self, number, detail):
        self.assertEqual(detail["failed"], [])
        self.assertTrue(detail["passed"] and all(detail["checks"].values()))
        self.assertEqual(score(number, detail)["strict"], PASS)

    def test_lens_wait_and_retry(self):
        r = np.zeros((1800, 112))
        r[120, 63] = .00002
        self.assertIsNone(engagement(r, 100, 80, .000025))
        r[1700:, 63] = .1
        self.assertEqual(engagement(r, 100, 80, .000025), 1700)
        # A continuously loaded flank cannot be cut to simulate a new turn.
        r[120:, 63] = .1
        self.assertIsNone(engagement(r, 100, 80, .000025))

    def test_wire_final_order_and_proof(self):
        x, r = wire_tape()
        # An earlier K2 attempt completely withdrew above the lip.
        r[220:223, 50] = .0045
        r[220:223, 55:57] = .01
        r[220:223, 26:28] = .12
        r[223:840, 50] = .002
        for n, mode in [(23, "proof"), (24, "retain"), (25, "ordered")]:
            d = wire.judge(x, r, rates(r), mode)
            self.assert_accepted(n, d)
            self.assertTrue(d["order"])
            self.assertEqual(d["events_s"]["free"], .4)
        r[:, 70] = 0
        d = wire.judge(x, r, rates(r), "proof")
        self.assertFalse(d["passed"])
        self.assertIn("loaded_clip", d["failed"])

    def test_latch_requires_new_proof_after_break(self):
        x, r = wire_tape()
        # An early unlatch is recoverable with a new full placement and pull.
        r[3200, 24:26] = .12
        d = wire.judge(x, r, rates(r), "proof")
        self.assert_accepted(23, d)
        self.assertEqual(d["events_s"]["placed"], .080025)
        # Latch fails again after the 85 ms pull. A final closed clip is insufficient.
        r[15998, 24:26] = .12
        d = wire.judge(x, r, rates(r), "proof")
        self.assertTrue(d["checks"]["locked"] and d["checks"]["terminal"])
        self.assertTrue(d["checks"]["loaded_clip"])
        self.assertGreater(d["events_s"]["last_unsealed"], d["events_s"]["loaded"])
        self.assertFalse(d["passed"] or d["checks"]["return_after_test"])
        self.assertEqual(score(23, d)["strict"], FAIL)

    def test_wrong_clip_order(self):
        x, r = wire_tape()
        for a, b in ((38, 50), (43, 55), (44, 56), (24, 26), (25, 27)):
            r[:, [a, b]] = r[:, [b, a]]
        for n, mode in [(23, "proof"), (25, "ordered")]:
            d = wire.judge(x, r, rates(r), mode)
            self.assertFalse(d["order"] or d["passed"])
            self.assertEqual(score(n, d)["strict"], FAIL)

    def test_cycle_requires_installation_and_return(self):
        for removed in ("installation", "return"):
            x, r, a = glass_tape(26)
            if removed == "installation":
                a[4450:7650, 18] = 0
            else:
                a[-1, 13] = 0
            d = handover.judge2(x, r, rates(r), "cycle")
            self.assertFalse(d["passed"])
            self.assertFalse(d["checks"]["held_free" if removed == "installation" else "returned"])
            self.assertEqual(score(26, d)["strict"], FAIL)

    def test_glass_regrasp_keeps_protection(self):
        for n, mode in ((26, "cycle"), (27, "extract"), (28, "seat"), (29, "guided")):
            with self.subTest(task=n):
                x, r, a = glass_tape(n)
                a[850:870, 11] = 0
                a[3750:3810, 11:13] = 0
                a[8820:8880, 11:13] = 0
                d = handover.judge2(x, r, rates(r), mode)
                self.assert_accepted(n, d)
                self.assertFalse(d["diagnostics"]["held_together"])
                if n != 27:
                    self.assertAlmostEqual(d["stage"]["longest_ms"], 29.5)
                if n == 26:
                    self.assertAlmostEqual(d["rack"]["longest_ms"], 23.5)
                a[900, 21] = .002
                damaged = handover.judge2(x, r, rates(r), mode)
                self.assertIn("protected_area", damaged["failed"])
                self.assertEqual(score(n, damaged)["strict"], FAIL)

    def test_gauge_regrasp_and_measurement(self):
        for n, mode in ((30, "inspect"), (31, "lift"), (32, "first"), (33, "seat")):
            with self.subTest(task=n):
                x, r = plate_tape(n)
                r[1020:1040, 24] = 0
                if n in (30, 33):
                    r[3160:3220, 24:26] = 0
                d = datum.judge(x, r, rates(r), mode)
                self.assert_accepted(n, d)
                self.assertFalse(d["diagnostics"]["held_out"])
                if n in (30, 33):
                    self.assertAlmostEqual(d["events_s"]["release"], .2225)
                    self.assertAlmostEqual(d["sharing_ms"], 61.5)
                if n == 30:
                    r[:, 35] = 0
                    self.assertFalse(datum.judge(x, r, rates(r), mode)["passed"])
                elif n == 33:
                    r[-1, 32] = 0
                    self.assertFalse(datum.judge(x, r, rates(r), mode)["passed"])
                else:
                    r[-1, 24] = 0
                    self.assertFalse(datum.judge(x, r, rates(r), mode)["passed"])

    def test_ambiguous_prior_witnesses(self):
        for n, name in ((18, "snap"), (23, "return_after_test"), (31, "held"), (32, "waiting")):
            test = rules(TASKS[n])[name].test
            self.assertIsNone(test({"checks": {name: False}}))
            self.assertTrue(test({"checks": {name: True}}))
            self.assertFalse(test({"outcome_rule": "final_attempt_v1", "checks": {name: False}}))
        self.assertEqual(score(31, {})["strict"], UNKNOWN)


if __name__ == "__main__":
    unittest.main()
