"""Exercise task 30 through the native sensor tape and the reported v2 checks."""

import json
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

import numpy as np

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import milli_sim
from milli_eval.credit_assembly import partial
from milli_eval.measure_assembly import measurements
from milli_eval.protocol_v2 import assess, rules
from milli_eval.v2_rules import FAIL, PASS, UNKNOWN

with milli_sim.session():
    from datumplate.grade import inspection


def probe(sequence, *, heights=None, offsets=None, forces=None, durations=None):
    """One sample per millisecond. Each visit is separated by a contact-free lift."""
    c = SimpleNamespace(
        dt=0.001,
        center=np.zeros(3),
        thick=0.0,
        probe_mass=0.001,
        probe_stiffness=400.0,
        probe_damping=1.0,
        touch=np.array([[0.0, 0.0], [10.0, 0.0], [20.0, 0.0]]),
    )
    rig = SimpleNamespace(c=c, mass=1 / 9.81)
    spans = [(durations or {}).get(i, 80) for i in range(len(sequence))]
    tape = np.zeros((150 + sum(spans) + len(spans) + 80, 80))
    tape[:, 0] = np.arange(len(tape)) * c.dt
    tape[:, 5] = 0.023  # hand clear
    tape[:, 8] = 0.005  # stylus retracted
    tape[:, 10] = 0.016
    tape[:, 69] = 1.0
    start = 150
    for i, (station, duration) in enumerate(zip(sequence, spans)):
        visit = tape[start : start + duration]
        visit[:, 6] = (c.touch[station, 0] + (offsets or {}).get(i, 0.0)) / 1000
        visit[:, 8] = 0.0
        visit[:, 35] = (forces or {}).get(i, 0.4)
        tape[start + duration, 8] = (heights or {}).get(i, 5.0) / 1000
        start += duration + 1
    # Match the plunger force and distribute its reaction across the three rests.
    tape[:, 1] = (tape[:, 35] - c.probe_mass * 9.81) / c.probe_stiffness
    tape[:, 62] = -tape[:, 35]
    load = rig.mass * 9.81 - tape[:, 62]
    tape[:, 32:35] = load[:, None] / 3
    seated = np.ones(len(tape), dtype=bool)
    return inspection(rig, tape, 149, seated, seated, load)


def archived(number):
    path = Path(__file__).resolve().parents[1] / f"diagnostics/failures/cases/{number}/grade.json"
    return json.loads(path.read_bytes())["tasks"]["inspect"]


class GaugeRecheck(unittest.TestCase):
    def test_allowed_sequences_and_evidence(self):
        for sequence in ([0, 1, 2], [0, 0, 1, 2], [0, 1, 1, 2], [0, 1, 2, 2]):
            with self.subTest(sequence=sequence):
                gauge, checks = probe(sequence, offsets={0: 0.25})
                self.assertTrue(all(checks.values()), checks)
                self.assertEqual(gauge["sequence"], sequence)
                self.assertEqual(gauge["count"], len(sequence))
                metrics = archived(31)
                metrics["fault"] = ""
                metrics["detail"]["checks"].update(checks)
                metrics["detail"]["gauge"] = gauge
                self.assertEqual(assess("gauge-inspect", metrics)["strict"], PASS)
                actual = measurements("gauge-inspect", rules("gauge-inspect")["gauge_settled"], metrics)
                for i in range(len(sequence)):
                    self.assertEqual(actual[f"detail.gauge.visits[{i}].longest_ms"], 80.0)

    def test_order_coverage_and_limit(self):
        for sequence in (
            [2, 1, 0],
            [0, 2],
            [0, 1, 1],
            [0, 1, 0, 2],
            [0, 1, 2, 1],
            [0, 0, 1, 1, 2],
            [0, 1, 1, 1, 2],
        ):
            with self.subTest(sequence=sequence):
                _, checks = probe(sequence)
                self.assertFalse(checks["ordered"])

    def test_no_best_of_two(self):
        for i in (1, 2):
            for field, value in (("durations", 79), ("offsets", 0.251), ("forces", 0.30), ("forces", 0.56)):
                with self.subTest(visit=i, field=field, value=value):
                    _, checks = probe([0, 1, 1, 2], **{field: {i: value}})
                    self.assertTrue(checks["ordered"])
                    self.assertFalse(checks["gauge_settled"])
                    if field == "offsets":
                        self.assertFalse(checks["gauge_addresses"])

    def test_lift_and_peak(self):
        gauge, checks = probe([0, 1, 1, 2], heights={1: 4.5}, durations={1: 40, 2: 40})
        self.assertEqual(gauge["count"], 3)
        self.assertFalse(checks["gauge_settled"])
        _, checks = probe([0, 1, 1, 2], heights={1: 4.501})
        self.assertTrue(all(checks.values()))
        _, checks = probe([0, 1, 1, 2], forces={2: 0.665})
        self.assertFalse(checks["stylus_force"])

    def test_partial_credit_counts_sites_once(self):
        rule = rules("gauge-inspect")["gauge_addresses"]
        for sequence, score in (
            ([0, 0, 1], 2 / 3),
            ([0, 1, 1], 2 / 3),
            ([0, 0], 1 / 3),
            ([0, 1, 0], None),
            ([0, 0, 1, 1], None),
        ):
            with self.subTest(sequence=sequence):
                gauge, checks = probe(sequence)
                actual = measurements("gauge-inspect", rule, {"gauge": gauge, "checks": checks})
                credit = partial("gauge-inspect", rule.key, actual)
                self.assertEqual(credit and credit[0], score)
                del actual["gauge.recheck_limit"]
                self.assertIsNone(partial("gauge-inspect", rule.key, actual))

    def test_old_four_visit_flags_cannot_be_reused(self):
        metrics = archived(31)
        gauge, checks = probe([0, 1, 1, 2])
        metrics["detail"]["gauge"] = gauge
        del gauge["recheck_limit"]
        changed = ("gauge_addresses", "ordered", "gauge_settled")
        for flag in (True, False):
            metrics["detail"]["checks"].update(dict.fromkeys(changed, flag))
            outcome = assess("gauge-inspect", metrics)["checks"]
            self.assertEqual([outcome[k] for k in changed], [UNKNOWN] * 3)
            self.assertEqual(outcome["gauge_retracted"], PASS)

    def test_historical_checks_and_missing_evidence(self):
        self.assertEqual(assess("gauge-inspect", archived(30))["checks"]["ordered"], FAIL)
        metrics = archived(31)
        self.assertEqual(assess("gauge-inspect", metrics)["checks"]["ordered"], PASS)
        del metrics["detail"]["checks"]["gauge_settled"]
        self.assertEqual(assess("gauge-inspect", metrics)["checks"]["gauge_settled"], UNKNOWN)


if __name__ == "__main__":
    unittest.main()
