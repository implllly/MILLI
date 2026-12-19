"""Run with python -B tools/test_measure_assembly.py. No simulator is needed."""
from copy import deepcopy
import csv
import json
from pathlib import Path
import re
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
if __name__ == "__main__":
    sys.path.insert(0, str(ROOT))

from milli_eval.common import TASKS
from milli_eval.measure_assembly import measurements
from milli_eval.v2_assembly import rules


CONTRACTS = {i: {r.key: r for r in rules(i)} for i in range(10, 34)}


def read(i, key, metrics):
    return measurements(TASKS[i], CONTRACTS[i][key], metrics)


def archived(i):
    doc = json.loads((ROOT / f"diagnostics/failures/cases/{i}/grade.json").read_bytes())
    if i >= 23:
        mode = ("proof", "retain", "ordered", "cycle", "extract", "seat", "guided",
                "inspect", "lift", "first", "seat")[i - 23]
        return doc["v2" if i == 29 else "tasks"][mode]
    return doc if "detail" in doc else {"detail": doc}


class AssemblyMeasurements(unittest.TestCase):
    def test_every_native_check_and_rule(self):
        with (ROOT / "runner/data/MILLI-verdict-33.csv").open(encoding="utf-8-sig", newline="") as f:
            native = {int(row["编号"]): set(row["实际执行键"].split(" / ")) for row in csv.DictReader(f)}
        for i, rules_by_name in CONTRACTS.items():
            covered = set()
            for key, rule in rules_by_name.items():
                with self.subTest(task=i, key=key):
                    match = re.search(r"detail\.checks\.(\w+)", rule.source)
                    check = match[1]
                    covered.add(check)
                    for value in (True, False):
                        data = {"detail": {"checks": {check: value}}}
                        self.assertEqual(read(i, key, data), {"detail.checks." + check: value})
                    if rule.group == "diagnostic":
                        data = {"detail": {"diagnostics": {key: False}}}
                        self.assertEqual(read(i, key, data), {"detail.diagnostics." + key: False})
                    elif not rule.source.startswith("detail.checks."):
                        field = rule.source.split()[0].split(".")[1]
                        actual = {"solver_ok": False, "overlap_ok": True,
                                  "pin_depth_um": [0, 0.75]}.get(field, 0)
                        data["detail"][field] = actual
                        self.assertEqual(read(i, key, data),
                                         {"detail.checks." + check: False, "detail." + field: actual})
                    self.assertEqual(read(i, key, {"strict": True, "success": True,
                                                  "detail": {"passed": False, "failed": [key]}}), {})
            introduced = {10: {"pickup"}, 11: {"pickup"}, 14: {"return_grip"}, 15: {"proof_grip"}}
            self.assertEqual(covered, native[i] | introduced.get(i, set()), i)

    def test_missing_and_malformed(self):
        rule = CONTRACTS[10]["overlap"]
        for value in (None, [], {}, "yes", 1, {"detail": None}, {"detail": {"checks": []}},
                      {"detail": {"checks": {"numeric": 1}, "peak_um": float("inf")}}):
            self.assertEqual(read(10, "overlap", value), {})
        for bad in ("true", 0, 1, {}, ["x"]):
            self.assertEqual(read(26, "solver_ok", {"detail": {"solver_ok": bad}}), {})
        self.assertEqual(measurements([], rule, {}), {})
        self.assertEqual(measurements("ffc", None, {}), {})
        self.assertEqual(measurements("rj45", rule, {"peak_um": 0}), {})
        self.assertEqual(read(23, "opening", {"detail": {"clips": [None, {}, []]}}), {})
        self.assertEqual(read(29, "stage_overlap", {"stage": "broken"}), {})
        self.assertEqual(read(10, "overlap", {"checks": {"numeric": False}, "peak_um": None}),
                         {"checks.numeric": False, "peak_um": None})

    def test_actuation_and_partial_measurements(self):
        metrics = dict(actuation=dict(speed_ratio=1.04, effort_ratio=0.5, peak_v=[0.5, 1.2],
                                      speed_ticks=[3, 12], position_excess=[0.0, 0.0]),
                       detail=dict(checks=dict(ac_speed=False, ac_effort=True)))
        self.assertEqual(read(10, "ac_speed", metrics),
                         {"detail.checks.ac_speed": False, "actuation.speed_ratio": 1.04,
                          "actuation.peak_v": [0.5, 1.2], "actuation.speed_ticks": [3, 12]})
        self.assertEqual(read(13, "ac_travel", metrics), {"actuation.position_excess": [0.0, 0.0]})
        self.assertEqual(read(17, "ac_effort", metrics),
                         {"detail.checks.ac_effort": True, "actuation.effort_ratio": 0.5})
        self.assertEqual(read(20, "duration", {"ticks": 440000, "dt": 1e-5}),
                         {"ticks": 440000, "dt": 1e-5})

    def test_actual_failure_witnesses(self):
        board = read(11, "contacts", archived(11))
        self.assertFalse(board["detail.checks.contacts"])
        self.assertEqual(board["detail.contacts"], 66)
        self.assertEqual(board["detail.missing"], [57])
        relay = read(12, "no_interference", archived(12))
        self.assertGreater(relay["detail.peak_interference_N"], 10)
        bearing = read(15, "proof", archived(15))
        self.assertFalse(bearing["detail.checks.proof"])
        self.assertAlmostEqual(bearing["detail.proof_ms"], 0.26)
        self.assertEqual(read(23, "lift_challenge", archived(23)),
                         {"detail.checks.lift_challenge": False, "detail.events_s.tested": None})
        stage = read(29, "stage_overlap", archived(29))
        self.assertFalse(stage["detail.checks.stage_overlap"])
        self.assertEqual(stage["detail.stage.gap_ms"], 5.35)
        self.assertTrue(read(29, "gripped_to_seat", archived(29))["detail.stage.continuous"])
        self.assertEqual(read(28, "stage_overlap", archived(28)), {})
        self.assertEqual(read(30, "ordered", archived(30)),
                         {"detail.checks.ordered": False, "detail.gauge.sequence": [2, 1, 0]})
        self.assertEqual(read(30, "gauge_settled", archived(30))["detail.gauge.visits[0].longest_ms"],
                         158.05)
        self.assertIn("detail.clips[2].passed_s", read(25, "passage", archived(25)))
        self.assertIn("detail.thread.advance_mm", read(21, "turned", archived(21)))

    def test_paths_round_trip_without_mutating_archive(self):
        # These archived reports predate some meters. Only task 20 has no bundled example.
        for i in CONTRACTS.keys() - {20}:
            metrics = archived(i)
            original = deepcopy(metrics)
            for key in CONTRACTS[i]:
                with self.subTest(task=i, key=key):
                    values = read(i, key, metrics)
                    json.dumps(values, allow_nan=False)
                    for path, value in values.items():
                        raw = metrics
                        for field in re.split(r"\.|\[", path):
                            raw = raw[int(field[:-1])] if field.endswith("]") else raw[field]
                        self.assertIs(type(value), type(raw), path)
                        self.assertEqual(value, raw, path)
                        if isinstance(value, list):
                            self.assertIsNot(value, raw, path)
            self.assertEqual(metrics, original)


if __name__ == "__main__":
    unittest.main()
