"""Offline tests. Run python -B tools/test_industrial_dimensions.py."""
import csv
import json
from collections import Counter, defaultdict
from copy import deepcopy
from pathlib import Path
import sys
import unittest


ROOT = Path(__file__).resolve().parents[1]
if __name__ == "__main__":
    sys.path.insert(0, str(ROOT))

from milli_eval.industrial_dimensions import TASKS, evaluate


def rows(name):
    with (ROOT / "runner" / "data" / name).open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))


class IndustrialDimensions(unittest.TestCase):
    def test_catalog(self):
        counts = dict(mounting=23, insertion=19, locking=16, loosening=4, inspection=8)
        self.assertEqual(set(TASKS), set(range(1, 34)))
        self.assertEqual(Counter(d for _, _, rules in TASKS.values() for d in rules), counts)
        for row in rows("dimensions.csv"):
            number = int(row["task_number"])
            zh, en, rules = TASKS[number]
            self.assertIn(row["task_zh"], zh)
            self.assertIn(row["task"], en)
            self.assertEqual(set(rules), {d for d in counts if row[d] == "1"})
            self.assertTrue(all(rules.values()))
            for strict in (True, False):
                self.assertEqual(evaluate(number, {"strict": strict}), dict.fromkeys(rules))

    def test_every_measured_check(self):
        # Start with the actual native key set for each reference, then change
        # one measurement at a time, including shared checks (RJ45 and M.2).
        effects = defaultdict(lambda: defaultdict(set))
        for row in rows("metrics.csv"):
            effects[int(row["task_number"])][row["check"]].add(row["dimension"].lower())
        for row in rows("MILLI-verdict-33.csv"):
            number = int(row["编号"])
            keys = row["实际执行键"].split(" / ")
            self.assertTrue(effects[number].keys() <= set(keys))
            passed = dict.fromkeys(TASKS[number][2], True)
            checks = dict.fromkeys(keys, True)
            metrics = {"strict": False, "detail": {"checks": checks}}
            self.assertEqual(evaluate(number, metrics), passed)
            for key, dimensions in effects[number].items():
                with self.subTest(number=number, key=key):
                    checks[key] = False
                    self.assertEqual(evaluate(number, metrics), {**passed, **dict.fromkeys(dimensions, False)})
                    del checks[key]
                    self.assertEqual(evaluate(number, metrics), {**passed, **dict.fromkeys(dimensions)})
                    checks[key] = True

    def test_archived_reports(self):
        rj45 = json.loads((ROOT / "diagnostics/rj45/report.json").read_text(encoding="utf8"))["metrics"]
        original = deepcopy(rj45)
        self.assertEqual(evaluate(1, rj45), dict(insertion=False, locking=True, inspection=True))
        self.assertEqual(rj45, original)
        usb = json.loads((ROOT / "runner/sample/demo/report.json").read_text(encoding="utf8"))["metrics"]
        self.assertEqual(evaluate(2, usb), {"insertion": False})

    def test_archived_failures_outside_and_inside_dimensions(self):
        cases = ROOT / "diagnostics" / "failures" / "cases"
        # Relay fails no_interference, a native check outside its three dimensions.
        relay = json.loads((cases / "12/grade.json").read_text(encoding="utf8"))
        self.assertFalse(relay["strict"])
        self.assertEqual(evaluate(12, relay), dict(mounting=True, locking=True, inspection=True))
        bearing = json.loads((cases / "15/grade.json").read_text(encoding="utf8"))
        self.assertEqual(evaluate(15, bearing),
                         dict(mounting=True, insertion=True, locking=True, inspection=False))

    def test_rj45_skipped_audit(self):
        base = dict(strict=False, fault="", elapsed_s=3.2, inserted_and_retained=False)
        failed = dict(insertion=False, locking=False, inspection=False)
        unknown = dict.fromkeys(failed)
        self.assertEqual(evaluate(1, dict(base, feed_lift=False)), failed)
        lifted = dict(base, feed_lift=True)
        self.assertEqual(evaluate(1, dict(lifted, final_pose_mm_deg=[11.6899, 0, 0, 0, 0, 0])), failed)
        # Passing the gate alone says nothing about the subsequent seven checks.
        self.assertEqual(evaluate(1, dict(lifted, final_pose_mm_deg=[11.69, 0, 0, 0, 0, 0])), unknown)
        self.assertEqual(evaluate(1, dict(base, feed_lift=False, elapsed_s=0)), unknown)
        self.assertEqual(evaluate(1, dict(base, feed_lift=False, fault="solver_warning")), unknown)
        self.assertEqual(evaluate(1, dict(lifted, final_pose_mm_deg=[None])), unknown)
        self.assertEqual(evaluate(1, base), unknown)

    def test_m3_drive_and_cycle(self):
        drive = dict(depth=True, pitch=True, bearing=True)
        self.assertEqual(evaluate(5, {"detail": {"checks": {"drive": drive}}}),
                         dict(insertion=None, locking=True))
        checks = {"transport.engaged": True, "fully_driven": False, "back_at_thread_start": False}
        self.assertEqual(evaluate(8, {"checks": checks}),
                         dict(insertion=True, locking=False, loosening=False, mounting=False))
        checks.update(fully_driven=True, drive=drive)
        self.assertEqual(evaluate(8, {"checks": checks}),
                         dict(insertion=True, locking=True, loosening=False, mounting=False))
        checks.update(back_at_thread_start=True, undo=dict(angle=True, depth=True, drift=True), store=False)
        self.assertEqual(evaluate(8, {"checks": checks}),
                         dict(insertion=True, locking=True, loosening=True, mounting=False))

    def test_incomplete_or_malformed_evidence(self):
        for invalid in (None, 0, 1, "false", [], {}):
            checks = {"depth": True, "alignment": invalid}
            self.assertEqual(evaluate(3, {"observed_checks": checks}), {"insertion": None})
        self.assertEqual(evaluate(9, {"detail": {"checks": {"through_all": True}}}),
                         dict(insertion=True, mounting=None))
        self.assertEqual(evaluate(10, None), dict(insertion=None, locking=None, inspection=None))
        self.assertEqual(evaluate(34, {}), {})


if __name__ == "__main__":
    unittest.main()
