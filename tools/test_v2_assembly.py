"""Read-only Protocol v2 assembly tests. Run python -B tools/test_v2_assembly.py."""
import csv
import json
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
if __name__ == "__main__":
    sys.path.insert(0, str(ROOT))

from milli_eval.v2_assembly import rules
from milli_eval.v2_rules import BLOCKED, FAIL, INVALID, NA, PASS, UNKNOWN, evaluate, validate


def _witnesses():
    path = ROOT / "runner/data/MILLI-verdict-33.csv"
    with path.open(encoding="utf-8-sig", newline="") as stream:
        return {int(r["编号"]): r["实际执行键"].split(" / ")
                for r in csv.DictReader(stream) if int(r["编号"]) >= 10}


WITNESSES = _witnesses()
CONTRACT = {number: validate(rules(number)) for number in range(10, 34)}


def score(number, changed=None, **detail):
    checks = dict.fromkeys(WITNESSES[number], True)
    checks.update(changed or {})
    if number in (13, 14):
        detail.setdefault("hold_rule", "single_face_v1")
    if number in (15, 17):
        detail.setdefault("support_rule", "single_pad_v1")
    return evaluate(CONTRACT[number], {"strict": False, "detail": dict(checks=checks, **detail)})


def archived(number):
    path = ROOT / "diagnostics/failures/cases" / str(number) / "grade.json"
    return json.loads(path.read_bytes())


class AssemblyRules(unittest.TestCase):
    def test_all_native_witnesses_and_missing_values(self):
        self.assertEqual(WITNESSES.keys(), CONTRACT.keys())
        for number, names in WITNESSES.items():
            contract = CONTRACT[number]
            self.assertEqual(len(contract), len({r.source for r in contract.values()}))
            self.assertEqual(score(number)["strict"], PASS)
            for name in names:
                with self.subTest(number=number, name=name):
                    # No native witness may silently disappear. An unsplit
                    # false safety conjunction alone cannot identify a cause.
                    result = score(number, {name: False})
                    self.assertIn(result["strict"], (FAIL, INVALID, UNKNOWN))
                    if name in contract:
                        self.assertEqual(result["checks"][name], FAIL)
                    self.assertEqual(score(number, {name: None})["strict"], UNKNOWN)
            for evidence in ({}, {"strict": True, "success": True}, {"detail": {"checks": 1}},
                             {"detail": {"passed": True}}, {"detail": None}):
                self.assertEqual(set(evaluate(contract, evidence)["checks"].values()), {UNKNOWN})

    def test_insertion_depth_has_one_owner_and_no_verdict_fallback(self):
        detail = score(11, {"depth": False})
        self.assertEqual(detail["groups"]["insertion"], FAIL)
        self.assertEqual(detail["groups"]["mounting"], PASS)
        self.assertEqual(detail["groups"]["locking"], PASS)
        self.assertEqual(detail["failed"], ["depth"])
        self.assertEqual(score(11, {"support": False})["groups"]["insertion"], PASS)
        for value in (None, 0, 1, "false", [], {}):
            self.assertEqual(score(11, {"depth": value})["checks"]["depth"], UNKNOWN)

    def test_active_inspection_and_quality(self):
        probes = {10: "loaded_proof", 12: "two_sided_pull", 13: "pull", 14: "pull",
                  15: "proof", 23: "loaded_clip", 30: "ordered"}
        for n in CONTRACT:
            result = score(n, {probes[n]: False} if n in probes else {})
            self.assertEqual(result["groups"]["inspection"], FAIL if n in probes else NA)
            self.assertEqual(result["groups"]["verification"], NA)
        self.assertEqual(score(13, {"hold": False})["groups"]["locking"], PASS)
        self.assertEqual(score(13, {"hold": False})["groups"]["quality"], FAIL)
        self.assertEqual(score(13, {"withdraw": False})["groups"]["locking"], FAIL)
        self.assertEqual(score(14, {"unlock": False})["groups"]["loosening"], FAIL)
        self.assertEqual(score(28, {"held_free": False})["groups"]["locking"], FAIL)
        self.assertEqual(score(30, {"stylus_force": False})["groups"]["quality"], FAIL)
        self.assertEqual(score(30, {"stylus_force": False})["groups"]["inspection"], PASS)

    def test_contact_history_needs_new_evidence(self):
        for n in (13, 14):
            checks = dict.fromkeys(WITNESSES[n], True)
            self.assertEqual(evaluate(CONTRACT[n], dict(checks=checks, drop_ms=0))["strict"], PASS)
            for drop in (None, 0.02, False, "0", float("nan")):
                self.assertEqual(evaluate(CONTRACT[n], dict(checks=checks, drop_ms=drop))["strict"], UNKNOWN)
            checks["hold"] = False
            self.assertEqual(evaluate(CONTRACT[n], dict(checks=checks, drop_ms=0))["strict"], UNKNOWN)
            self.assertEqual(score(n, hold_rule="other", drop_ms=0)["strict"], UNKNOWN)
            self.assertEqual(score(n, {"pull": False}, hold_rule=None)["strict"], FAIL)
        for n in (15, 17):
            checks = dict.fromkeys(WITNESSES[n], True)
            for value in (False, True):
                checks["uninterrupted_support"] = value
                self.assertEqual(evaluate(CONTRACT[n], dict(checks=checks))["strict"], UNKNOWN)
            self.assertEqual(score(n, support_rule="other")["strict"], UNKNOWN)
            self.assertEqual(score(n, {"seat": False}, support_rule=None)["checks"]["uninterrupted_support"], BLOCKED)
        self.assertNotIn("uninterrupted_support", CONTRACT[16])

    def test_physical_prerequisites(self):
        for n, first, later in [(15, "regrasp", "proof"), (18, "press", "snap"),
                                 (23, "lift_challenge", "loaded_clip"),
                                 (26, "open_again", "remove"), (30, "primary", "both_locators")]:
            with self.subTest(task=n, prerequisite=first):
                failed = score(n, {first: False})
                self.assertEqual(failed["checks"][first], FAIL)
                self.assertEqual(failed["checks"][later], BLOCKED)
                self.assertEqual(score(n, {first: None})["checks"][later], UNKNOWN)

    def test_solver_is_distinct_from_physical_overload(self):
        # Boundaries follow the native unrounded all-step witnesses.
        examples = [
            (10, "numeric", dict(peak_um=20, crowns_um=7, iterations=69),
             dict(crowns_um=8), dict(iterations=70)),
            (11, "numeric", dict(overlap_um=24, signal_um=11, solver=59),
             dict(overlap_um=25), dict(solver=60)),
            (12, "numerics", dict(saturated=0, iterations=57),
             dict(saturated=1), dict(iterations=58)),
            (13, "numerics", dict(saturated=0, iterations=61),
             dict(saturated=1), dict(iterations=62)),
            (15, "numerics", dict(fraction=.99, iterations=64),
             dict(fraction=.999999), dict(iterations=65)),
            (23, "numerical", dict(max_overlap_um=109, final_overlap_um=39, solver_ok=True),
             dict(final_overlap_um=40), dict(solver_ok=False)),
            (26, "numerical", dict(overlap_ok=True, solver_ok=True),
             dict(overlap_ok=False), dict(solver_ok=False)),
            (30, "numerical", dict(depth_um=24, pin_depth_um=[1, 1], solver=64),
             dict(pin_depth_um=[1, 1.25]), dict(solver=65)),
        ]
        for n, combined, good, collision, invalid in examples:
            with self.subTest(task=n):
                self.assertEqual(score(n, **good)["strict"], PASS)
                bad = score(n, {combined: False}, **{**good, **collision})
                self.assertEqual(bad["groups"]["quality"], FAIL)
                self.assertEqual(bad["groups"]["validity"], PASS)
                self.assertEqual(bad["strict"], FAIL)
                self.assertEqual(score(n, {combined: False}, **{**good, **invalid})["strict"], INVALID)
        self.assertEqual(score(19, {"iterations": False})["strict"], INVALID)
        self.assertEqual(score(21, {"integration": False}, max_iterations=36)["strict"], INVALID)
        self.assertEqual(score(21, {"integration": False, "impact": False},
                               max_iterations=35)["strict"], FAIL)

    def test_ambiguous_and_malformed_safety_evidence(self):
        old = score(29, {"numerical": False})
        self.assertEqual(old["strict"], UNKNOWN)
        self.assertEqual(set(old["unknown"]), {"solver_ok", "overlap_ok"})
        self.assertEqual(score(29, {"numerical": False}, overlap_ok=False)["strict"], FAIL)
        for value in (None, "true", 1):
            self.assertEqual(score(29, solver_ok=value)["strict"], UNKNOWN)
        for value in (None, True, -1, float("nan"), float("inf"), "12"):
            self.assertEqual(score(10, peak_um=value)["strict"], UNKNOWN)
        for value in ([1], [1, True], [0, None], 1):
            self.assertEqual(score(30, pin_depth_um=value)["strict"], UNKNOWN)

    def test_archived_physical_evidence(self):
        relay = evaluate(CONTRACT[12], archived(12))
        self.assertEqual(relay["failed"], ["no_interference"])
        self.assertEqual(relay["groups"]["inspection"], PASS)
        self.assertEqual(relay["groups"]["quality"], FAIL)
        bearing = evaluate(CONTRACT[15], archived(15))
        self.assertEqual(bearing["failed"], ["proof"])
        self.assertEqual(bearing["groups"]["locking"], PASS)
        wire = archived(23)["tasks"]
        self.assertEqual(evaluate(CONTRACT[24], wire["retain"])["strict"], PASS)
        check = evaluate(CONTRACT[23], wire["proof"])
        self.assertEqual(check["failed"], ["lift_challenge"])
        self.assertEqual(check["checks"]["loaded_clip"], BLOCKED)
        self.assertEqual(evaluate(CONTRACT[30], archived(30)["tasks"]["inspect"])["failed"], ["ordered"])
        self.assertEqual(evaluate(CONTRACT[30], archived(31)["tasks"]["inspect"])["strict"], PASS)
        # The older slide record lacks the positive load-transfer witnesses.
        old = evaluate(CONTRACT[28], archived(28)["tasks"]["seat"])
        self.assertEqual(old["strict"], UNKNOWN)
        self.assertEqual(set(old["unknown"]), {"stage_overlap", "gripped_to_seat"})


if __name__ == "__main__":
    unittest.main()
