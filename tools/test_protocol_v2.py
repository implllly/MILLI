"""End-to-end contract, scoring, versioning and attribution tests. No GPU or policy."""
import csv
from io import StringIO
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from milli_eval import dimensions as v1, protocol_v2 as v2
from milli_eval.cli import entry, read_plan
from milli_eval.ledger import finish, initial, summarize, table
from milli_eval.v2_rules import Rule, validate, PASS, FAIL, BLOCKED, INVALID, UNKNOWN, NA
from scorecard import unified
from scorecard.schedule import DEFAULTS, write, table as write_csv

SAFE = dict(ticks=40, geometry=dict(valid=True, steps=40, limit_mm=1.0, self_contact_steps=0,
                                  max_depth_mm=.14, max_visual_mm=.18, first_violation=None,
                                  mesh=dict(valid=True, violation=None, frames=2, hz=50, limit_mm=1.,
                                            max_depth_mm=0., open_crossings=0, hits=[], robot_parts=8, scene_parts=3)))
LENS = dict(SAFE, lifted=True, lateral_mm=.3, height_mm=.1, tilt_deg=.1,
            inserted=True, latched=True, released=True, stable_s=.2)
KEYCAP = dict(SAFE, lifted=True, seated=True, pressed=True, released=True, returned=True,
              grounded=True, stable_s=.2)
LEAF = dict(SAFE, detached=True, grasped_at_rupture=True, root_gap_mm=45., damaged=False, held_s=.2)


def episode(task, metrics, seed=0, budget="full-budget"):
    spec = v2.catalog()[task]
    key = spec["native_id"]
    options = dict(seed=seed, arm="ac", agent="example:make", observation="proprio")
    job = (entry("life", dict(options, task=key)) if isinstance(key, str)
           else entry("random", dict(options, number=key)))
    row = initial(dict(job, dimensions_version=v2.VERSION, rules_sha256=v2.digest()))
    if metrics is not None:
        row.update(score_status="scored", native_strict=True, budget=budget)
        v2.project(row, metrics)
    return finish(row)


def group(rows):
    return summarize(rows, "local")["milli"]["groups"][0]


class Protocol(unittest.TestCase):
    def test_coverage(self):
        d = v2.listing()
        self.assertEqual([d["by_dimension"][g] for g in v1.AXES], [31, 43, 28, 13, 9])
        self.assertEqual(d["by_domain"], {"industrial": 33, "everyday": 30})
        for task, spec in v2.catalog().items():
            with self.subTest(task=task):
                rules = v2.rules(task)
                self.assertEqual({r.group for r in rules.values()} & set(v1.AXES), spec["criteria"].keys())
                self.assertEqual(v2.assess(task, {})["strict"], UNKNOWN)
                self.assertNotEqual(v2.assess(task, dict(strict=True, success=True))["strict"], PASS)
        self.assertNotIn("inspection", v2.catalog()["rj45"]["criteria"])
        self.assertEqual(v2.rules("rj45")["pull"].group, "verification")
        self.assertEqual(v2.rules("rj45")["control"].group, "diagnostic")

    def test_diagnostic_unavailable_or_failed_never_blocks_a_result(self):
        def check(key, group, *requires):
            return Rule(key, group, key, "observed", "bool", "final", lambda m: m.get(key), requires)
        diag = check("continuity", "diagnostic")
        with self.assertRaisesRegex(ValueError, "diagnostic"):
            validate([diag, check("aligned", "insertion", "continuity")])
        rules = validate([diag, check("aligned", "insertion"), check("no_damage", "safety")])
        for value in (None, False, True):
            result = v2.evaluate(rules, dict(aligned=True, continuity=value, no_damage=True))
            self.assertEqual((result["strict"], result["functional"]), (PASS, PASS))
            self.assertFalse(result["unknown"] or result["failed"])
        damaged = v2.evaluate(rules, dict(aligned=True, no_damage=False))
        self.assertEqual((damaged["strict"], damaged["functional"]), (FAIL, PASS))
        self.assertEqual(damaged["failed"], ["no_damage"])

    def test_invalid_graph(self):
        def check(key, *names):
            return Rule(key, "mounting", "x", "x < 1", "mm", "final", lambda m: True, names)
        for bad in ([check("a"), check("a")], [check("a", "b")], [check("a", "b"), check("b", "a")]):
            with self.assertRaises(ValueError):
                validate(bad)

    def test_attribution_and_five_axis_mean(self):
        rows = [episode("lens", LENS), episode("keycap", KEYCAP), episode("yellow-leaf", LEAF)]
        self.assertEqual(group(rows)["dimension_pass_score"], 100.)
        self.assertIsNone(group(rows[:2])["dimension_pass_score"])
        rows[0] = episode("lens", dict(LENS, latched=False))
        result = group(rows)
        self.assertEqual(result["dimension_pass_score"], 80.)
        self.assertAlmostEqual(result["overall"]["rate"], 2/3)
        self.assertNotIn("changed_strict", result)
        rows[0] = episode("lens", dict(LENS, released=False, stable_s=0))
        self.assertEqual(group(rows)["dimension_pass_score"], 100.)
        self.assertEqual(rows[0]["v2"]["groups"]["quality"], FAIL)
        self.assertFalse(rows[0]["strict"])

    def test_task_weighting_and_reach(self):
        a, b = episode("lens", LENS), episode("lens", dict(LENS, lifted=False), seed=1)
        c = episode("keycap", KEYCAP)
        g = group([a, b, c])
        self.assertEqual(g["overall"]["rate"], .75)
        ins = g["dimensions"]["insertion"]
        self.assertEqual((ins["rate"], ins["not_reached"], ins["reached_rate"]), (.5, 1, 1.))
        status = next(csv.DictReader(StringIO(table([b], "run").lstrip("\ufeff"))))
        self.assertEqual((status["insertion"], status["locking"], status["inspection"]), (BLOCKED, BLOCKED, NA))

    def test_invalid_and_partial(self):
        for f in ("solver_warning", "integration", "nonfinite", "prefix_grip"):
            r = episode("rj45", dict(fault=f))
            self.assertEqual(r["v2"]["strict"], INVALID)
            self.assertEqual(r["failed_checks"], [])
            self.assertIn("runtime_valid", r["v2"]["invalid"])
            s = summarize([r], "x")
            self.assertFalse(s["evaluation_complete"])
            self.assertEqual((s["scored_rollouts"], s["executed_rollouts"]), (0, 1))
            self.assertEqual(group([r])["overall"]["unknown"], 1)
        r = episode("usb-c", dict(fault="unreachable_pose", ticks=0))
        self.assertTrue(v2.complete(r))
        self.assertEqual(r["v2"]["groups"]["insertion"], BLOCKED)
        self.assertEqual(r["failed_checks"], [])
        self.assertEqual(r["v2"]["groups"]["safety"], FAIL)
        r = episode("m3-insert", dict(fault="incident", ticks=1000, detail={"checks": {}}))
        self.assertIn("transport.engaged", r["v2"]["unknown"])
        self.assertFalse(v2.complete(r))
        b = episode("lens", dict(LENS, latched=None))
        self.assertFalse(summarize([b], "x")["evaluation_complete"])
        self.assertIsNone(b["strict"])

    def test_missing_and_diagnostic(self):
        rows = [episode("keycap", KEYCAP), episode("yellow-leaf", LEAF)]
        g = group([*rows, episode("lens", None)])
        self.assertIsNone(g["dimension_pass_score"])
        self.assertIsNone(g["overall"]["rate"])
        self.assertEqual((g["overall"]["lower"], g["overall"]["upper"]), (2/3, 1.))
        with self.assertRaisesRegex(ValueError, "rules"):
            initial(dict(rows[0], rules_sha256="0"*64))
        for r in rows:
            r["budget"] = "diagnostic"
        self.assertIsNone(group([*rows, episode("lens", LENS, budget="diagnostic")])["dimension_pass_score"])

    def test_plan_versions_and_rule_tampering(self):
        options = dict(arm="ac", seed=10, episodes=2, tasks=[], domain=None, capability=None)
        protocol = dict(DEFAULTS, observation="proprio")
        with TemporaryDirectory() as tmp:
            path = Path(tmp)
            old, cases = unified.build(options, protocol, version=v1.VERSION)
            write(path/"plan.json", old)
            write_csv(path/"cases.csv", cases)
            self.assertEqual(read_plan(path), old)
            output = path/"new"
            unified.save_plan(SimpleNamespace(**options, profile=None, task=[], output=output), protocol)
            plan = read_plan(output)
            self.assertEqual((plan["version"], len(plan["cases"])), (v2.VERSION, 126))
            with (output/"rules.csv").open(encoding="utf-8-sig") as fp:
                rules = list(csv.DictReader(fp))
            self.assertEqual(len(rules), sum(len(v2.public_rules(t)) for t in v2.catalog()))
            (output/"rules.csv").write_bytes(b"tampered")
            with self.assertRaisesRegex(ValueError, "rule table"):
                read_plan(output)


if __name__ == "__main__":
    unittest.main()
