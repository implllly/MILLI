"""Regression tests for the graded report. No simulation or rendering required."""
import csv
import io
from copy import deepcopy
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch
import unittest

from milli_eval import cli, evaluation, ledger, points, protocol_v2
from milli_eval.bundle import publish
from milli_eval.outcomes import EVIDENCE, TERMINAL
from milli_eval.common import load, save, sha
from milli_eval.verify import verify
from tools.test_evaluation import plan, VIDEO
from tools.test_protocol_v2 import episode, LENS, KEYCAP
from tools.test_v2_precision import cable, seating


def sample(items):
    rows, metrics = zip(*items)
    summary = ledger.summarize(rows, "test")
    original = deepcopy(summary)
    with patch.object(evaluation, "_metrics", side_effect=metrics):
        out = evaluation.build(None, rows, summary)
    assert summary == original and summary["milli"]["groups"] == out["summary"]["groups"]
    return out["summary"]["scorecard"], out["episodes"]


def entry(task, data, seed=0, **config):
    row = episode(task, data, seed)
    row["declared"].update(config)
    return row, data


class Points(unittest.TestCase):
    def test_every_contract_has_action_evidence_and_perfect_score(self):
        for (task, key), events in EVIDENCE.items():
            contract = protocol_v2.rules(task)
            self.assertIn(contract[key].group, points.AXES)
            for name in events:
                self.assertIn(contract[name].group, points.AXES)
                self.assertNotIn((task, name), EVIDENCE)
        for (task, key), axis in TERMINAL.items():
            self.assertIn(protocol_v2.rules(task)[key].group, ("quality", "verification"))
            self.assertIn(axis, protocol_v2.catalog()[task]["criteria"])
        for t, meta in protocol_v2.catalog().items():
            with self.subTest(task=t):
                rules = protocol_v2.rules(t)
                e = dict(task=t, score_status="scored", functional="PASS", unknown=[],
                         checks={k: dict(status="PASS", actual={}, group=r.group) for k,r in rules.items()})
                points.assess(e)
                self.assertEqual(e["episode_score"], 100.)
                self.assertEqual({k for k,v in e["dimension_scores"].items() if v is not None},
                                 set(meta["criteria"]))
                for status in ("FAIL", "UNKNOWN"):
                    for k, r in rules.items():
                        if r.group == "diagnostic":
                            e["checks"][k]["status"] = status
                    points.assess(e)
                    self.assertEqual(e["episode_score"], 100.)
                for group in ("safety", "validity", "diagnostic"):
                    self.assertTrue(all(c["points"] is None for c in e["checks"].values()
                                        if c["group"] == group))
                for k in rules:
                    e["checks"][k]["status"] = "NOT_REACHED"
                e["functional"] = "FAIL"
                points.assess(e)
                self.assertEqual(e["episode_score"], 0.)

    def test_pull_and_release_are_independent_result_evidence(self):
        m = cable()
        m["detail"].update(seating=seating())
        m["detail"]["checks"]["pull"] = False
        m["detail"]["pull_x"] = 11.69
        m["detail"]["pull_solver"] = 12
        m["detail"]["solver_limit"] = 80
        _, data = sample([entry("rj45", m)])
        e = data["rj45/seed-0"]
        self.assertEqual(e["functional"], "FAIL")
        self.assertEqual(e["dimension_scores"]["insertion"], 100.)
        self.assertAlmostEqual(e["dimension_scores"]["locking"], 200/3)
        self.assertEqual(e["checks"]["pull"]["score_axis"], "locking")

    def test_safety_is_reported_independently(self):
        hit = deepcopy(KEYCAP)
        hit["geometry"]["self_contact_steps"] = 7
        card, data = sample([entry("keycap", hit)])
        e = data["keycap/seed-0"]
        self.assertEqual((e["functional"], e["gates"]["safety"]), ("PASS", "FAIL"))
        self.assertEqual(e["failure_reasons"], {})
        self.assertIsNone(e["outcome_reason"])
        self.assertEqual(e["episode_score"], 100.)
        self.assertEqual(card["groups"][0]["functional_rate"], 1.)
        self.assertEqual(card["groups"][0]["safety_rate"], 0.)
        self.assertEqual(card["groups"][0]["by_task"]["keycap"]["functional_rate"], 1.)

    def test_one_task_and_partial_credit_do_not_change_functional_sr(self):
        near = dict(LENS, lateral_mm=1.32)
        card, data = sample([entry("lens", LENS), entry("lens", near, 1)])
        e = data["lens/seed-1"]
        g = card["groups"][0]
        self.assertAlmostEqual(e["checks"]["lateral_mm"]["points"], 50)
        self.assertEqual(e["functional"], "FAIL")
        self.assertAlmostEqual(e["episode_score"], (87.5+100+100)/3)
        self.assertEqual(g["functional_rate"], .5)
        self.assertAlmostEqual(g["milli_score"], (100+e["episode_score"])/2)
        self.assertAlmostEqual(g["milli_score"], g["by_task"]["lens"]["task_score"])
        self.assertEqual(g["coverage"], 3)
        self.assertFalse(g["full_five"])
        self.assertIsNone(g["dimension_scores"]["inspection"])
        self.assertEqual(g["by_task"]["lens"]["functional_rate"], .5)

    def test_rj45_window_and_no_free_points(self):
        m = cable()
        m["detail"].update(seating=seating(), pin_min=0.)
        m["detail"]["checks"]["pins"] = False
        card, data = sample([entry("rj45", m)])
        e = data["rj45/seed-0"]
        self.assertEqual(e["functional"], "FAIL")
        self.assertAlmostEqual(e["dimension_scores"]["insertion"], 200/3)
        self.assertEqual(e["dimension_scores"]["locking"], 100.)
        self.assertEqual(card["groups"][0]["functional_rate"], 0.)
        self.assertEqual(card["groups"][0]["coverage"], 2)
        self.assertIsNone(e["checks"]["motion_safe"]["points"])
        self.assertNotIn("solver", e["checks"])
        for lift, x, expected in [(False,12,0.), (True,-1,0.), (True,11.6,95/6)]:
            _, data = sample([entry("rj45", dict(feed_lift=lift,fault="",final_pose_mm_deg=[x]))])
            e = data["rj45/seed-0"]
            self.assertAlmostEqual(e["episode_score"], expected)
            self.assertEqual(e["checks"]["pins"]["points"], 0)
            self.assertEqual(e["checks"]["pins"]["credit_basis"], "not_reached")

    def test_fixture_geometry_and_rest_are_not_task_progress(self):
        cases = {
            "icsp": "complete tilt stable release",
            "terminal": "correct_port",
            "terminal-release": "correct_port",
            "bearing-lock": "groove settled upper_travel",
            "circlip": "groove settled",
            "lens-preload": "glass_balance face_up settled",
            "lens-seat": "glass_balance face_up settled",
            "slide-extract": "clear_of_source",
            "m3-loosen": "undo.starts_near_target undo.tilt undo.drift undo.key_removed",
        }
        for task, idle in cases.items():
            with self.subTest(task=task):
                rules = protocol_v2.rules(task)
                self.assertTrue(set(idle.split()) <= rules.keys())
                checks = {k: dict(group=r.group, status="PASS" if k in idle.split() else "FAIL",
                                  actual={}) for k, r in rules.items()}
                if task == "m3-loosen":
                    checks["undo.angle"]["actual"] = {"detail.detail.undo.turns": 1.529e-5}
                e = dict(task=task, score_status="scored", functional="FAIL", checks=checks)
                points.assess(e)
                self.assertEqual(e["episode_score"], 0.)
                self.assertFalse(any(e["dimension_scores"].values()))

    def test_idle_connector_receives_no_points_for_rest_or_release(self):
        e = dict(task="usb-c", score_status="scored", functional="FAIL", unknown=[], checks={})
        for key, r in protocol_v2.rules("usb-c").items():
            good = r.group in ("safety", "validity") or key in ("stationary", "alignment", "released")
            e["checks"][key] = dict(group=r.group, status="PASS" if good else "FAIL", actual={})
        points.assess(e)
        self.assertEqual(e["episode_score"], 0.)
        self.assertEqual(e["checks"]["stationary"]["credit_basis"], "no_result")

    def test_missing_safety_cannot_block_publication(self):
        missing = deepcopy(KEYCAP)
        del missing["geometry"]
        card, data = sample([entry("keycap", missing)])
        e = data["keycap/seed-0"]
        self.assertEqual((e["gates"]["safety"], e["functional"], e["episode_score"]), ("UNKNOWN", "PASS", 100.))
        self.assertTrue(card["groups"][0]["comparable"])
        self.assertEqual(card["groups"][0]["milli_score"], 100.)
        self.assertIsNone(card["groups"][0]["safety_rate"])

    def test_task_macro_and_dimension_macro(self):
        failed = dict(KEYCAP, lifted=False, seated=False, pressed=False, returned=False, stable_s=0.)
        card, _ = sample([entry("lens", LENS, i) for i in range(3)]+[entry("keycap", failed)])
        g = card["groups"][0]
        self.assertEqual(g["by_task"]["keycap"]["task_score"], 0.)
        self.assertEqual(g["functional_rate"], .5)
        self.assertEqual(g["dimension_scores"]["mounting"], 50.)
        self.assertEqual(g["dimension_scores"]["insertion"], 100.)
        self.assertEqual(g["dimension_scores"]["locking"], 100.)
        self.assertEqual(g["dimension_scores"]["inspection"], 0.)
        self.assertAlmostEqual(g["milli_score"], (50+100+100+0)/4)

    def test_invalid_missing_and_safety(self):
        for m in (dict(LENS, latched=None), None):
            card, data = sample([entry("lens", m)])
            g = card["groups"][0]
            self.assertIsNone(g["milli_score"])
            self.assertIsNone(g["by_task"]["lens"]["task_score"])
            self.assertIsNone(data["lens/seed-0"]["episode_score"])
            if m is None:
                self.assertTrue(all(c["points"] is None for c in data["lens/seed-0"]["checks"].values()))
        card, data = sample([entry("lens", dict(LENS, fault="unreachable_pose"))])
        self.assertEqual(card["groups"][0]["milli_score"], 100.)
        self.assertIsNone(data["lens/seed-0"]["score_reason"])
        self.assertEqual(card["groups"][0]["safety_rate"], 0.)
        card, data = sample([entry("lens", dict(LENS, fault="solver_warning"))])
        self.assertEqual(card["groups"][0]["milli_score"], 100.)
        self.assertEqual(data["lens/seed-0"]["functional"], "PASS")

    def test_unreachable_first_command(self):
        for task in protocol_v2.catalog():
            with self.subTest(task=task):
                card, data = sample([entry(task, dict(fault="unreachable_pose", ticks=0))])
                e = next(iter(data.values()))
                self.assertEqual((e["functional"], e["score_reason"], e["episode_score"]),
                                 ("NOT_REACHED", "motion_stop", 0.))
                self.assertEqual(e["unknown"], [])
                self.assertEqual(card["groups"][0]["milli_score"], 0.)

    def test_exclusions_and_isolated_groups(self):
        excluded, m = entry("lens", LENS)
        excluded["split"] = "fault"
        card, data = sample([(excluded, m)])
        self.assertEqual(card["groups"], [])
        e = data["lens/seed-0"]
        self.assertTrue(all(c["points"] is None for c in e["checks"].values()))
        self.assertIsNone(e["episode_score"])
        rows = [entry("lens", LENS, 0, stride=1), entry("lens", LENS, 1, stride=15)]
        card,_ = sample(rows)
        self.assertEqual(len(card["groups"]), 2)
        self.assertEqual(card["mixed_preview"]["planned"],2)
        self.assertFalse(card["mixed_preview"]["comparable"])
        rows[1][0]["declared"]["hz"] = 5
        card,_ = sample(rows)
        self.assertIsNone(card["mixed_preview"])
        missing,_ = entry("lens", None, 2)
        missing["declared"] = {}
        card,_ = sample(rows+[(missing,None)])
        for g in card["groups"]:
            self.assertIsNone(g["milli_score"])
            self.assertIsNone(g["by_task"]["lens"]["task_score"])
            self.assertIsNone(g["by_task"]["lens"]["functional_rate"])

    def test_artifact_links_and_tamper(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)/"run"
            cli.initialize(root,list(plan()),VIDEO)
            summary = publish(root)
            path = root/"evaluation.json"
            doc = load(path)
            self.assertEqual(doc["schema_version"],"milli.evaluation/4")
            self.assertEqual(doc["summary"]["scorecard"],summary["scorecard"])
            self.assertEqual(summary["scorecard"]["groups"][0]["tasks"],63)
            self.assertIn('id="card-tab"',(root/"report.html").read_text("utf8"))
            fields = csv.DictReader(io.StringIO((root/"episodes.csv").read_text("utf-8-sig"))).fieldnames
            for k in ("functional", "episode_score", "task_score", "milli_score", "insertion_score"):
                self.assertIn(k,fields)
            verify(root,allow_incomplete=True)
            doc["episodes"]["rj45/seed-0"]["episode_score"] = 100
            save(path,doc)
            receipt = root/"records/index.json"
            save(receipt,dict(load(receipt), **{"evaluation.json":sha(path)}))
            with self.assertRaisesRegex(ValueError,"evaluation.json mismatch"):
                verify(root,allow_incomplete=True)


if __name__ == "__main__":
    unittest.main()
