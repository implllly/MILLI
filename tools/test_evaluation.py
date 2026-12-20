"""Standalone evaluation.json regression tests. No model or renderer required."""
from copy import deepcopy
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from milli_eval import cli, dimensions, evaluation, protocol_v2
from milli_eval.bundle import publish
from milli_eval.common import load, save, sha
from milli_eval.ledger import summarize
from milli_eval.verify import verify
from tools.test_protocol_v2 import episode, LENS, KEYCAP, LEAF
from tools.test_v2_precision import cable, seating


VIDEO = dict(renderer="mujoco", width=160, samples=1, threads=1, fps=5)


def plan():
    for task in protocol_v2.catalog().values():
        native = task["native_id"]
        opts = dict(seed=0, arm="ac", agent="policy:make", observation="proprio")
        yield (cli.entry("life", dict(opts, task=native)) if isinstance(native, str)
               else cli.entry("random", dict(opts, number=native)))


class Evaluation(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)/"bundle"

    def test_63_pending_cases_are_not_failures(self):
        cli.initialize(self.root, list(plan()), VIDEO)
        summary = publish(self.root)
        artifact = self.root/"evaluation.json"
        self.assertEqual(cli.links(self.root, summary)["evaluation"], str(artifact))
        out = load(artifact)
        self.assertEqual(out["rules_sha256"], protocol_v2.digest())
        self.assertEqual(out["run_id"], summary["run_id"])
        self.assertEqual(out["summary"]["tasks"], 63)
        self.assertEqual(out["summary"]["scored"], 0)
        self.assertEqual(out["summary"]["functional_counts"]["UNKNOWN"], 63)
        self.assertEqual(len(out["episodes"]), 63)
        self.assertFalse(verify(self.root, allow_incomplete=True)["complete"])
        for e in out["episodes"].values():
            self.assertEqual(e["failure_reasons"], {})
            self.assertEqual(set(e["dimensions"]), set(dimensions.AXES))
            rules = protocol_v2.public_rules(e["task"])
            self.assertEqual(e["checks"].keys(), rules.keys())
            for key, check in e["checks"].items():
                for field, value in rules[key].spec().items():
                    if field != "key":
                        self.assertEqual(check[field], value)
                self.assertIsNone(check["actual"])
                self.assertEqual(check["status"], "UNKNOWN")
                self.assertTrue(check["reason"])

    def test_actuals_and_prerequisites(self):
        observed = dict(LENS, lifted=False, lateral_mm=1.1, inserted=False, latched=False, stable_s=0.)
        row = episode("lens", observed)
        before = deepcopy((row, observed))
        e = evaluation.episode(row, observed)
        self.assertEqual(before, (row, observed))
        self.assertEqual(e["dimensions"]["mounting"], "FAIL")
        self.assertEqual(e["dimensions"]["inspection"], "N/A")
        self.assertEqual(e["checks"]["lifted"]["actual"], {"lifted": False})
        self.assertEqual(e["checks"]["stable_s"]["actual"], {"stable_s": 0.})
        self.assertEqual(e["checks"]["lateral_mm"]["actual"], {"lateral_mm": 1.1})
        self.assertIn("0.88", e["failure_reasons"]["lateral_mm"])
        self.assertIn("1.1", e["failure_reasons"]["lateral_mm"])
        self.assertEqual(e["checks"]["inserted"]["blocked_by"], ["lifted"])
        self.assertEqual(e["checks"]["inserted"]["status"], "NOT_REACHED")
        self.assertNotIn("inserted", e["failure_reasons"])
        self.assertEqual(e["checks"]["motion_safe"]["actual"], {"motion_stopped": False,
                                                             "self_contact_steps": 0})
        self.assertEqual(e["measurements"]["lateral_mm"], 1.1)

    def test_rj45_meter_and_native_contacts(self):
        observed = cable()
        observed["detail"].update(seating=seating(), pin_min=0.)
        observed["detail"]["checks"]["pins"] = False
        e = evaluation.episode(episode("rj45", observed), observed)
        self.assertEqual(e["checks"]["depth"]["actual"]["detail.seating.min_depth_mm"], 11.706)
        self.assertEqual(e["checks"]["latch"]["actual"]["detail.seating.tab_min_deg"], -2.01)
        self.assertEqual(e["dimensions"]["locking"], "PASS")
        pins = e["checks"]["pins"]
        self.assertEqual(pins["group"], "insertion")
        self.assertEqual(pins["actual"]["detail.pin_min"], 0.)
        self.assertEqual(pins["unit"], "N")
        self.assertIn("0.01", pins["requirement"])
        self.assertIn("pins", e["outcome_reason"])
        self.assertIn("pins", e["failure_reasons"])

    def test_invalid_unknown_and_interrupted(self):
        metrics = {"fault": "solver_warning"}
        e = evaluation.episode(episode("rj45", metrics), metrics)
        self.assertEqual(e["functional"], "UNKNOWN")
        self.assertNotIn("runtime_valid", e["checks"])
        self.assertNotIn("runtime_valid", e["outcome_reason"])
        self.assertNotIn("fault", e)
        self.assertEqual(e["failure_reasons"], {})
        missing = dict(LENS, latched=None)
        check = evaluation.episode(episode("lens", missing), missing)["checks"]["latched"]
        self.assertEqual(check["status"], "UNKNOWN")
        self.assertTrue(check["reason"])
        interrupted = dict(episode("lens", None), score_status="interrupted")
        e = evaluation.episode(interrupted, LENS)
        self.assertTrue(all(x["actual"] is None for x in e["checks"].values()))
        self.assertIn("中断", e["checks"]["latched"]["reason"])
        self.assertIn("中断", e["outcome_reason"])
        self.assertEqual(e["measurements"], {})

    def test_live_batch_can_be_inspected_before_final_report(self):
        cli.initialize(self.root, [next(plan())], VIDEO)
        publish(self.root, final=False)
        self.assertFalse((self.root/"evaluation.json").exists())
        self.assertNotIn("evaluation.json", (self.root/"report.html").read_text("utf8"))
        verify(self.root, allow_incomplete=True)
        publish(self.root)
        self.assertTrue((self.root/"evaluation.json").is_file())
        verify(self.root, allow_incomplete=True)

    def test_old_v2_bundle_can_be_verified_and_upgraded_without_plan_changes(self):
        cli.initialize(self.root, [next(plan())], VIDEO)
        path = self.root/"records/plan.json"
        cfg = load(path)
        del cfg["evaluation_format"]
        save(path, cfg)
        before = sha(path)
        live = publish(self.root, final=False)
        verify(self.root, allow_incomplete=True)
        final = publish(self.root, report_only=True)
        self.assertEqual(sha(path), before)
        self.assertEqual(final["run_id"], live["run_id"])
        self.assertTrue((self.root/"evaluation.json").is_file())
        verify(self.root, allow_incomplete=True)

    def test_missing_legacy_episode_does_not_invent_a_controller(self):
        job = cli.entry("random", dict(number=1, seed=2, arm="ac"), variant="legacy")
        cli.initialize(self.root, [job], VIDEO)
        publish(self.root)
        detail = load(self.root/"evaluation.json")
        e = detail["episodes"][job["episode_id"]]
        self.assertEqual(e["functional"], "UNKNOWN")
        for field in ("method", "protocol", "config_sha256"):
            self.assertIsNone(e[field])
        verify(self.root, allow_incomplete=True)

    def test_five_axis_scores_match_official_summary(self):
        samples = [("lens", dict(LENS, latched=False)), ("keycap", KEYCAP), ("yellow-leaf", LEAF)]
        rows = [episode(t, m) for t, m in samples]
        original = summarize(rows, "test")
        with patch.object(evaluation, "_metrics", side_effect=[m for t, m in samples]):
            out = evaluation.build(self.root, rows, original)
        group = out["summary"]["groups"][0]
        self.assertEqual(group["dimension_pass_score"], 80.)
        self.assertEqual(group["dimensions"], original["milli"]["groups"][0]["dimensions"])
        self.assertEqual(group["overall"]["rate"], 2/3)
        self.assertEqual(out["episodes"]["lens/seed-0"]["functional"], "FAIL")

    def test_modified_deleted_and_rebuilt(self):
        cli.initialize(self.root, [next(plan())], VIDEO)
        publish(self.root)
        path, receipt = self.root/"evaluation.json", self.root/"records/index.json"
        original = path.read_bytes()
        doc = load(path)
        doc["episodes"]["rj45/seed-0"]["checks"]["pins"]["actual"] = {"detail.pin_min": 12}
        save(path, doc)
        with self.assertRaisesRegex(ValueError, "changed report"):
            verify(self.root, allow_incomplete=True)
        index = load(receipt)
        index["evaluation.json"] = sha(path)
        save(receipt, index)
        with self.assertRaisesRegex(ValueError, "evaluation.json mismatch"):
            verify(self.root, allow_incomplete=True)
        path.unlink()
        del index["evaluation.json"]
        save(receipt, index)
        with self.assertRaisesRegex(ValueError, "unexpected root layout"):
            verify(self.root, allow_incomplete=True)
        publish(self.root, report_only=True)
        verify(self.root, allow_incomplete=True)
        self.assertEqual(original, path.read_bytes())

    def test_frozen_v1_is_not_relabelled(self):
        cli.initialize(self.root, [dict(next(plan()), dimensions_version=dimensions.VERSION)], VIDEO)
        summary = publish(self.root)
        self.assertNotIn("evaluation", cli.links(self.root, summary))
        self.assertNotIn("evaluation.json", (self.root/"report.html").read_text("utf8"))
        self.assertFalse((self.root/"evaluation.json").exists())
        verify(self.root, allow_incomplete=True)


if __name__ == "__main__":
    unittest.main()
