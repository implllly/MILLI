"""Public score invariance across the 63 task contracts."""
import csv
from dataclasses import replace
from io import StringIO
import json
import unittest
from unittest.mock import patch

from milli_eval import evaluation, ledger, protocol_v2 as protocol, report
from milli_eval.v2_rules import FUNCTION, PUBLIC, PASS, FAIL, UNKNOWN, INVALID, validate
from tools.test_protocol_v2 import episode, LENS
from tools.test_v2_precision import original


class PublicBenchmark(unittest.TestCase):
    def test_contract_cannot_depend_on_non_result_checks(self):
        rules = protocol.rules("icsp")
        for name in ("runtime_valid", "carry", "peak_pin", "load"):
            with self.subTest(name=name), self.assertRaises(ValueError):
                validate([rules[name], replace(rules["through_all"], requires=(name,))])

    def test_every_task_and_both_outcomes_are_independent_of_audit_state(self):
        for task in protocol.catalog():
            rules = protocol.rules(task)
            for observed in (True, False):
                for state in (True, False, UNKNOWN, INVALID):
                    with self.subTest(task=task, observed=observed, audit=state):
                        values = {k: observed if r.group in FUNCTION else state for k, r in rules.items()}
                        revised = {k: replace(r, test=lambda m, k=k: m[k]) for k, r in rules.items()}
                        result = protocol.evaluate(revised, values)
                        public = protocol.public_result(task, result)
                        self.assertEqual(public["functional"], PASS if observed else FAIL)
                        self.assertEqual(set(public["groups"]), set(PUBLIC))
                        self.assertFalse(public["unknown"] or public["invalid"])
                        self.assertTrue(all(rules[k].group in FUNCTION for k in public["failed"]))
                        self.assertTrue(protocol.complete(dict(task=task, score_status="scored", v2=result)))

    def test_publication_independent_of_private_checks_for_all_five_axes(self):
        rows, metrics = [], []
        for task in protocol.catalog():
            rules = protocol.rules(task)
            values = {k: True if r.group in FUNCTION else None for k, r in rules.items()}
            with patch.object(protocol, "rules", return_value={
                    k: replace(r, test=lambda m, k=k: m[k]) for k, r in rules.items()}):
                rows.append(episode(task, values))
            metrics.append({})
        summary = ledger.summarize(rows, "all")
        self.assertTrue(summary["evaluation_complete"])
        self.assertEqual(summary["scored_rollouts"], 63)
        with patch.object(evaluation, "_metrics", side_effect=metrics):
            detail = evaluation.build(None, rows, summary)
        group, = detail["summary"]["scorecard"]["groups"]
        self.assertTrue(group["full_five"] and group["comparable"])
        self.assertEqual(group["dimension_scores"], dict.fromkeys(protocol.AXES, 100.))
        self.assertEqual((group["functional_rate"], group["milli_score"]), (1., 100.))
        self.assertIsNone(group["safety_rate"])

    def test_simulation_and_solver_data_never_reach_public_exports(self):
        m = original(9)
        m["fault"] = "solver_warning"
        m["detail"]["checks"].update(peak_pin=False, all_contacts=False, solver=False, no_incident=False)
        row = episode("icsp", m)
        self.assertEqual(row["v2"]["strict"], INVALID)
        self.assertEqual(row["v2"]["groups"]["simulation"], FAIL)
        # Even a missing private verdict must not block publication.
        del row["strict"]
        summary = ledger.summarize([row], "icsp")
        with patch.object(evaluation, "_metrics", return_value=m):
            detail = evaluation.build(None, [row], summary)
        doc = detail["episodes"][row["episode_id"]]
        self.assertEqual(doc["functional"], PASS)
        self.assertEqual(doc["episode_score"], 100.)
        self.assertEqual(doc["gates"]["safety"], FAIL)
        self.assertIsNone(doc["outcome_reason"])
        self.assertEqual(summary["groups"][0]["passed"], 1)
        table = ledger.table([row], "icsp", detail=detail)
        result, = csv.DictReader(StringIO(table.lstrip("\ufeff")))
        self.assertEqual((result["functional"], result["functional_status"], result["safety"]),
                         ("true", PASS, FAIL))
        self.assertNotIn("strict", result)
        payload = report.payload_for([row], summary, detail)
        public = table + json.dumps([detail, payload, summary])
        for token in ("runtime_valid", "solver_warning", "peak_pin_um", "all_contacts", "native_strict",
                      "strict_rate", "diagnostics", "validity", "strict_counts"):
            self.assertNotIn(token, public)

    def test_incomplete_geometry_cannot_change_partial_credit(self):
        values = dict(LENS, lateral_mm=1.32)
        outputs = []
        for geometry in (LENS["geometry"], None, {}, [], dict(LENS["geometry"], mesh={"valid": False})):
            m = dict(values, geometry=geometry)
            row = episode("lens", m)
            summary = ledger.summarize([row], "lens")
            with patch.object(evaluation, "_metrics", return_value=m):
                detail = evaluation.build(None, [row], summary)
            group, = detail["summary"]["scorecard"]["groups"]
            outputs.append((group["functional_rate"], group["milli_score"], group["dimension_scores"]))
        self.assertEqual(outputs, [outputs[0]] * len(outputs))
        self.assertEqual(outputs[0][0], 0.)
        self.assertAlmostEqual(outputs[0][1], (87.5 + 100 + 100) / 3)


if __name__ == "__main__":
    unittest.main()
