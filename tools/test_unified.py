"""Offline regression tests for the 63-task catalog, plans, and task-macro scores."""
import csv
import io
import json
import os
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
if __name__ == "__main__":
    sys.path.insert(0, str(ROOT))

from milli_eval import dimensions as d
from milli_eval.cli import entry, read_plan, worker_args
from milli_eval.ledger import finish, initial, summarize, table
from scorecard.schedule import DEFAULTS, registry
from scorecard import unified


def selection(**options):
    return dict(dict(arm="ac", seed=0, episodes=1, domain=None, tasks=[], capability=None), **options)


def row(name, seed, verdict, **changes):
    spec = d.catalog()[name]
    opts = dict(seed=seed, arm="ac", agent="policy:make", observation="proprio")
    job = (entry("life", dict(opts, task=spec["native_id"])) if spec["domain"] == "everyday" else
           entry("random", dict(opts, number=spec["native_id"])))
    data = initial(dict(job, dimensions_version=d.VERSION))
    if verdict is not None:
        data.update(strict=verdict, score_status="scored", budget="full-budget",
                    dimensions=dict.fromkeys(data["dimensions"], verdict))
    data.update(changes)
    return finish(data)


class Unified(unittest.TestCase):
    def test_registry_and_robots(self):
        idx = d.listing()
        self.assertEqual(idx["by_domain"], {"industrial": 33, "everyday": 30})
        self.assertEqual([idx["by_dimension"][k] for k in d.AXES], [31, 43, 25, 13, 10])
        self.assertEqual(idx["robot_tasks"], 435)
        old = {(r["number"], r["arm"]) for r in registry().values() if not r["exclusion"]}
        new = {(r["native_id"], a) for r in idx["entries"] if r["domain"] == "industrial"
               for a in r["robots"]}
        self.assertEqual(old, new)
        self.assertEqual(sum(not v["exclusion"] for v in registry().values()), 934)

    def test_frozen_jobs(self):
        counts = {"ac": 63, "piper": 34, "l5": 34, "panda": 34}
        for robot in d.ROBOTS:
            count = counts.get(robot, 30)
            plan, rows = unified.build(selection(arm=robot, episodes=2, seed=43), DEFAULTS)
            self.assertEqual(len(rows), 2*count)
            self.assertEqual({r["seed"] for r in rows}, {43, 44})
            ids = set()
            for case in plan["cases"]:
                opts = dict(plan["defaults"], **case, agent="policy:make")
                track = opts.pop("track")
                ids.add(entry(track, opts)["episode_id"])
                worker_args(track, opts, Path("output"))
                if track == "random":
                    self.assertEqual(opts["posture"], "handoff" if opts["number"] in (6, 7) else "home")
            self.assertEqual(len(ids), len(rows))

    def test_select(self):
        plan, _ = unified.build(selection(tasks=["life/lens", "02"]), DEFAULTS)
        self.assertEqual(plan["coverage"]["by_domain"], {"industrial": 1, "everyday": 1})
        plan, _ = unified.build(selection(capability="inspection"), DEFAULTS)
        self.assertNotIn(1, [c.get("number") for c in plan["cases"]])
        old, _ = unified.build(selection(capability="inspection"), DEFAULTS, version=d.VERSION)
        self.assertEqual(old["coverage"]["tasks"], 10)
        for opts in [dict(tasks=["life/rj45"]), dict(arm="panda", tasks=["6"]),
                     dict(episodes=0), dict(seed=2**32-1, episodes=2), dict(domain="unknown")]:
            with self.assertRaises(ValueError):
                unified.build(selection(**opts), DEFAULTS)

    def test_plan_integrity(self):
        with TemporaryDirectory() as tmp, patch.dict(os.environ, MILLI_VISUAL_PROFILE="realistic",
                                                       MILLI_VISUAL_SEED="42"):
            path = Path(tmp)/"plan"
            unified.save_plan(SimpleNamespace(**selection(), profile=None, task=None, output=path), DEFAULTS)
            first = read_plan(path)
            os.environ["MILLI_VISUAL_SEED"] = "43"
            with self.assertRaisesRegex(ValueError, "visual"):
                read_plan(path)
            self.assertEqual(unified.open_plan(path), first)
            altered = json.loads(json.dumps(first))
            altered["cases"][0]["seed"] += 1
            (path/"plan.json").write_text(json.dumps(altered))
            with self.assertRaises(ValueError):
                unified.open_plan(path)
            (path/"plan.json").write_text(json.dumps(first))
            (path/"cases.csv").write_bytes(b"edited")
            with self.assertRaises(ValueError):
                unified.open_plan(path)

    def test_task_weighting_and_independent_dimensions(self):
        a, b, c = row("usb-c", 0, True), row("usb-c", 1, True), row("lens", 0, False)
        c["dimensions"]["insertion"] = True
        scores = summarize([a, b, c], "example")["milli"]["groups"]
        self.assertEqual(len(scores), 1)
        g = scores[0]
        self.assertEqual(g["overall"]["rate"], .5)
        self.assertEqual(g["dimensions"]["insertion"]["rate"], 1)
        self.assertEqual(g["dimensions"]["locking"]["rate"], 0)
        self.assertEqual(g["dimensions"]["locking"]["eligible"], 1)
        self.assertIsNone(g["dimensions"]["inspection"]["rate"])
        self.assertEqual(len(g["by_domain"]), 2)

    def test_missing_unknown_and_na(self):
        a, b = row("lens", 0, True), row("usb-c", 1, None)
        a["dimensions"]["mounting"] = None
        g = d.summarize([a, b])["groups"][0]
        self.assertIsNone(g["overall"]["rate"])
        self.assertEqual((g["overall"]["lower"], g["overall"]["upper"]), (.5, 1))
        self.assertEqual(g["dimensions"]["mounting"]["missing"], 1)
        self.assertEqual(g["dimensions"]["locking"]["rate"], 1)
        self.assertEqual(g["dimensions"]["insertion"]["missing"], 1)
        x, y = csv.DictReader(io.StringIO(table([a,b], "run").lstrip("\ufeff")))
        self.assertEqual((x["mounting"], x["locking"], y["locking"], y["insertion"]),
                         ("unknown", "true", "N/A", "unknown"))

    def test_compatibility_and_comparability(self):
        historic = finish(initial(entry("life", dict(task="lens", seed=3))))
        self.assertNotIn("milli", summarize([historic], "legacy"))
        self.assertNotIn("mounting", table([historic], "legacy").splitlines()[0])
        a, b = row("lens", 0, True), row("usb-c", 1, True)
        for key, value in (("posture", "ready"), ("robot", "l5"), ("budget", "diagnostic"),
                           ("variant", "other"), ("checkpoint_sha256", "abc")):
            self.assertEqual(len(d.summarize([a,dict(b, **{key:value})])["groups"]), 2)
        for r in (a,b):
            r["declared"]["observation"] = "rgb"
        b["visual_profile"] = "visual-v1-realistic-s5"
        self.assertEqual(len(d.summarize([a,b])["groups"]), 2)
        m = d.summarize([a,dict(b, split="fault"),dict(b, budget="example")])
        self.assertEqual(m["excluded"], {"fault":1, "example":1})
        self.assertEqual(m["groups"][0]["planned"], 1)

    def test_empty_bundle_preserves_declared_denominators(self):
        from milli_eval.bundle import publish
        from milli_eval.cli import initialize
        from milli_eval.common import load, save
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "bundle"
            plan, _ = unified.build(selection(tasks=["1", "lens"]), DEFAULTS, "legacy")
            jobs = []
            for case in plan["cases"]:
                opts = dict(plan["defaults"], **case, agent="policy:make")
                job = entry(opts.pop("track"), opts)
                job["unified_plan_sha256"] = plan["plan_sha256"]
                job["declared"]["visual_profile"] = "legacy"
                jobs.append(job)
            initialize(path, jobs, dict(renderer="mujoco", width=160, samples=1, threads=1, fps=5))
            publish(path)
            result = unified._read_bundle(path, plan, False)
            self.assertEqual(result["overall"]["missing"], 2)
            self.assertEqual(result["dimensions"]["insertion"]["missing"], 2)
            self.assertIsNone(result["overall"]["rate"])
            with self.assertRaisesRegex(ValueError, "incomplete"):
                unified._read_bundle(path, plan, True)
            frozen = path/"records/plan.json"
            doc = load(frozen)
            doc["cases"][0]["seed"] += 1
            save(frozen, doc)
            with self.assertRaisesRegex(ValueError, "differs from unified plan"):
                unified._read_bundle(path, plan, False)

    def test_public_report_separates_functional_and_safety_evidence(self):
        from milli_eval import evaluation, points, protocol_v2
        from tools.test_protocol_v2 import episode, LENS

        metrics = dict(LENS, fault="solver_warning")
        case = episode("lens", metrics)
        self.assertEqual(case["v2"]["functional"], "PASS")
        self.assertEqual(case["v2"]["strict"], "INVALID")
        report = protocol_v2.summarize([case])
        detail = {case["episode_id"]: evaluation.episode(case, metrics)}
        group = report["groups"][0]
        group["scorecard"] = points.build([case], detail, report)["groups"][0]
        plan, _ = unified.build(selection(tasks=["lens"]), dict(DEFAULTS, observation="proprio"))
        with TemporaryDirectory() as tmp, patch.object(unified, "open_plan", return_value=plan), \
                patch.object(unified, "_read_bundle", return_value=group):
            args = SimpleNamespace(plan=None, runs=None, output=Path(tmp)/"out", compare=None,
                                   require_receipts=False, require_complete=True)
            method = unified.report(args)["methods"]["A"]
            self.assertEqual(method["functional"]["rate"], 1.)
            self.assertIn("safety", method["gates"])
            self.assertNotIn("validity", method["gates"])
            with (args.output/"scores.csv").open(encoding="utf-8-sig") as f:
                scores = {(r["scope"], r["dimension"]): r for r in csv.DictReader(f)}
            headline = scores["overall", "functional"]
            self.assertEqual(float(headline["rate"]), 1.)
            self.assertEqual(float(headline["milli_score"]), 100.)
            self.assertNotIn("native_strict_rate", headline)
            self.assertNotIn(("overall", "strict"), scores)
            self.assertNotIn(("lens", "simulation"), scores)
            self.assertEqual(float(scores["lens", "insertion"]["dimension_score"]), 100.)
            self.assertEqual(float(scores["lens", "functional"]["task_score"]), 100.)

    def test_ambiguous_import_suppresses_comparison(self):
        a = row("lens", 0, True)
        b = row("usb-c", 1, True, posture="ready")
        unknown = row("lens", 3, None, declared={})
        groups = d.summarize([a, b, unknown])["groups"]
        self.assertEqual(len(groups), 3)
        for group in groups:
            self.assertTrue(group["unresolved_protocol"])
            self.assertIsNone(group["overall"]["rate"])

    def test_missing_import_cannot_inflate_score(self):
        a = row("lens", 0, True)
        b = row("usb-c", 0, None, declared={})
        g = d.summarize([a,b])["groups"][0]
        self.assertEqual(g["overall"]["missing"], 1)
        self.assertIsNone(g["overall"]["rate"])


if __name__ == "__main__":
    unittest.main()
