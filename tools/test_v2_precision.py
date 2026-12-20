"""Offline regression tests for Protocol v2 industrial 01–09 and the private meter."""
from copy import deepcopy
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace as Box
import unittest

import h5py
import numpy as np

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from engine.ethernet.grip import insertion_grip
from milli_eval import STATE_FORMAT, evaluation, points, protocol_v2
from milli_eval.capture import terminal_meter
from milli_eval.common import TASKS, dumps, sha
from milli_eval.evidence import evidence_files, v2_metrics
from milli_eval.v2_precision import rules
from milli_eval.v2_rules import BLOCKED, FAIL, INVALID, NA, PASS, UNKNOWN, evaluate, validate


ROOT = Path(__file__).resolve().parents[1]


def score(number, metrics):
    return evaluate(validate(rules(number)), metrics)


def original(number):
    with np.load(ROOT / f"runner/examples/episodes/{number:02d}-ac.npz", allow_pickle=False) as data:
        return json.loads(str(data["report"]))["metrics"]


def cable():
    m = original(1)
    m["detail"]["checks"]["control"] = True
    return m


def seating():
    return dict(min_depth_mm=11.706, max_depth_mm=12.90, tab_abs_deg=.79, tab_min_deg=-2.01)


class Precision(unittest.TestCase):
    def test_native_coverage(self):
        for number in range(1, 10):
            with self.subTest(number=number):
                m = original(number)
                expected = PASS if m["strict"] else FAIL
                m["strict"] = not m["strict"]
                m["success"] = m["strict"]
                m["detail"].update(passed=m["strict"])
                before = deepcopy(m)
                v = score(number, m)
                if number == 1:
                    # A failed legacy grip check does not cancel functional acceptance.
                    self.assertEqual(v["strict"], PASS)
                    self.assertEqual(v["diagnostics"]["control"], UNKNOWN)
                else:
                    self.assertEqual(v["strict"], expected)
                    self.assertFalse(v["unknown"])
                self.assertEqual(set(m["detail"]["checks"]) - v["checks"].keys(),
                                 {"lock"} if number == 1 else set())
                self.assertEqual(m, before)
                self.assertEqual(score(number, dict(strict=True, success=True))["strict"], UNKNOWN)

    def test_functional_witnesses_are_required(self):
        for n in range(2, 10):
            m = original(n)
            checks = m["detail"]["checks"]
            for rule in rules(n):
                key = rule.key
                if rule.group == "diagnostic":
                    continue
                with self.subTest(task=n, key=key):
                    checks[key] = False
                    self.assertEqual(score(n, m)["strict"], INVALID if key == "solver" else FAIL)
                    checks[key] = 1
                    self.assertEqual(score(n, m)["strict"], UNKNOWN)
                    checks[key] = True

    def test_rj45_grip_window(self):
        dt = .000025
        trace = np.zeros((26, 17))
        trace[:, 0] = np.arange(len(trace))*dt
        trace[:, 1] = np.linspace(0., 11.64, len(trace))
        trace[:, 15:17] = .02
        self.assertTrue(insertion_grip(trace, dt)[0])
        trace[1:21:2, 15] = .01
        ok, fields = insertion_grip(trace, dt)
        self.assertTrue(ok)
        self.assertAlmostEqual(fields["grip_loss_ms"], .25)
        self.assertAlmostEqual(fields["grip_longest_ms"], .025)
        for i, col, v in ((21, 15, .01), (2, 16, 0.), (1, 16, .01), (0, 1, -.01),
                          (2, 1, 11.65), (2, 1, .20), (1, 1, .1), (2, 0, 3*dt),
                          (2, 15, np.nan), (0, 15, 0.), (-1, 15, 0.)):
            with self.subTest(i=i, col=col, v=v):
                z = trace.copy()
                z[i, col] = v
                if (i, col) == (1, 1):
                    z[0, 1] = .2
                self.assertFalse(insertion_grip(z, dt)[0])
        self.assertFalse(insertion_grip(trace[:0], dt)[0])

    def test_rj45_archived_trace(self):
        with np.load(ROOT / "diagnostics/rj45/witness.npz", allow_pickle=False) as data:
            ok, fields = insertion_grip(data["raw"], .000025)
        self.assertTrue(ok)
        self.assertEqual(fields["grip_samples"], 31824)
        self.assertAlmostEqual(fields["grip_loss_ms"], .225)
        self.assertAlmostEqual(fields["grip_longest_ms"], .025)
        self.assertTrue(fields["grip_recovered"])
        m = cable()
        m["detail"].update(fields)
        self.assertEqual(score(1, m)["strict"], PASS)

    def test_rj45_ownership(self):
        m = original(1)
        m["detail"].update(grip_samples=20, grip_recovered=False,
                           grip_longest_ms=.05, grip_loss_ms=.05)
        self.assertEqual(score(1, m)["groups"], dict(
            mounting=NA, insertion=PASS, locking=PASS, loosening=NA, inspection=NA,
            quality=PASS, verification=PASS, validity=PASS, safety=PASS, simulation=PASS, diagnostic=FAIL))
        self.assertEqual(score(1, m)["strict"], PASS)
        m = cable()
        m["detail"].update(solver_limit=80, solver_warning=False, pull_x=11.69)
        m["detail"]["checks"]["pull"] = False
        groups = score(1, m)["groups"]
        self.assertEqual((groups["insertion"], groups["locking"], groups["verification"]),
                         (PASS, PASS, FAIL))

    def test_depth_and_latch_boundaries(self):
        for edit, insertion, locking in (
                ({}, PASS, PASS), ({"min_depth_mm": 11.705}, FAIL, PASS),
                ({"max_depth_mm": 12.9001}, FAIL, PASS), ({"tab_abs_deg": .8}, PASS, FAIL),
                ({"tab_min_deg": -2.}, PASS, FAIL), ({"tab_min_deg": None}, PASS, UNKNOWN)):
            with self.subTest(edit=edit):
                m = cable()
                m["detail"]["seating"] = {**seating(), **edit}
                m["detail"]["checks"]["lock"] = not edit
                groups = score(1, m)["groups"]
                self.assertEqual((groups["insertion"], groups["locking"]), (insertion, locking))

    def test_ambiguous_legacy_failures(self):
        for name, physical, evidence in [
            ("lock", "depth", {"final_x": 11.70}),
            ("pull", "pull", {"pull_min_pin": .01}),
            ("quality", "quality", {"peak_um": 40.001}),
        ]:
            m = cable()
            m["detail"]["checks"][name] = False
            v = score(1, m)
            self.assertEqual(v["checks"][physical], UNKNOWN)
            self.assertEqual(v["strict"], UNKNOWN)
            m["detail"].update(evidence)
            self.assertEqual(score(1, m)["checks"][physical], FAIL)
            self.assertEqual(score(1, m)["strict"], FAIL)

    def test_solver_is_not_a_policy_failure(self):
        for field in ("solver", "pull_solver"):
            m = cable()
            d = m["detail"]
            d.update(solver_limit=80, solver_warning=False)
            d[field] = 80
            physical = "quality" if field == "solver" else "pull"
            d["checks"][physical] = False
            v = score(1, m)
            self.assertEqual(v["strict"], INVALID)
            self.assertEqual(v["invalid"], [field])
            self.assertEqual(v["failed"], [])
            d[field] = 79
            # Legacy pull=False alone cannot distinguish a numerical alarm
            # from a real loss of latch retention or pin contact.
            self.assertEqual(score(1, m)["strict"], UNKNOWN if field == "pull_solver" else FAIL)

    def test_rj45_pull_outcome_is_independent_of_numerics(self):
        m = cable()
        d = m["detail"]
        d.update(service_min_x=11.701, pull_wrong_max=.009, pull_x=11.70,
                 solver_limit=80, solver_warning=False)
        self.assertEqual(score(1, m)["functional"], PASS)
        d["checks"].update(pull=False, quality=False)
        d.update(pull_peak_um=21., peak_um=41., solver_warning=True, pull_solver=80)
        m["fault"] = "solver_warning"
        result = score(1, m)
        self.assertEqual(result["checks"]["pull_overlap"], FAIL)
        self.assertEqual(result["checks"]["pull"], PASS)
        self.assertEqual(result["functional"], PASS)
        self.assertEqual(result["strict"], INVALID)
        for field in ("pull_solver", "solver_limit", "solver_warning", "solver", "pull_peak_um"):
            del d[field]
        self.assertEqual(score(1, m)["functional"], PASS)
        for field, value in (("service_min_x", 11.7), ("service_min_pin", .01), ("pull_x", 11.699),
                             ("pull_min_pin", .01), ("pull_catch", .1), ("pull_wrong_max", .01)):
            with self.subTest(field=field):
                current = deepcopy(m)
                current["detail"][field] = value
                current["detail"]["checks"]["pull"] = True
                self.assertEqual(score(1, current)["functional"], FAIL)

    def test_public_scores_do_not_include_pull_diagnostics(self):
        def public(metrics):
            result = protocol_v2.assess("rj45", metrics)
            row = dict(task="rj45", v2=result, score_status="scored", track="seeded", declared={"agent": "test"})
            output = evaluation.episode(row, metrics)
            points.assess(output)
            return output

        m = cable()
        d = m["detail"]
        d.update(service_min_x=12., pull_wrong_max=.004, seating=seating(),
                 solver_limit=80, solver_warning=False)
        baseline = public(m)
        self.assertEqual(baseline["episode_score"], 100.)
        d["checks"].update(pull=False, quality=False)
        d.update(solver_warning=True, pull_peak_um=42., peak_um=44., pull_solver=99)
        m["fault"] = "solver_warning"
        self.assertEqual(public(m), baseline)
        d["pull_wrong_max"] = .01
        failed = public(m)
        self.assertEqual(failed["functional"], FAIL)
        self.assertAlmostEqual(failed["dimension_scores"]["locking"], 200 / 3)

    def test_rj45_legacy_negative_cannot_locate_the_pull_failure(self):
        m = cable()
        d = m["detail"]
        d["checks"]["pull"] = False
        d.update(pull_peak_um=45., solver_limit=80, pull_solver=10)
        self.assertEqual(score(1, m)["functional"], UNKNOWN)
        d.update(pull_wrong_max=.003)
        self.assertEqual(score(1, m)["functional"], UNKNOWN)
        d.update(service_min_x=12.)
        self.assertEqual(score(1, m)["functional"], PASS)
        d.update(service_min_x=None)
        self.assertEqual(score(1, m)["functional"], UNKNOWN)

    def test_rj45_skipped_audit(self):
        m = dict(feed_lift=False, fault="", elapsed_s=0.)
        self.assertEqual(score(1, m)["strict"], UNKNOWN)
        m["elapsed_s"] = 1.
        self.assertEqual(score(1, m)["strict"], UNKNOWN)
        m["final_pose_mm_deg"] = [-26.]
        self.assertEqual(score(1, m)["groups"]["insertion"], BLOCKED)
        m.update(feed_lift=True, final_pose_mm_deg=[11.6899])
        self.assertEqual(score(1, m)["groups"]["insertion"], FAIL)
        self.assertEqual(score(1, m)["groups"]["locking"], BLOCKED)
        m["final_pose_mm_deg"] = [11.69]
        self.assertEqual(score(1, m)["strict"], UNKNOWN)

    def test_m3_missing_transport_and_skipped_stages(self):
        m = original(5)
        checks = m["detail"]["checks"]
        m["detail"]["checks"] = {k: v for k, v in checks.items() if not k.startswith("transport.")}
        self.assertEqual(score(5, m)["groups"]["insertion"], UNKNOWN)
        for failure, group in [("fully_driven", "locking"), ("back_at_thread_start", "loosening")]:
            m = original(8)
            m["detail"]["checks"][failure] = False
            v = score(8, m)
            self.assertEqual(v["groups"][group], FAIL)
            self.assertEqual(v["groups"]["mounting"], BLOCKED)
            self.assertNotIn("store.location", v["failed"])
        m = original(8)
        m["detail"]["checks"]["store"] = False
        self.assertEqual(score(8, m)["groups"]["mounting"], BLOCKED)


class Meter(unittest.TestCase):
    def test_substep_window(self):
        raw = np.zeros((300, 32))
        raw[:, 0] = np.arange(300) * .001
        raw[:50, 1] = -25.
        raw[:50, 4] = -7.
        raw[50:200, 4] = -2.01
        raw[200:, 1] = 12.90
        raw[200, 1] = 11.706
        raw[299, 4] = -.79
        m = Box(opt=Box(timestep=.001, iterations=80))
        s = Box(m=m, d=Box(warning=Box(number=np.zeros(1))), meter=Box(parts=[raw], signal=lambda: raw))
        env = Box(s=s, protocol=Box(start="feed"), clock0=0., fault="")
        got = terminal_meter(Box(native=env), "rj45")
        self.assertEqual(got, dict(seating=seating(), solver_limit=80, solver_warning=False))
        env.pull_meter = dict(service_min_x=12., pull_wrong_max=.005)
        self.assertEqual(terminal_meter(env, "rj45"), {**got, **env.pull_meter})
        env.protocol.start = "handoff"
        env.clock0 = .2
        self.assertEqual(terminal_meter(env, "rj45")["seating"]["tab_min_deg"], -.79)

    def test_wire_and_slide_witnesses(self):
        env = Box(a=Box(m=Box(opt=Box(iterations=80))), raw=np.zeros((301, 128)),
                  cursor=300, c=Box(dt=.001))
        env.raw[-1, 111] = 80  # unused capacity
        self.assertEqual(terminal_meter(env, "wire-clips"), {"solver_ok": True})
        env.raw[15, 111] = 80
        self.assertEqual(terminal_meter(env, "wire-pull"), {"solver_ok": False})
        env.raw = np.zeros((300, 160))
        env.raw[20, 16] = .000044
        env.raw[0, 22] = 80
        self.assertEqual(terminal_meter(env, "slide-cycle"), {"solver_ok": False, "overlap_ok": True})
        env.raw[150, 16] = .000008
        self.assertFalse(terminal_meter(env, "slide-seat")["overlap_ok"])

    def test_archive_binding(self):
        with TemporaryDirectory() as folder:
            root = Path(folder)
            archive, observation, tape = [root / n for n in ("episode.npz", "observations.h5", "states.h5")]
            archive.write_bytes(b"episode")
            observation.write_bytes(b"observations")
            extra = dict(seating=seating(), solver_limit=80, solver_warning=False)
            record = dict(file=tape.name, format=STATE_FORMAT, count=300, model_sha256="model")
            with h5py.File(tape, "w") as f:
                f.attrs.update(**record, complete=True, episode_sha256=sha(archive),
                               observation_sha256=sha(observation))
            def read(number=1, meter=None):
                if meter is not None:
                    with h5py.File(tape, "r+") as f:
                        f.attrs["meter_v2"] = dumps(dict(task=TASKS[number], detail=meter))
                data = dict(case=dict(number=number, key=f"{number:02d}-ac"), archive=sha(archive),
                            recording=dict(sha256=sha(observation), states=dict(record, sha256=sha(tape))))
                (root / "result.json").write_text(dumps(data), encoding="utf8")
                return evidence_files(root)
            m = cable()
            self.assertIs(v2_metrics(root, read(), "rj45", m), m)
            measured = v2_metrics(root, read(meter=extra), "rj45", m)
            self.assertEqual(measured["detail"], dict(m["detail"], **extra))
            self.assertNotIn("seating", m["detail"])
            extra = dict(seating=seating(), service_min_x=12., pull_wrong_max=.001)
            files = read(meter=extra)
            measured = v2_metrics(root, files, "rj45", m)
            self.assertEqual(measured["detail"], dict(m["detail"], **extra))
            self.assertNotIn("pull_wrong_max", m["detail"])
            with self.assertRaisesRegex(ValueError, "checksum"):
                v2_metrics(root, {**files, tape.name: "wrong"}, "rj45", m)
            with self.assertRaisesRegex(ValueError, "unbound"):
                v2_metrics(root, {**files, archive.name: "wrong"}, "rj45", m)

            bad = dict(extra, solver_limit=-1, solver_warning="unknown")
            measured = v2_metrics(root, read(meter=bad), "rj45", m)
            self.assertEqual(score(1, measured)["functional"], PASS)
            self.assertEqual(score(1, measured)["checks"]["solver"], UNKNOWN)
            for meter in (dict(extra, unrecognized=True), dict(extra, service_min_x=None)):
                with self.assertRaisesRegex(ValueError, "invalid RJ45 meter"):
                    v2_metrics(root, read(meter=meter), "rj45", m)
            with self.assertRaisesRegex(ValueError, "conflicting"):
                v2_metrics(root, read(meter=extra), "rj45", measured)

            for number in range(23, 30):
                task = TASKS[number]
                raw = original(number)
                baseline = protocol_v2.assess(task, raw)
                public = protocol_v2.public_result(task, baseline)
                fields = ["solver_ok"] if number < 26 else ["solver_ok", "overlap_ok"]
                for value in (False, 1, "unknown", None):
                    with self.subTest(task=task, value=value):
                        files = read(number, dict.fromkeys(fields, value))
                        observed = v2_metrics(root, files, task, raw)
                        result = protocol_v2.assess(task, observed)
                        self.assertEqual(protocol_v2.public_result(task, result), public)
                        for key in fields:
                            self.assertEqual(result["checks"][key], FAIL if value is False else UNKNOWN)
                with self.assertRaisesRegex(ValueError, "invalid solver meter"):
                    v2_metrics(root, read(number, {"unrecognized": True}), task, raw)


if __name__ == "__main__":
    unittest.main()
