"""Run python -B tools/test_credit_assembly.py. Uses no engine, model or GPU."""
from copy import deepcopy
import json
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
if __name__ == "__main__":
    sys.path.insert(0, str(ROOT))

from milli_eval.common import TASKS
from milli_eval.credit_assembly import partial
from milli_eval.measure_assembly import measurements
from milli_eval.v2_assembly import rules


def data(**values):
    return {"detail." + k: v for k, v in values.items()}


def example(number, key):
    m = json.loads((ROOT / f"diagnostics/failures/cases/{number}/grade.json").read_bytes())
    rule = next(r for r in rules(number) if r.key == key)
    return partial(TASKS[number], key, measurements(TASKS[number], rule, {"detail": m}))


class AssemblyCredit(unittest.TestCase):
    def score(self, task, key, actual, expected):
        before = deepcopy(actual)
        result = partial(task, key, actual)
        self.assertEqual(before, actual)
        self.assertIsNotNone(result, (task, key, actual))
        value, formula = result
        self.assertAlmostEqual(value, expected)
        self.assertGreaterEqual(value, 0)
        self.assertLess(value, 1)
        self.assertRegex(formula, "[一-龥]")

    def test_contact_window_evidence(self):
        terminal = dict(hold_rule="single_face_v1", carry_drop_ms=.72, carry_drop_total_ms=1.5,
                        strict_drop_ms=.16, events=dict(lift=1, end_pull=2), drop_ms=.72)
        bearing = dict(support_rule="single_pad_v1", support_drop_ms=.12, support_drop_total_ms=.16)
        for n, key, fields, expected in [(13, "hold", terminal, .75), (14, "hold", terminal, .75),
                                         (15, "uninterrupted_support", bearing, .8),
                                         (17, "uninterrupted_support", bearing, .8)]:
            r = next(r for r in rules(n) if r.key == key)
            m = {"detail": dict(fields, checks={key: False})}
            guard = "carry_single_face" if n in (13, 14) else "support_protected"
            self.assertIsNone(partial(TASKS[n], key, measurements(TASKS[n], r, m)))
            for value in (False, None, 1, "true"):
                m["detail"][guard] = value
                self.assertIsNone(partial(TASKS[n], key, measurements(TASKS[n], r, m)))
            m["detail"][guard] = True
            self.score(TASKS[n], key, measurements(TASKS[n], r, m), expected)

    def test_each_station_and_task(self):
        cases = [
            (10, "locked", data(closed_deg=3.6, cam_min_N=.003), .6),
            (11, "support", data(min_boss_N=.004, retainer_force_N=.014), .5),
            (12, "two_sided_pull", data(proof_ms=12), .4),
            (13, "pull", data(proof_ms=30), .75),
            (14, "unlock", data(open_fraction=.9, withdrawal_ms=3,
                               **{"events.regrasp": 1, "events.unlock": 2, "events.escape": 3,
                                  "events.clear": 4}), .5),
            (15, "proof", data(proof_ms=20), .4),
            (16, "delivery", data(drop_ms=.54), .8),
            (17, "transport", data(ring_gap_ms=.63), .5),
            (18, "gravity", data(vertical_N=1.165, weight_N=1), .5),
            (19, "duration", {"ticks": 7500, "dt": 1.e-5}, .5),
            (20, "transport", data(separation_ms=1.215, **{"times_s.lift": 1, "times_s.arrive": 2}), .5),
            (21, "turned", data(**{"thread.turn_deg": 540, "thread.advance_mm": .225,
                                    "thread.largest_step_deg": 1.1}), .5),
            (22, "glass_balance", data(net_lens_contact_N=.95, lens_weight_N=1), .75),
            (23, "motion_radius", data(min_radius_mm=18), .5),
            (24, "final_radius", data(min_end_radius_mm=9), .5),
            (25, "opening", data(**{"clips[0].passed_s": 1, "clips[1].passed_s": 2,
                                     "clips[2].passed_s": None}), 2/3),
            (26, "rack_overlap", data(**{"rack.gap_ms": 2.8, "rack.longest_ms": 12}), .6),
            (27, "clear_of_source", data(end_rack_mm=[-22, 15, 30]), .5),
            (28, "feed", data(**{"events_s.initial": .075}), .75),
            (29, "stage_overlap", data(**{"stage.longest_ms": 12, "stage.gap_ms": 2.5}), .75),
            (30, "gauge_addresses", data(**{"gauge.count": 2, "gauge.sequence": [1, 0],
                                             "gauge.mistarget": 0}), 2/3),
            (31, "source", data(**{"events_s.stock": .09}), .5),
            (32, "carried", data(grip_lapse_to_primary_ms=1.25), .75),
            (33, "pin_overlap", data(pin_depth_um=[1., 1.5]), .8),
        ]
        self.assertEqual({c[0] for c in cases}, set(range(10, 34)))
        for i, key, actual, expected in cases:
            with self.subTest(task=i, key=key):
                self.assertIn(key, {r.key for r in rules(i)})
                self.score(TASKS[i], key, actual, expected)

    def test_archived_contacts_and_pull_before_capping(self):
        self.assertAlmostEqual(example(10, "correct")[0], 11/12)
        self.assertAlmostEqual(example(11, "contacts")[0], 66/67)
        self.assertAlmostEqual(example(15, "proof")[0], .26/50)
        self.assertIsNone(example(10, "proof"))  # missing temporal ordering
        self.assertIsNone(example(11, "order"))

    def test_exact_thresholds_and_minimum(self):
        self.score("m2", "angle", data(first_pitch_deg=16), .8)
        self.score("m2", "angle", data(first_pitch_deg=39), .7)
        self.score("m2", "carry", data(pick_time_s=.2, key_entry_s=.245, transport_gap_ms=0), .5)
        self.score("ffc", "correct", data(contacts=11, wrong_N=.0017, substrate_N=0), .3)
        self.score("ffc", "stable", data(ticks=800, dt=.0001, stationary_um=18), .8)
        self.score("wire-pull", "free_time", {"ticks": 750, "dt": .0001}, .5)
        self.score("seal", "overlap", data(max_overlap_um=275, end_overlap_um=42), .5)
        self.score("terminal", "overlap", data(overlap_um=200, spring_um=10, guide_um=3), 0)
        self.score("lens-preload", "helix", data(**{"thread.min_gap_mm": -.03,
                   "thread.max_gap_mm": .1, "thread.band_mm": .12, "thread.load_time_s": .5}), .75)
        self.score("gauge-inspect", "in_tolerance", data(**{
            "min_straight[0].contained": True, "min_straight[0].straight_mm": 9.4,
            "min_straight[0].clearance_um": .1, "min_straight[1].straight_mm": 1.05,
            "min_straight[1].clearance_um": -.3, "min_straight[1].contained": False}), .5)

    def test_no_proxy_incomplete_or_passing_looking(self):
        for task, key, actual in (
            ("ffc", "correct", data(contacts=10, substrate_N=0)),
            ("ffc", "level", data(parallel_deg=1)),
            ("ffc", "proof", data(loaded_ms=5, pull_ms=5)),
            ("m2", "angle", data(first_pitch_deg=25)),
            ("m2", "depth", data(terminal_xyz_mm=[-1., 0., 0.], tail_error_mm=.4)),
            ("din-rail", "two_sided_pull", data(proof_ms=29.99999999)),
            ("terminal", "pull", data(mean_pull_N=.7)),
            ("terminal", "hold", data(drop_ms=.5)),
            ("bearing-lock", "upper_travel", data(max_up_mm=.31)),
            ("seal", "gravity", data(vertical_N=1, weight_N=0)),
            ("lens-preload", "turned", data(**{"thread.turn_deg": 180})),
            ("wire-pull", "opening", data(**{"clips[0].passed_s": 1, "clips[1].passed_s": 2})),
            ("wire-pull", "locked", data(**{"clips[0].held": True, "clips[1].held": False})),
            ("slide-seat", "stage_overlap", data(**{"stage.longest_ms": 6, "stage.gap_ms": None})),
            ("slide-seat", "overlap_ok", data(overlap_ok=False)),
            ("gauge-inspect", "pin_overlap", data(pin_depth_um=[2.])),
            ("gauge-first", "waiting", data(phase1_held_ms=40)),
        ):
            with self.subTest(task=task, key=key):
                self.assertIsNone(partial(task, key, actual))

    def test_bad_inputs_and_safety_gates(self):
        for x in (None, True, "0.3", {}, [], -1, float("nan"), float("inf"), 10**500):
            self.assertIsNone(partial("terminal", "pull", data(proof_ms=x)))
        self.assertIsNone(partial("terminal", "pull", data(proof_ms=20, **{"checks.pull": True})))
        self.assertIsNone(partial("unknown", "pull", data(proof_ms=20)))
        for task in TASKS[10:]:
            for key in ("runtime_valid", "motion_safe", "solver_ok", "ac_speed", "ac_effort",
                        "ac_travel", "iterations", "joint_limits", "no_collision"):
                self.assertIsNone(partial(task, key, data(solver=80, iterations=80, niter_reported=80)))
            for rule in rules(TASKS.index(task)):
                self.assertIsNone(partial(task, rule.key, {}))
                self.assertIsNone(partial(task, rule.key, None))


if __name__ == "__main__":
    unittest.main()
