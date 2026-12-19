"""Offline tests of continuous evidence for failed industrial 01–09 checks."""
from copy import deepcopy
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
if __name__ == "__main__":
    sys.path.insert(0, str(ROOT))

from milli_eval.common import TASKS
from milli_eval.credit_precision import partial
from milli_eval.measure_precision import measurements
from milli_eval.v2_precision import rules


class PrecisionCredit(unittest.TestCase):
    def expect(self, task, key, actual, want):
        before = deepcopy(actual)
        credit, formula = partial(task, key, actual)
        self.assertAlmostEqual(credit, want, msg=(task, key, formula))
        self.assertRegex(formula, "[一-龥]")
        self.assertEqual(actual, before)

    def test_rj45_positive_axial_progress_only(self):
        for x, score in ((-1., 0.), (0., 0.), (5.845, .5), (11.68, 11.68/11.69)):
            self.expect("rj45", "audit_depth", {"final_pose_mm_deg[0]": x}, score)
        for x in (11.69, 12., True, "3", None, float("inf"), float("nan")):
            self.assertIsNone(partial("rj45", "audit_depth", {"final_pose_mm_deg[0]": x}))

    def test_rj45_window_extrema_and_latch(self):
        depth = {"detail.seating.min_depth_mm": 11., "detail.seating.max_depth_mm": 15.48}
        self.expect("rj45", "depth", depth, .8)
        depth["detail.seating.max_depth_mm"] = 12.
        self.expect("rj45", "depth", depth, 11./11.705)
        depth["detail.seating.min_depth_mm"] = 12.1
        self.assertIsNone(partial("rj45", "depth", depth))
        tab = {"detail.seating.tab_min_deg": -1., "detail.seating.tab_abs_deg": 1.}
        self.expect("rj45", "latch", tab, .5)
        tab["detail.seating.tab_min_deg"] = 3.
        self.expect("rj45", "latch", tab, 0.)
        self.assertIsNone(partial("rj45", "depth", {"detail.final_x": 9., "detail.checks.lock": False}))
        self.assertIsNone(partial("rj45", "latch", {"detail.pull_min_tab": -1.}))

    def test_rj45_grip_credit_uses_window(self):
        a = {"detail.grip_samples": 100, "detail.grip_loss_ms": .30, "detail.grip_longest_ms": .025,
             "detail.grip_recovered": True, "detail.min_grip": 0.}
        self.expect("rj45", "control", a, .8)
        a["detail.grip_recovered"] = False
        self.assertIsNone(partial("rj45", "control", a))

    def test_rj45_quality_requires_both_measurements(self):
        self.expect("rj45", "quality", {"detail.mate_um": 26., "detail.peak_um": 48.}, .7)
        self.expect("rj45", "quality", {"detail.mate_um": 10., "detail.peak_um": 88.}, 0.)
        self.assertIsNone(partial("rj45", "quality", {"detail.mate_um": 26.}))
        self.assertIsNone(partial("rj45", "quality", {"detail.mate_um": 20., "detail.peak_um": 40.}))
        self.expect("rj45", "control", {"detail.min_grip": .004}, .4)
        self.assertIsNone(partial("rj45", "pull", {"detail.service_x": 7., "detail.pull_x": 10.}))

    def test_usb_mating(self):
        self.expect("usb-c", "depth", {"detail.depth_range_mm": [4.74, 4.81], "detail.depth_target_mm": 4.8}, .5)
        self.expect("usb-a", "alignment", {"detail.max_lateral_mm": .27, "detail.rotation_deg": 1.8}, .5)
        self.expect("usb-a", "retained", {"detail.at_stop_N": .018, "detail.detent_min_N": [.004, .012]}, .4)
        self.expect("usb-c", "backed", {"detail.rear_spring_N": [.001, .002, .003, .004]}, .2)
        self.assertIsNone(partial("usb-c", "backed", {"detail.rear_spring_N": [.002, .004]}))
        pins = {"detail.desired_contacts": 4, "detail.contact_count": 3,
                "detail.pin_minimum_N": [.007, .004, .01, .008], "detail.wrong_pair_N": .00075}
        self.expect("usb-a", "contacts", pins, .5)
        pins["detail.desired_contacts"] = 5
        self.assertIsNone(partial("usb-a", "contacts", pins))

    def test_observation_window_is_not_a_terminal_sample(self):
        readings = {"detail.ticks": 100, "detail.dt": .001, "detail.settled_um": 14.}
        self.expect("icsp", "stable", readings, .5)
        self.expect("usb-a", "stationary", readings, .5)
        readings["detail.dt"] = 0
        self.assertIsNone(partial("icsp", "stable", readings))
        self.assertIsNone(partial("m3-drive", "drive.depth", {"detail.detail.drive.depth_mm": 9.}))
        self.assertIsNone(partial("m3-loosen", "undo.bearing", {"detail.detail.undo.load_average_N": .002}))
        self.assertIsNone(partial("icsp", "through_all", {"detail.through": [True]*5 + [False]}))

    def test_icsp_credits_pins_with_a_verified_one_to_one_mapping(self):
        readings = {"detail.through": [True]*5 + [False], "detail.pin_to_hole": [6, 5, 4, 3, 2, 1]}
        self.expect("icsp", "through_all", readings, 5/6)
        readings["detail.pin_to_hole"] = [1, 1, 3, 4, 5, 6]
        self.assertIsNone(partial("icsp", "through_all", readings))

    def test_icsp_seating(self):
        self.expect("icsp", "flush", {"detail.lower_face_mm": [.015, .09]}, .75)
        self.expect("icsp", "supported", {"detail.load_min_N": .0009}, .6)
        self.expect("icsp", "tilt", {"detail.maximum_tilt_deg": 2.25}, .5)
        self.expect("icsp", "carry", {"detail.vertical_lift_mm": 3., "detail.duration_gripped_s": .1,
                                      "detail.unsupported_ticks": 0}, .4)
        self.assertIsNone(partial("icsp", "release", {"detail.pad_residual_N": .00004}))

    def test_m3_mapping_and_ratios(self):
        m = dict(detail=dict(checks={"drive.driven": False},
                             detail=dict(drive=dict(loaded_motion=.6, quarter_turns_with_contact=18))))
        rule = next(r for r in rules(8) if r.key == "drive.driven")
        self.expect("m3-cycle", rule.key, measurements("m3-cycle", rule, m), .4)
        self.expect("m3-loosen", "undo.angle", {"detail.detail.undo.turns": 5.8}, .5)
        self.expect("m3-drive", "drive.pitch", {"detail.detail.drive.pitch_mm": .5045}, .5)
        self.expect("m3-insert", "withdrawn", {"detail.detail.tcp_distance_mm": 7}, .5)
        self.expect("m3-return", "store.steady_key", {"detail.detail.store.key_drift_um": 18.}, .8)
        self.assertIsNone(partial("m3-drive", "drive.pitch", {"detail.detail.drive.pitch_mm": .503}))

    def test_m3_requires_all_relevant_overlap_peaks(self):
        observed = {f"detail.detail.peak_overlap_um[{i}]": i * 13. for i in (1, 2, 3, 9, 10)}
        self.expect("m3-drive", "jaw_penetration", observed, .7)
        observed.pop("detail.detail.peak_overlap_um[2]")
        self.assertIsNone(partial("m3-drive", "jaw_penetration", observed))

    def test_never_score_empty_boolean_or_safety_evidence(self):
        for i in range(1, 10):
            for r in rules(i):
                with self.subTest(task=i, key=r.key):
                    self.assertIsNone(partial(TASKS[i], r.key, {}))
                    self.assertIsNone(partial(TASKS[i], r.key, {"detail.checks." + r.key: False}))
        for key in ("motion_safe", "runtime_valid", "solver", "pull_solver", "free"):
            self.assertIsNone(partial("rj45", key, {"detail.solver": 60, "detail.solver_limit": 58,
                                                   "detail.bad": [.1, 0., 0.]}))


if __name__ == "__main__":
    unittest.main()
