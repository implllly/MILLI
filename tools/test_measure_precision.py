"""Standard-library tests for the presentation of industrial 01–09 evidence."""
from copy import deepcopy
import csv
import json
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
if __name__ == "__main__":
    sys.path.insert(0, str(ROOT))

from milli_eval.common import TASKS
from milli_eval.measure_precision import measurements
from milli_eval.v2_precision import rules


def read(number, key, metrics):
    rule = next(rule for rule in rules(number) if rule.key == key)
    return measurements(TASKS[number], rule, metrics)


def fixture(path):
    return json.loads((ROOT / path).read_bytes())["metrics"]


class PrecisionEvidence(unittest.TestCase):
    def test_coverage_and_no_inference_from_task_verdicts(self):
        with (ROOT / "runner/data/MILLI-verdict-33.csv").open(encoding="utf-8-sig", newline="") as f:
            records = list(csv.DictReader(f))
        for number in range(1, 10):
            names = records[number - 1]["实际执行键"].split(" / ")
            m = dict(feed_lift=True, elapsed_s=1., final_pose_mm_deg=[12.],
                     detail=dict(checks=dict.fromkeys(names, True)))
            for rule in rules(number):
                with self.subTest(task=number, rule=rule.key):
                    observed = measurements(number, rule, m)
                    self.assertTrue(observed)
                    self.assertEqual(observed, measurements(TASKS[number], rule, m))
                    self.assertEqual(measurements(number, rule, dict(strict=True, success=True)), {})
                    self.assertEqual(measurements(number, rule, {"detail": None}), {})

    def test_rj45_legacy_conjunction_is_not_a_sensor(self):
        m = fixture("diagnostics/rj45/report.json")
        d = m["detail"]
        d["checks"]["lock"] = False
        self.assertEqual(read(1, "latch", m), {"detail.checks.lock": False})
        self.assertEqual(read(1, "depth", m), {"detail.checks.lock": False, "detail.final_x": d["final_x"]})
        self.assertEqual(read(1, "solver", m),
                         {"detail.solver": d["solver"], "detail.checks.quality": d["checks"]["quality"]})
        self.assertEqual(read(1, "pull_solver", m)["detail.checks.pull"], d["checks"]["pull"])
        self.assertEqual(read(1, "control", m), {"detail.checks.control": False, "detail.min_grip": 0.})
        self.assertEqual(read(1, "audit_depth", m)["final_pose_mm_deg[0]"], m["final_pose_mm_deg"][0])
        for key, names in {
            "pins": ["pin_min"], "free": ["bad"], "released": ["airgap_mm"],
            "quality": ["mate_um", "peak_um"],
            "pull": ["service_x", "service_min_pin", "pull_x", "pull_min_pin", "pull_catch"],
            "pull_overlap": ["pull_peak_um"],
        }.items():
            data = read(1, key, m)
            for field in names:
                self.assertEqual(data["detail." + field], d[field])

    def test_rj45_pull_measurements_exclude_combined_and_numerical_flags(self):
        m = fixture("diagnostics/rj45/report.json")
        d = m["detail"]
        d.update(service_min_x=12.0, pull_wrong_max=.001, pull_peak_um=50., pull_solver=999)
        d["checks"]["pull"] = False
        expected = ("service_min_x", "service_min_pin", "pull_x", "pull_min_pin", "pull_catch", "pull_wrong_max")
        self.assertEqual(read(1, "pull", m), {"detail." + k: d[k] for k in expected})
        self.assertEqual(read(1, "pull_overlap", m), {"detail.pull_peak_um": 50.})
        m["fault"] = "solver_warning"
        self.assertIs(read(1, "feed_lift", m)["feed_lift"], True)

    def test_rj45_seating_is_separate_from_pull_and_point_samples(self):
        m = dict(detail=dict(checks=dict(lock=False, pull=True), final_x=14., pull_min_tab=.42,
                             solver=17, solver_limit=40, solver_warning=False, pull_solver=16,
                             seating=dict(min_depth_mm=11.62, max_depth_mm=12.94,
                                          tab_abs_deg=.01, tab_min_deg=-3.29)))
        self.assertEqual(read(1, "depth", m),
                         {"detail.seating.min_depth_mm": 11.62, "detail.seating.max_depth_mm": 12.94})
        self.assertEqual(read(1, "latch", m),
                         {"detail.seating.tab_abs_deg": .01, "detail.seating.tab_min_deg": -3.29})
        self.assertEqual(read(1, "solver", m),
                         {"detail.solver": 17, "detail.solver_limit": 40, "detail.solver_warning": False})
        self.assertEqual(read(1, "pull_solver", m), {"detail.pull_solver": 16, "detail.solver_limit": 40})
        del m["detail"]["seating"]["tab_min_deg"]
        self.assertEqual(read(1, "latch", m), {"detail.seating.tab_abs_deg": .01})
        self.assertEqual(read(1, "feed_lift", dict(feed_lift=False, fault="solver_warning")), {})

    def test_usb_corrected_depth_contacts_and_no_mutation(self):
        m = fixture("runner/sample/demo/report.json")
        initial = deepcopy(m)
        d = m["detail"]
        depth = read(2, "depth", m)
        self.assertEqual(depth["detail.depth_range_mm"], d["depth_range_mm"])
        self.assertEqual(depth["detail.depth_target_mm"], d["depth_target_mm"])
        self.assertNotIn("detail.raw_depth_mm", depth)
        self.assertEqual(read(2, "backed", m)["detail.rear_spring_N"], d["rear_spring_N"])
        for number in (2, 3):
            pins = read(number, "contacts", m)
            self.assertEqual(pins["detail.pin_minimum_N"], d["pin_minimum_N"])
            self.assertEqual(pins["detail.wrong_pair_N"], d["wrong_pair_N"])
            pins["detail.pin_minimum_N"].append(100.)
            self.assertEqual(read(number, "alignment", m)["detail.max_lateral_mm"], d["max_lateral_mm"])
        self.assertEqual(m, initial)

    def test_m3_literal_dotted_checks_and_nested_physical_data(self):
        m = dict(detail=dict(checks={"drive.angle": False, "drive.pitch": True, "undo.bearing": False},
                             detail=dict(drive=dict(turns=10.04, pitch_mm=.501, min_seat_N=.023),
                                         undo=dict(turns=11., load_average_N=.011, min_seat_N=0.))))
        self.assertEqual(read(8, "drive.angle", m),
                         {"detail.checks.drive.angle": False, "detail.detail.drive.turns": 10.04})
        self.assertEqual(read(5, "drive.pitch", m)["detail.detail.drive.pitch_mm"], .501)
        self.assertEqual(read(5, "drive.bearing", m), {"detail.detail.drive.min_seat_N": .023})
        self.assertEqual(read(6, "undo.bearing", m),
                         {"detail.checks.undo.bearing": False, "detail.detail.undo.load_average_N": .011})

    def test_m3_contact_indices(self):
        m = dict(detail=dict(detail=dict(peak_overlap_um=list(range(12)), peak_solver=5)),
                 actuation=dict(travel_excess=0.))
        for key, subset in {"jaw_penetration": [1, 2, 3, 9, 10], "socket": [4, 5], "thread": [6],
                            "guide": [7], "head": [8], "feeder": [11]}.items():
            self.assertEqual(read(4, key, m),
                             {f"detail.detail.peak_overlap_um[{i}]": i for i in subset})
        self.assertEqual(read(5, "solver", m), {"detail.detail.peak_solver": 5})
        self.assertEqual(read(7, "travel", m), {"actuation.travel_excess": 0.})

    def test_m3_stage_boundaries(self):
        checks = {"fully_driven": False, "back_at_thread_start": False}
        m = dict(detail=dict(checks=checks, detail=dict(dt=.000125)))
        self.assertEqual(read(8, "fully_driven", m), {"detail.checks.fully_driven": False})
        self.assertEqual(read(8, "back_at_thread_start", m), {})
        self.assertEqual(read(8, "undo.angle", m), {})
        checks.update(fully_driven=True, back_at_thread_start=True, store=False)
        m["detail"]["detail"]["cut_ticks"] = [80, 360, 600]
        self.assertEqual(read(8, "back_at_thread_start", m)["detail.detail.cut_ticks[2]"], 600)
        self.assertEqual(read(8, "store.location", m), {})
        self.assertEqual(read(5, "transport.airlift", m), {})

    def test_m3_native_events_and_storage(self):
        data = dict(dt=.000125, transport=dict(entrance=152, held_in_hole=201, max_guide_gap_ticks=0),
                    half=dict(depth_mm=6.02, end_range_um=12.4), tcp_distance_mm=25.1,
                    store=dict(end_feed_error_mm=.09, end_feed_depth_mm=12.01, key_drift_um=16.5))
        m = dict(detail=dict(detail=data, checks={"transport.engaged": False}))
        self.assertEqual(read(4, "transport.engaged", m), {"detail.checks.transport.engaged": False})
        self.assertEqual(read(4, "transport.controlled_entry", m)["detail.detail.transport.max_guide_gap_ticks"], 0)
        self.assertEqual(read(4, "half.part_still", m), {"detail.detail.half.end_range_um": 12.4})
        self.assertEqual(read(4, "withdrawn", m), {"detail.detail.tcp_distance_mm": 25.1})
        self.assertEqual(read(7, "store.steady_key", m), {"detail.detail.store.key_drift_um": 16.5})

    def test_header_missing_pin_keeps_index(self):
        m = dict(detail=dict(checks={"through_all": False}, through=[True] * 5 + [False],
                             emergence_mm=[.90] * 5 + [None], maximum_tilt_deg=.8,
                             lower_face_mm=[.033, .037], load_min_N=.002))
        obs = read(9, "through_all", m)
        self.assertEqual(obs["detail.emergence_mm"], [.90] * 5 + [None])
        self.assertFalse(obs["detail.checks.through_all"])
        self.assertEqual(read(9, "tilt", m), {"detail.maximum_tilt_deg": .8})
        self.assertEqual(read(9, "flush", m), {"detail.lower_face_mm": [.033, .037]})
        self.assertEqual(read(9, "supported", m), {"detail.load_min_N": .002})


if __name__ == "__main__":
    unittest.main()
