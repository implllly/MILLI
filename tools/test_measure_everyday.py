"""Offline extraction tests. Run python -B tools/test_measure_everyday.py."""

from copy import deepcopy
from dataclasses import replace
import json
from pathlib import Path
import sys
import unittest


ROOT = Path(__file__).resolve().parents[1]
if __name__ == "__main__":
    sys.path.insert(0, str(ROOT))

from milli_eval.life_dimensions import TASKS
from milli_eval.measure_everyday import measurements
from milli_eval.v2_everyday import rules
from tools.test_v2_everyday import expansion


def read(task, key, metrics):
    rule = next(r for r in rules("life/" + task) if r.key == key)
    return measurements(task, rule, metrics)


def lookup(metrics, path):
    value = metrics
    for step in path.split("."):
        value = value[step[:-3]][0] if step.endswith("[0]") else value[step]
    return value


class EverydayMeasurements(unittest.TestCase):
    def test_catalog_and_round_trip(self):
        path = ROOT / "docs" / "media" / "everyday" / "evidence.json"
        rows = json.loads(path.read_text(encoding="utf-8"))["rows"]
        examples = [(row["task"].removeprefix("life/"), row[kind]["metrics"])
                    for row in rows for kind in ("reference", "negative") if row.get(kind)]
        self.assertEqual(len(examples), 42)
        # The other 24 scenes use the synthetic inputs of the v2 rule tests.
        examples.extend(expansion())
        self.assertEqual({"life/" + t for t, _ in examples}, set(TASKS))
        seen = set()
        for task, metrics in examples:
            original = deepcopy(metrics)
            for rule in rules("life/" + task):
                with self.subTest(task=task, rule=rule.key):
                    seen.add((task, rule.key))
                    fields = measurements(task, rule, metrics)
                    self.assertTrue(fields)
                    self.assertFalse({"strict", "success"} & fields.keys())
                    self.assertEqual(json.loads(json.dumps(fields, allow_nan=False)), fields)
                    for key, actual in fields.items():
                        expected = lookup(metrics, key)
                        self.assertEqual(actual, expected)
                        self.assertIs(type(actual), type(expected))
                    if not rule.source.startswith("L/R."):
                        self.assertLessEqual(set(rule.source.split(", ")), fields.keys())
                    self.assertEqual(measurements(task, rule, {"strict": True, "success": True}), {})
            self.assertEqual(metrics, original)
        self.assertEqual(len(seen), 182)

    def test_dual_buds(self):
        left = dict(lifted=True, xy_mm=.1, z_mm=-.1, yaw_deg=358., tilt_deg=2.,
                    both_pins_touch=False, pins_mm=[0, .02], tabs_N=[0., .01])
        right = dict(left, xy_mm=.2, pins_mm=[.03, .4], both_pins_touch=True)
        m = dict(L=left, R=right, lid_closed=False, lid_deg=1.5)
        fit = read("earbuds", "bud_fit", m)
        self.assertEqual(fit, {side + "." + field: m[side][field] for side in ("L", "R")
                               for field in ("xy_mm", "z_mm", "yaw_deg", "tilt_deg")})
        self.assertEqual(read("earbuds", "bud_pickup", m), {"L.lifted": True, "R.lifted": True})
        contacts = read("earbuds", "contacts", m)
        self.assertIs(contacts["L.both_pins_touch"], False)
        self.assertIs(contacts["R.both_pins_touch"], True)
        self.assertEqual(contacts["R.pins_mm"], [.03, .4])
        self.assertEqual(contacts["L.tabs_N"], [0., .01])
        contacts["R.pins_mm"].clear()
        self.assertEqual(right["pins_mm"], [.03, .4])
        self.assertEqual(read("earbuds", "lid_closed", m), {"lid_closed": False, "lid_deg": 1.5})
        m["R"] = "broken"
        self.assertEqual(read("earbuds", "bud_fit", m), {k: v for k, v in fit.items() if k.startswith("L.")})

    def test_nested_guard(self):
        m = dict(load_guard=dict(valid=False, peak=dict(grip_N=60., dock_mm=0.), limits=dict(grip_N=56.)))
        self.assertEqual(read("earbuds", "load_guard", m), {
            "load_guard.valid": False, "load_guard.peak.grip_N": 60., "load_guard.peak.dock_mm": 0.,
        })
        self.assertEqual(read("earbuds", "load_guard", {"load_guard": {"peak": []}}), {})

    def test_values_are_observed_not_derived(self):
        m = dict(axis_deg=1., error_deg=179., depth_mm=4.875, goal_mm=5., mated=True)
        self.assertEqual(read("mac-usb", "orientation", m), {"axis_deg": 1., "error_deg": 179.})
        self.assertEqual(read("mac-usb", "insertion_depth", m), {"depth_mm": 4.875, "goal_mm": 5.})
        self.assertEqual(read("mac-usb", "insertion_depth", {"depth_mm": 0.}), {"depth_mm": 0.})
        self.assertEqual(read("pods", "axial_fit", {"xyz_in_mate_mm": [-.21, 1, 2]}),
                         {"xyz_in_mate_mm[0]": -.21})
        self.assertEqual(read("binder", "rings_still", {"stable_s": 0.}), {"stable_s": 0.})
        self.assertEqual(read("lens", "inserted", {"inserted": True, "turn_deg": 47.}), {"inserted": True})
        self.assertEqual(read("lens", "latched", {"latched": False, "turn_deg": 47., "lock_bolt_mm": .8}),
                         {"latched": False, "turn_deg": 47., "lock_bolt_mm": .8})
        self.assertEqual(read("keycap", "pressed", {"pressed": False, "max_travel_mm": 2., "travel_mm": 0.}),
                         {"pressed": False, "max_travel_mm": 2.})
        rule = replace(rules("life/lens")[0], test=lambda m: self.fail("unexpected predicate evaluation"))
        self.assertEqual(measurements("lens", rule, {"lifted": False}), {"lifted": False})

    def test_extra_measurements(self):
        m = dict(seated=True, spring_contact=True, compression_mm=[.1, .2], depth_mm=5.8, roll_deg=1.)
        self.assertEqual(read("laptop-usbc", "seated", m), m)
        self.assertNotIn("roll_deg", read("laptop-power", "seated", m))
        slots = dict(seated_cells=[None, 2], compression_mm=[0., .8])
        self.assertEqual(read("remote", "cells", slots), slots)
        for task, key, field, value in (
            ("stapler", "in_feed_contact", "follower_mm", -13.4),
            ("zipper", "inserted", "pin_xy_mm", [.1, -.1]),
            ("lint-filter", "pressed", "peak_travel_mm", .45),
            ("ear-tip", "crossed", "peak_spread_mm", [.1, .3]),
            ("change-refill", "spent_stable_s", "spent_on_desk", False),
            ("shirt-button", "retained", "fold_deg", [5., 6.]),
            ("yellow-leaf", "detached", "peak_load_N", [.32, .15]),
            ("zip-bag", "closed", "open_length_mm", 0.),
        ):
            with self.subTest(task=task, key=key, field=field):
                self.assertEqual(read(task, key, {field: value}), {field: value})

    def test_bad_inputs(self):
        for bad in (None, False, [], 1, "missing", object()):
            self.assertEqual(read("lens", "latched", bad), {})
        for bad in (None, "false", {}, object(), float("nan"), float("inf")):
            self.assertEqual(read("lens", "latched", {"latched": bad}), {})
        for bad in (None, False, [], [1], [1, 2], [{"x": 1}, 2, 3], "xyz"):
            self.assertEqual(read("pods", "axial_fit", {"xyz_in_mate_mm": bad}), {})
        self.assertEqual(read("earbuds", "bud_fit", {"L.xy_mm": 1, "L": []}), {})
        self.assertEqual(read("earbuds", "contacts", {"L": {"pins_mm": [1, float("nan")]}}), {})
        self.assertEqual(measurements("bad", rules("life/lens")[0], {"lifted": False}), {})
        self.assertEqual(measurements("lens", None, {"lifted": False}), {})


if __name__ == "__main__":
    unittest.main()
