"""Offline tests for continuous Everyday progress. No engine or policy runs."""

from copy import deepcopy
import json
from math import degrees
from pathlib import Path
import sys
import unittest


ROOT = Path(__file__).resolve().parents[1]
if __name__ == "__main__":
    sys.path.insert(0, str(ROOT))

from milli_eval.credit_everyday import partial
from milli_eval.life_dimensions import TASKS
from milli_eval.measure_everyday import measurements
from milli_eval.v2_everyday import rules
from tools.test_v2_everyday import expansion


def numeric_failures():
    """Native measurements. Each case has a minimum subscore of one half."""
    for tasks, target in (
        ("lens earbuds stapler lint-filter", .15), ("binder", .16),
        ("zipper keycap refill change-refill", .18), ("door-key lockbox", .12),
        ("remote ear-tip shirt-button zip-bag bottle", .2), ("laptop-usbc laptop-power", .25),
    ):
        for task in tasks.split():
            yield task, "stable_s", {"stable_s": target / 2}
    yield "pods", "hold_s", {"hold_s": .12}
    for task in ("mac-usb", "mac-mag", "p52", "x230", "jotter", "jotter-change"):
        yield task, "hold_s", {"hold_s": (.24 - 1e-10) / 2}
    for task in ("cabinet", "cabinet-stocked", "chest", "chest-stocked"):
        yield task, "open_deg", {"open_deg": 20.}
        yield task, "open_hold_s", {"open_hold_s": .15}
    for task, key, value in (
        ("lens", "lateral_mm", 1.32), ("lens", "height_mm", -.63), ("lens", "tilt_deg", 1.8),
        ("binder", "n_holes", 3), ("binder", "open_deg", -1.875), ("stapler", "open_deg", 1.8),
        ("zipper", "n_closed", 9), ("zipper", "slider_mm", 64.5), ("x230", "axis_deg", 4.5),
        ("jotter-change", "old_distance_mm", 42.5), ("pods", "lift_mm", 3.),
        ("remote", "lifted", 1), ("change-refill", "spent_stable_s", .06),
        ("door-key", "swing_deg", degrees(.064)), ("lockbox", "lid_deg", degrees(.145)),
        ("bottle", "clockwise_deg", 225.), ("bottle", "gap_mm", -.12),
        ("bottle", "lateral_mm", .27), ("bottle", "tilt_deg", 1.425),
        ("yellow-leaf", "root_gap_mm", 17.5), ("yellow-leaf", "held_s", .075),
    ):
        yield task, key, {key: value}

    yield "lens", "latched", dict(latched=False, lateral_mm=.01, height_mm=0., tilt_deg=0.,
                                   turn_deg=407., lock_bolt_mm=.41)
    bud = dict(lifted=True, xy_mm=.1, z_mm=.1, yaw_deg=342., tilt_deg=2.)
    yield "earbuds", "bud_fit", dict(L=bud, R=dict(bud, yaw_deg=0.))
    pins = dict(both_pins_touch=True, pins_mm=[.5, .0125], tabs_N=[.02, .03])
    yield "earbuds", "contacts", dict(L=pins, R=pins)
    yield "binder", "sheet_height", dict(heights_mm=[5.] * 5 + [11.25])
    yield "zipper", "inserted", dict(inserted=False, pin_xy_mm=[.7, -.525])
    yield "lint-filter", "flush", dict(flush=False, corner_heights_mm=[0., .1, -.525, .2])
    yield "lint-filter", "pressed", dict(pressed=False, peak_travel_mm=.215)
    yield "lint-filter", "latched", dict(latched=False, offset_mm=[0., -.765, 0.], travel_mm=.2)
    for task in ("mac-usb", "mac-mag", "p52", "x230"):
        yield task, "lateral_mm", dict(lateral_mm=.27 if task.startswith("mac") else .45)
        yield task, "insertion_depth", dict(depth_mm=4.655 if task == "mac-mag" else 4.25, goal_mm=5.)
    for task in ("mac-usb", "mac-mag", "p52", "pods"):
        yield task, "orientation", dict(axis_deg=0., error_deg=171. if task == "pods" else 175.5)
    for task in ("jotter", "jotter-change"):
        yield task, "lateral_mm", dict(lateral_mm=.84)
        yield task, "axis_deg", dict(axis_deg=2.25)
        yield task, "axial_fit", dict(xyz_in_mate_mm=[-1.05, 0., 0.])
    yield "pods", "lateral_mm", dict(lateral_mm=.45)
    yield "pods", "axial_fit", dict(xyz_in_mate_mm=[-.48, 0., 0.])
    yield "pods", "clips", dict(clip_mm=[-.15, .09])
    yield "pods", "bud_grip", dict(holding_bud=[1, 1])
    yield "keycap", "returned", dict(returned=False, travel_mm=-.27)
    yield "remote", "cells", dict(seated_cells=[2, None])
    yield "ear-tip", "crossed", dict(crossed=[True, False], peak_spread_mm=[.3, .055])
    yield "ear-tip", "seated", dict(seated=False, depth_mm=1.715, offset_mm=.05, twist_deg=15.5,
                                    tilt_deg=5., spread_mm=[.05, .03])


class EverydayCredit(unittest.TestCase):
    def test_numeric_failures_share_native_windows(self):
        supported = set()
        for task, key, metrics in numeric_failures():
            with self.subTest(task=task, key=key):
                rule = next(r for r in rules("life/" + task) if r.key == key)
                self.assertIs(rule.test(metrics), False)
                actual = measurements(task, rule, metrics)
                original = deepcopy(actual)
                score, formula = partial(task, key, actual)
                self.assertAlmostEqual(score, .5)
                self.assertRegex(formula, "[一-鿿]")
                self.assertIn("/", formula)
                self.assertEqual(actual, original)
                supported.add((task, key))
        self.assertEqual(len(supported), 88)
        self.assertEqual({"life/" + t for t, _ in supported}, set(TASKS))

    def test_published_panda_zipper(self):
        data = json.loads((ROOT / "docs/media/everyday/evidence.json").read_text(encoding="utf8"))
        m = next(r["reference"]["metrics"] for r in data["rows"]
                 if r["arm"] == "panda" and r["task"] == "life/zipper")
        rule = next(r for r in rules("life/zipper") if r.key == "slider_mm")
        self.assertIs(rule.test(m), False)
        value, _ = partial("zipper", rule.key, measurements("zipper", rule, m))
        self.assertAlmostEqual(value, m["slider_mm"] / 129)
        self.assertAlmostEqual(value, .9119581137171695)

    def test_passing_or_rounded_values(self):
        data = json.loads((ROOT / "docs/media/everyday/evidence.json").read_text(encoding="utf8"))
        examples = [(r["task"][5:], r["reference"]["metrics"]) for r in data["rows"]
                    if r["reference"]["metrics"]["success"]]
        for task, metrics in [*examples, *expansion()]:
            for rule in rules("life/" + task):
                actual = measurements(task, rule, metrics)
                self.assertIsNone(partial(task, rule.key, actual), (task, rule.key))
        for task, key, a in (
            ("lens", "lateral_mm", {"lateral_mm": .88}),
            ("mac-mag", "orientation", dict(axis_deg=0., error_deg=177.)),
            ("mac-usb", "insertion_depth", dict(depth_mm=5.36, goal_mm=5.)),
            ("mac-usb", "hold_s", dict(hold_s=.24 - 1e-11)),
            ("lockbox", "stable_s", {"stable_s": .12}),
            ("keycap", "returned", dict(returned=False, travel_mm=.175)),
        ):
            self.assertIsNone(partial(task, key, a))

    def test_asymmetric_tolerances_counts_and_clipping(self):
        bag = rules("life/zip-bag")[0]
        measured = dict(closed=12, stations=17)
        self.assertIs(bag.test(measured), False)
        self.assertAlmostEqual(partial("zip-bag", bag.key, measurements("zip-bag", bag, measured))[0], 12 / 17)
        self.assertAlmostEqual(partial("mac-usb", "insertion_depth", dict(depth_mm=5.54, goal_mm=5.))[0], .5)
        self.assertAlmostEqual(partial("bottle", "gap_mm", {"gap_mm": .21})[0], .5)
        self.assertEqual(partial("bottle", "clockwise_deg", {"clockwise_deg": -3.})[0], 0.)
        self.assertEqual(partial("lens", "height_mm", {"height_mm": -2.})[0], 0.)
        self.assertGreater(partial("lens", "height_mm", {"height_mm": .421})[0], .95)

    def test_missing_evidence_and_independent_guards(self):
        for name in TASKS:
            for rule in rules(name):
                self.assertIsNone(partial(name[5:], rule.key, {}))
        for task, key, actual in (
            ("lens", "latched", {"turn_deg": 20.}),
            ("keycap", "pressed", {"max_travel_mm": 1.}),
            ("keycap", "seated", {"lateral_mm": .2}),
            ("earbuds", "load_guard", {"load_guard.peak.grip_N": 57.}),
            ("earbuds", "contacts", {"L.both_pins_touch": False, "L.pins_mm": [.1, .01]}),
            ("binder", "rings_still", {"stable_s": 0.}),
            ("lint-filter", "hooks", {"hooks": [True, False]}),
            ("laptop-usbc", "damaged", {"compression_mm": [.26, .3]}),
            ("remote", "cells", {"seated_cells": [True, 2]}),
            ("remote", "cells", {"seated_cells": [2, 2]}),
            ("zipper", "n_closed", {"n_closed": 8.5}),
            ("zip-bag", "closed", {"closed": 12, "stations": 13}),
            ("ear-tip", "crossed", {"crossed": [False, True], "peak_spread_mm": [.15, .08]}),
            ("pods", "bud_grip", {"holding_bud": [3]}),
            ("pods", "clips", {"clip_mm": [.12]}),
            ("pods", "hold_s", {"hold_s": -.01}),
            ("lens", "runtime_valid", {"fault": "solver_warning"}),
            ("lens", "motion_safe", {"fault": "stop"}),
        ):
            self.assertIsNone(partial(task, key, actual), (task, key))
        for bad in (None, float("inf"), float("nan"), True, False, "2", [], 10 ** 500):
            self.assertIsNone(partial("binder", "open_deg", {"open_deg": bad}))
        self.assertIsNone(partial("unknown", "stable_s", {"stable_s": .1}))


if __name__ == "__main__":
    unittest.main()
