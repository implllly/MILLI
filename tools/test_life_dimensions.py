"""Offline checks for the Everyday crosswalk. Run python -B tools/test_life_dimensions.py."""

from collections import Counter
from copy import deepcopy
import json
from pathlib import Path
import sys
import unittest


ROOT = Path(__file__).resolve().parents[1]
if __name__ == "__main__":
    sys.path.insert(0, str(ROOT))

from milli_eval.life_dimensions import TASKS, evaluate


class LifeDimensions(unittest.TestCase):
    def test_catalog(self):
        self.assertEqual(len(TASKS), 30)
        self.assertEqual(Counter(d for _, _, rules in TASKS.values() for d in rules),
                         dict(mounting=8, insertion=24, locking=9, loosening=9, inspection=2))
        self.assertEqual({k for k, (_, _, rules) in TASKS.items() if "inspection" in rules},
                         {"life/keycap", "life/pods"})
        for task, (zh, en, rules) in TASKS.items():
            self.assertTrue(task.startswith("life/"))
            self.assertTrue(zh and en and rules and all(rules.values()))
            self.assertRegex(zh, "[一-鿿]")
            for description in rules.values():
                self.assertRegex(description, "[一-鿿]")

    def test_missing_evidence(self):
        self.assertEqual(evaluate("life/unknown", {}), {})
        for task, (_, _, rules) in TASKS.items():
            for metrics in (None, [], {}, {"success": True, "strict": True}, {"success": False}):
                with self.subTest(task=task, metrics=metrics):
                    self.assertEqual(evaluate(task, metrics), dict.fromkeys(rules))

    def test_published_examples(self):
        # The checked-in file includes failures of the references themselves.
        path = ROOT / "docs" / "media" / "everyday" / "evidence.json"
        rows = json.loads(path.read_text(encoding="utf-8"))["rows"]
        self.assertEqual({r["task"] for r in rows}, {
            "life/lens", "life/earbuds", "life/binder", "life/stapler",
            "life/zipper", "life/lint-filter",
        })
        counts = Counter()
        for row in rows:
            task = row["task"]
            for kind in ("reference", "negative"):
                metrics = (row.get(kind) or {}).get("metrics")
                if metrics is None:
                    continue
                with self.subTest(task=task, arm=row["arm"], kind=kind):
                    original = deepcopy(metrics)
                    flags = evaluate(task, metrics)
                    self.assertEqual(metrics, original)
                    self.assertTrue(flags)
                    self.assertNotIn(None, flags.values())
                    self.assertEqual(evaluate(task, dict(metrics, success=not metrics["success"])), flags)
                    counts[kind, metrics["success"]] += 1
                    if kind == "negative":
                        self.assertFalse(any(flags.values()))
                    elif metrics["success"]:
                        self.assertTrue(all(flags.values()))
                    elif task == "life/stapler":
                        self.assertEqual(flags, dict(mounting=True, insertion=False))
                    else:
                        self.assertIn(False, flags.values())
        self.assertEqual(counts, {("reference", True): 30, ("reference", False): 6,
                                  ("negative", False): 6})

    def test_lens_and_buds_geometry(self):
        lens = dict(lifted=True, lateral_mm=.87, height_mm=-.41, tilt_deg=1.19,
                    inserted=True, latched=False)
        self.assertEqual(evaluate("life/lens", lens), dict(mounting=True, insertion=True, locking=False))
        for key, limit in (("lateral_mm", .88), ("height_mm", -.42), ("tilt_deg", 1.2)):
            self.assertFalse(evaluate("life/lens", {**lens, key: limit})["mounting"])
        bud = dict(lifted=True, xy_mm=.64, z_mm=-.23, yaw_deg=349, tilt_deg=3.9, engaged=True)
        self.assertEqual(evaluate("life/earbuds", dict(L=bud, R=bud)), dict(mounting=True, insertion=True))
        self.assertEqual(evaluate("life/earbuds", dict(L=bud, R=dict(bud, engaged=False))),
                         dict(mounting=True, insertion=False))
        for key, limit in (("xy_mm", .65), ("z_mm", -.24), ("yaw_deg", -12), ("tilt_deg", 4)):
            flags = evaluate("life/earbuds", dict(L=bud, R={**bud, key: limit}))
            self.assertIs(flags["mounting"], False)

    def test_binder_missing_angular_velocity(self):
        m = dict(n_holes=6, heights_mm=[7.49] * 6, threaded=True, open_deg=0, stable_s=0)
        self.assertEqual(evaluate("life/binder", m), dict(mounting=True, insertion=True, locking=None))
        for angle in (-1.25, 1.25):
            self.assertIs(evaluate("life/binder", dict(m, open_deg=angle))["locking"], False)
        self.assertIs(evaluate("life/binder", dict(m, stable_s=.001))["locking"], True)
        for heights, result in (([0] * 5, None), ([0] * 5 + [7.5], False), ([0] * 5 + [None], None)):
            self.assertIs(evaluate("life/binder", dict(m, heights_mm=heights))["mounting"], result)

    def test_stapler_zipper_and_filter(self):
        m = dict(loaded=True, in_guide=True, in_feed_contact=True, open_deg=-1.2)
        self.assertEqual(evaluate("life/stapler", m), dict(mounting=True, insertion=False))
        zipper = dict(seated_before_pull=True, inserted=True, moved_slider=True, slider_mm=129, n_closed=18)
        self.assertEqual(evaluate("life/zipper", zipper), dict(insertion=True, locking=True))
        for patch in (dict(slider_mm=128.99), dict(n_closed=17), dict(moved_slider=False)):
            self.assertEqual(evaluate("life/zipper", {**zipper, **patch}), dict(insertion=True, locking=False))
        for hooks, result in (([True], None), ([True, 1], None), ([True, False], False), ([True, True], True)):
            self.assertIs(evaluate("life/lint-filter", dict(hooks=hooks))["insertion"], result)

    def test_expansion_events(self):
        # Synthetic metrics for the 24 expansion scenes, including partial outcomes.
        for name in ("mac-mag", "mac-usb", "p52", "x230", "jotter"):
            for event in (True, False):
                self.assertEqual(evaluate("life/" + name, dict(mated=event, success=False)),
                                 dict(insertion=event))
        self.assertEqual(evaluate("life/jotter-change", dict(mated=False, old_removed=True)),
                         dict(insertion=False, loosening=True))
        for name in ("cabinet", "cabinet-stocked", "chest", "chest-stocked"):
            for turned, angle, result in ((True, 40, True), (False, 40, False), (True, 39.99, False)):
                m = dict(mated=True, turned=turned, open_deg=angle)
                self.assertEqual(evaluate("life/" + name, m), dict(insertion=True, loosening=result))
        for held, result in ((.24, True), (.24 - 1e-11, True), (.23999, False)):
            self.assertEqual(evaluate("life/pods", dict(mated=True, hold_s=held)),
                             dict(locking=True, inspection=result))

    def test_domestic_installations(self):
        for name in ("laptop-usbc", "laptop-power"):
            m = dict(loaded=True, seated=True, damaged=False)
            self.assertEqual(evaluate("life/" + name, m), dict(insertion=True))
            for key in m:
                self.assertEqual(evaluate("life/" + name, {**m, key: not m[key]}), dict(insertion=False))
        m = dict(lifted=True, seated=True, pressed=True, released=True, returned=True, success=False)
        self.assertEqual(evaluate("life/keycap", m), dict(mounting=True, inspection=True))
        for key in ("pressed", "released", "returned"):
            self.assertEqual(evaluate("life/keycap", {**m, key: False}), dict(mounting=True, inspection=False))
        for slots, result in (([2, 1], True), ([1, 1], False), ([None, 2], False), ([], None), ([True, 2], None)):
            self.assertEqual(evaluate("life/remote", dict(lifted=2, seated_cells=slots)), dict(mounting=result))
        for crossed, result in (([True, True], True), ([True, False], False), ([True], None)):
            m = dict(entered=True, crossed=crossed, seated=True)
            self.assertEqual(evaluate("life/ear-tip", m), dict(insertion=True, locking=result))

    def test_replacement_and_unlocking(self):
        m = dict(fed=True, seated=True, withdrawn=True, put_aside=False)
        self.assertEqual(evaluate("life/refill", m), dict(insertion=True))
        self.assertEqual(evaluate("life/change-refill", m), dict(insertion=True, loosening=False))
        self.assertEqual(evaluate("life/change-refill", dict(m, seated=False, put_aside=True)),
                         dict(insertion=False, loosening=True))
        for task, entry, override in (("life/door-key", "seated", "forced"), ("life/lockbox", "inserted", "bypass")):
            for forced in (True, False):
                m = {entry: True, "unlocked": True, override: forced}
                self.assertEqual(evaluate(task, m), dict(insertion=True, loosening=not forced))

    def test_retention_and_detachment(self):
        m = dict(through=True, retained=True, damaged=True)
        self.assertEqual(evaluate("life/shirt-button", m), dict(insertion=True, locking=False))
        self.assertEqual(evaluate("life/shirt-button", dict(m, damaged=False)), dict(insertion=True, locking=True))
        for closed in (16, 17):
            self.assertEqual(evaluate("life/zip-bag", dict(closed=closed)), dict(locking=closed == 17))
        for seated in (True, False):
            self.assertEqual(evaluate("life/bottle", dict(engaged=True, seated=seated)),
                             dict(mounting=True, locking=seated))
        m = dict(grasped_at_rupture=True, detached=True, damaged=False, root_gap_mm=35.01)
        self.assertEqual(evaluate("life/yellow-leaf", m), dict(loosening=True))
        for patch in (dict(root_gap_mm=35), dict(damaged=True), dict(grasped_at_rupture=False), dict(detached=False)):
            self.assertEqual(evaluate("life/yellow-leaf", {**m, **patch}), dict(loosening=False))

    def test_bad_evidence_and_decisive_violations(self):
        for invalid in (float("inf"), float("nan"), "1", True, None):
            self.assertIsNone(evaluate("life/pods", dict(hold_s=invalid))["inspection"])
        for invalid in (1, "true", "false", None):
            self.assertIsNone(evaluate("life/pods", dict(mated=invalid))["locking"])
        self.assertIs(evaluate("life/keycap", dict(pressed=False))["inspection"], False)
        self.assertIsNone(evaluate("life/keycap", dict(pressed=True))["inspection"])


if __name__ == "__main__":
    unittest.main()
