"""Offline Protocol v2 Everyday checks. Run python -B tools/test_v2_everyday.py."""

from collections import Counter
from copy import deepcopy
import json
from math import degrees
from pathlib import Path
import sys
import unittest


ROOT = Path(__file__).resolve().parents[1]
if __name__ == "__main__":
    sys.path.insert(0, str(ROOT))

from milli_eval.life_dimensions import TASKS
from milli_eval.v2_everyday import rules
from milli_eval.v2_rules import BLOCKED, FAIL, NA, PASS, UNKNOWN, evaluate, validate


def score(name, metrics, **changes):
    return evaluate(validate(rules("life/" + name)), {**metrics, **changes})


def expansion():
    """Synthetic native fields, one nominal case per expansion scene."""
    for name in ("mac-usb", "mac-mag", "p52", "x230"):
        yield name, dict(mated=True, depth_mm=5., goal_mm=5., lateral_mm=0., axis_deg=1.,
                         error_deg=179., released=True, hold_s=.24)
    for name in ("cabinet", "cabinet-stocked", "chest", "chest-stocked"):
        fields = dict(mated=True, turned=True, open_deg=40., open_hold_s=.30, depth_mm=0.)
        if name.endswith("-stocked"):
            count = 3 if name.startswith("cabinet") else 2
            fields.update(contents_retained=[True] * count, contents_off_desk=[True] * count)
        yield name, fields
    jotter = dict(mated=True, xyz_in_mate_mm=[0., 0., 0.], lateral_mm=.3, axis_deg=1.,
                  released=True, hold_s=.24)
    yield "jotter", jotter
    yield "jotter-change", dict(jotter, old_pulled=True, old_removed=True, old_distance_mm=85.)
    yield "pods", dict(mated=True, xyz_in_mate_mm=[0., 0., 0.], lateral_mm=.05, axis_deg=1.,
                       error_deg=1., clip_mm=[.01, -.09], released=True, holding_bud=[0, 2],
                       lift_mm=7., no_external_contact=True, hold_s=.24)
    for name in ("laptop-usbc", "laptop-power"):
        yield name, dict(lifted=True, loaded=True, seated=True, damaged=False, released=True, stable_s=.25)
    yield "keycap", dict(lifted=True, seated=True, pressed=True, released=True, returned=True,
                         grounded=True, stable_s=.18)
    yield "remote", dict(lifted=2, seated_cells=[2, 1], released=True, on_desk=True, stable_s=.20)
    yield "ear-tip", dict(entered=True, crossed=[True, True], seated=True, withdrawn=True, stable_s=.20)
    refill = dict(fed=True, seated=True, released=True, stable_s=.18)
    yield "refill", refill
    yield "change-refill", dict(refill, withdrawn=True, put_aside=True, spent_stable_s=.12)
    yield "door-key", dict(seated=True, unlocked=True, forced=False, door_held=True, swing_deg=8., stable_s=.12)
    yield "lockbox", dict(inserted=True, unlocked=True, bypass=False, lid_held=True, lid_deg=17., stable_s=.121)
    yield "shirt-button", dict(through=True, retained=True, released=True, damaged=False, stable_s=.2,
                               peak_spread_mm=[.2, .2], fold_deg=[1., 1.])
    yield "zip-bag", dict(closed=17, released=True, stable_s=.2)
    yield "bottle", dict(engaged=True, clockwise_deg=450., gap_mm=-.08, lateral_mm=.1, tilt_deg=.5,
                         released=True, stable_s=.2)
    yield "yellow-leaf", dict(detached=True, controlled_detachment=True, grasped_at_rupture=True, root_gap_mm=36.,
                              damaged=False, held_s=.15)


class EverydayV2(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        evidence = ROOT / "docs" / "media" / "everyday" / "evidence.json"
        cls.rows = json.loads(evidence.read_text(encoding="utf-8"))["rows"]
        cls.cases = {row["task"][5:]: row["reference"]["metrics"]
                     for row in cls.rows if row["arm"] == "ac"}
        cls.cases.update(expansion())

    def test_complete_registry(self):
        self.assertEqual(len(self.cases), 30)
        self.assertEqual({"life/" + t for t in self.cases}, set(TASKS))
        inspecting = set()
        for name, m in self.cases.items():
            with self.subTest(name=name):
                spec = validate(rules("life/" + name))
                self.assertTrue(all(r.source not in ("strict", "success") for r in spec.values()))
                original = deepcopy(m)
                result = evaluate(spec, m)
                self.assertEqual(m, original)
                self.assertEqual(result["strict"], PASS, result)
                self.assertEqual(result, score(name, m, strict=False, success=False))
                self.assertEqual(result["groups"]["verification"], NA)
                if result["groups"]["inspection"] != NA:
                    inspecting.add(name)
                missing = evaluate(spec, dict(strict=True, success=True))
                self.assertEqual(set(missing["checks"].values()), {UNKNOWN})
        self.assertEqual(inspecting, {"keycap", "pods"})

    def test_published_reference_and_negative_runs(self):
        counts = Counter()
        for row in self.rows:
            for kind in ("reference", "negative"):
                m = (row.get(kind) or {}).get("metrics")
                if m is None:
                    continue
                with self.subTest(task=row["task"], arm=row["arm"], kind=kind):
                    v = score(row["task"][5:], m)
                    self.assertEqual(v["strict"], PASS if m["success"] else FAIL, v)
                    self.assertEqual(v, score(row["task"][5:], m, success=not m["success"]))
                    counts[kind, v["strict"]] += 1
        self.assertEqual(counts, {("reference", PASS): 30, ("reference", FAIL): 6, ("negative", FAIL): 6})

    def test_lens_stages_and_quality(self):
        m = self.cases["lens"]
        for field, value in (("height_mm", -.42), ("tilt_deg", 1.2), ("lateral_mm", .88)):
            self.assertEqual(score("lens", m, **{field: value})["groups"]["mounting"], FAIL)
        v = score("lens", m, inserted=False, latched=False, stable_s=0)
        self.assertEqual(v["groups"]["insertion"], FAIL)
        self.assertEqual(v["groups"]["locking"], BLOCKED)
        v = score("lens", m, latched=False, stable_s=0)
        self.assertEqual(v["groups"]["insertion"], PASS)
        self.assertEqual(v["groups"]["locking"], FAIL)
        v = score("lens", m, released=False, stable_s=0)
        self.assertEqual(v["groups"]["locking"], PASS)
        self.assertEqual(v["groups"]["quality"], FAIL)

    def test_earbud_measurements(self):
        m = self.cases["earbuds"]
        v = score("earbuds", m, R=dict(m["R"], pins_mm=[.025, .5]))
        self.assertEqual(v["groups"]["mounting"], PASS)
        self.assertEqual(v["groups"]["insertion"], FAIL)
        self.assertEqual(score("earbuds", m, L=None)["strict"], UNKNOWN)
        self.assertEqual(score("earbuds", m, lid_closed=False)["groups"]["quality"], FAIL)
        self.assertEqual(score("earbuds", m, load_guard={"valid": False})["groups"]["safety"], FAIL)
        self.assertEqual(score("earbuds", m, load_guard={})["strict"], UNKNOWN)

    def test_binder_missing_velocity(self):
        m = self.cases["binder"]
        v = score("binder", m, stable_s=0)
        self.assertEqual(v["groups"]["locking"], UNKNOWN)
        self.assertEqual(v["groups"]["quality"], FAIL)
        self.assertEqual(score("binder", m, stable_s=.01)["groups"]["locking"], PASS)
        self.assertEqual(score("binder", m, open_deg=-1.25)["groups"]["locking"], FAIL)
        self.assertEqual(score("binder", m, heights_mm=[0] * 5 + [7.5])["groups"]["mounting"], FAIL)
        self.assertEqual(score("binder", m, n_holes=5)["groups"]["insertion"], FAIL)

    def test_stapler_zipper_and_filter(self):
        m = self.cases["stapler"]
        self.assertEqual(score("stapler", m, open_deg=1.2)["groups"]["quality"], FAIL)
        self.assertEqual(score("stapler", m, in_guide=False)["groups"]["mounting"], FAIL)
        self.assertEqual(score("stapler", m, in_feed_contact=False)["groups"]["insertion"], FAIL)
        z = self.cases["zipper"]
        self.assertEqual(score("zipper", z, inserted=False)["groups"]["insertion"], FAIL)
        self.assertEqual(score("zipper", z, slider_mm=129)["strict"], PASS)
        for fields in (dict(n_closed=17), dict(slider_mm=128.99)):
            self.assertEqual(score("zipper", z, **fields)["groups"]["locking"], FAIL)
        self.assertEqual(score("zipper", z, moved_slider=False)["strict"], PASS)
        f = self.cases["lint-filter"]
        self.assertEqual(score("lint-filter", f, hooks=[True, False])["groups"]["insertion"], FAIL)
        self.assertEqual(score("lint-filter", f, pressed=False)["checks"]["latched"], BLOCKED)
        self.assertEqual(score("lint-filter", f, hooks=[1, True])["strict"], UNKNOWN)

    def test_plug_ever_vs_present_and_reversibility(self):
        for name in ("mac-usb", "mac-mag", "p52", "x230"):
            with self.subTest(name=name):
                m = self.cases[name]
                back = .23 if name == "mac-mag" else .5
                self.assertEqual(score(name, m, depth_mm=5. - back)["strict"], PASS)
                self.assertEqual(score(name, m, depth_mm=5.36)["strict"], PASS)
                self.assertEqual(score(name, m, depth_mm=5. - back - .001)["groups"]["insertion"], FAIL)
                limit = .18 if name.startswith("mac-") else .3
                self.assertEqual(score(name, m, lateral_mm=limit)["groups"]["insertion"], FAIL)
                v = score(name, m, depth_mm=0., hold_s=0.)
                self.assertEqual(v["checks"]["mated"], PASS)
                self.assertEqual(v["groups"]["insertion"], FAIL)
                self.assertEqual(score(name, m, hold_s=.24 - 1e-11)["strict"], PASS)
                self.assertEqual(score(name, m, hold_s=.24 - 1e-9)["groups"]["quality"], FAIL)
                self.assertEqual(score(name, m, axis_deg=3, error_deg=180)["groups"]["insertion"], FAIL)
                if name != "x230":
                    self.assertEqual(score(name, m, error_deg=177.)["groups"]["insertion"], FAIL)
                    self.assertEqual(score(name, m, axis_deg=2.5, error_deg=177.5)["groups"]["insertion"], FAIL)
                    self.assertEqual(score(name, m, error_deg=2.)["groups"]["insertion"], PASS)
                    self.assertEqual(score(name, m, axis_deg=None, error_deg=179.)["groups"]["insertion"], UNKNOWN)

    def test_unlock_measures_insertion_at_key_stage(self):
        for name in ("cabinet", "cabinet-stocked", "chest", "chest-stocked"):
            m = self.cases[name]
            self.assertEqual(score(name, m, depth_mm=0.)["strict"], PASS)
            self.assertEqual(score(name, m, open_deg=39.999)["groups"]["loosening"], FAIL)
            self.assertEqual(score(name, m, open_hold_s=.299999)["groups"]["quality"], FAIL)
            old = dict(mated=True, turned=True, open_deg=42., hold_s=.60)
            self.assertEqual(score(name, old)["strict"], UNKNOWN)
            self.assertEqual(score(name, m, turned=False)["checks"]["open_deg"], BLOCKED)
            self.assertEqual(score(name, m, mated=None)["groups"]["insertion"], UNKNOWN)
        for name, angle, threshold, override in (("door-key", "swing_deg", .128, "forced"),
                                                  ("lockbox", "lid_deg", .29, "bypass")):
            m = self.cases[name]
            self.assertEqual(score(name, m, **{angle: degrees(threshold)})["groups"]["loosening"], FAIL)
            self.assertEqual(score(name, m, **{override: True})["groups"]["safety"], FAIL)
            self.assertEqual(score(name, m, stable_s=.12)["strict"], FAIL if name == "lockbox" else PASS)

    def test_each_stocked_item_is_protected(self):
        for name, count in (("cabinet-stocked", 3), ("chest-stocked", 2)):
            for key in ("contents_retained", "contents_off_desk"):
                m = deepcopy(self.cases[name])
                for i in range(count):
                    flags = [j != i for j in range(count)]
                    self.assertEqual(score(name, m, **{key: flags})["checks"]["contents_safe"], FAIL)
                for bad in ([True], [1] * count, None):
                    self.assertEqual(score(name, m, **{key: bad})["strict"], UNKNOWN)
                del m[key]
                self.assertEqual(score(name, m)["strict"], UNKNOWN)

    def test_replacements(self):
        for name in ("jotter", "jotter-change"):
            m = self.cases[name]
            for x in (-.7, 1.15):
                self.assertEqual(score(name, m, xyz_in_mate_mm=[x, 0, 0])["groups"]["insertion"], FAIL)
        j = self.cases["jotter-change"]
        self.assertEqual(score("jotter-change", j, old_distance_mm=84.99)["groups"]["loosening"], FAIL)
        self.assertEqual(score("jotter-change", j, old_pulled=False)["groups"]["insertion"], BLOCKED)
        for name in ("refill", "change-refill"):
            self.assertEqual(score(name, self.cases[name], seated=False)["groups"]["insertion"], FAIL)
        m = self.cases["change-refill"]
        self.assertEqual(score("change-refill", m, spent_stable_s=0.)["groups"]["loosening"], FAIL)
        v = score("change-refill", m, put_aside=False)
        self.assertEqual(v["groups"]["insertion"], PASS)
        self.assertEqual(v["strict"], FAIL)

    def test_active_inspection(self):
        pods = self.cases["pods"]
        old = dict(pods)
        del old["no_external_contact"]
        self.assertEqual(score("pods", old)["strict"], UNKNOWN)
        for fields in (dict(lift_mm=6.), dict(holding_bud=[1, 1]), dict(hold_s=.24 - 1e-11),
                       dict(no_external_contact=False)):
            v = score("pods", pods, **fields)
            self.assertEqual(v["groups"]["locking"], PASS)
            self.assertEqual(v["groups"]["inspection"], FAIL)
        self.assertEqual(score("pods", pods, clip_mm=[-.1, 0])["groups"]["locking"], FAIL)
        self.assertEqual(score("pods", pods, released=False)["groups"]["inspection"], BLOCKED)
        k = self.cases["keycap"]
        self.assertEqual(score("keycap", k, pressed=False)["checks"]["returned"], BLOCKED)
        self.assertEqual(score("keycap", k, returned=False)["groups"]["inspection"], FAIL)
        self.assertEqual(score("keycap", k, grounded=False)["groups"]["quality"], FAIL)

    def test_button_overlap_does_not_establish_material_damage(self):
        m = self.cases["shirt-button"]
        for fields, expected in (({}, UNKNOWN), (dict(penetration_mm=.32), UNKNOWN),
                                 (dict(penetration_mm=.35, peak_spread_mm=[0, 6.19]), FAIL)):
            result = score("shirt-button", m, damaged=True, **fields)
            self.assertEqual(result["functional"], PASS)
            self.assertEqual(result["groups"]["safety"], expected)

    def test_damaged_vs_seated(self):
        for name in ("laptop-usbc", "laptop-power", "shirt-button", "yellow-leaf"):
            m = self.cases[name]
            v = score(name, m, damaged=True, **({"penetration_mm": .1} if name == "shirt-button" else {}))
            self.assertEqual(v["strict"], FAIL)
            self.assertEqual(v["failed"], ["damaged"])
            self.assertEqual(v["groups"]["safety"], FAIL)
            self.assertEqual(v["functional"], PASS)
        for name in ("laptop-usbc", "laptop-power"):
            self.assertEqual(score(name, self.cases[name], seated=False)["groups"]["insertion"], FAIL)
        leaf = self.cases["yellow-leaf"]
        self.assertEqual(score("yellow-leaf", leaf, root_gap_mm=35.)["groups"]["loosening"], FAIL)
        self.assertEqual(score("yellow-leaf", leaf, held_s=.149)["groups"]["quality"], FAIL)

    def test_retention_and_malformed_fields(self):
        r = self.cases["remote"]
        for slots, result in (([2, 2], FAIL), ([None, 2], FAIL), ([True, 2], UNKNOWN), ([], UNKNOWN)):
            self.assertEqual(score("remote", r, seated_cells=slots)["groups"]["mounting"], result)
        f = self.cases["ear-tip"]
        self.assertEqual(score("ear-tip", f, crossed=[True, False])["groups"]["locking"], FAIL)
        self.assertEqual(score("ear-tip", f, seated=False)["groups"]["insertion"], FAIL)
        self.assertEqual(score("ear-tip", f, seated=False)["groups"]["locking"], BLOCKED)
        self.assertEqual(score("shirt-button", self.cases["shirt-button"], retained=False)["groups"]["locking"], FAIL)
        self.assertEqual(score("zip-bag", self.cases["zip-bag"], closed=16)["groups"]["locking"], FAIL)
        b = self.cases["bottle"]
        for patch in (dict(clockwise_deg=449.99), dict(gap_mm=.14), dict(tilt_deg=.95), dict(lateral_mm=.18)):
            self.assertEqual(score("bottle", b, **patch)["groups"]["locking"], FAIL)
        for value in (float("nan"), float("inf"), "450", True, None):
            self.assertEqual(score("bottle", b, clockwise_deg=value)["strict"], UNKNOWN)


if __name__ == "__main__":
    unittest.main()
