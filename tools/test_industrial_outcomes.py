"""Native observer controls. Synthetic traces test scoring, not dynamical reachability."""

from pathlib import Path
import sys
from types import SimpleNamespace as Box
import unittest
from unittest.mock import patch

import numpy as np

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import milli_sim
from engine.milli_robots.signals import plain
from milli_eval.common import TASKS
from milli_eval.protocol_v2 import assess
from milli_eval.v2_rules import FAIL, PASS, UNKNOWN
from tools.test_assembly_contact_windows import bearing, ring, terminal, wire

with milli_sim.session():
    from edgekey import grade as card
    from ethernet.cert import audit
    from fastener import grade as screw
    from flexlock.bench import release_tests
    from precisionbench.assembly import Assembly
    from precisionbench.fixtures import USB_C
    from railmount import grade as rail
    from throughhole import audit as header
    from usbbay.qualify import grade as usb


def signal(count, width, dt=25e-6):
    raw = np.zeros((count, width))
    raw[:, 0] = np.arange(count) * dt
    raw[:, 4] = 1
    model = Box(opt=Box(timestep=dt, iterations=70))
    return raw, Box(m=model, width=width, frame=False)


def score(number, detail, **metrics):
    detail = plain(detail)
    if number >= 10:
        detail["checks"].update(ac_speed=True, ac_effort=True, ac_travel=True)
    return assess(TASKS[number], dict(detail=detail, fault="", **metrics))


class OutcomeChecks(unittest.TestCase):
    def accepted(self, number, detail, **metrics):
        self.assertTrue(detail.get("passed", detail.get("pass")), detail["checks"])
        self.assertTrue(all(detail["checks"].values()))
        result = score(number, detail, **metrics)
        self.assertEqual(result["strict"], PASS, result)
        return result

    def rejected(self, number, detail, key, **metrics):
        self.assertFalse(detail.get("passed", detail.get("pass")))
        result = score(number, detail, **metrics)
        self.assertIn(key, result["failed"], result)
        self.assertEqual(result["strict"], FAIL)

    def test_rj45_reinsert_then_pull(self):
        raw, world = signal(7000, 32)
        raw[:, 4], raw[:, 1], raw[:, 5:13], raw[:, 14] = 0, 12, .1, .2
        raw[:300, 1], raw[300:900, 1] = 1, -1
        raw[900:2000, 1] = np.linspace(0, 11.8, 1100)
        raw[:2000, 15:17], raw[100:300, 15:17], raw[1300, 4] = 1, 0, -3
        world.a = Box(pose=lambda: np.zeros(3), names=["dummy"])
        world.r = Box(gap=lambda _: 19)
        world.d = Box(warning=Box(number=np.zeros(2)))
        world.reltcp = lambda: np.full(3, 20.)
        pull = raw[-4000:].copy()
        start = dict(feed_lift=True, elapsed_s=1.)
        result = self.accepted(1, audit(world, raw, pull, 0), **start)
        self.assertEqual(result["diagnostics"]["control"], FAIL)
        meter = {}
        pull[-1, 24], pull[-1, 29] = 21., 70
        detail = audit(world, raw, pull, 0, pull_meter=meter)
        self.assertEqual(detail, audit(world, raw, pull, 0))
        self.assertFalse(detail["checks"]["pull"])
        self.assertEqual(meter, dict(service_min_x=12., pull_wrong_max=0.))
        self.assertEqual(score(1, {**detail, **meter}, **start)["functional"], PASS)
        for col, value in ((1, 11.7), (13, .01)):
            current = pull.copy()
            current[0, col] = value
            detail = audit(world, raw, current, 0, pull_meter=meter)
            self.assertEqual(score(1, {**detail, **meter}, **start)["functional"], FAIL)
        pull[-1, 24], pull[-1, 29], pull[-1, 14] = 0, 0, 0
        self.rejected(1, audit(world, raw, pull, 0), "pull", **start)

    def test_usb_pickup_is_independent_of_continuity(self):
        for number, kind, count, depth in [(2, "c", 16, 4.8), (3, "a", 4, 8.88)]:
            raw, world = signal(21000, 64)
            world.bitcount = count
            world.c = Box(item=kind, origin=np.zeros(3), R=np.eye(3), invert=False, depth=depth,
                          shield="formed4" if number == 2 else "")
            world.tip_pose, world.pose = lambda: np.array([100., 0., 0.]), lambda: np.zeros(3)
            # Even a plug already seated at reset does not establish a pickup.
            raw[:, 1], raw[:, 16:19], raw[:, 32:32+count], raw[:, 56:60] = depth/1000, .1, .1, .1
            self.rejected(number, usb(world, raw), "pickup")
            raw[:11000, 1], raw[:11000, 3], raw[:11000, 16] = -.1, .012, 0
            raw[:11000, 9:11], raw[5500, 9] = 1, 0
            self.assertEqual(self.accepted(number, usb(world, raw))["diagnostics"]["carry"], FAIL)
            raw[-1, 17] = 0
            self.rejected(number, usb(world, raw), "retained")
            raw[-1, 17], raw[-1, 1] = .1, 0
            self.rejected(number, usb(world, raw), "depth")

    def test_assembly_terminal_reward_requires_pickup_and_both_detents(self):
        raw, world = signal(100, 64)
        world.d = Box(time=1., qpos=np.zeros(1), qvel=np.zeros(1), ctrl=np.zeros(1))
        flags = dict.fromkeys(("pickup", "retained", "contacts", "depth", "alignment", "released", "stationary"), True)
        env = Box(a=world, raw=raw, cursor=len(raw), fault="", task=USB_C, relay=[], clock0=0., presteps=0,
                  grade=lambda *_: {"checks": flags, "pass": all(flags.values())})
        for key in ("pickup", "retained", "depth", "contacts"):
            flags[key] = False
            self.assertFalse(Assembly._finish(env)["inserted_and_retained"])
            flags[key] = True
        self.assertTrue(Assembly._finish(env)["inserted_and_retained"])

    def test_legacy_lift_requires_evidence(self):
        def pickup(**fields):
            metrics = dict(detail=dict(checks=dict(carry=False), **fields), fault="")
            return assess("usb-a", metrics)["checks"]["pickup"]
        self.assertEqual(pickup(), UNKNOWN)
        self.assertEqual(pickup(duration_carried_s=.3, vertical_lift_mm=12), UNKNOWN)
        self.assertEqual(pickup(duration_carried_s=.3, vertical_lift_mm=12, unsupported_ticks=1), PASS)
        self.assertEqual(pickup(duration_carried_s=0, vertical_lift_mm=12, unsupported_ticks=1), FAIL)

    def test_torque_and_final_load_still_required(self):
        r, _ = signal(10000, 64, .000125)
        r[:, 1], r[2000:8400, 1], r[8400:, 1] = 6, np.linspace(6, 12, 6400), 12
        r[2000:8400, 2], r[8400:, 2] = np.linspace(0, 12, 6400), 12
        r[:500, 50], r[500:1950, 32], r[500:, 10:12] = .02, 5., .1
        r[1950:8400, 3], r[1950:8400, 51], r[8400:, 3] = .8, .01, -3
        r[8400:, 17], r[2100:2750, 10] = .01, 0
        rate = dict(ticks=len(r), speed_ratio=0., effort_ratio=0., travel_excess=0.)
        def grade():
            return screw.decision(r, .000125, "drive", rate)
        self.assertTrue(grade()["passed"])
        self.assertFalse(grade()["diagnostics"]["drive.driven"])
        r[-1, 17] = 0
        self.assertEqual(grade()["failed"], ["drive.bearing"])
        r[-1, 17], r[:, 51] = .01, 0
        self.assertEqual(grade()["failed"], ["drive.tool_drive"])

    def test_header_requires_every_pin_and_real_pickup(self):
        r, w = signal(21000, 32)
        w.c = Box(at=np.zeros(3), R=np.eye(3), src=np.zeros(3), pitch=header.PITCH,
                  diameter=1.02, width=header.WIDTH, bend=0, sides=64)
        w.names, w.local = [f"tail{i}" for i in range(1, 7)], lambda: np.ones(3)*20
        r[:, 3], r[:, 17] = header.LAND/1000, .1
        self.rejected(9, header.grade(w, r), "pickup")
        r[:12000, 3], r[:12000, 8:10], r[1500, 8] = .006, .1, 0
        self.accepted(9, header.grade(w, r))
        w.names.pop()
        self.rejected(9, header.grade(w, r), "complete")

    def test_ffc_requires_a_loaded_verification_after_insertion(self):
        r, w = signal(30000, 52, 10e-6)
        w.c = Box(width=6., travel=2., at=np.zeros(3), table=0., thickness=.1)
        w.s = Box(c=w.c, m=w.m, R=np.eye(3))
        r[:15000, 1], r[:15000, 3], r[1, 19], r[2:15010, 8] = -.004, .001, .1, np.pi/2
        r[15000:15005, 1], r[15005:, 1], r[:17020, 22:24] = .001, .002, .1
        r[900, 22], r[15010:, 20], r[15010:, 32:44] = 0, .1, .1
        r[15020:17020, 24] = -.21
        self.accepted(10, release_tests(w, r))
        r[15020, 24] = 0
        self.rejected(10, release_tests(w, r), "loaded_proof")

    def test_card_retries_do_not_mask_incomplete_locking(self):
        r, w = signal(11000, 108)
        w.c = Box(source=np.array([-20, 0, 0]), pivot=np.array([-80, 0, 0]))
        r[:5000, 1], r[100:5000, 3] = -.020, .004
        r[5000:5100, 1], r[5100:5200, 1], r[5200:, 3] = -.002, -.00055, card.SLOT*.001
        r[5000:5200, 4], r[5000:5200, 6] = np.cos(np.deg2rad(12.)), np.sin(np.deg2rad(12.))
        r[:10, 34], r[50:5500, 10:14], r[5100:, 36:103], r[5200:, 14] = .1, .1, .1, .1
        r[5300, 17], r[5300, 8], r[5400:, 8], r[5400:, 16] = .1, .6, np.deg2rad(108), .1
        r[4000, 10], r[4700, 1] = 0, -.0028  # first approach is flat and withdrawn
        self.accepted(11, card.measures(w, r))
        r[-1, 8] = 0
        self.rejected(11, card.measures(w, r), "cam")

    def test_rail_regrasp_needs_full_pull(self):
        r, w = signal(8000, 48)
        w.c = Box(rail=35., steel=1., width=10., bias=0., pickup=[0, 0, 0], bay=0., mass=.05)
        r[:80, 34], r[20:2500, 10:14], r[80:200, 3] = .02, .1, .012
        r[200:300, 4], r[200:300, 6] = np.cos(np.deg2rad(5)), -np.sin(np.deg2rad(5))
        r[200:300, 3], r[250:, 17], r[250:300, 8] = .0027, .2, .0011
        r[300:, 8], r[300:, 19], r[300:, 21], r[300:, 39] = .0001, .2, -.2, .01
        r[400:2000, 9], r[400:2000, 20], r[:, 38] = 1.6, -.2, .4905
        r[400:2000, 38], r[2600:, 44:], r[340:370, 10:14] = -1.2, .1, 0
        self.accepted(12, rail.judge(w, r))
        r[400:1000, 9] = 0
        self.rejected(12, rail.judge(w, r), "two_sided_pull")

    def test_stationary_sensors_never_establish_success(self):
        for n, width, grade in [
            (10, 52, release_tests), (11, 108, card.measures), (12, 48, rail.judge)
        ]:
            r, w = signal(8000, width)
            w.c = Box(width=10., travel=2., at=np.zeros(3), table=0., thickness=.1,
                      source=np.array([-20, 0, 0]), pivot=np.array([-80, 0, 0]),
                      rail=35., steel=1., bias=0., pickup=[0, 0, 0], bay=0., mass=.05)
            w.s = Box(c=w.c, m=w.m, R=np.eye(3))
            self.rejected(n, grade(w, r), "pickup" if n != 12 else "from_rack")
        for n in (13, 14):
            w, r = terminal(n == 14)
            r[:, 1:] = r[0, 1:]
            self.rejected(n, wire.judge(w, r, n == 14), "take")
        for n, mode in [(15, "complete"), (16, "bearing"), (17, "install")]:
            w, r = bearing(n == 15)
            r[:, 1:] = r[0, 1:]
            with patch.object(ring, "ledge", return_value=(10., 10.)):
                self.rejected(n, ring.judge(w, r, mode), "take")

    def test_wire_regrasp_does_not_replace_pull_or_release(self):
        for n in (13, 14):
            w, r = terminal(n == 14)
            if n == 13:
                r[2300:2303, 14:18], r[2300:2303, 52] = .2, .01
            else:
                r[8560, 16], r[8860, 16] = 0, 0
            self.accepted(n, wire.judge(w, r, n == 14))
            r[241, 18] = 0
            self.rejected(n, wire.judge(w, r, n == 14), "pull")

    def test_new_clip_requires_a_new_pull(self):
        w, r = bearing(True)
        with patch.object(ring, "ledge", return_value=(10., 10.)):
            # Refit before the proof, leaving over 120 ms to settle again.
            r[7100, 44] = 0
            self.accepted(15, ring.judge(w, r, "complete"))
            # The same interruption after the only proof invalidates that proof.
            r[17500, 44] = 0
            self.rejected(15, ring.judge(w, r, "complete"), "regrasp")

    def test_support_and_snap_are_terminal_requirements(self):
        for n, mode in [(15, "complete"), (16, "bearing"), (17, "install")]:
            w, r = bearing(n == 15)
            with patch.object(ring, "ledge", return_value=(10., 10.)):
                self.accepted(n, ring.judge(w, r, mode))
                r[-1, 28] = 0
                self.rejected(n, ring.judge(w, r, mode), "weight")
                if n != 16:
                    r[-1, 28], r[-1, 44] = .2, 0
                    self.rejected(n, ring.judge(w, r, mode), "final_clip")


if __name__ == "__main__":
    unittest.main()
